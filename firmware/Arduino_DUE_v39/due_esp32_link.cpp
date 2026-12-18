#include "screen_seting.h"
#include "screen_limiter_bt.h"
#include "screen_limiter_line.h"
#include "screen_limiter_sum.h"
#include "screen_limiter_mic.h"
#include "due_esp32_link.h"
#include "screen_mikser.h"
#include "screen_vu.h"
#include "screen_eq20.h"
#include "screen_eq6_mic.h"
#include "screen_eq5_bt.h"
#include "screen_eq5_line.h"
#include "screen_tuning.h"
#include "screens.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

static const uint32_t LINK_BAUD = 115200;
static const uint8_t STX = 0x02;
static const uint8_t ETX = 0x03;

// Logowanie kazdej ramki VU/PEQ bardzo obciaza DUE i USB Serial.
// Zostawiamy diagnostyke zdarzen, ale wylaczamy lawine ramek czasu rzeczywistego.
static const bool LOG_LINK_TRAFFIC = false;
static const bool LOG_PEQ4_TX = false;

static bool rxInFrame = false;
static bool rxGotType = false;
static char rxType = 0;
static char rxBuf[128];
static size_t rxLen = 0;
static uint32_t lastRxByteMs = 0;

// SD moze byc wywolywane wewnatrz handleFrame(SUMMARY). Nie wolno wtedy
// rekurencyjnie uruchamiac parsera, bo nadpisalby dane zapisywanego kanalu.
static const size_t RX_DEFERRED_SIZE = 4096;
static uint8_t rxDeferred[RX_DEFERRED_SIZE];
static size_t rxDeferredHead = 0, rxDeferredTail = 0;
static bool rxDeferredOverflow = false;

void dueEsp32LinkCaptureRx()
{
  while (Serial2.available()) {
    int c = Serial2.read();
    if (c < 0) break;
    size_t next = (rxDeferredHead + 1) % RX_DEFERRED_SIZE;
    if (next == rxDeferredTail) {
      rxDeferredOverflow = true;
      continue;
    }
    rxDeferred[rxDeferredHead] = (uint8_t)c;
    rxDeferredHead = next;
  }
}

static int dueEsp32LinkReadBuffered()
{
  if (rxDeferredTail != rxDeferredHead) {
    int c = rxDeferred[rxDeferredTail];
    rxDeferredTail = (rxDeferredTail + 1) % RX_DEFERRED_SIZE;
    return c;
  }
  return Serial2.available() ? Serial2.read() : -1;
}

static uint32_t lastPingMs = 0;
static uint32_t pingCounter = 0;
static uint32_t lastPongMs = 0;
static bool linkAlive = false;
static bool timeoutPrinted = false;

// Stabilizacja krytycznych komend TUNING DUE -> ESP32.
// TUNE_START oraz wybor mikrofonu wymagaja teraz jawnego ACK.
// Brak ACK powoduje automatyczne ponowienie tej samej ramki.
static bool gCriticalTunePending = false;
static char gCriticalTunePayload[64] = "";
static char gCriticalTuneAckTag[24] = "";
static uint8_t gCriticalTuneAttempts = 0;
static uint32_t gCriticalTuneLastTxMs = 0;
static const uint8_t CRITICAL_TUNE_MAX_ATTEMPTS = 5;
static const uint32_t CRITICAL_TUNE_RETRY_MS = 300;

// Punkt I: handshake i stan pelnej synchronizacji MIXER.
// DUE najpierw konczy obsluge MIKSER_LOADED/READY, a dopiero po krotkiej
// przerwie potwierdza ESP32 gotowosc do przyjecia calego stanu.
static bool gMixerSyncInProgress = false;
static bool gFilterSyncReadyPending = false;
static uint32_t gFilterSyncReadyAtMs = 0;
static const uint32_t FILTERSYNC_READY_DELAY_MS = 80;

// Punkt I: kontrola kompletnosci paczki FILTERSYNC. Kazda ramka danych ma
// numer sekwencyjny i CRC16; DUE potwierdza komplet dopiero po odebraniu
// wszystkich unikalnych ramek bez bledu.
static const uint8_t FILTERSYNC_MAX_DATA_FRAMES = 80;
static uint8_t gFilterSyncExpectedFrames = 0;
static uint8_t gFilterSyncReceivedFrames = 0;
static uint8_t gFilterSyncNextSeq = 1;
static uint8_t gFilterSyncAttempt = 0;
static bool gFilterSyncHadError = false;
static bool gFilterSyncSeen[FILTERSYNC_MAX_DATA_FRAMES + 1] = { false };

static void sendFrame(char type, const char *payload)
{
  Serial2.write(STX);
  Serial2.write((uint8_t)type);
  Serial2.print(payload);
  Serial2.write(ETX);
}

bool dueEsp32LinkSendCriticalTuneCommand(const char* payload, const char* ackTag)
{
  if (payload == nullptr || ackTag == nullptr || payload[0] == '\0' || ackTag[0] == '\0') {
    return false;
  }

  if (gCriticalTunePending) {
    // Ta sama komenda jest juz w kolejce - nie tworzymy drugiej.
    if (strcmp(gCriticalTunePayload, payload) == 0 &&
        strcmp(gCriticalTuneAckTag, ackTag) == 0) {
      return true;
    }

    Serial.print("[TUNE LINK] BUSY - czekam na ACK dla: ");
    Serial.println(gCriticalTunePayload);
    return false;
  }

  strncpy(gCriticalTunePayload, payload, sizeof(gCriticalTunePayload) - 1);
  gCriticalTunePayload[sizeof(gCriticalTunePayload) - 1] = '\0';
  strncpy(gCriticalTuneAckTag, ackTag, sizeof(gCriticalTuneAckTag) - 1);
  gCriticalTuneAckTag[sizeof(gCriticalTuneAckTag) - 1] = '\0';

  gCriticalTunePending = true;
  gCriticalTuneAttempts = 1;
  gCriticalTuneLastTxMs = millis();

  sendFrame('T', gCriticalTunePayload);

  Serial.print("[TUNE LINK] TX krytyczna 1/");
  Serial.print(CRITICAL_TUNE_MAX_ATTEMPTS);
  Serial.print(" tag=");
  Serial.print(gCriticalTuneAckTag);
  Serial.print(" payload=");
  Serial.println(gCriticalTunePayload);
  return true;
}

static uint16_t filterSyncCrc16(const char* text)
{
  uint16_t crc = 0xFFFF;
  if (!text) return crc;

  while (*text) {
    crc ^= (uint8_t)(*text++);
    for (uint8_t i = 0; i < 8; ++i) {
      if (crc & 1U) crc = (uint16_t)((crc >> 1) ^ 0xA001U);
      else          crc = (uint16_t)(crc >> 1);
    }
  }
  return crc;
}

static void resetFilterSyncCounters(uint8_t expectedFrames, uint8_t attempt)
{
  gFilterSyncExpectedFrames = expectedFrames;
  gFilterSyncReceivedFrames = 0;
  gFilterSyncNextSeq = 1;
  gFilterSyncAttempt = attempt;
  gFilterSyncHadError = false;
  for (uint8_t i = 0; i <= FILTERSYNC_MAX_DATA_FRAMES; ++i) {
    gFilterSyncSeen[i] = false;
  }
}

static void redrawAfterMixerFilterSync()
{
  if (currentScreen == SCREEN_EQ5_BT) {
    drawEQ5BtScreen();
  }
  else if (currentScreen == SCREEN_EQ5_LINE) {
    drawEQ5LineScreen();
  }
  else if (currentScreen == EQ20) {
    drawEQ20Screen();
  }
  else if (currentScreen == SCREEN_EQ6_MIC) {
    drawEQ6MicScreen();
  }
  else if (currentScreen == MIXER) {
    drawMixerScreen();
  }
}

static void scheduleFilterSyncReady(const char* reason)
{
  gFilterSyncReadyPending = true;
  gFilterSyncReadyAtMs = millis() + FILTERSYNC_READY_DELAY_MS;
  Serial.print("[POINT I] Zaplanowano FILTERSYNC_READY po: ");
  Serial.println(reason ? reason : "UNKNOWN");
}

static bool parseStrictBinaryValue(const char* text, bool* valueOut)
{
  if (text == nullptr || valueOut == nullptr) return false;
  if (strcmp(text, "0") == 0) { *valueOut = false; return true; }
  if (strcmp(text, "1") == 0) { *valueOut = true;  return true; }
  return false;
}

static void handleReadbackFrame(const char *payload)
{
  // MICCLIP,0 / MICCLIP,1
  if (strncmp(payload, "MICCLIP,", 8) == 0) {
    int clip = atoi(payload + 8);
    mixerSetMicClipFromEsp32(clip == 1);
    return;
  }

  // BTCLIP,0 / BTCLIP,1
  if (strncmp(payload, "BTCLIP,", 7) == 0) {
    int clip = atoi(payload + 7);
    mixerSetBluetoothClipFromEsp32(clip == 1);
    return;
  }

  // LINECLIP,0 / LINECLIP,1
  if (strncmp(payload, "LINECLIP,", 9) == 0) {
    int clip = atoi(payload + 9);
    mixerSetLineClipFromEsp32(clip == 1);
    return;
  }

  // SUMLIMVU,x
  if (strncmp(payload, "SUMLIMVU,", 9) == 0) {
    float value01 = strtof(payload + 9, nullptr);
    mixerSetSumLimiterVuFromEsp32(value01);
    limiterSumSetLimiterVu(value01);
    return;
  }

  // SUMVU,L,R
  if (strncmp(payload, "SUMVU,", 6) == 0) {
    const char *p = payload + 6;
    char *endPtr = nullptr;

    float sumL01 = strtof(p, &endPtr);
    if (endPtr == p || *endPtr != ',') {
      return;
    }

    p = endPtr + 1;
    float sumR01 = strtof(p, &endPtr);
    if (endPtr == p) {
      return;
    }

    settingReceiveVu(false,sumL01,sumR01);
    mixerSetSumVuFromEsp32(sumL01, sumR01);
    limiterSumSetVu(true, sumL01, sumR01);
    limiterBtSetVu(true, sumL01, sumR01);
    limiterLineSetVu(true, sumL01, sumR01);
    limiterMicSetVu(true, sumL01, sumR01);
    vuSetSumFromEsp32(sumL01, sumR01);
    eq20SetSumVuFromEsp32(sumL01, sumR01);
    eq6MicSetSumVuFromEsp32(sumL01, sumR01);
    eq5BtSetSumVuFromEsp32(sumL01, sumR01);
    eq5LineSetSumVuFromEsp32(sumL01, sumR01);
    return;
  }

  // MICVU,L,R
  if (strncmp(payload, "MICVU,", 6) == 0) {
    const char *p = payload + 6;
    char *endPtr = nullptr;

    float micL01 = strtof(p, &endPtr);
    if (endPtr == p || *endPtr != ',') {
      return;
    }

    p = endPtr + 1;
    float micR01 = strtof(p, &endPtr);
    if (endPtr == p) {
      return;
    }

    mixerSetMicVuFromEsp32(micL01, micR01);
    vuSetMicFromEsp32(micL01, micR01);
    limiterMicSetVu(false, micL01, micR01);
    eq6MicSetMicVuFromEsp32(micL01, micR01);
    return;
  }

  // AUXVU,L,R
  if (strncmp(payload, "AUXVU,", 6) == 0) {
    const char *p = payload + 6;
    char *endPtr = nullptr;

    float auxL01 = strtof(p, &endPtr);
    if (endPtr == p || *endPtr != ',') {
      return;
    }

    p = endPtr + 1;
    float auxR01 = strtof(p, &endPtr);
    if (endPtr == p) {
      return;
    }

    settingReceiveVu(true,auxL01,auxR01);
    mixerSetAuxVuFromEsp32(auxL01, auxR01);
    return;
  }

  // LINEVU,L,R
  if (strncmp(payload, "LINEVU,", 7) == 0) {
    const char *p = payload + 7;
    char *endPtr = nullptr;

    float lineL01 = strtof(p, &endPtr);
    if (endPtr == p || *endPtr != ',') {
      return;
    }

    p = endPtr + 1;
    float lineR01 = strtof(p, &endPtr);
    if (endPtr == p) {
      return;
    }

    mixerSetLineVuFromEsp32(lineL01, lineR01);
    vuSetLineFromEsp32(lineL01, lineR01);
    limiterLineSetVu(false, lineL01, lineR01);
    eq5LineSetLineVuFromEsp32(lineL01, lineR01);
    return;
  }

  // BTVU,L,R
  if (strncmp(payload, "BTVU,", 5) == 0) {
    const char *p = payload + 5;
    char *endPtr = nullptr;

    float btL01 = strtof(p, &endPtr);
    if (endPtr == p || *endPtr != ',') {
      return;
    }

    p = endPtr + 1;
    float btR01 = strtof(p, &endPtr);
    if (endPtr == p) {
      return;
    }

    mixerSetBluetoothVuFromEsp32(btL01, btR01);
    vuSetBtFromEsp32(btL01, btR01);
    limiterBtSetVu(false, btL01, btR01);
    eq5BtSetBtVuFromEsp32(btL01, btR01);
    return;
  }

  // stary format awaryjny
  if (strncmp(payload, "SUM,", 4) == 0) {
    return;
  }
}

static void handleFrame(char type, const char *payload)
{
  if (LOG_LINK_TRAFFIC) {
    Serial.print("[ESP32->DUE] type=");
    Serial.print(type);
    Serial.print(" payload=");
    Serial.println(payload);
  }

  if(type=='S' && (strncmp(payload,"SINESTATE,",10)==0 || strncmp(payload,"SINEACK,",8)==0)) {
    bool ack=strncmp(payload,"SINEACK,",8)==0;unsigned long v[4];char tail=0;
    if(sscanf(payload+(ack?8:10),"%lu,%lu,%lu,%lu%c",&v[0],&v[1],&v[2],&v[3],&tail)==4)settingReceiveSine(v,ack);
    return;
  }
  if(type=='S' && strncmp(payload,"SINEERR,",8)==0){settingSineReadError(payload+8);return;}
  if(type=='S' && (strncmp(payload,"SWEEPSTATE,",11)==0 || strncmp(payload,"SWEEPACK,",9)==0)) {
    bool ack=strncmp(payload,"SWEEPACK,",9)==0;
    unsigned long v[4];char tail=0;
    if(sscanf(payload+(ack?9:11),"%lu,%lu,%lu,%lu%c",&v[0],&v[1],&v[2],&v[3],&tail)==4)
      settingReceiveSweep(v,ack);
    return;
  }
  if(type=='S' && strncmp(payload,"SWEEPERR,",9)==0){settingSweepRemoteError();return;}
  if(type=='S' && strncmp(payload,"GENSTATE,",9)==0) {
    int v[7];char tail=0;
    if(sscanf(payload+9,"%d,%d,%d,%d,%d,%d,%d%c",&v[0],&v[1],&v[2],&v[3],&v[4],&v[5],&v[6],&tail)==7)
      settingReceiveGenerators(v);
    return;
  }
  if(type=='S' && strncmp(payload,"GENACK,",7)==0) {
    int id,value;char tail=0;
    if(sscanf(payload+7,"%d,%d%c",&id,&value,&tail)==2)settingGeneratorAck(id,value);
    return;
  }
  if(type=='S' && strncmp(payload,"GENERR,",7)==0){settingGeneratorsUnavailable();return;}
  if(type=='S' && (strncmp(payload,"LINESRCSTATE,",13)==0 || strncmp(payload,"LINESRCACK,",11)==0 || strncmp(payload,"LINEGAINACK,",12)==0)) {
    const bool gainAck=strncmp(payload,"LINEGAINACK,",12)==0;
    const bool ack=strncmp(payload,"LINESRCACK,",11)==0;
    const char* p=payload+(gainAck?12:(ack?11:13));
    if((p[0]=='0' || p[0]=='1') && p[1]==',') {
      char* end=nullptr;const float db=strtof(p+2,&end);
      if(end!=p+2 && *end=='\0' && isfinite(db) && db>=-20.001f && db<=30.001f) {
        if(gainAck)mixerReceiveLineGain(p[0]=='1',db);
        else mixerReceiveLineSource(p[0]=='1',ack,db);
      }
    }
    return;
  }
  if(type=='S' && strncmp(payload,"LINESRCERR,",11)==0) {
    mixerLineSourceUnavailable();return;
  }
  if (type == 'S' && strncmp(payload,"SETTINGSTATE,",13)==0) {
    int inside,eqOff,limiter,n=0;
    if(sscanf(payload+13,"%d,%d,%d%n",&inside,&eqOff,&limiter,&n)==3 &&
       payload[13+n]=='\0' && (inside==0||inside==1) &&
       (eqOff==0||eqOff==1) && (limiter==0||limiter==1))
      settingReceiveState(inside!=0,eqOff!=0,limiter!=0);
    return;
  }
  if (type == 'S' && strncmp(payload,"SETTINGERR,",11)==0) {
    settingStateUnavailable();return;
  }
  if (type == 'S' && strncmp(payload,"SUMEQ20PP,",10)==0) {
    if(strcmp(payload+10,"0")==0 || strcmp(payload+10,"1")==0)
      mixerSetSumEq20PrePostState(payload[10]=='1',currentScreen==MIXER);
    return;
  }

  // ACK/NACK krytycznych komend TUNING.
  if (strncmp(payload, "TUNE_CMD_ACK,", 13) == 0) {
    const char* tag = payload + 13;

    if (gCriticalTunePending && strcmp(tag, gCriticalTuneAckTag) == 0) {
      Serial.print("[TUNE LINK] ACK ");
      Serial.print(tag);
      Serial.print(" po probie ");
      Serial.print(gCriticalTuneAttempts);
      Serial.print("/");
      Serial.println(CRITICAL_TUNE_MAX_ATTEMPTS);

      gCriticalTunePending = false;
      gCriticalTunePayload[0] = '\0';
      gCriticalTuneAckTag[0] = '\0';
      gCriticalTuneAttempts = 0;
    } else {
      Serial.print("[TUNE LINK] ACK spozniony/nieoczekiwany: ");
      Serial.println(payload);
    }
    return;
  }

  if (strncmp(payload, "TUNE_CMD_NACK,", 14) == 0) {
    const char* tag = payload + 14;
    Serial.print("[TUNE LINK] NACK z ESP32: ");
    Serial.println(tag);

    if (gCriticalTunePending && strcmp(tag, gCriticalTuneAckTag) == 0) {
      gCriticalTunePending = false;
      gCriticalTunePayload[0] = '\0';
      gCriticalTuneAckTag[0] = '\0';
      gCriticalTuneAttempts = 0;
    }

    char statusLine[64];
    snprintf(statusLine, sizeof(statusLine), "ERROR,UART NACK %s", tag);
    tuningAddAutoEqStatusLine(statusLine);
    return;
  }

  // Potwierdzenia zaladowania programu ADAU1452 z ESP32.
  // ESP32 moze przyslac je typem 'T' albo innym typem sterujacym,
  // dlatego sprawdzamy payload niezaleznie od typu ramki.
  if (strcmp(payload, "TUNE_LOADED") == 0) {
    Serial.println("[DUE] Potwierdzenie: TUNE_LOADED");
    tuningSetLoadedFromESP32();
    return;
  }

  if (strcmp(payload, "MIKSER_LOADED") == 0 || strcmp(payload, "MIXER_LOADED") == 0) {
    Serial.println("[DUE] Potwierdzenie: MIKSER_LOADED");
    tuningSetMixerLoadedFromESP32();
    scheduleFilterSyncReady("MIKSER_LOADED");
    return;
  }

  // Status bezpiecznego ladowania DSP: proba / retry / blad krytyczny.
  if (strncmp(payload, "LOAD_ATTEMPT,", 13) == 0) {
    char which[12] = "";
    unsigned int attempt = 0;
    unsigned int maxAttempts = 0;

    if (sscanf(payload, "LOAD_ATTEMPT,%11[^,],%u,%u",
               which, &attempt, &maxAttempts) == 3) {
      Serial.print("[DUE] DSP load attempt: ");
      Serial.println(payload);
      tuningSetLoadAttemptFromESP32(which, (uint8_t)attempt, (uint8_t)maxAttempts);
    }
    return;
  }

  if (strncmp(payload, "LOAD_RETRY,", 11) == 0) {
    char which[12] = "";
    unsigned int nextAttempt = 0;
    unsigned int maxAttempts = 0;

    if (sscanf(payload, "LOAD_RETRY,%11[^,],%u,%u",
               which, &nextAttempt, &maxAttempts) == 3) {
      Serial.print("[DUE] DSP load retry: ");
      Serial.println(payload);
      tuningSetLoadRetryFromESP32(which, (uint8_t)nextAttempt, (uint8_t)maxAttempts);
    }
    return;
  }

  if (strncmp(payload, "LOAD_ERROR_FATAL,", 17) == 0) {
    const char* which = payload + 17;
    Serial.print("[DUE] DSP LOAD FATAL: ");
    Serial.println(which);
    tuningSetLoadFatalFromESP32(which);
    return;
  }

  // Zgodnosc wsteczna ze starszym ESP32: zwykly LOAD_ERROR tez traktujemy
  // jako stan krytyczny, bo nie mamy wtedy potwierdzenia poprawnego programu DSP.
  if (strncmp(payload, "LOAD_ERROR,", 11) == 0) {
    const char* which = payload + 11;
    Serial.print("[DUE] DSP LOAD ERROR (legacy): ");
    Serial.println(which);
    tuningSetLoadFatalFromESP32(which);
    return;
  }

  if (type == 'H') {
    if (strcmp(payload, "READY") == 0) {
      linkAlive = true;
      lastPongMs = millis();
      timeoutPrinted = false;
      Serial.println("[DUE] ESP32 READY");
      scheduleFilterSyncReady("READY");
      return;
    }

    if (strncmp(payload, "PONG,", 5) == 0) {
      linkAlive = true;
      lastPongMs = millis();
      timeoutPrinted = false;

      Serial.print("[DUE] Otrzymano ");
      Serial.println(payload);
      return;
    }
  }

  if (type == 'A') {
    // AutoEQ / AutoTune status z ESP32.
    // Tylko wyswietlanie na ekranie Tuning - bez zmiany logiki sterowania.
    tuningAddAutoEqStatusLine(payload);
    return;
  }

  if (type == 'M') {
    if (strncmp(payload, "MASTER,", 7) == 0) {
      float db = atof(payload + 7);
      if(!limiterSumFaderDragActive()) mixerSetMasterDb(db, true);
      Serial.print("[DUE] MASTER z ESP32: ");
      Serial.println(db, 1);
      return;
    }
  }

  if (type == 'B') {
    if (strncmp(payload, "BT,", 3) == 0) {
      float db = atof(payload + 3);
      mixerSetBluetoothDb(db, true);
      Serial.print("[DUE] BT gain z ESP32: ");
      Serial.println(db, 1);
      return;
    }
  }

  if (type == 'I') {
    if (strncmp(payload, "MIC,", 4) == 0) {
      float db = atof(payload + 4);
      mixerSetMicGainDb(db, true);
      Serial.print("[DUE] MIC gain z ESP32: ");
      Serial.println(db, 1);
      return;
    }
  }

  if (type == 'S') {
    const bool redrawMixerNow = !gMixerSyncInProgress;

    // Punkt I audytu: pelna synchronizacja filtrow MIXER.
    // BEGIN podaje liczbe oczekiwanych ramek i numer proby. Dane synchronizacji
    // sa opakowane jako FS,<seq>,<CRC16>,<payload>. Dopiero poprawny komplet
    // jest potwierdzany do ESP32 przez FILTERSYNC_ACK,OK.
    if (strncmp(payload, "FILTERSYNC,BEGIN,", 17) == 0) {
      unsigned int expected = 0;
      unsigned int attempt = 0;
      if (sscanf(payload, "FILTERSYNC,BEGIN,%u,%u", &expected, &attempt) == 2 &&
          expected > 0 && expected <= FILTERSYNC_MAX_DATA_FRAMES &&
          attempt > 0 && attempt <= 255) {
        gMixerSyncInProgress = true;
        resetFilterSyncCounters((uint8_t)expected, (uint8_t)attempt);
        Serial.print("[POINT I] Synchronizacja filtrow MIXER: BEGIN | expected=");
        Serial.print(expected);
        Serial.print(" | attempt=");
        Serial.println(attempt);
      } else {
        gMixerSyncInProgress = false;
        Serial.print("[POINT I] ODRZUCAM uszkodzony FILTERSYNC BEGIN: ");
        Serial.println(payload);
      }
      return;
    }

    if (strncmp(payload, "FS,", 3) == 0) {
      if (!gMixerSyncInProgress) {
        Serial.print("[POINT I] ODRZUCAM ramke FS poza synchronizacja: ");
        Serial.println(payload);
        return;
      }

      const char* pSeq = payload + 3;
      char* endSeq = nullptr;
      unsigned long seq = strtoul(pSeq, &endSeq, 10);
      if (endSeq == pSeq || *endSeq != ',') {
        gFilterSyncHadError = true;
        Serial.print("[POINT I] FILTERSYNC ERROR: zly numer sekwencji: ");
        Serial.println(payload);
        return;
      }

      const char* pCrc = endSeq + 1;
      char* endCrc = nullptr;
      unsigned long crcRx = strtoul(pCrc, &endCrc, 16);
      if (endCrc == pCrc || *endCrc != ',') {
        gFilterSyncHadError = true;
        Serial.print("[POINT I] FILTERSYNC ERROR: zly CRC field: ");
        Serial.println(payload);
        return;
      }

      const char* innerPayload = endCrc + 1;
      if (seq == 0 || seq > gFilterSyncExpectedFrames || seq > FILTERSYNC_MAX_DATA_FRAMES) {
        gFilterSyncHadError = true;
        Serial.print("[POINT I] FILTERSYNC ERROR: seq poza zakresem: ");
        Serial.println(seq);
        return;
      }

      const uint16_t crcCalc = filterSyncCrc16(innerPayload);
      if ((uint16_t)crcRx != crcCalc) {
        gFilterSyncHadError = true;
        Serial.print("[POINT I] FILTERSYNC ERROR: CRC seq=");
        Serial.print(seq);
        Serial.print(" rx=0x");
        Serial.print((unsigned int)crcRx, HEX);
        Serial.print(" calc=0x");
        Serial.println((unsigned int)crcCalc, HEX);
        if (seq >= gFilterSyncNextSeq) gFilterSyncNextSeq = (uint8_t)(seq + 1);
        return;
      }

      if (gFilterSyncSeen[seq]) {
        gFilterSyncHadError = true;
        Serial.print("[POINT I] FILTERSYNC ERROR: duplikat seq=");
        Serial.println(seq);
        return;
      }

      if (seq != gFilterSyncNextSeq) {
        gFilterSyncHadError = true;
        Serial.print("[POINT I] FILTERSYNC ERROR: kolejnosc, expected seq=");
        Serial.print(gFilterSyncNextSeq);
        Serial.print(" got=");
        Serial.println(seq);
      }

      gFilterSyncSeen[seq] = true;
      gFilterSyncReceivedFrames++;
      while (gFilterSyncNextSeq <= gFilterSyncExpectedFrames &&
             gFilterSyncSeen[gFilterSyncNextSeq]) {
        gFilterSyncNextSeq++;
      }

      // Payload ma prawidlowy numer i CRC - zastosuj go normalnym parserem.
      // gMixerSyncInProgress pozostaje true, wiec nie ma odrysowania po kazdej ramce.
      handleFrame('S', innerPayload);
      return;
    }

    if (strncmp(payload, "FILTERSYNC,DONE,", 16) == 0) {
      unsigned int expected = 0;
      unsigned int attempt = 0;
      const bool parsed = (sscanf(payload, "FILTERSYNC,DONE,%u,%u", &expected, &attempt) == 2);
      const bool metadataOk = parsed &&
                              expected == gFilterSyncExpectedFrames &&
                              attempt == gFilterSyncAttempt;
      const bool complete = gMixerSyncInProgress && metadataOk &&
                            !gFilterSyncHadError &&
                            gFilterSyncReceivedFrames == gFilterSyncExpectedFrames &&
                            gFilterSyncNextSeq == (uint8_t)(gFilterSyncExpectedFrames + 1);

      char ack[64];
      snprintf(ack, sizeof(ack), "FILTERSYNC_ACK,%s,%u,%u,%u",
               complete ? "OK" : "ERROR",
               (unsigned)gFilterSyncReceivedFrames,
               (unsigned)gFilterSyncExpectedFrames,
               (unsigned)gFilterSyncAttempt);
      sendFrame('S', ack);

      if (complete) {
        gMixerSyncInProgress = false;
        Serial.print("[POINT I] Synchronizacja filtrow MIXER: SYNC OK | komplet ");
        Serial.print(gFilterSyncReceivedFrames);
        Serial.print("/");
        Serial.print(gFilterSyncExpectedFrames);
        Serial.print(" | attempt=");
        Serial.println(gFilterSyncAttempt);
        redrawAfterMixerFilterSync();
      } else {
        gMixerSyncInProgress = false;
        Serial.print("[POINT I] Synchronizacja filtrow MIXER: SYNC ERROR | got=");
        Serial.print(gFilterSyncReceivedFrames);
        Serial.print(" expected=");
        Serial.print(gFilterSyncExpectedFrames);
        Serial.print(" | attempt=");
        Serial.println(gFilterSyncAttempt);
      }
      return;
    }

    if (strncmp(payload, "FILTERSYNC,FAILED,", 18) == 0) {
      gMixerSyncInProgress = false;
      Serial.print("[POINT I] FILTERSYNC FAILED po stronie ESP32: ");
      Serial.println(payload);
      return;
    }

    if (strncmp(payload, "FILTERSYNC,ABORT", 16) == 0) {
      gMixerSyncInProgress = false;
      Serial.print("[POINT I] Synchronizacja MIXER przerwana: ");
      Serial.println(payload);
      return;
    }

    if (strncmp(payload, "BTPEQ4,", 7) == 0) {
      unsigned int band = 0;
      float freqHz = 0.0f, q = 0.0f, db = 0.0f;
      if (sscanf(payload + 7, "%u,%f,%f,%f", &band, &freqHz, &q, &db) == 4 && band < 4) {
        eq5BtSetPeq4BandFromEsp32((uint8_t)band, freqHz, q, db);
      }
      return;
    }

    if (strncmp(payload, "LINEPEQ4,", 9) == 0) {
      unsigned int band = 0;
      float freqHz = 0.0f, q = 0.0f, db = 0.0f;
      if (sscanf(payload + 9, "%u,%f,%f,%f", &band, &freqHz, &q, &db) == 4 && band < 4) {
        eq5LineSetPeq4BandFromEsp32((uint8_t)band, freqHz, q, db);
      }
      return;
    }

    if (strncmp(payload, "MICEQ6,", 7) == 0) {
      unsigned int band = 0;
      float db = 0.0f;
      if (sscanf(payload + 7, "%u,%f", &band, &db) == 2 && band < 6) {
        eq6MicSetBandDbFromEsp32((uint8_t)band, db);
      }
      return;
    }

    if (strncmp(payload, "EQ20,", 5) == 0) {
      char channel = 0;
      unsigned int band = 0;
      float db = 0.0f;
      if (sscanf(payload + 5, "%c,%u,%f", &channel, &band, &db) == 3 && band < 20) {
        eq20SetBandDbFromEsp32(channel, (uint8_t)band, db);
      }
      return;
    }

    if (strncmp(payload, "SUBBASS,", 8) == 0) {
      float freqHz = 0.0f, db = 0.0f;
      if (sscanf(payload + 8, "%f,%f", &freqHz, &db) == 2) {
        mixerSetSubBassFromEsp32(freqHz, db, false);
      }
      return;
    }

    // Stany mikrofonow w programie Tuning:
    // TUNEMICIN  = ReadBack4_2 -> Mic Inside
    // TUNEMICOUT = ReadBack4   -> Mic Outside
    // Wartosc 1 = brak sygnalu >= -40 dB, wartosc 0 = sygnal obecny.
    if (strncmp(payload, "TUNEMICIN,", 10) == 0) {
      int rb = atoi(payload + 10);
      tuningSetMicInsideReadbackFromESP32(rb != 0);
      Serial.print("[DUE] TUNEMICIN = ");
      Serial.println(rb);
      return;
    }

    if (strncmp(payload, "TUNEMICOUT,", 11) == 0) {
      int rb = atoi(payload + 11);
      tuningSetMicOutsideReadbackFromESP32(rb != 0);
      Serial.print("[DUE] TUNEMICOUT = ");
      Serial.println(rb);
      return;
    }

    if (strncmp(payload, "SIGMIC,", 7) == 0) {
      bool active = false;
      if (!parseStrictBinaryValue(payload + 7, &active)) {
        Serial.print("[DUE] ODRZUCAM uszkodzone SIGMIC: ");
        Serial.println(payload);
        return;
      }
      mixerSetMicSignalState(active, redrawMixerNow);
      Serial.print("[DUE] SIGMIC = ");
      Serial.println(active ? 1 : 0);
      return;
    }

    if (strncmp(payload, "SIGBT,", 6) == 0) {
      bool active = false;
      if (!parseStrictBinaryValue(payload + 6, &active)) {
        Serial.print("[DUE] ODRZUCAM uszkodzone SIGBT: ");
        Serial.println(payload);
        return;
      }
      mixerSetBluetoothSignalState(active, redrawMixerNow);
      Serial.print("[DUE] SIGBT = ");
      Serial.println(active ? 1 : 0);
      return;
    }

    if (strncmp(payload, "SIGLINE,", 8) == 0) {
      bool active = false;
      if (!parseStrictBinaryValue(payload + 8, &active)) {
        Serial.print("[DUE] ODRZUCAM uszkodzone SIGLINE: ");
        Serial.println(payload);
        return;
      }
      mixerSetLineSignalState(active, redrawMixerNow);
      Serial.print("[DUE] SIGLINE = ");
      Serial.println(active ? 1 : 0);
      return;
    }

    if (strncmp(payload, "MICSW,", 6) == 0) {
      mixerSetMicSwitchState(atoi(payload + 6) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "BTSW,", 5) == 0) {
      mixerSetBluetoothSwitchState(atoi(payload + 5) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "LINESW,", 7) == 0) {
      mixerSetLineSwitchState(atoi(payload + 7) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "AUXSW,", 6) == 0) {
      mixerSetAuxSwitchState(atoi(payload + 6) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "SUMSW,", 6) == 0) {
      mixerSetSumSwitchState(atoi(payload + 6) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "MICLIM,", 7) == 0) {
      mixerSetMicLimiterState(atoi(payload + 7) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "BTSC", 4) == 0) {Serial.print("[BT LIMITER RX] ");Serial.println(payload);}
    if(strncmp(payload,"BTMEMSTATE,",11)==0){
      unsigned mask=0;int active=0,used=0;
      if(sscanf(payload+11,"%u,%d%n",&mask,&active,&used)==2 && payload[11+used]=='\0' && mask<=127 && active>=0 && active<=7)limiterBtMemoryState((uint8_t)mask,active);
      else limiterBtMemoryError("FORMAT");return;
    }
    if(strncmp(payload,"BTMEMACK,",9)==0){
      char action[5]={0};unsigned mask=0;int slot=0,active=0,used=0;
      if(sscanf(payload+9,"%4[^,],%d,%u,%d%n",action,&slot,&mask,&active,&used)==4 && payload[9+used]=='\0' && slot>=1 && slot<=7 && mask<=127 && active>=0 && active<=7 && (strcmp(action,"SAVE")==0||strcmp(action,"LOAD")==0))limiterBtMemoryAck(strcmp(action,"SAVE")==0,slot,(uint8_t)mask,active);
      else limiterBtMemoryError("FORMAT");return;
    }
    if(strncmp(payload,"BTMEMERR,",9)==0){limiterBtMemoryError(payload+9);return;}
    if(strncmp(payload,"BTCRSTATE,",10)==0){
      float v[4],g;int used=0;
      if(sscanf(payload+10,"%f,%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&g,&used)==5 && payload[10+used]=='\0')limiterBtSetCurve(v,g);
      else limiterBtCurveError("FORMAT");
      return;
    }
    if(strncmp(payload,"BTCRERR,",8)==0){limiterBtCurveError(payload+8);return;}
    if (strncmp(payload,"BTSCRESETOK,",12)==0){
      float v[4];int used=0;
      if(sscanf(payload+12,"%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&used)==4 && payload[12+used]=='\0')limiterBtResetDone(v);
      else limiterBtScalarError("FORMAT");
      return;
    }
    if (strncmp(payload, "BTSCSTATE,", 10) == 0) {
      float v[4]; int used=0;
      if(sscanf(payload+10,"%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&used)==4 && payload[10+used]=='\0')
        limiterBtSetScalars(v);
      else limiterBtScalarError("FORMAT");
      return;
    }
    if(strncmp(payload,"BTSCERR,",8)==0){limiterBtScalarError(payload+8);return;}
    if(strncmp(payload,"LNMEMSTATE,",11)==0){
      unsigned mask=0;int active=0,used=0;
      if(sscanf(payload+11,"%u,%d%n",&mask,&active,&used)==2 && payload[11+used]=='\0' && mask<=127 && active>=0 && active<=7)limiterLineMemoryState((uint8_t)mask,active);
      else limiterLineMemoryError("FORMAT");return;
    }
    if(strncmp(payload,"LNMEMACK,",9)==0){
      char action[5]={0};unsigned mask=0;int slot=0,active=0,used=0;
      if(sscanf(payload+9,"%4[^,],%d,%u,%d%n",action,&slot,&mask,&active,&used)==4 && payload[9+used]=='\0' && slot>=1 && slot<=7 && mask<=127 && active>=0 && active<=7 && (strcmp(action,"SAVE")==0||strcmp(action,"LOAD")==0))limiterLineMemoryAck(strcmp(action,"SAVE")==0,slot,(uint8_t)mask,active);
      else limiterLineMemoryError("FORMAT");return;
    }
    if(strncmp(payload,"LNMEMERR,",9)==0){limiterLineMemoryError(payload+9);return;}
    if(strncmp(payload,"LNCRSTATE,",10)==0){
      float v[4],g;int used=0;
      if(sscanf(payload+10,"%f,%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&g,&used)==5 && payload[10+used]=='\0')limiterLineSetCurve(v,g);
      else limiterLineCurveError("FORMAT");
      return;
    }
    if(strncmp(payload,"LNCRERR,",8)==0){limiterLineCurveError(payload+8);return;}
    if (strncmp(payload,"LNSCRESETOK,",12)==0){
      float v[4];int used=0;
      if(sscanf(payload+12,"%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&used)==4 && payload[12+used]=='\0')limiterLineResetDone(v);
      else limiterLineScalarError("FORMAT");
      return;
    }
    if (strncmp(payload, "LNSCSTATE,", 10) == 0) {
      float v[4]; int used=0;
      if(sscanf(payload+10,"%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&used)==4 && payload[10+used]=='\0')
        limiterLineSetScalars(v);
      else limiterLineScalarError("FORMAT");
      return;
    }
    if(strncmp(payload,"LNSCERR,",8)==0){limiterLineScalarError(payload+8);return;}
    if(strncmp(payload,"SMMEMSTATE,",11)==0){
      unsigned mask=0;int active=0,used=0;
      if(sscanf(payload+11,"%u,%d%n",&mask,&active,&used)==2 && payload[11+used]=='\0' && mask<=127 && active>=0 && active<=7)limiterSumMemoryState((uint8_t)mask,active);
      else limiterSumMemoryError("FORMAT");return;
    }
    if(strncmp(payload,"SMMEMACK,",9)==0){
      char action[5]={0};unsigned mask=0;int slot=0,active=0,used=0;
      if(sscanf(payload+9,"%4[^,],%d,%u,%d%n",action,&slot,&mask,&active,&used)==4 && payload[9+used]=='\0' && slot>=1 && slot<=7 && mask<=127 && active>=0 && active<=7 && (strcmp(action,"SAVE")==0||strcmp(action,"LOAD")==0))limiterSumMemoryAck(strcmp(action,"SAVE")==0,slot,(uint8_t)mask,active);
      else limiterSumMemoryError("FORMAT");return;
    }
    if(strncmp(payload,"SMMEMERR,",9)==0){limiterSumMemoryError(payload+9);return;}
    if(strncmp(payload,"SMCRSTATE,",10)==0){
      float v[4],g;int used=0;
      if(sscanf(payload+10,"%f,%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&g,&used)==5 && payload[10+used]=='\0')limiterSumSetCurve(v,g);
      else limiterSumCurveError("FORMAT");
      return;
    }
    if(strncmp(payload,"SMCRERR,",8)==0){limiterSumCurveError(payload+8);return;}
    if (strncmp(payload,"SMSCRESETOK,",12)==0){
      float v[4];int used=0;
      if(sscanf(payload+12,"%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&used)==4 && payload[12+used]=='\0')limiterSumResetDone(v);
      else limiterSumScalarError("FORMAT");
      return;
    }
    if (strncmp(payload, "SMSCSTATE,", 10) == 0) {
      float v[4]; int used=0;
      if(sscanf(payload+10,"%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&used)==4 && payload[10+used]=='\0')
        limiterSumSetScalars(v);
      else limiterSumScalarError("FORMAT");
      return;
    }
    if(strncmp(payload,"SMSCERR,",8)==0){limiterSumScalarError(payload+8);return;}
    if(strncmp(payload,"MCMEMSTATE,",11)==0){
      unsigned mask=0;int active=0,used=0;
      if(sscanf(payload+11,"%u,%d%n",&mask,&active,&used)==2 && payload[11+used]=='\0' && mask<=127 && active>=0 && active<=7)limiterMicMemoryState((uint8_t)mask,active);
      else limiterMicMemoryError("FORMAT");return;
    }
    if(strncmp(payload,"MCMEMACK,",9)==0){
      char action[5]={0};unsigned mask=0;int slot=0,active=0,used=0;
      if(sscanf(payload+9,"%4[^,],%d,%u,%d%n",action,&slot,&mask,&active,&used)==4 && payload[9+used]=='\0' && slot>=1 && slot<=7 && mask<=127 && active>=0 && active<=7 && (strcmp(action,"SAVE")==0||strcmp(action,"LOAD")==0))limiterMicMemoryAck(strcmp(action,"SAVE")==0,slot,(uint8_t)mask,active);
      else limiterMicMemoryError("FORMAT");return;
    }
    if(strncmp(payload,"MCMEMERR,",9)==0){limiterMicMemoryError(payload+9);return;}
    if(strncmp(payload,"MCCRSTATE,",10)==0){
      float v[4],g;int used=0;
      if(sscanf(payload+10,"%f,%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&g,&used)==5 && payload[10+used]=='\0')limiterMicSetCurve(v,g);
      else limiterMicCurveError("FORMAT");
      return;
    }
    if(strncmp(payload,"MCCRERR,",8)==0){limiterMicCurveError(payload+8);return;}
    if (strncmp(payload,"MCSCRESETOK,",12)==0){
      float v[4];int used=0;
      if(sscanf(payload+12,"%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&used)==4 && payload[12+used]=='\0')limiterMicResetDone(v);
      else limiterMicScalarError("FORMAT");
      return;
    }
    if (strncmp(payload, "MCSCSTATE,", 10) == 0) {
      float v[4]; int used=0;
      if(sscanf(payload+10,"%f,%f,%f,%f%n",&v[0],&v[1],&v[2],&v[3],&used)==4 && payload[10+used]=='\0')
        limiterMicSetScalars(v);
      else limiterMicScalarError("FORMAT");
      return;
    }
    if(strncmp(payload,"MCSCERR,",8)==0){limiterMicScalarError(payload+8);return;}
    if(strncmp(payload,"CMD_REJECTED,",13)==0){limiterBtScalarError("MODE");limiterLineScalarError("MODE");limiterMicScalarError("MODE");limiterSumScalarError("MODE");}
    if (strncmp(payload, "BTLIM,", 6) == 0) {
      mixerSetBluetoothLimiterState(atoi(payload + 6) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "LINELIM,", 8) == 0) {
      mixerSetLineLimiterState(atoi(payload + 8) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "SUMLIM,", 7) == 0) {
      mixerSetSumLimiterState(atoi(payload + 7) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "MICDBL,", 7) == 0) {
      mixerSetMicDoublerState(atoi(payload + 7) != 0, redrawMixerNow);
      return;
    }
    if (strncmp(payload, "MICDBLG,", 8) == 0) {
      mixerSetMicDoublerStrengthDb(atof(payload + 8), redrawMixerNow);
      return;
    }

    if (strncmp(payload, "MASTER,", 7) == 0) {
      if(!limiterSumFaderDragActive()) mixerSetMasterDb(atof(payload + 7), redrawMixerNow);
      return;
    }
    if (strncmp(payload, "MIC,", 4) == 0) {
      mixerSetMicGainDb(atof(payload + 4), redrawMixerNow);
      return;
    }
    if (strncmp(payload, "MICFDB,", 7) == 0) {
      if(!limiterMicFaderDragActive()) mixerSetMicFaderDb(atof(payload + 7), redrawMixerNow);
      return;
    }
    if (strncmp(payload, "BT,", 3) == 0) {
      mixerSetBluetoothDb(atof(payload + 3), redrawMixerNow);
      return;
    }
    if (strncmp(payload, "BTFDB,", 6) == 0) {
      if(!limiterBtFaderDragActive()) mixerSetBluetoothFaderDb(atof(payload + 6), redrawMixerNow);
      return;
    }
    if (strncmp(payload, "LINE,", 5) == 0) {
      mixerSetLineGainDb(atof(payload + 5), redrawMixerNow);
      return;
    }
    if (strncmp(payload, "LINEFDB,", 8) == 0) {
      if(!limiterLineFaderDragActive()) mixerSetLineFaderDb(atof(payload + 8), redrawMixerNow);
      return;
    }
    if (strncmp(payload, "AUXFDB,", 7) == 0) {
      mixerSetAuxFaderDb(atof(payload + 7), redrawMixerNow);
      return;
    }
  }

  if (type == 'R') {
    handleReadbackFrame(payload);
    return;
  }
}

void dueEsp32LinkBegin()
{
  rxDeferredHead = rxDeferredTail = 0;
  rxDeferredOverflow = false;
  Serial2.begin(LINK_BAUD);
  Serial.println("[DUE] Serial2 start (ESP32), baud=115200");

  delay(50);
  sendFrame('H', "HELLO");
  Serial.println("[DUE] Wyslano HELLO");
}

// Only interactive MIXER EQ edits enter this queue. Presets stay immediate.
// Snapshot values: incoming readback must not replace a pending finger position.
struct EqDragValue { bool pending; float frequency, q, db; };
static EqDragValue eqDrag[54] = {};
static uint32_t eqDragLastMs = 0;
static bool eqDragSent = false;

static void queueEqDrag(unsigned slot, float frequency, float q, float db)
{
  if (slot >= 54) return;
  eqDrag[slot] = {true, frequency, q, db};
}

void dueEsp32LinkQueueMicEq6BandDb(uint8_t band, float db)
{
  if (band < 6) queueEqDrag(band, 0, 0, db);
}
void dueEsp32LinkQueueBtPeq4Band(uint8_t band, float frequency, float q, float db)
{
  if (band < 4) queueEqDrag(6 + band, frequency, q, db);
}
void dueEsp32LinkQueueLinePeq4Band(uint8_t band, float frequency, float q, float db)
{
  if (band < 4) queueEqDrag(10 + band, frequency, q, db);
}
void dueEsp32LinkQueueEq20BandDb(char channel, uint8_t band, float db)
{
  if (band < 20 && (channel == 'L' || channel == 'R'))
    queueEqDrag(14 + 2 * band + (channel == 'R'), 0, 0, db);
}

void dueEsp32LinkFlushEqDrag()
{
  bool sent = false;
  for (unsigned slot = 0; slot < 54; ++slot) {
    if (!eqDrag[slot].pending) continue;
    EqDragValue value = eqDrag[slot];
    eqDrag[slot].pending = false;
    if (slot < 6) dueEsp32LinkSendMicEq6BandDb(slot, value.db);
    else if (slot < 10) dueEsp32LinkSendBtPeq4Band(slot - 6, value.frequency, value.q, value.db);
    else if (slot < 14) dueEsp32LinkSendLinePeq4Band(slot - 10, value.frequency, value.q, value.db);
    else dueEsp32LinkSendEq20BandDb((slot - 14) % 2 ? 'R' : 'L', (slot - 14) / 2, value.db);
    sent = true;
  }
  if (sent) { eqDragLastMs = millis(); eqDragSent = true; }
}

static void serviceEqDrag()
{
  // A mode transition must never carry an old MIXER edit into TUNING.
  if (currentScreen != EQ20 && currentScreen != SCREEN_EQ6_MIC &&
      currentScreen != SCREEN_EQ5_BT && currentScreen != SCREEN_EQ5_LINE) {
    for (unsigned i = 0; i < 54; ++i) eqDrag[i].pending = false;
    return;
  }
  if (!eqDragSent || (uint32_t)(millis() - eqDragLastMs) >= 40)
    dueEsp32LinkFlushEqDrag();
}

void dueEsp32LinkUpdate()
{
  serviceEqDrag();
  if (rxDeferredOverflow) {
    Serial.println("[DUE] RX SD queue overflow - utrata danych");
    rxDeferredOverflow = false;
  }
  int nextByte;
  while ((nextByte = dueEsp32LinkReadBuffered()) >= 0) {
    char c = (char)nextByte;
    lastRxByteMs = millis();

    if (c == STX) {
      rxInFrame = true;
      rxGotType = false;
      rxType = 0;
      rxLen = 0;
      rxBuf[0] = '\0';
      continue;
    }

    if (!rxInFrame) continue;

    if (!rxGotType) {
      rxType = c;
      rxGotType = true;
      continue;
    }

    if (c == ETX) {
      rxBuf[rxLen] = '\0';
      handleFrame(rxType, rxBuf);

      rxInFrame = false;
      rxGotType = false;
      rxType = 0;
      rxLen = 0;
      rxBuf[0] = '\0';
      continue;
    }

    if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
      rxBuf[rxLen] = '\0';
    } else {
      Serial.println("[DUE] RX overflow - reset ramki");
      rxInFrame = false;
      rxGotType = false;
      rxType = 0;
      rxLen = 0;
      rxBuf[0] = '\0';
    }
  }

  if (rxInFrame && (millis() - lastRxByteMs > 100)) {
    Serial.println("[DUE] RX timeout - reset parsera");
    rxInFrame = false;
    rxGotType = false;
    rxType = 0;
    rxLen = 0;
    rxBuf[0] = '\0';
  }

  // LINE source polling also runs on MIXER subpages. No LCD drawing here:
  // mixerServiceLineSource() only paints while currentScreen == MIXER.
  // Keep the existing MIXER/VU update paths and never poll in TUNING/BOOT.
  switch (currentScreen) {
    case SETING:
    case EQ20:
    case SCREEN_EQ6_MIC:
    case SCREEN_EQ5_BT:
    case SCREEN_EQ5_LINE:
    case SCREEN_LIMITER_BT:
    case SCREEN_LIMITER_LINE:
    case SCREEN_LIMITER_MIC:
    case SCREEN_LIMITER_SUM:
      mixerServiceLineSource();
      break;
    default:
      break;
  }

  // Retry krytycznej komendy TUNING, jesli ESP32 nie odeslal ACK.
  if (gCriticalTunePending &&
      (uint32_t)(millis() - gCriticalTuneLastTxMs) >= CRITICAL_TUNE_RETRY_MS) {

    if (gCriticalTuneAttempts < CRITICAL_TUNE_MAX_ATTEMPTS) {
      gCriticalTuneAttempts++;
      gCriticalTuneLastTxMs = millis();
      sendFrame('T', gCriticalTunePayload);

      Serial.print("[TUNE LINK] RETRY ");
      Serial.print(gCriticalTuneAttempts);
      Serial.print("/");
      Serial.print(CRITICAL_TUNE_MAX_ATTEMPTS);
      Serial.print(" tag=");
      Serial.print(gCriticalTuneAckTag);
      Serial.print(" payload=");
      Serial.println(gCriticalTunePayload);
    } else {
      Serial.print("[TUNE LINK] ERROR - brak ACK po ");
      Serial.print(CRITICAL_TUNE_MAX_ATTEMPTS);
      Serial.print(" probach | tag=");
      Serial.print(gCriticalTuneAckTag);
      Serial.print(" payload=");
      Serial.println(gCriticalTunePayload);

      char statusLine[80];
      snprintf(statusLine, sizeof(statusLine),
               "ERROR,UART brak ACK %s po %u probach",
               gCriticalTuneAckTag,
               (unsigned)CRITICAL_TUNE_MAX_ATTEMPTS);
      tuningAddAutoEqStatusLine(statusLine);

      gCriticalTunePending = false;
      gCriticalTunePayload[0] = '\0';
      gCriticalTuneAckTag[0] = '\0';
      gCriticalTuneAttempts = 0;
    }
  }

  // Punkt I: handshake dopiero poza obsluga odebranej ramki i po krotkim
  // czasie na zakonczenie odswiezania GUI.
  if (gFilterSyncReadyPending && (int32_t)(millis() - gFilterSyncReadyAtMs) >= 0) {
    gFilterSyncReadyPending = false;
    sendFrame('S', "FILTERSYNC_READY");
    Serial.println("[POINT I] DUE -> ESP32: FILTERSYNC_READY");
  }

  /*
  if (millis() - lastPingMs >= 1000) {
    lastPingMs = millis();
    pingCounter++;

    char payload[32];
    snprintf(payload, sizeof(payload), "PING,%lu", (unsigned long)pingCounter);
    sendFrame('H', payload);

    Serial.print("[DUE] Wyslano ");
    Serial.println(payload);
  }
  */

  if (linkAlive && (millis() - lastPongMs > 3000)) {
    linkAlive = false;
    if (!timeoutPrinted) {
      timeoutPrinted = true;
      Serial.println("[DUE] Brak odpowiedzi z ESP32 > 3 s");
    }
  }
}

bool dueEsp32LinkIsAlive()
{
  return linkAlive;
}

void dueEsp32LinkSendMasterDb(float db)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "M,%.1f", db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano MASTER do ESP32: ");
  Serial.println(payload);
}

void dueEsp32LinkSendLineGain(float val)
{
  char payload[32];
  bool digital=false;
  if(!mixerGetLineGainSource(digital))return;
  snprintf(payload, sizeof(payload), "LINE,%d,%.6f",digital?1:0,val);

  Serial2.write(0x02);
  Serial2.write('C');
  Serial2.print(payload);
  Serial2.write(0x03);

  Serial.print("[DUE] Wyslano LINE: ");
  Serial.println(payload);
}


void dueEsp32LinkSendMicGainDb(float db)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "MIC,%.1f", db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano MIC do ESP32: ");
  Serial.println(payload);
}

void dueEsp32LinkSendBluetoothDb(float db)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "BT,%.1f", db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano BLUETOOTH do ESP32: ");
  Serial.println(payload);
}

void dueEsp32LinkSendLineFader(float val)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "LINEF,%.6f", val);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano LINEF: ");
  Serial.println(payload);
}

void dueEsp32LinkSendBluetoothFader(float val)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "BTF,%.6f", val);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano BTF: ");
  Serial.println(payload);
}

void dueEsp32LinkSendMicFader(float val)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "MICF,%.6f", val);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano MICF: ");
  Serial.println(payload);
}

void dueEsp32LinkSendAuxFader(float val)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "AUXF,%.6f", val);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano AUXF: ");
  Serial.println(payload);
}


void dueEsp32LinkSendGenerator440Db(float db)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "GEN440,%.1f", db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano GEN440 do ESP32: ");
  Serial.println(payload);
}

void dueEsp32LinkSendMicSwitch(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "MICSW,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendBluetoothSwitch(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "BTSW,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendLineSwitch(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "LINESW,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendAuxSwitch(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "AUXSW,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendSumSwitch(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "SUMSW,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendMicLimiter(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "MICLIM,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendBluetoothLimiter(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "BTLIM,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendLineLimiter(bool on)
{
  char payload[20];
  snprintf(payload, sizeof(payload), "LINELIM,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendSumLimiter(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "SUMLIM,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendMicDoubler(bool on)
{
  char payload[16];
  snprintf(payload, sizeof(payload), "MICDBL,%d", on ? 1 : 0);
  sendFrame('C', payload);
}

void dueEsp32LinkSendAuxEq20PrePost(bool post)
{
  char payload[20];
  snprintf(payload, sizeof(payload), "AUXEQ20PP,%d", post ? 1 : 0);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano AUX EQ20 PRE/POST: ");
  Serial.println(payload);
}

void dueEsp32LinkSendSumEq20PrePost(bool post)
{
  char payload[20];
  snprintf(payload, sizeof(payload), "SUMEQ20PP,%d", post ? 1 : 0);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano SUMA EQ20 PRE/POST: ");
  Serial.println(payload);
}

void dueEsp32LinkSendMicDoublerStrengthDb(float db)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "MICDBLG,%.1f", db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano MICDBLG: ");
  Serial.println(payload);
}




void dueEsp32LinkSendSubBass(float freqHz, float db)
{
  char payload[40];
  snprintf(payload, sizeof(payload), "SUBBASS,%.0f,%.1f", freqHz, db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano SUBBASS do ESP32: ");
  Serial.println(payload);
}

void dueEsp32LinkSendMicEq6BandDb(uint8_t band, float db)
{
  if (band < 6) eqDrag[band].pending = false;
  char payload[32];
  snprintf(payload, sizeof(payload), "MICEQ6,%u,%.1f", (unsigned)band, db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano MICEQ6: ");
  Serial.println(payload);
}


void dueEsp32LinkSendBtEq5BandDb(uint8_t band, float db)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "BTEQ5,%u,%.1f", (unsigned)band, db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano BTEQ5: ");
  Serial.println(payload);
}


void dueEsp32LinkSendLineEq5BandDb(uint8_t band, float db)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "LINEEQ5,%u,%.1f", (unsigned)band, db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano LINEEQ5: ");
  Serial.println(payload);
}

void dueEsp32LinkSendBtPeq4Band(uint8_t band, float freqHz, float q, float db)
{
  if (band < 4) eqDrag[6 + band].pending = false;
  char payload[64];
  snprintf(payload, sizeof(payload), "BTPEQ4,%u,%.1f,%.2f,%.1f",
           (unsigned)band, freqHz, q, db);
  sendFrame('C', payload);

  if (LOG_PEQ4_TX) {
    Serial.print("[DUE] Wyslano BTPEQ4: ");
    Serial.println(payload);
  }
}

void dueEsp32LinkSendLinePeq4Band(uint8_t band, float freqHz, float q, float db)
{
  if (band < 4) eqDrag[10 + band].pending = false;
  char payload[64];
  snprintf(payload, sizeof(payload), "LINEPEQ4,%u,%.1f,%.2f,%.1f",
           (unsigned)band, freqHz, q, db);
  sendFrame('C', payload);

  if (LOG_PEQ4_TX) {
    Serial.print("[DUE] Wyslano LINEPEQ4: ");
    Serial.println(payload);
  }
}

void dueEsp32LinkSendEq20BandDb(char channel, uint8_t band, float db)
{
  if (band < 20 && (channel == 'L' || channel == 'R'))
    eqDrag[14 + 2 * band + (channel == 'R')].pending = false;
  char payload[40];
  snprintf(payload, sizeof(payload), "EQ20,%c,%u,%.2f", channel, (unsigned)band, db);
  sendFrame('C', payload);

  Serial.print("[DUE] Wyslano EQ20 do ESP32: ");
  Serial.println(payload);
}

void dueEsp32LinkGetBtLimiterScalars(){sendFrame('C',"BTSCGET");}
void dueEsp32LinkSetBtLimiterScalar(uint8_t id,float value){
 char p[48];snprintf(p,sizeof(p),"BTSCSET,%u,%.4f",(unsigned)id,value);sendFrame('C',p);
}

void dueEsp32LinkResetBtLimiter(){sendFrame('C',"BTSCRESET");}

void dueEsp32LinkGetBtLimiterCurve(){sendFrame('C',"BTCRGET");}
void dueEsp32LinkSetBtLimiterCurve(uint8_t id,float value){
 char p[48];snprintf(p,sizeof(p),"BTCRSET,%u,%.6f",(unsigned)id,value);sendFrame('C',p);
}

void dueEsp32LinkGetBtLimiterMemories(){sendFrame('C',"BTMEMGET");}
void dueEsp32LinkBtLimiterMemory(bool save,uint8_t slot){
 char p[32];snprintf(p,sizeof(p),"BTMEM%s,%u",save?"SAVE":"LOAD",(unsigned)slot);sendFrame('C',p);
}

void dueEsp32LinkGetLineLimiterScalars(){sendFrame('C',"LNSCGET");}
void dueEsp32LinkSetLineLimiterScalar(uint8_t id,float value){
 char p[48];snprintf(p,sizeof(p),"LNSCSET,%u,%.4f",(unsigned)id,value);sendFrame('C',p);
}

void dueEsp32LinkResetLineLimiter(){sendFrame('C',"LNSCRESET");}

void dueEsp32LinkGetLineLimiterCurve(){sendFrame('C',"LNCRGET");}
void dueEsp32LinkSetLineLimiterCurve(uint8_t id,float value){
 char p[48];snprintf(p,sizeof(p),"LNCRSET,%u,%.6f",(unsigned)id,value);sendFrame('C',p);
}

void dueEsp32LinkGetLineLimiterMemories(){sendFrame('C',"LNMEMGET");}
void dueEsp32LinkLineLimiterMemory(bool save,uint8_t slot){
 char p[32];snprintf(p,sizeof(p),"LNMEM%s,%u",save?"SAVE":"LOAD",(unsigned)slot);sendFrame('C',p);
}

void dueEsp32LinkGetMicLimiterScalars(){sendFrame('C',"MCSCGET");}
void dueEsp32LinkSetMicLimiterScalar(uint8_t id,float value){
 char p[48];snprintf(p,sizeof(p),"MCSCSET,%u,%.4f",(unsigned)id,value);sendFrame('C',p);
}

void dueEsp32LinkResetMicLimiter(){sendFrame('C',"MCSCRESET");}

void dueEsp32LinkGetMicLimiterCurve(){sendFrame('C',"MCCRGET");}
void dueEsp32LinkSetMicLimiterCurve(uint8_t id,float value){
 char p[48];snprintf(p,sizeof(p),"MCCRSET,%u,%.6f",(unsigned)id,value);sendFrame('C',p);
}

void dueEsp32LinkGetMicLimiterMemories(){sendFrame('C',"MCMEMGET");}
void dueEsp32LinkMicLimiterMemory(bool save,uint8_t slot){
 char p[32];snprintf(p,sizeof(p),"MCMEM%s,%u",save?"SAVE":"LOAD",(unsigned)slot);sendFrame('C',p);
}

void dueEsp32LinkGetSumLimiterScalars(){sendFrame('C',"SMSCGET");}
void dueEsp32LinkSetSumLimiterScalar(uint8_t id,float value){
 char p[48];snprintf(p,sizeof(p),"SMSCSET,%u,%.4f",(unsigned)id,value);sendFrame('C',p);
}

void dueEsp32LinkResetSumLimiter(){sendFrame('C',"SMSCRESET");}

void dueEsp32LinkGetSumLimiterCurve(){sendFrame('C',"SMCRGET");}
void dueEsp32LinkSetSumLimiterCurve(uint8_t id,float value){
 char p[48];snprintf(p,sizeof(p),"SMCRSET,%u,%.6f",(unsigned)id,value);sendFrame('C',p);
}

void dueEsp32LinkGetSumLimiterMemories(){sendFrame('C',"SMMEMGET");}
void dueEsp32LinkSumLimiterMemory(bool save,uint8_t slot){
 char p[32];snprintf(p,sizeof(p),"SMMEM%s,%u",save?"SAVE":"LOAD",(unsigned)slot);sendFrame('C',p);
}


void dueEsp32LinkGetLineSource() { sendFrame('C',"LINESRCGET"); }
void dueEsp32LinkSendLineSource(bool digital) { sendFrame('C',digital?"LINESRC,1":"LINESRC,0"); }

void dueEsp32LinkGetSettingState() { sendFrame('C',"SETTINGGET"); }
void dueEsp32LinkSendMixerMicInside(bool inside) { sendFrame('C',inside?"MIXMIC,1":"MIXMIC,0"); }

void dueEsp32LinkSetGenerator(int id,int value) {
  char p[40];snprintf(p,sizeof(p),"GENSET,%d,%d",id,value);sendFrame('C',p);
}

void dueEsp32LinkGetSweep(){sendFrame('C',"SWEEPGET");}
void dueEsp32LinkSetSweep(const unsigned long v[4]) {
 char b[80];snprintf(b,sizeof(b),"SWEEPSET,%lu,%lu,%lu,%lu",v[0],v[1],v[2],v[3]);sendFrame('C',b);
}

void dueEsp32LinkGetSine(){sendFrame('C',"SINEGET");}
void dueEsp32LinkSetSine(const unsigned long v[4]) {
 char b[80];snprintf(b,sizeof(b),"SINESET,%lu,%lu,%lu,1",v[0],v[1],v[2]);sendFrame('C',b);
}
