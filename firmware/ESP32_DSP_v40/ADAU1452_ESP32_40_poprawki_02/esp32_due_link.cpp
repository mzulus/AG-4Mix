extern bool mixerMonitorEnabled();
extern const char* getSettingSineReadErrorForDue();
extern bool getSettingSineForDue(unsigned long v[4]);
extern bool setSettingSineFromDue(const unsigned long v[4]);
extern bool getSettingSweepForDue(unsigned long v[4]);
extern bool setSettingSweepFromDue(const unsigned long v[4]);
extern bool getSettingGeneratorsForDue(int values[7]);
extern bool setSettingGeneratorFromDue(int id,int value);
extern bool getMixerMicInsideForDue(bool &inside);
extern bool setMixerMicInsideFromDue(bool inside);
extern bool getLineDigitalForDue(bool &digital);
extern bool setLineDigitalFromDue(bool digital);
extern bool getSumEq20OffForDue();
#include "esp32_due_link.h"
#include "auto_tune.h"
#include <Wire.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <errno.h>
#include <Preferences.h>
#include <stddef.h>
#include "SigmaStudioFW.h"
#include "bt_limiter_scalar.h"
#include "bt_limiter_curve.h"
#include "ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h"

// ===== PROTOTYPY FUNKCJI =====
static void sendMasterToDue(float db);
static void sendBluetoothToDue(float db);
static void sendMicToDue(float db);

// te funkcje są w głównym pliku .ino
extern bool setMasterDbFromDue(float db);
extern float getMasterDbForDue();

extern bool setMicGainDbFromDue(float db);
extern bool setMicFaderDbFromDue(float db);
extern float getMicGainDbForDue();
extern float getMicFaderDbForDue();

extern bool setBluetoothDbFromDue(float db);
extern bool setBluetoothFaderDbFromDue(float db);
extern float getBluetoothDbForDue();
extern float getBluetoothFaderDbForDue();

extern bool setLineGainForSourceFromDue(bool digital,float db);
extern bool setLineFaderDbFromDue(float db);
extern float getLineGainDbForDue();
extern float getLineFaderDbForDue();

extern bool setAuxFaderDbFromDue(float db);
extern float getAuxFaderDbForDue();

extern bool setGenerator440DbFromDue(float db);
extern float getGenerator440DbForDue();

extern void saveCurrentMixerState();
extern bool setMicSwitchFromDue(bool on);
extern bool setBluetoothSwitchFromDue(bool on);
extern bool setLineSwitchFromDue(bool on);
extern bool setAuxSwitchFromDue(bool on);
extern bool setSumSwitchFromDue(bool on);
extern bool getMicSwitchForDue();
extern bool getBluetoothSwitchForDue();
extern bool getLineSwitchForDue();
extern bool getAuxSwitchForDue();
extern bool getSumSwitchForDue();
extern bool setMicLimiterFromDue(bool on);
extern bool setBluetoothLimiterFromDue(bool on);
extern bool setLineLimiterFromDue(bool on);
extern bool setSumLimiterFromDue(bool on);
extern bool setAuxEq20FromDue(bool on);
extern bool setSumEq20FromDue(bool eqOff);
extern bool getMicLimiterForDue();
extern bool getBluetoothLimiterForDue();
extern bool getLineLimiterForDue();
extern bool getSumLimiterForDue();
extern bool setMicDoublerFromDue(bool on);
extern bool getMicDoublerForDue();
extern bool setMicDoublerStrengthDbFromDue(float db);
extern float getMicDoublerStrengthDbForDue();
extern bool setMicEq6BandDbFromDue(uint8_t band, float db);
extern bool setBtEq5BandDbFromDue(uint8_t band, float db);
extern bool setLineEq5BandDbFromDue(uint8_t band, float db);
extern bool setBtPeq4FromDue(uint8_t band, float freqHz, float q, float db);
extern bool setLinePeq4FromDue(uint8_t band, float freqHz, float q, float db);
extern bool setEq20BandDbFromDue(char channel, uint8_t band, float db);
extern bool setSubBassFromDue(float freqHz, float db);

extern bool getMicEq6StateForDue(uint8_t band, float* db);
extern bool getBtPeq4StateForDue(uint8_t band, float* freqHz, float* q, float* db);
extern bool getLinePeq4StateForDue(uint8_t band, float* freqHz, float* q, float* db);
extern bool getEq20StateForDue(char channel, uint8_t band, float* db);
extern bool getSubBassStateForDue(float* freqHz, float* db);

extern bool loadTuningProgramFromDue();
extern bool loadMixerProgramFromDue();
extern bool selectTuningMicInsideFromDue();
extern bool selectTuningMicOutsideFromDue();
extern bool startTuningAfterTuneButtonFromDue();
extern void autoTuneStart();
extern void autoTuneSetTargetCurveFromDue(const char* curveName);
extern void autoTuneAbortNoMic();
extern void autoTuneRequestStopFromDue();
extern void autoTuneMicReady(const char* micName);

// Punkt F audytu: stan aktualnie zaladowanego programu DSP.
// Funkcje sa w glownym pliku .ino, bo tam wykonywany jest LOAD.
extern bool dspProgramIsMixerActive();
extern bool dspProgramIsTuningActive();
extern bool dspProgramIsLoading();
extern bool dspProgramIsError();
extern const char* dspProgramModeName();

// AutoEQ musi byc bezpiecznie zatrzymany przed zmiana programu DSP.
extern bool autoTuneIsRunning();
extern bool autoTuneStopForProgramSwitch();

static HardwareSerial DuePort(2);   // UART2 na ESP32

static const uint32_t DUE_LINK_BAUD = 115200;
static const int DUE_RX_PIN = 16;   // ESP32 RX  <- DUE TX2 pin 17
static const int DUE_TX_PIN = 17;   // ESP32 TX  -> DUE RX2 pin 16

static const uint8_t STX = 0x02;
static const uint8_t ETX = 0x03;

// MUSI być ten sam adres, którego używa działający loader
static const uint8_t ADAU_7BIT = 0x3B;

// ===== SUMA =====
// RMS/PEAK: po zmianie eksportu SigmaStudio nazwy ReadBack są inne,
// dlatego mapujemy je na aktualne makra z nowego PARAM.h
// SUM VU: lewy i prawy kanał z aktualnych ReadBacków
static const uint16_t RB_SUM_L_ADDR = MOD_READBACK11_5_READBACKALGNEWSIGMA3001VALUE_ADDR;
static const uint16_t RB_SUM_R_ADDR = MOD_READBACK9_4_READBACKALGNEWSIGMA3002VALUE_ADDR;
// SUM LIMITER VU:
// W starej mapie ReadBack9_4 mial adres 875. W nowym projekcie XLR_h
// ten sam ReadBack9_4 ma adres 863. Uzywamy symbolu z PARAM.h, aby
// kolejna zmiana mapy nie zostawila tu starego adresu na sztywno.
static const uint16_t RB_SUM_LIMITER_VU_ADDR = MOD_READBACK9_4_READBACKALGNEWSIGMA3002VALUE_ADDR;
static const uint16_t RB_AUX_R_ADDR = MOD_READBACK11_6_READBACKALGNEWSIGMA3006VALUE_ADDR;
static const uint16_t RB_AUX_L_ADDR = MOD_READBACK11_7_READBACKALGNEWSIGMA3008VALUE_ADDR;
static const uint16_t RB_BT_R_ADDR  = MOD_READBACK9_2_READBACKALGNEWSIGMA30011VALUE_ADDR;
static const uint16_t RB_BT_L_ADDR  = MOD_READBACK11_3_READBACKALGNEWSIGMA3004VALUE_ADDR;
static const uint16_t RB_LINE_L_ADDR = MOD_READBACK11_4_READBACKALGNEWSIGMA30012VALUE_ADDR;
static const uint16_t RB_LINE_R_ADDR = MOD_READBACK9_3_READBACKALGNEWSIGMA30013VALUE_ADDR;
static const uint16_t RB_MIC_R_ADDR  = MOD_READBACK9_READBACKALGNEWSIGMA30010VALUE_ADDR;
static const uint16_t RB_MIC_L_ADDR  = MOD_READBACK11_2_READBACKALGNEWSIGMA3003VALUE_ADDR;

static bool rxInFrame = false;
static bool rxGotType = false;
static char rxType = 0;
static char rxBuf[128];
static size_t rxLen = 0;
static uint32_t lastRxByteMs = 0;

static uint32_t lastSendMs = 0;

// Chroni przed rekurencyjna/zalegla druga komenda LOAD podczas lagodnego
// zatrzymywania AutoEQ (autoTuneDelayWithStop obsluguje wtedy UART).
static bool gProgramSwitchInProgress = false;

// Punkt I: pelna synchronizacja stanu MIXER jest wysylana dopiero po
// gotowosci DUE i porcjowana, aby nie przepelnic bufora UART podczas
// odswiezania GUI. W czasie synchronizacji telemetria czasu rzeczywistego
// jest wstrzymana.
static bool gMixerStateSyncActive = false;
static bool gMixerStateSyncWaitingAck = false;
static uint8_t gMixerStateSyncStep = 0;
static uint8_t gMixerStateSyncAttempt = 0;
static uint32_t gMixerStateSyncLastSendMs = 0;
static uint32_t gMixerStateSyncAckDeadlineMs = 0;
static const uint32_t MIXER_STATE_SYNC_FRAME_INTERVAL_MS = 10;
static const uint32_t MIXER_STATE_SYNC_ACK_TIMEOUT_MS = 1200;
static const uint8_t MIXER_STATE_SYNC_DATA_FRAMES = 74;
static const uint8_t MIXER_STATE_SYNC_MAX_ATTEMPTS = 3;

// gotowy poziom VU po stronie ESP32
static float gSumVuL01 = 0.0f;
static float gSumVuR01 = 0.0f;
static float gSumLimiterVu01 = 0.0f;

static void resetRxParser()
{
  rxInFrame = false;
  rxGotType = false;
  rxType = 0;
  rxLen = 0;
  rxBuf[0] = '\0';
}

static void sendFrame(char type, const char *payload)
{
  // Wyciszamy tylko kopie na USB. Ramki do DUE zawsze wychodza przez UART2.
  // Bledu nie wolno ukryc, nawet gdy odpowiedz jest jedynym sladem nieudanego zapisu.
  if (type == 'S' && (strstr(payload, "ERR,") || strstr(payload, "NACK,"))) {
    Serial.printf("[ERR] ESP32->DUE %s\n", payload);
  } else if (type == 'S' && mixerMonitorEnabled()) {
    if ((strncmp(payload,"BTSC",4)==0||strncmp(payload,"BTCR",4)==0||strncmp(payload,"BTMEM",5)==0)) Serial.printf("[BT LIMITER TX] type=%c payload=%s\n",type,payload);
    if (strncmp(payload,"LNSC",4)==0||strncmp(payload,"LNCR",4)==0||strncmp(payload,"LNMEM",5)==0) Serial.printf("[LINE LIMITER TX] type=%c payload=%s\n",type,payload);
    if(strncmp(payload,"MCSC",4)==0||strncmp(payload,"MCCR",4)==0||strncmp(payload,"MCMEM",5)==0) Serial.printf("[MIC LIMITER TX] type=%c payload=%s\n",type,payload);
    if(strncmp(payload,"SMSC",4)==0||strncmp(payload,"SMCR",4)==0||strncmp(payload,"SMMEM",5)==0) Serial.printf("[SUM LIMITER TX] type=%c payload=%s\n",type,payload);
  }
  DuePort.write(STX);
  DuePort.write((uint8_t)type);
  DuePort.print(payload);
  DuePort.write(ETX);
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

static void sendMixerSyncPayload(const char* payload)
{
  char wrapped[128];
  const uint16_t crc = filterSyncCrc16(payload);
  snprintf(wrapped, sizeof(wrapped), "FS,%u,%04X,%s",
           (unsigned)gMixerStateSyncStep, (unsigned)crc, payload);
  sendFrame('S', wrapped);
}

static bool i2cRead4(uint16_t subaddr, uint8_t out4[4])
{
  Wire.beginTransmission(ADAU_7BIT);
  Wire.write((uint8_t)(subaddr >> 8));
  Wire.write((uint8_t)(subaddr & 0xFF));

  uint8_t err = Wire.endTransmission(false);
  if (err != 0) {
    Serial.print("[ESP32] I2C addr phase error @");
    Serial.print(subaddr);
    Serial.print(" err=");
    Serial.println(err);
    return false;
  }

  int got = Wire.requestFrom((int)ADAU_7BIT, 4);
  if (got != 4) {
    Serial.print("[ESP32] I2C read len error @");
    Serial.print(subaddr);
    Serial.print(" got=");
    Serial.println(got);
    return false;
  }

  out4[0] = (uint8_t)Wire.read();
  out4[1] = (uint8_t)Wire.read();
  out4[2] = (uint8_t)Wire.read();
  out4[3] = (uint8_t)Wire.read();
  return true;
}


// Only the four scalar parameters of Compressor2_3. Curve points and mux/gain
// compensation are intentionally untouched by this first integration step.
static const uint16_t btScalarAddr[4]={
 MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003ATTENUATION_ADDR,
 MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003TC_ADDR,
 MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003HOLD_ADDR,
 MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003DECAY_ADDR
};
static_assert(MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003HOLD_ADDR ==
 MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003TC_ADDR+1,"Attack/Hold must be contiguous");
static double btScalarKnown[4]={0,1,80,180};
static uint32_t btScalarKnownWord[4]={0,0,0,0};
static int btPresetActive=0;
static void btPresetState();
static bool btScalarFault=false;
static uint8_t btScalarDefaults[4][4];
static bool btScalarDefaultsValid=false;
static const uint16_t btCurveAddr=MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003POINTS0_ADDR;
static_assert(MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003POINTS52_ADDR==btCurveAddr+52,"BT curve must be contiguous");
static uint8_t btCurveDefaults[212],btCurveCurrent[212];
// Effective curve in this exact Mixer export, recovered from its 53 points.
// SigmaStudio's displayed slider ratio (48.5) is not the effective BP slope.
static const BtLimiterCurve::Params btCurveInitial={-3,47.17661736071483,1,1};
static BtLimiterCurve::Params btCurveParams=btCurveInitial;
static double btCurvePackedGain=0;
static bool btCurveReady=false;
static bool btCurveRead(uint8_t* b){for(int i=0;i<53;i++)if(!i2cRead4(btCurveAddr+i,b+4*i))return false;return true;}
void esp32DueLinkCaptureBtLimiterDefaults(){
 btScalarDefaultsValid=false;btCurveReady=false;btPresetActive=0;
 for(int i=0;i<4;i++){
  btScalarKnownWord[i]=0;
  if(!i2cRead4(btScalarAddr[i],btScalarDefaults[i])){Serial.println("[BT LIMITER DEFAULTS] READ ERROR");return;}
 }
 if(!btCurveRead(btCurveDefaults)){Serial.println("[BT LIMITER DEFAULTS] CURVE READ ERROR");return;}
 memcpy(btCurveCurrent,btCurveDefaults,212);btCurveParams=btCurveInitial;btCurvePackedGain=0;
 uint32_t expected[53];bool matched=BtLimiterCurve::generate(btCurveInitial,0,expected);
 for(int i=0;i<53&&matched;i++){
  uint32_t actual=BtLimiterScalar::word(btCurveDefaults+4*i);
  matched=llabs((long long)actual-expected[i])<=1;
 }
 btCurveReady=matched;btScalarDefaultsValid=true;btScalarFault=false;
 if (!matched || mixerMonitorEnabled()) Serial.printf("[BT LIMITER DEFAULTS] Captured 57 words; curve metadata=%s\n",matched?"OK":"UNMATCHED");
}

static bool btScalarRead(uint8_t b[4][4],double v[4]) {
 for(int n=0;n<4;n++) {
  if(!i2cRead4(btScalarAddr[n],b[n])){Serial.printf("[BT LIMITER READ] I2C ERROR id=%d addr=0x%04X\n",n+4,btScalarAddr[n]);return false;}
  uint32_t w=BtLimiterScalar::word(b[n]);
  v[n]=w==btScalarKnownWord[n]?btScalarKnown[n]:BtLimiterScalar::decode(n+4,w);
  if (mixerMonitorEnabled()) Serial.printf("[BT LIMITER READ] id=%d addr=0x%04X word=0x%08lX value=%.6f\n",n+4,btScalarAddr[n],(unsigned long)w,v[n]);
  // Decoded, quantized DSP values may lie just outside the nominal range.
  if(!isfinite(v[n]) || v[n]< (n==0?-24.01:0.99) || v[n]>(n==0?24.01:(n==1?500.5:2100)))return false;
 }
 return true;
}
static void btScalarState() {
 uint8_t b[4][4];double v[4];
 if(!btScalarRead(b,v)){sendFrame('S',"BTSCERR,READ");return;}
 char msg[100];snprintf(msg,sizeof(msg),"BTSCSTATE,%.4f,%.4f,%.4f,%.4f",v[0],v[1],v[2],v[3]);
 sendFrame('S',msg);
}
static void btScalarSet(int id,double value) {
 if(btScalarFault){sendFrame('S',"BTSCERR,RESET_REQUIRED");return;}
 uint8_t old[4][4];double v[4];
 if(!BtLimiterScalar::valid(id,value)){sendFrame('S',"BTSCERR,RANGE");return;}
 if(!btScalarRead(old,v)){sendFrame('S',"BTSCERR,READ");return;}
 uint8_t next[4][4];memcpy(next,old,sizeof(next));
 int n=id-4;v[n]=value;
 if(id==5 && v[2]<value)v[2]=value;
 if(id==6 && value<v[1])v[2]=v[1];
 bool changed[4]={false,false,false,false};changed[n]=true;
 if(id==5 && BtLimiterScalar::decode(6,BtLimiterScalar::word(old[2]))<value)changed[2]=true;
 for(int i=0;i<4;i++)if(changed[i])BtLimiterScalar::bytes(BtLimiterScalar::encode(i+4,v[i]),next[i]);
 // Attack/Hold in a single contiguous I2C transfer; no intermediate Hold<Attack.
 bool ok;
 if(id==5 || id==6){uint8_t pair[8];memcpy(pair,next[1],4);memcpy(pair+4,next[2],4);ok=sigma_write_block(btScalarAddr[1],pair,8);}
 else ok=sigma_write_block(btScalarAddr[n],next[n],4);
 for(int i=0;i<4 && ok;i++)if(changed[i]){uint8_t check[4];ok=i2cRead4(btScalarAddr[i],check)&&memcmp(check,next[i],4)==0;}
 if(!ok){
  bool restored=true;
  if(id==5 || id==6){uint8_t pair[8];memcpy(pair,old[1],4);memcpy(pair+4,old[2],4);restored=sigma_write_block(btScalarAddr[1],pair,8);}
  else restored=sigma_write_block(btScalarAddr[n],old[n],4);
  for(int i=0;i<4;i++)if(changed[i]){uint8_t check[4];bool match=i2cRead4(btScalarAddr[i],check)&&memcmp(check,old[i],4)==0;restored=match&&restored;}
  btScalarFault=!restored;if(btScalarFault)btPresetActive=0;
  sendFrame('S',restored?"BTSCERR,WRITE_ROLLED_BACK":"BTSCERR,RESET_REQUIRED");return;
 }
 for(int i=0;i<4;i++)if(changed[i]){btScalarKnown[i]=v[i];btScalarKnownWord[i]=BtLimiterScalar::word(next[i]);}
 if (mixerMonitorEnabled()) Serial.printf("[BT LIMITER] DSP OK id=%d value=%.4f Hold=%.4f\n",id,value,v[2]);
 btPresetActive=0;btScalarState();btPresetState();
}



static bool btCurveApply(const uint8_t target[212],const uint8_t* scalars=nullptr){
 uint8_t oldCurve[212],oldScalars[16],fader[4];
 const uint16_t faderAddr=MOD_MULTIPLE1_7_ALG0_TARGET_ADDR;
 if(!btCurveRead(oldCurve)||!i2cRead4(faderAddr,fader)){sendFrame('S',"BTSCERR,READ");return false;}
 for(int i=0;i<4;i++)if(!i2cRead4(btScalarAddr[1]+i,oldScalars+4*i)){sendFrame('S',"BTSCERR,READ");return false;}
 uint8_t zero[4]={0,0,0,0},check[212];
 // Avoid processing a partially written 53-point table. Only BT is muted;
 // exact fader bytes are restored, without changing Mixer state or NVS.
 bool ok=sigma_write_block(faderAddr,zero,4);
 if(ok){uint8_t q[4];ok=i2cRead4(faderAddr,q)&&memcmp(q,zero,4)==0;}
 if(ok){delay(10);ok=sigma_write_block(btCurveAddr,target,212);}
 if(ok)ok=btCurveRead(check)&&memcmp(check,target,212)==0;
 if(ok&&scalars)ok=sigma_write_block(btScalarAddr[1],scalars,16);
 for(int i=0;i<4&&ok&&scalars;i++){uint8_t q[4];ok=i2cRead4(btScalarAddr[1]+i,q)&&memcmp(q,scalars+4*i,4)==0;}
 if(ok)ok=sigma_write_block(faderAddr,fader,4);
 if(ok){uint8_t q[4];ok=i2cRead4(faderAddr,q)&&memcmp(q,fader,4)==0;}
 if(!ok){
  // Keep/restore mute while rolling back both data ranges.
  bool restored=sigma_write_block(faderAddr,zero,4);
  bool q=sigma_write_block(btCurveAddr,oldCurve,212);restored=q&&restored;
  q=btCurveRead(check)&&memcmp(check,oldCurve,212)==0;restored=q&&restored;
  if(scalars){q=sigma_write_block(btScalarAddr[1],oldScalars,16);restored=q&&restored;}
  for(int i=0;i<4&&scalars;i++){uint8_t bytes[4];q=i2cRead4(btScalarAddr[1]+i,bytes)&&memcmp(bytes,oldScalars+4*i,4)==0;restored=q&&restored;}
  // Restore output only after a verified rollback.
  if(restored){q=sigma_write_block(faderAddr,fader,4);restored=q&&restored;uint8_t bytes[4];q=i2cRead4(faderAddr,bytes)&&memcmp(bytes,fader,4)==0;restored=q&&restored;}
  if(!restored)sigma_write_block(faderAddr,zero,4);
  btScalarFault=!restored;if(btScalarFault)btPresetActive=0;
  sendFrame('S',restored?"BTSCERR,WRITE_ROLLED_BACK":"BTSCERR,RESET_REQUIRED");return false;
 }
 memcpy(btCurveCurrent,target,212);return true;
}
static void btCurveState(){
 if(!btCurveReady){sendFrame('S',"BTCRERR,UNMATCHED_EXPORT");return;}
 uint8_t actual[212];
 if(!btCurveRead(actual)||memcmp(actual,btCurveCurrent,212)!=0){sendFrame('S',"BTCRERR,CURVE_CHANGED");return;}
 char msg[112];snprintf(msg,sizeof(msg),"BTCRSTATE,%.6f,%.6f,%.6f,%.0f,%.4f",btCurveParams.threshold,btCurveParams.ratio,btCurveParams.expander,btCurveParams.knee,btCurvePackedGain);
 sendFrame('S',msg);
}
static void btCurveSet(int id,double value){
 if(btScalarFault){sendFrame('S',"BTSCERR,RESET_REQUIRED");return;}
 if(!btCurveReady){sendFrame('S',"BTCRERR,UNMATCHED_EXPORT");return;}
 uint8_t actual[212];
 if(!btCurveRead(actual)||memcmp(actual,btCurveCurrent,212)!=0){sendFrame('S',"BTCRERR,CURVE_CHANGED");return;}
 BtLimiterCurve::Params next=btCurveParams;
 if(id==0)next.threshold=value;else if(id==1)next.ratio=value;else if(id==2)next.expander=value;else if(id==3)next.knee=value;else{sendFrame('S',"BTCRERR,RANGE");return;}
 uint8_t b[4][4];double v[4];uint32_t words[53];uint8_t target[212];
 if(!btScalarRead(b,v)){sendFrame('S',"BTSCERR,READ");return;}
 if(!BtLimiterCurve::generate(next,v[0],words)){sendFrame('S',"BTCRERR,RANGE");return;}
 for(int i=0;i<53;i++)BtLimiterScalar::bytes(words[i],target+4*i);
 if(!btCurveApply(target))return;
 btCurveParams=next;btCurvePackedGain=v[0];
 if (mixerMonitorEnabled()) Serial.printf("[BT LIMITER CURVE] DSP OK id=%d value=%.4f; 53 points verified\n",id,value);
 btPresetActive=0;btCurveState();btPresetState();
}
static void btScalarReset(){
 if(!btScalarDefaultsValid){sendFrame('S',"BTSCERR,NO_DEFAULTS");return;}
 if(btScalarFault){sendFrame('S',"BTSCERR,RESET_REQUIRED");return;}
 uint8_t target[16];for(int i=0;i<4;i++)memcpy(target+4*i,btScalarDefaults[(i+1)%4],4);
 if(!btCurveApply(btCurveDefaults,target))return;
 for(int i=0;i<4;i++){
  btScalarKnownWord[i]=BtLimiterScalar::word(btScalarDefaults[i]);
  btScalarKnown[i]=BtLimiterScalar::decode(i+4,btScalarKnownWord[i]);
 }
 btCurveParams=btCurveInitial;btCurvePackedGain=0;
 char msg[100];snprintf(msg,sizeof(msg),"BTSCRESETOK,%.4f,%.4f,%.4f,%.4f",btScalarKnown[0],btScalarKnown[1],btScalarKnown[2],btScalarKnown[3]);
 btPresetActive=0;sendFrame('S',msg);btCurveState();btPresetState();
 if (mixerMonitorEnabled()) Serial.println("[BT LIMITER RESET] DSP verified - 57 loaded words restored");
}
static_assert(MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003DECAY_ADDR==MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003TC_ADDR+2,"Decay must be contiguous");
static_assert(MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003ATTENUATION_ADDR==MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003TC_ADDR+3,"Gain must be contiguous");


// Seven persistent slots, separate from Mixer preferences and EQ20 SD files.
struct BtPresetBlob {
 uint32_t magic,version;
 uint8_t curve[212],scalars[16]; // TC / HOLD / DECAY / ATTENUATION order
 double values[8],packedGain;
 uint32_t crc;
};
static Preferences btPresetPrefs;
static bool btPresetPrefsReady=false;
static int btPresetCachedMask=-1;
static bool btPresetOpen(){if(!btPresetPrefsReady)btPresetPrefsReady=btPresetPrefs.begin("btlimiter",false);return btPresetPrefsReady;}
static uint32_t btPresetCrc(const BtPresetBlob& p){
 uint32_t c=0xffffffffU;const uint8_t* b=(const uint8_t*)&p;
 for(size_t i=0;i<offsetof(BtPresetBlob,crc);i++){c^=b[i];for(int k=0;k<8;k++)c=(c>>1)^((c&1)?0xedb88320U:0);}
 return ~c;
}
static bool btPresetValid(const BtPresetBlob& p){
 if(p.magic!=0x42545031U||p.version!=1||p.crc!=btPresetCrc(p))return false;
 BtLimiterCurve::Params curve={p.values[0],p.values[1],p.values[2],p.values[3]};uint32_t words[53];
 if(!BtLimiterCurve::generate(curve,p.packedGain,words))return false;
 for(int i=0;i<53;i++)if(llabs((long long)words[i]-BtLimiterScalar::word(p.curve+4*i))>1)return false;
 for(int i=0;i<4;i++){
  double v=p.values[i+4];uint32_t w=BtLimiterScalar::word(p.scalars+4*((i+3)%4));
  if(!isfinite(v)||v<(i==0?-24.01:0.99)||v>(i==0?24.01:(i==1?500.5:2100)))return false;
  if(llabs((long long)BtLimiterScalar::encode(i+4,v)-w)>1)return false;
 }
 return p.values[6]+0.03>=p.values[5];
}
static bool btPresetRead(int slot,BtPresetBlob& p){
 if(slot<1||slot>7||!btPresetOpen())return false;
 char key[4];snprintf(key,sizeof(key),"m%d",slot);
 return btPresetPrefs.getBytesLength(key)==sizeof(p)&&btPresetPrefs.getBytes(key,&p,sizeof(p))==sizeof(p)&&btPresetValid(p);
}
static uint8_t btPresetMask(){if(btPresetCachedMask>=0)return (uint8_t)btPresetCachedMask;uint8_t mask=0;BtPresetBlob p;for(int slot=1;slot<=7;slot++)if(btPresetRead(slot,p))mask|=1U<<(slot-1);btPresetCachedMask=mask;return mask;}
static void btPresetState(){
 if(!btPresetOpen()){sendFrame('S',"BTMEMERR,NVS");return;}
 char msg[48];snprintf(msg,sizeof(msg),"BTMEMSTATE,%u,%d",(unsigned)btPresetMask(),btPresetActive);sendFrame('S',msg);
}
static void btPresetCommand(bool save,int slot){
 if(slot<1||slot>7){sendFrame('S',"BTMEMERR,SLOT");return;}
 if(btScalarFault){sendFrame('S',"BTMEMERR,RESET_REQUIRED");return;}
 if(!btCurveReady){sendFrame('S',"BTMEMERR,UNMATCHED_EXPORT");return;}
 if(!btPresetOpen()){sendFrame('S',"BTMEMERR,NVS");return;}
 BtPresetBlob p;memset(&p,0,sizeof(p));
 if(save){
  p.magic=0x42545031U;p.version=1;
  if(!btCurveRead(p.curve)||memcmp(p.curve,btCurveCurrent,212)!=0){sendFrame('S',"BTMEMERR,CURVE_READ");return;}
  uint8_t b[4][4];double v[4];if(!btScalarRead(b,v)){sendFrame('S',"BTMEMERR,READ");return;}
  p.values[0]=btCurveParams.threshold;p.values[1]=btCurveParams.ratio;p.values[2]=btCurveParams.expander;p.values[3]=btCurveParams.knee;
  for(int i=0;i<4;i++){p.values[i+4]=v[i];memcpy(p.scalars+4*i,b[(i+1)%4],4);}
  p.packedGain=btCurvePackedGain;p.crc=btPresetCrc(p);
  if(!btPresetValid(p)){sendFrame('S',"BTMEMERR,DATA");return;}
  char key[4];snprintf(key,sizeof(key),"m%d",slot);
  if(btPresetPrefs.putBytes(key,&p,sizeof(p))!=sizeof(p)){sendFrame('S',"BTMEMERR,SAVE");return;}
  btPresetCachedMask=-1;BtPresetBlob verify;
  if(!btPresetRead(slot,verify)||memcmp(&p,&verify,sizeof(p))!=0){sendFrame('S',"BTMEMERR,VERIFY");return;}
 }else{
  if(!btPresetRead(slot,p)){btPresetCachedMask=-1;btPresetState();sendFrame('S',"BTMEMERR,EMPTY_OR_INVALID");return;}
  if(!btCurveApply(p.curve,p.scalars)){btPresetState();sendFrame('S',"BTMEMERR,DSP_WRITE");return;}
  btCurveParams={p.values[0],p.values[1],p.values[2],p.values[3]};btCurvePackedGain=p.packedGain;
  for(int i=0;i<4;i++){btScalarKnown[i]=p.values[i+4];btScalarKnownWord[i]=BtLimiterScalar::word(p.scalars+4*((i+3)%4));}
  btPresetActive=slot;btScalarState();btCurveState();
 }
 char msg[64];snprintf(msg,sizeof(msg),"BTMEMACK,%s,%d,%u,%d",save?"SAVE":"LOAD",slot,(unsigned)btPresetMask(),btPresetActive);sendFrame('S',msg);
 if (mixerMonitorEnabled()) Serial.printf("[BT LIMITER MEMORY] %s M%d OK - %s\n",save?"SAVE":"LOAD",slot,save?"NVS verified":"57 DSP words verified");
}

#include "line_limiter_dsp.h"
#include "sum_limiter_dsp.h"
#include "mic_limiter_dsp.h"

static int32_t bytesBEToS32(const uint8_t b[4])
{
  return ((int32_t)(int8_t)b[0] << 24) |
         ((int32_t)b[1] << 16) |
         ((int32_t)b[2] << 8)  |
         (int32_t)b[3];
}

static float fix824ToFloat(const uint8_t b[4])
{
  int32_t v = bytesBEToS32(b);
  return (float)((double)v / 16776816.0);
}

static float rawAbsToDb(float rawAbs)
{
  if (rawAbs < 1.0e-9f) rawAbs = 1.0e-9f;
  return 20.0f * log10f(rawAbs);
}

static float dbToVu01(float db)
{
  // Kalibracja na podstawie rzeczywistych pomiarów:
  //
  // 1) Generator 0 dB, SUMA -32 dB:
  //    ReadBack ~ -28.9 dB  -> 3 kratki
  //
  // 2) Generator 0 dB, SUMA -11 dB:
  //    ReadBack ~ -7.9 dB   -> 12 kratek
  //
  // Założenia dodatkowe:
  //    -32.0 dB -> start / 1 kratka
  //      0.0 dB -> pełne 14 kratek

  const float DB_BAR1 = -32.0f;  // 1 kratka
  const float DB_BAR3 = -28.9f;  // 3 kratki
  const float DB_BAR12 = -7.9f;  // 12 kratek
  const float DB_FULL = 0.0f;    // 14 kratek

  float bars = 0.0f;

  if (db < DB_BAR1) {
    bars = 0.0f;
  }
  else if (db <= DB_BAR3) {
    // od 1 do 3 kratek
    bars = 1.0f + (db - DB_BAR1) * (2.0f / (DB_BAR3 - DB_BAR1));
  }
  else if (db <= DB_BAR12) {
    // od 3 do 12 kratek
    bars = 3.0f + (db - DB_BAR3) * (9.0f / (DB_BAR12 - DB_BAR3));
  }
  else if (db <= DB_FULL) {
    // od 12 do 14 kratek
    bars = 12.0f + (db - DB_BAR12) * (2.0f / (DB_FULL - DB_BAR12));
  }
  else {
    bars = 14.0f;
  }

  if (bars < 0.0f) bars = 0.0f;
  if (bars > 14.0f) bars = 14.0f;

  return bars / 14.0f;
}

static float smoothVu(float current, float target)
{
  // szybszy atak, wolniejszy opad
  if (target > current) {
    current = current * 0.45f + target * 0.55f;
  } else {
    current = current * 0.86f + target * 0.14f;
  }

  if (current < 0.0f) current = 0.0f;
  if (current > 1.0f) current = 1.0f;
  return current;
}

static void sendSumReadbacks()
{
  uint8_t bL[4];
  uint8_t bR[4];

  if (!i2cRead4(RB_SUM_L_ADDR, bL)) {
    Serial.println("[ESP32] BLAD odczytu SUM L (ReadBack11_5)");
    return;
  }

  if (!i2cRead4(RB_SUM_R_ADDR, bR)) {
    Serial.println("[ESP32] BLAD odczytu SUM R (ReadBack9_4)");
    return;
  }

  float rawL = fix824ToFloat(bL);
  float rawR = fix824ToFloat(bR);

  float absL = fabsf(rawL);
  float absR = fabsf(rawR);

  float dbL = rawAbsToDb(absL);
  float dbR = rawAbsToDb(absR);

  float vuLTarget = dbToVu01(dbL);
  float vuRTarget = dbToVu01(dbR);

  gSumVuL01 = smoothVu(gSumVuL01, vuLTarget);
  gSumVuR01 = smoothVu(gSumVuR01, vuRTarget);

  char payload[96];
  snprintf(payload, sizeof(payload), "SUMVU,%.3f,%.3f", gSumVuL01, gSumVuR01);
  sendFrame('R', payload);

  // ===== SUM LIMITER VU =====
  // Czytamy aktualny ReadBack9_4 z adresu z PARAM.h.
  // Ten adres nie jest czystym Gain Reduction, ale realnie reaguje na prace toru limitera.
  // Wskaznik pokazujemy TYLKO wtedy, gdy:
  //   1) SUMA jest wlaczona
  //   2) Limiter SUMA jest wlaczony
  // Gdy Limiter OFF albo SUMA OFF -> wysylamy 0.000 i wskaznik ma byc pusty.
  float limTarget = 0.0f;

  if (getSumSwitchForDue() && getSumLimiterForDue()) {
    uint8_t bSumLim[4];

    if (i2cRead4(RB_SUM_LIMITER_VU_ADDR, bSumLim)) {
      float rb = fix824ToFloat(bSumLim);

      if (rb < 0.0f) rb = 0.0f;
      if (rb > 1.0f) rb = 1.0f;

      // Im wiekszy ReadBack9_4, tym wieksze wskazanie VU limitera.
      limTarget = rb;
    }
  }

  gSumLimiterVu01 = smoothVu(gSumLimiterVu01, limTarget);

  // Przy OFF szybciej wyzeruj wskaznik, zeby nie zostawal zawieszony slupkiem.
  if (!getSumSwitchForDue() || !getSumLimiterForDue()) {
    gSumLimiterVu01 = 0.0f;
  }

  char payloadLim[64];
  snprintf(payloadLim, sizeof(payloadLim), "SUMLIMVU,%.3f", gSumLimiterVu01);
  sendFrame('R', payloadLim);

  // ===== AUX VU =====
  uint8_t bAuxL[4];
  uint8_t bAuxR[4];

  if (i2cRead4(RB_AUX_L_ADDR, bAuxL) && i2cRead4(RB_AUX_R_ADDR, bAuxR)) {
    float rawAuxL = fix824ToFloat(bAuxL);
    float rawAuxR = fix824ToFloat(bAuxR);

    float absAuxL = fabsf(rawAuxL);
    float absAuxR = fabsf(rawAuxR);

    float dbAuxL = rawAbsToDb(absAuxL);
    float dbAuxR = rawAbsToDb(absAuxR);

    float vuAuxLTarget = dbToVu01(dbAuxL);
    float vuAuxRTarget = dbToVu01(dbAuxR);

    static float gAuxVuL01 = 0.0f;
    static float gAuxVuR01 = 0.0f;

    gAuxVuL01 = smoothVu(gAuxVuL01, vuAuxLTarget);
    gAuxVuR01 = smoothVu(gAuxVuR01, vuAuxRTarget);

    char payloadAux[96];
    snprintf(payloadAux, sizeof(payloadAux), "AUXVU,%.3f,%.3f", gAuxVuL01, gAuxVuR01);
    sendFrame('R', payloadAux);
  } else {
    Serial.println("[ESP32] BLAD odczytu AUX VU (ReadBack11_6 / ReadBack11_7)");
  }

    // ===== LINE VU =====
  uint8_t bLineL[4];
  uint8_t bLineR[4];

  if (i2cRead4(RB_LINE_L_ADDR, bLineL) && i2cRead4(RB_LINE_R_ADDR, bLineR)) {
    float rawLineL = fix824ToFloat(bLineL);
    float rawLineR = fix824ToFloat(bLineR);

    float absLineL = fabsf(rawLineL);
    float absLineR = fabsf(rawLineR);

    float dbLineL = rawAbsToDb(absLineL);
    float dbLineR = rawAbsToDb(absLineR);

    float vuLineLTarget = dbToVu01(dbLineL);
    float vuLineRTarget = dbToVu01(dbLineR);

    static float gLineVuL01 = 0.0f;
    static float gLineVuR01 = 0.0f;

    gLineVuL01 = smoothVu(gLineVuL01, vuLineLTarget);
    gLineVuR01 = smoothVu(gLineVuR01, vuLineRTarget);

    char payloadLine[96];
    snprintf(payloadLine, sizeof(payloadLine), "LINEVU,%.3f,%.3f", gLineVuR01, gLineVuL01);
    sendFrame('R', payloadLine);
  } else {
    Serial.println("[ESP32] BLAD odczytu LINE VU (ReadBack11_4 / ReadBack9_3)");
  }

  // ===== BT VU =====
  uint8_t bBtL[4];
  uint8_t bBtR[4];

  if (i2cRead4(RB_BT_L_ADDR, bBtL) && i2cRead4(RB_BT_R_ADDR, bBtR)) {
    float rawBtL = fix824ToFloat(bBtL);
    float rawBtR = fix824ToFloat(bBtR);

    float absBtL = fabsf(rawBtL);
    float absBtR = fabsf(rawBtR);

    float dbBtL = rawAbsToDb(absBtL);
    float dbBtR = rawAbsToDb(absBtR);

    float vuBtLTarget = dbToVu01(dbBtL);
    float vuBtRTarget = dbToVu01(dbBtR);

    static float gBtVuL01 = 0.0f;
    static float gBtVuR01 = 0.0f;

    gBtVuL01 = smoothVu(gBtVuL01, vuBtLTarget);
    gBtVuR01 = smoothVu(gBtVuR01, vuBtRTarget);

    char payloadBt[96];
    snprintf(payloadBt, sizeof(payloadBt), "BTVU,%.3f,%.3f", gBtVuR01, gBtVuL01);
    sendFrame('R', payloadBt);
  } else {
    Serial.println("[ESP32] BLAD odczytu BT VU (ReadBack11_3 / ReadBack9_2)");
  }

  // ===== MIC VU =====
  uint8_t bMicL[4];
  uint8_t bMicR[4];

  if (i2cRead4(RB_MIC_L_ADDR, bMicL) && i2cRead4(RB_MIC_R_ADDR, bMicR)) {
    float rawMicL = fix824ToFloat(bMicL);
    float rawMicR = fix824ToFloat(bMicR);

    float absMicL = fabsf(rawMicL);
    float absMicR = fabsf(rawMicR);

    float dbMicL = rawAbsToDb(absMicL);
    float dbMicR = rawAbsToDb(absMicR);

    float vuMicLTarget = dbToVu01(dbMicL);
    float vuMicRTarget = dbToVu01(dbMicR);

    static float gMicVuL01 = 0.0f;
    static float gMicVuR01 = 0.0f;

    gMicVuL01 = smoothVu(gMicVuL01, vuMicLTarget);
    gMicVuR01 = smoothVu(gMicVuR01, vuMicRTarget);

    char payloadMic[96];
    snprintf(payloadMic, sizeof(payloadMic), "MICVU,%.3f,%.3f", gMicVuL01, gMicVuR01);
    sendFrame('R', payloadMic);
  } else {
    Serial.println("[ESP32] BLAD odczytu MIC VU (ReadBack11_2 / ReadBack9)");
  }

  // ===== CLIP-y =====
  const float CLIP_ON_THRESHOLD  = 1.02f;
  const float CLIP_OFF_THRESHOLD = 0.98f;
  const uint32_t CLIP_RESEND_MS  = 200;

  static uint8_t micClipState  = 0;
  static uint8_t btClipState   = 0;
  static uint8_t lineClipState = 0;

  static uint8_t micOnCount = 0,  micOffCount = 0;
  static uint8_t btOnCount  = 0,  btOffCount  = 0;
  static uint8_t lineOnCount = 0, lineOffCount = 0;

  static bool micClipValid  = false;
  static bool btClipValid   = false;
  static bool lineClipValid = false;

  static uint32_t lastMicClipSendMs  = 0;
  static uint32_t lastBtClipSendMs   = 0;
  static uint32_t lastLineClipSendMs = 0;

  uint32_t nowMs = millis();
  uint8_t bClip[4];

  // ---------------------------------------------------------
  // MIC CLIP : ReadBack4_4
  // ---------------------------------------------------------
  if (!i2cRead4(MOD_READBACK4_4_READBACKALGNEWSIGMA30015VALUE_ADDR, bClip)) {
    Serial.println("[ESP32] BLAD odczytu MIC CLIP (ReadBack4_4)");
  } else {
    float micClip = fix824ToFloat(bClip);
    uint8_t prevState = micClipState;

    if (micClip >= CLIP_ON_THRESHOLD) {
      if (micOnCount < 2) micOnCount++;
      micOffCount = 0;
    } else if (micClip <= CLIP_OFF_THRESHOLD) {
      if (micOffCount < 2) micOffCount++;
      micOnCount = 0;
    } else {
      micOnCount = 0;
      micOffCount = 0;
    }

    if (!micClipState && micOnCount >= 2) {
      micClipState = 1;
      micOnCount = 0;
    } else if (micClipState && micOffCount >= 2) {
      micClipState = 0;
      micOffCount = 0;
    }

    bool shouldSend = false;
    if (!micClipValid || micClipState != prevState) {
      shouldSend = true;
    } else if (nowMs - lastMicClipSendMs >= CLIP_RESEND_MS) {
      shouldSend = true;
    }

    if (shouldSend) {
      char payloadClip[32];
      snprintf(payloadClip, sizeof(payloadClip), "MICCLIP,%d", micClipState);
      sendFrame('R', payloadClip);
      micClipValid = true;
      lastMicClipSendMs = nowMs;
    }
  }

  // ---------------------------------------------------------
  // BT CLIP : ReadBack4_5
  // ---------------------------------------------------------
  if (!i2cRead4(MOD_READBACK4_5_READBACKALGNEWSIGMA30014VALUE_ADDR, bClip)) {
    Serial.println("[ESP32] BLAD odczytu BT CLIP (ReadBack4_5)");
  } else {
    float btClip = fix824ToFloat(bClip);
    uint8_t prevState = btClipState;

    if (btClip >= CLIP_ON_THRESHOLD) {
      if (btOnCount < 2) btOnCount++;
      btOffCount = 0;
    } else if (btClip <= CLIP_OFF_THRESHOLD) {
      if (btOffCount < 2) btOffCount++;
      btOnCount = 0;
    } else {
      btOnCount = 0;
      btOffCount = 0;
    }

    if (!btClipState && btOnCount >= 2) {
      btClipState = 1;
      btOnCount = 0;
    } else if (btClipState && btOffCount >= 2) {
      btClipState = 0;
      btOffCount = 0;
    }

    bool shouldSend = false;
    if (!btClipValid || btClipState != prevState) {
      shouldSend = true;
    } else if (nowMs - lastBtClipSendMs >= CLIP_RESEND_MS) {
      shouldSend = true;
    }

    if (shouldSend) {
      char payloadClip[32];
      snprintf(payloadClip, sizeof(payloadClip), "BTCLIP,%d", btClipState);
      sendFrame('R', payloadClip);
      btClipValid = true;
      lastBtClipSendMs = nowMs;
    }
  }

  // ---------------------------------------------------------
  // LINE CLIP : ReadBack4_6
  // ---------------------------------------------------------
  if (!i2cRead4(MOD_READBACK4_6_READBACKALGNEWSIGMA30016VALUE_ADDR, bClip)) {
    Serial.println("[ESP32] BLAD odczytu LINE CLIP (ReadBack4_6)");
  } else {
    float lineClip = fix824ToFloat(bClip);
    uint8_t prevState = lineClipState;

    if (lineClip >= CLIP_ON_THRESHOLD) {
      if (lineOnCount < 2) lineOnCount++;
      lineOffCount = 0;
    } else if (lineClip <= CLIP_OFF_THRESHOLD) {
      if (lineOffCount < 2) lineOffCount++;
      lineOnCount = 0;
    } else {
      lineOnCount = 0;
      lineOffCount = 0;
    }

    if (!lineClipState && lineOnCount >= 2) {
      lineClipState = 1;
      lineOnCount = 0;
    } else if (lineClipState && lineOffCount >= 2) {
      lineClipState = 0;
      lineOffCount = 0;
    }

    bool shouldSend = false;
    if (!lineClipValid || lineClipState != prevState) {
      shouldSend = true;
    } else if (nowMs - lastLineClipSendMs >= CLIP_RESEND_MS) {
      shouldSend = true;
    }

    if (shouldSend) {
      char payloadClip[32];
      snprintf(payloadClip, sizeof(payloadClip), "LINECLIP,%d", lineClipState);
      sendFrame('R', payloadClip);
      lineClipValid = true;
      lastLineClipSendMs = nowMs;
    }
  }
}

static void sendStateDbToDue(const char* key, float db, bool syncFrame = false)
{
  char payload[48];
  snprintf(payload, sizeof(payload), "%s,%.1f", key, db);
  if (syncFrame) sendMixerSyncPayload(payload);
  else           sendFrame('S', payload);
  if (mixerMonitorEnabled()) {
    Serial.print("[ESP32] Wyslano STATE: ");
    Serial.println(payload);
  }
}

static void sendStateBoolToDue(const char* key, bool on, bool syncFrame = false)
{
  char payload[32];
  snprintf(payload, sizeof(payload), "%s,%d", key, on ? 1 : 0);
  if (syncFrame) sendMixerSyncPayload(payload);
  else           sendFrame('S', payload);
  if (mixerMonitorEnabled()) {
    Serial.print("[ESP32] Wyslano SWITCH: ");
    Serial.println(payload);
  }
}

static void sendMicEq6StateToDue(uint8_t band, bool syncFrame = false)
{
  float db = 0.0f;
  if (!getMicEq6StateForDue(band, &db)) return;

  char payload[40];
  snprintf(payload, sizeof(payload), "MICEQ6,%u,%.2f", (unsigned)band, db);
  if (syncFrame) sendMixerSyncPayload(payload);
  else           sendFrame('S', payload);
}

static void sendBtPeq4StateToDue(uint8_t band, bool syncFrame = false)
{
  float freqHz = 0.0f, q = 0.0f, db = 0.0f;
  if (!getBtPeq4StateForDue(band, &freqHz, &q, &db)) return;

  char payload[72];
  snprintf(payload, sizeof(payload), "BTPEQ4,%u,%.1f,%.2f,%.2f",
           (unsigned)band, freqHz, q, db);
  if (syncFrame) sendMixerSyncPayload(payload);
  else           sendFrame('S', payload);
}

static void sendLinePeq4StateToDue(uint8_t band, bool syncFrame = false)
{
  float freqHz = 0.0f, q = 0.0f, db = 0.0f;
  if (!getLinePeq4StateForDue(band, &freqHz, &q, &db)) return;

  char payload[72];
  snprintf(payload, sizeof(payload), "LINEPEQ4,%u,%.1f,%.2f,%.2f",
           (unsigned)band, freqHz, q, db);
  if (syncFrame) sendMixerSyncPayload(payload);
  else           sendFrame('S', payload);
}

static void sendEq20StateToDue(char channel, uint8_t band, bool syncFrame = false)
{
  float db = 0.0f;
  if (!getEq20StateForDue(channel, band, &db)) return;

  char payload[48];
  snprintf(payload, sizeof(payload), "EQ20,%c,%u,%.2f",
           channel, (unsigned)band, db);
  if (syncFrame) sendMixerSyncPayload(payload);
  else           sendFrame('S', payload);
}

static void sendSubBassStateToDue(bool syncFrame = false)
{
  float freqHz = 0.0f, db = 0.0f;
  if (!getSubBassStateForDue(&freqHz, &db)) return;

  char payload[48];
  snprintf(payload, sizeof(payload), "SUBBASS,%.1f,%.2f", freqHz, db);
  if (syncFrame) sendMixerSyncPayload(payload);
  else           sendFrame('S', payload);
}

static void failMixerStateSync(const char* reason)
{
  char payload[64];
  snprintf(payload, sizeof(payload), "FILTERSYNC,FAILED,%u,%s",
           (unsigned)gMixerStateSyncAttempt, reason ? reason : "UNKNOWN");
  sendFrame('S', payload);
  gMixerStateSyncActive = false;
  gMixerStateSyncWaitingAck = false;
  lastSendMs = millis();
  Serial.printf("[POINT I] FILTERSYNC FAILED po %u probach | reason=%s\n",
                (unsigned)gMixerStateSyncAttempt, reason ? reason : "UNKNOWN");
}

static void restartMixerStateSyncAttempt(const char* reason)
{
  if (gMixerStateSyncAttempt >= MIXER_STATE_SYNC_MAX_ATTEMPTS) {
    failMixerStateSync(reason);
    return;
  }

  gMixerStateSyncAttempt++;
  gMixerStateSyncStep = 0;
  gMixerStateSyncWaitingAck = false;
  gMixerStateSyncLastSendMs = 0;
  gMixerStateSyncAckDeadlineMs = 0;
  Serial.printf("[POINT I] Ponawiam FILTERSYNC %u/%u | reason=%s\n",
                (unsigned)gMixerStateSyncAttempt,
                (unsigned)MIXER_STATE_SYNC_MAX_ATTEMPTS,
                reason ? reason : "UNKNOWN");
}

static void beginMixerStateSyncFromDue()
{
  if (!dspProgramIsMixerActive()) {
    Serial.printf("[POINT I] FILTERSYNC_READY z DUE zignorowane - aktywny tryb DSP: %s\n",
                  dspProgramModeName());
    return;
  }

  if (gMixerStateSyncActive) {
    Serial.println("[POINT I] FILTERSYNC_READY podczas aktywnej synchronizacji - ignoruje duplikat");
    return;
  }

  gMixerStateSyncActive = true;
  gMixerStateSyncWaitingAck = false;
  gMixerStateSyncStep = 0;
  gMixerStateSyncAttempt = 1;
  gMixerStateSyncLastSendMs = 0;
  gMixerStateSyncAckDeadlineMs = 0;
  if (mixerMonitorEnabled()) {
    Serial.printf("[POINT I] DUE gotowe - rozpoczynam FILTERSYNC %u/%u\n",
                  (unsigned)gMixerStateSyncAttempt,
                  (unsigned)MIXER_STATE_SYNC_MAX_ATTEMPTS);
  }
}

static void handleMixerStateSyncAck(const char* payload)
{
  if (!gMixerStateSyncActive || !gMixerStateSyncWaitingAck) {
    Serial.print("[POINT I] Nieoczekiwany FILTERSYNC_ACK: ");
    Serial.println(payload);
    return;
  }

  char status[12] = "";
  unsigned int got = 0;
  unsigned int expected = 0;
  unsigned int attempt = 0;

  if (sscanf(payload, "FILTERSYNC_ACK,%11[^,],%u,%u,%u",
             status, &got, &expected, &attempt) != 4) {
    Serial.print("[POINT I] Uszkodzony FILTERSYNC_ACK: ");
    Serial.println(payload);
    restartMixerStateSyncAttempt("BAD_ACK");
    return;
  }

  if (attempt != gMixerStateSyncAttempt) {
    Serial.printf("[POINT I] Stary FILTERSYNC_ACK pominiety | ack=%u current=%u\n",
                  attempt, (unsigned)gMixerStateSyncAttempt);
    return;
  }

  if (strcmp(status, "OK") == 0 &&
      got == MIXER_STATE_SYNC_DATA_FRAMES &&
      expected == MIXER_STATE_SYNC_DATA_FRAMES) {
    gMixerStateSyncActive = false;
    gMixerStateSyncWaitingAck = false;
    lastSendMs = millis();
    if (mixerMonitorEnabled()) {
      Serial.printf("[POINT I] FILTERSYNC OK | komplet %u/%u | proba %u/%u\n",
                    got, expected, attempt, (unsigned)MIXER_STATE_SYNC_MAX_ATTEMPTS);
    }
    return;
  }

  Serial.printf("[POINT I] FILTERSYNC ERROR z DUE | got=%u expected=%u attempt=%u\n",
                got, expected, attempt);
  restartMixerStateSyncAttempt("DUE_REPORTED_ERROR");
}

static void serviceMixerStateSync()
{
  if (!gMixerStateSyncActive) return;

  if (!dspProgramIsMixerActive()) {
    sendFrame('S', "FILTERSYNC,ABORT,MODE_CHANGE");
    gMixerStateSyncActive = false;
    gMixerStateSyncWaitingAck = false;
    Serial.println("[POINT I] Synchronizacja MIXER przerwana - program DSP nie jest juz MIXER");
    return;
  }

  const uint32_t now = millis();

  if (gMixerStateSyncWaitingAck) {
    if ((int32_t)(now - gMixerStateSyncAckDeadlineMs) >= 0) {
      Serial.printf("[POINT I] Brak FILTERSYNC_ACK dla proby %u/%u\n",
                    (unsigned)gMixerStateSyncAttempt,
                    (unsigned)MIXER_STATE_SYNC_MAX_ATTEMPTS);
      restartMixerStateSyncAttempt("ACK_TIMEOUT");
    }
    return;
  }

  if (gMixerStateSyncStep != 0 &&
      (uint32_t)(now - gMixerStateSyncLastSendMs) < MIXER_STATE_SYNC_FRAME_INTERVAL_MS) {
    return;
  }

  const uint8_t step = gMixerStateSyncStep;

  switch (step) {
    case 0: {
      char payload[48];
      snprintf(payload, sizeof(payload), "FILTERSYNC,BEGIN,%u,%u",
               (unsigned)MIXER_STATE_SYNC_DATA_FRAMES,
               (unsigned)gMixerStateSyncAttempt);
      sendFrame('S', payload);
      break;
    }
    case 1:  sendStateDbToDue("MASTER", getMasterDbForDue(), true); break;
    case 2:  sendStateDbToDue("MIC", getMicGainDbForDue(), true); break;
    case 3:  sendStateDbToDue("MICFDB", getMicFaderDbForDue(), true); break;
    case 4:  sendStateDbToDue("BT", getBluetoothDbForDue(), true); break;
    case 5:  sendStateDbToDue("BTFDB", getBluetoothFaderDbForDue(), true); break;
    case 6:  sendStateDbToDue("LINE", getLineGainDbForDue(), true); break;
    case 7:  sendStateDbToDue("LINEFDB", getLineFaderDbForDue(), true); break;
    case 8:  sendStateDbToDue("AUXFDB", getAuxFaderDbForDue(), true); break;
    case 9:  sendStateBoolToDue("MICSW", getMicSwitchForDue(), true); break;
    case 10: sendStateBoolToDue("BTSW", getBluetoothSwitchForDue(), true); break;
    case 11: sendStateBoolToDue("LINESW", getLineSwitchForDue(), true); break;
    case 12: sendStateBoolToDue("AUXSW", getAuxSwitchForDue(), true); break;
    case 13: sendStateBoolToDue("SUMSW", getSumSwitchForDue(), true); break;
    case 14: sendStateBoolToDue("MICLIM", getMicLimiterForDue(), true); break;
    case 15: sendStateBoolToDue("BTLIM", getBluetoothLimiterForDue(), true); break;
    case 16: sendStateBoolToDue("LINELIM", getLineLimiterForDue(), true); break;
    case 17: sendStateBoolToDue("SUMLIM", getSumLimiterForDue(), true); break;
    case 18: sendStateBoolToDue("MICDBL", getMicDoublerForDue(), true); break;
    case 19: sendStateDbToDue("MICDBLG", getMicDoublerStrengthDbForDue(), true); break;

    default:
      if (step >= 20 && step <= 27) {
        const uint8_t n = step - 20;
        const uint8_t band = n / 2;
        if ((n & 1U) == 0) sendBtPeq4StateToDue(band, true);
        else               sendLinePeq4StateToDue(band, true);
      }
      else if (step >= 28 && step <= 33) {
        sendMicEq6StateToDue(step - 28, true);
      }
      else if (step >= 34 && step <= 73) {
        const uint8_t n = step - 34;
        const uint8_t band = n / 2;
        const char channel = ((n & 1U) == 0) ? 'L' : 'R';
        sendEq20StateToDue(channel, band, true);
      }
      else if (step == 74) {
        sendSubBassStateToDue(true);
      }
      else if (step == 75) {
        char payload[48];
        snprintf(payload, sizeof(payload), "FILTERSYNC,DONE,%u,%u",
                 (unsigned)MIXER_STATE_SYNC_DATA_FRAMES,
                 (unsigned)gMixerStateSyncAttempt);
        sendFrame('S', payload);
        gMixerStateSyncWaitingAck = true;
        gMixerStateSyncAckDeadlineMs = now + MIXER_STATE_SYNC_ACK_TIMEOUT_MS;
        if (mixerMonitorEnabled()) {
          Serial.printf("[POINT I] Pelny stan MIXER wyslany - czekam na ACK | %u ramek | proba %u/%u\n",
                        (unsigned)MIXER_STATE_SYNC_DATA_FRAMES,
                        (unsigned)gMixerStateSyncAttempt,
                        (unsigned)MIXER_STATE_SYNC_MAX_ATTEMPTS);
        }
        return;
      }
      break;
  }

  gMixerStateSyncStep++;
  gMixerStateSyncLastSendMs = now;
}


static bool payloadEqualsAnyLoadTune(const char* payload)
{
  return strcmp(payload, "LOAD_TUNE") == 0 ||
         strcmp(payload, "LOAD_TUNING") == 0 ||
         strcmp(payload, "Load Tune") == 0;
}

static bool payloadEqualsAnyLoadMixer(const char* payload)
{
  return strcmp(payload, "LOAD_MIKSER") == 0 ||
         strcmp(payload, "LOAD_MIXER") == 0 ||
         strcmp(payload, "Load Mikser") == 0 ||
         strcmp(payload, "Load Mixer") == 0;
}

static bool payloadIsProgramLoad(const char* payload)
{
  return payloadEqualsAnyLoadTune(payload) || payloadEqualsAnyLoadMixer(payload);
}

static bool payloadIsTuningOnly(const char* payload)
{
  if (strcmp(payload, "TUNE_STOP") == 0 ||
      strcmp(payload, "STOP_TUNE") == 0 ||
      strcmp(payload, "STOP") == 0 ||
      strcmp(payload, "TUNE_START") == 0 ||
      strcmp(payload, "Tune Start") == 0 ||
      strcmp(payload, "TUNE") == 0 ||
      strcmp(payload, "MIC_OUTSIDE") == 0 ||
      strcmp(payload, "TUNE_MIC_OUTSIDE") == 0 ||
      strcmp(payload, "Mic Outside") == 0 ||
      strcmp(payload, "MIC_INSIDE") == 0 ||
      strcmp(payload, "TUNE_MIC_INSIDE") == 0 ||
      strcmp(payload, "Mic Inside") == 0 ||
      strcmp(payload, "MIC_NONE") == 0 ||
      strcmp(payload, "TUNE_MIC_NONE") == 0 ||
      strcmp(payload, "Mic None") == 0) {
    return true;
  }

  return strncmp(payload, "TUNE_START,", 11) == 0;
}

static bool payloadIsMixerOnly(const char* payload)
{
  if(strcmp(payload,"LINESRCGET")==0 || strncmp(payload,"LINESRC,",8)==0)return true;
  if(strcmp(payload,"SINEGET")==0 || strncmp(payload,"SINESET,",8)==0)return true;
  if(strcmp(payload,"SWEEPGET")==0 || strncmp(payload,"SWEEPSET,",9)==0 || strcmp(payload,"SETTINGGET")==0 || strncmp(payload,"GENSET,",7)==0 || strncmp(payload,"MIXMIC,",7)==0)return true;
  // Wszystkie ponizsze komendy uzywaja mapy adresow programu MIXER.
  if ((payload[0] == 'M' && payload[1] == ',') ||
      strncmp(payload, "MIC,", 4) == 0 ||
      strncmp(payload, "MICF,", 5) == 0 ||
      strncmp(payload, "BT,", 3) == 0 ||
      strncmp(payload, "BTF,", 4) == 0 ||
      strncmp(payload, "LINE,", 5) == 0 ||
      strncmp(payload, "LINEF,", 6) == 0 ||
      strncmp(payload, "AUXF,", 5) == 0 ||
      strncmp(payload, "MICSW,", 6) == 0 ||
      strncmp(payload, "BTSW,", 5) == 0 ||
      strncmp(payload, "LINESW,", 7) == 0 ||
      strncmp(payload, "AUXSW,", 6) == 0 ||
      strncmp(payload, "SUMSW,", 6) == 0 ||
      strncmp(payload, "MICLIM,", 7) == 0 ||
      strncmp(payload, "BTLIM,", 6) == 0 ||
      strcmp(payload, "BTMEMGET") == 0 ||
      strncmp(payload,"BTMEMSAVE,",10)==0 ||
      strncmp(payload,"BTMEMLOAD,",10)==0 ||
      strcmp(payload, "BTCRGET") == 0 ||
      strncmp(payload, "BTCRSET,", 8) == 0 ||
      strcmp(payload, "BTSCGET") == 0 ||
      strcmp(payload, "BTSCRESET") == 0 ||
      strncmp(payload, "BTSCSET,", 8) == 0 ||
      strcmp(payload, "LNMEMGET") == 0 ||
      strncmp(payload,"LNMEMSAVE,",10)==0 ||
      strncmp(payload,"LNMEMLOAD,",10)==0 ||
      strcmp(payload, "LNCRGET") == 0 ||
      strncmp(payload, "LNCRSET,", 8) == 0 ||
      strcmp(payload, "LNSCGET") == 0 ||
      strcmp(payload, "LNSCRESET") == 0 ||
      strncmp(payload, "LNSCSET,", 8) == 0 ||
      strcmp(payload, "SMMEMGET") == 0 ||
      strncmp(payload,"SMMEMSAVE,",10)==0 ||
      strncmp(payload,"SMMEMLOAD,",10)==0 ||
      strcmp(payload, "SMCRGET") == 0 ||
      strncmp(payload, "SMCRSET,", 8) == 0 ||
      strcmp(payload, "SMSCGET") == 0 ||
      strcmp(payload, "SMSCRESET") == 0 ||
      strncmp(payload, "SMSCSET,", 8) == 0 ||
      strcmp(payload, "MCMEMGET") == 0 ||
      strncmp(payload,"MCMEMSAVE,",10)==0 ||
      strncmp(payload,"MCMEMLOAD,",10)==0 ||
      strcmp(payload, "MCCRGET") == 0 ||
      strncmp(payload, "MCCRSET,", 8) == 0 ||
      strcmp(payload, "MCSCGET") == 0 ||
      strcmp(payload, "MCSCRESET") == 0 ||
      strncmp(payload, "MCSCSET,", 8) == 0 ||
      strncmp(payload, "LINELIM,", 8) == 0 ||
      strncmp(payload, "SUMLIM,", 7) == 0 ||
      strncmp(payload, "AUXEQ20PP,", 10) == 0 ||
      strncmp(payload, "SUMEQ20PP,", 10) == 0 ||
      strncmp(payload, "MICDBL,", 7) == 0 ||
      strncmp(payload, "MICDBLG,", 8) == 0 ||
      strncmp(payload, "MICEQ6,", 7) == 0 ||
      strncmp(payload, "BTPEQ4,", 7) == 0 ||
      strncmp(payload, "LINEPEQ4,", 9) == 0 ||
      strncmp(payload, "BTEQ5,", 6) == 0 ||
      strncmp(payload, "LINEEQ5,", 8) == 0 ||
      strncmp(payload, "SUBBASS,", 8) == 0 ||
      strncmp(payload, "EQ20,", 5) == 0 ||
      strncmp(payload, "GEN440,", 7) == 0) {
    return true;
  }

  return false;
}

static void rejectControlCommandForMode(const char* payload, const char* reason)
{
  Serial.printf("[MODE GUARD] BLOKADA | mode=%s | reason=%s | payload=%s\n",
                dspProgramModeName(),
                reason ? reason : "-",
                payload ? payload : "-");

  char msg[64];
  snprintf(msg, sizeof(msg), "CMD_REJECTED,%s,%s",
           dspProgramModeName(),
           reason ? reason : "MODE");
  sendFrame('S', msg);
}

static bool controlCommandAllowedForCurrentMode(const char* payload)
{
  // Podczas zatrzymywania AutoEQ przed LOAD obsluga UART nadal pracuje.
  // Druga zalegla ramka LOAD/CTRL nie moze wejsc rekurencyjnie w ten sam proces.
  if (gProgramSwitchInProgress) {
    rejectControlCommandForMode(payload, "PROGRAM_SWITCH_IN_PROGRESS");
    return false;
  }

  // Po bledzie krytycznym punkt D wymaga pelnego resetu. Nie probujemy
  // wykonywac kolejnych komend ani ponownego LOAD "bokiem".
  if (dspProgramIsError()) {
    rejectControlCommandForMode(payload, "DSP_ERROR_RESET_REQUIRED");
    return false;
  }

  // W czasie LOAD nie wolno wykonac zadnej zaleglej ramki ze starej mapy.
  if (dspProgramIsLoading()) {
    rejectControlCommandForMode(payload, "DSP_LOADING");
    return false;
  }

  // LOAD jest dozwolony z MIXER/TUNING/UNKNOWN. Sama funkcja LOAD
  // wybierze prawidlowa metode wyciszenia poprzedniego programu.
  if (payloadIsProgramLoad(payload)) {
    return true;
  }

  if (payloadIsMixerOnly(payload) && !dspProgramIsMixerActive()) {
    rejectControlCommandForMode(payload, "MIXER_MAP_NOT_ACTIVE");
    return false;
  }

  if (payloadIsTuningOnly(payload) && !dspProgramIsTuningActive()) {
    rejectControlCommandForMode(payload, "TUNING_MAP_NOT_ACTIVE");
    return false;
  }

  return true;
}

// Punkt K audytu: licznik komend PEQ4, ktore przeszly pelna walidacje parsera
// i zostaly skierowane do settera DSP. Uzywany takze przez KTEST.
static uint32_t gPeq4DispatchCount = 0;

// Ochrona przed skutkiem utraconego ACK wyboru mikrofonu.
// Jesli DUE powtorzy te sama komende w ramach retry, nie resetujemy ponownie
// 3-sekundowego okna potwierdzenia mikrofonu - tylko odsylamy ACK.
static char gLastTuneMicAckKind = 0; // 'O' = outside, 'I' = inside
static uint32_t gLastTuneMicAckMs = 0;

static void sendSettingStateToDue() {
  bool inside=false;
  if(!getMixerMicInsideForDue(inside)){sendFrame('S',"SETTINGERR,READ");return;}
  char p[40];snprintf(p,sizeof(p),"SETTINGSTATE,%d,%d,%d",inside?1:0,
    getSumEq20OffForDue()?1:0,getSumLimiterForDue()?1:0);
  sendFrame('S',p);
  int v[7];
  if(!getSettingGeneratorsForDue(v)){sendFrame('S',"GENERR,READ");return;}
  char g[64];snprintf(g,sizeof(g),"GENSTATE,%d,%d,%d,%d,%d,%d,%d",v[0],v[1],v[2],v[3],v[4],v[5],v[6]);
  sendFrame('S',g);
}


static void sendSettingSine(bool ack) {
 unsigned long v[4];if(!getSettingSineForDue(v)){
 char err[40];snprintf(err,sizeof(err),"SINEERR,%s",getSettingSineReadErrorForDue());sendFrame('S',err);return;
 }
 char b[80];snprintf(b,sizeof(b),"%s,%lu,%lu,%lu,%lu",ack?"SINEACK":"SINESTATE",v[0],v[1],v[2],v[3]);sendFrame('S',b);
}
static void sendSettingSweep(bool ack) {
 unsigned long v[4];if(!getSettingSweepForDue(v)){sendFrame('S',"SWEEPERR,READ");return;}
 char b[80];snprintf(b,sizeof(b),"%s,%lu,%lu,%lu,%lu",ack?"SWEEPACK":"SWEEPSTATE",v[0],v[1],v[2],v[3]);
 sendFrame('S',b);
}
// Strict bounded decimal parser: no signs, overflow, whitespace or trailing data.
static bool parseSettingSweep(const char* p,unsigned long v[4]) {
 for(int i=0;i<4;++i) {
   unsigned long n=0;int digits=0;
   while(*p>='0' && *p<='9') {if(++digits>7)return false;n=n*10+(*p++-'0');}
   if(!digits)return false;
   v[i]=n;
   if(i<3){if(*p++!=',')return false;}else if(*p!='\0')return false;
 }
 return true;
}

static void handleLineSource(const char* payload) {
  const bool get=strcmp(payload,"LINESRCGET")==0;
  if(!get && !(strncmp(payload,"LINESRC,",8)==0 &&
       (payload[8]=='0'||payload[8]=='1') && payload[9]=='\0')) {
    sendFrame('S',"LINESRCERR,FORMAT");return;
  }
  if(!get && !setLineDigitalFromDue(payload[8]=='1')) {
    sendFrame('S',"LINESRCERR,WRITE");return;
  }
  bool digital=false;
  if(!getLineDigitalForDue(digital)){sendFrame('S',"LINESRCERR,READ");return;}
  char reply[48];snprintf(reply,sizeof(reply),"%s,%d,%.3f",get?"LINESRCSTATE":"LINESRCACK",digital?1:0,getLineGainDbForDue());
  sendFrame('S',reply);
}

static void handleControlFrame(const char *payload)
{
  if (mixerMonitorEnabled()) {
    Serial.print("[ESP32] Komenda CTRL: ");
    Serial.println(payload);
  }

  if (!controlCommandAllowedForCurrentMode(payload)) {
    if(strcmp(payload,"LINESRCGET")==0 || strncmp(payload,"LINESRC,",8)==0 || strncmp(payload,"LINE,",5)==0)sendFrame('S',"LINESRCERR,MODE");
    if(strcmp(payload,"SINEGET")==0 || strncmp(payload,"SINESET,",8)==0)sendFrame('S',"SINEERR,MODE");
    if(strcmp(payload,"SWEEPGET")==0 || strncmp(payload,"SWEEPSET,",9)==0)sendFrame('S',"SWEEPERR,MODE");
    if(strcmp(payload,"SWEEPGET")==0 || strncmp(payload,"SWEEPSET,",9)==0 || strcmp(payload,"SETTINGGET")==0 || strncmp(payload,"GENSET,",7)==0 || strncmp(payload,"MIXMIC,",7)==0)sendFrame('S',"SETTINGERR,MODE");
    return;
  }

  if(strcmp(payload,"LINESRCGET")==0 || strncmp(payload,"LINESRC,",8)==0){handleLineSource(payload);return;}
  if(strcmp(payload,"SINEGET")==0){sendSettingSine(false);return;}
  if(strncmp(payload,"SINESET,",8)==0) {
    unsigned long v[4];
    if(!parseSettingSweep(payload+8,v)){sendFrame('S',"SINEERR,FORMAT");return;}
    if(!setSettingSineFromDue(v)){sendFrame('S',"SINEERR,WRITE");return;}
    sendSettingSine(true);return;
  }
  if(strcmp(payload,"SWEEPGET")==0){sendSettingSweep(false);return;}
  if(strncmp(payload,"SWEEPSET,",9)==0) {
    unsigned long v[4];
    if(!parseSettingSweep(payload+9,v)){sendFrame('S',"SWEEPERR,FORMAT");return;}
    if(!setSettingSweepFromDue(v)){sendFrame('S',"SWEEPERR,WRITE");return;}
    sendSettingSweep(true);return;
  }
  if(strncmp(payload,"GENSET,",7)==0) {
    int id=0,value=0;char tail=0;
    if(strlen(payload)>12 || payload[7]<'0' || payload[7]>'6' || payload[8]!=',' ||
       sscanf(payload+7,"%d,%d%c",&id,&value,&tail)!=2 || id<0 || id>6 ||
       ((id<3 || id>=5)?(value < -41 || value > 12):(value<0 || value>1))) {
      sendFrame('S',"GENERR,FORMAT");return;
    }
    if(!setSettingGeneratorFromDue(id,value)){sendFrame('S',"GENERR,WRITE");return;}
    char ack[40];snprintf(ack,sizeof(ack),"GENACK,%d,%d",id,value);sendFrame('S',ack);
    return;
  }
  if(strcmp(payload,"SETTINGGET")==0){sendSettingStateToDue();return;}
  if(strncmp(payload,"MIXMIC,",7)==0) {
    if(strcmp(payload+7,"0")!=0 && strcmp(payload+7,"1")!=0){sendFrame('S',"SETTINGERR,FORMAT");return;}
    if(setMixerMicInsideFromDue(payload[7]=='1'))sendSettingStateToDue();
    else sendFrame('S',"SETTINGERR,WRITE");
    return;
  }

  // Punkt F: jezeli zalegla/awaryjna komenda LOAD przyjdzie podczas AutoEQ,
  // najpierw bezpiecznie wylaczamy generator i zamykamy AutoEQ, a dopiero
  // potem wolno przeladowac program DSP.
  if (payloadIsProgramLoad(payload)) {
    gProgramSwitchInProgress = true;

    if (autoTuneIsRunning()) {
      Serial.println("[MODE GUARD] LOAD podczas AutoEQ -> najpierw bezpieczny STOP AutoEQ");
      bool stopOk = autoTuneStopForProgramSwitch();
      if (!stopOk) {
        Serial.println("[MODE GUARD] UWAGA: STOP AutoEQ zglosil blad I2C; LOAD bedzie kontynuowany ze sprzetowym MUTE i retry.");
      }
    }
  }

  // Komendy zmiany programu ADAU1452 z DUE.
  // Obsługujemy kilka zapisów, żeby nie utknąć na nazwie komendy po stronie DUE.
  if (strcmp(payload, "LOAD_TUNE") == 0 ||
      strcmp(payload, "LOAD_TUNING") == 0 ||
      strcmp(payload, "Load Tune") == 0) {
    bool ok = loadTuningProgramFromDue();
    gProgramSwitchInProgress = false;

    if (ok) {
      esp32DueLinkSendTuneLoaded();
    } else {
      esp32DueLinkSendLoadError("TUNE");
    }
    return;
  }

  if (strcmp(payload, "LOAD_MIKSER") == 0 ||
      strcmp(payload, "LOAD_MIXER") == 0 ||
      strcmp(payload, "Load Mikser") == 0 ||
      strcmp(payload, "Load Mixer") == 0) {
    bool ok = loadMixerProgramFromDue();
    gProgramSwitchInProgress = false;

    if (ok) {
      // Punkt I: po MIKSER_LOADED czekamy, az DUE skonczy obsluge ekranu
      // i odesle FILTERSYNC_READY. Dopiero wtedy rusza porcjowana synchronizacja.
      esp32DueLinkSendMixerLoaded();
    } else {
      esp32DueLinkSendLoadError("MIKSER");
    }
    return;
  }

  if (strcmp(payload, "TUNE_STOP") == 0 ||
      strcmp(payload, "STOP_TUNE") == 0 ||
      strcmp(payload, "STOP") == 0) {
    autoTuneRequestStopFromDue();
    return;
  }

  if (strcmp(payload, "TUNE_START") == 0 ||
      strncmp(payload, "TUNE_START,", 11) == 0 ||
      strcmp(payload, "Tune Start") == 0 ||
      strcmp(payload, "TUNE") == 0) {

    // Krytyczna komenda startu ma ACK/retry po stronie DUE.
    // Jesli ACK zginal i DUE powtorzy TUNE_START, nie restartujemy juz
    // dzialajacego AutoEQ - tylko ponownie potwierdzamy przyjecie.
    if (autoTuneIsRunning()) {
      sendFrame('S', "TUNE_CMD_ACK,START");
      if (mixerMonitorEnabled()) Serial.println("[TUNE LINK] Powtorny TUNE_START podczas aktywnego AutoEQ -> ACK bez restartu");
      return;
    }

    // Nowa sesja AutoEQ - kasujemy pamiec ACK poprzedniego wyboru mikrofonu.
    gLastTuneMicAckKind = 0;
    gLastTuneMicAckMs = 0;

    // TUNE_START przenosi trzy ustawienia sesji:
    // TUNE_START,<CURVE>,<RUNMODE>,<ACCURACY>
    // np. TUNE_START,FLAT,SEPARATE,PRECISE
    //     TUNE_START,FLAT,LR,COARSE
    //
    // Zgodnosc wstecz:
    // - brak RUNMODE  -> SEPARATE
    // - brak ACCURACY -> PRECISE (obecna logika MAX PRIORITY FINE)
    if (strncmp(payload, "TUNE_START,", 11) == 0) {
      char args[80];
      strncpy(args, payload + 11, sizeof(args) - 1);
      args[sizeof(args) - 1] = '\0';

      char* modePart = strchr(args, ',');
      char* accuracyPart = nullptr;

      if (modePart != nullptr) {
        *modePart = '\0';
        modePart++;

        accuracyPart = strchr(modePart, ',');
        if (accuracyPart != nullptr) {
          *accuracyPart = '\0';
          accuracyPart++;
        }
      }

      if (mixerMonitorEnabled()) {
        Serial.print("[ESP32] AutoEQ target curve: ");
        Serial.println(args);
      }

      autoTuneSetTargetCurveFromDue(args);
      autoTuneSetRunModeFromDue(
        (modePart != nullptr && modePart[0] != '\0') ? modePart : "SEPARATE");
      autoTuneSetAccuracyModeFromDue(
        (accuracyPart != nullptr && accuracyPart[0] != '\0') ? accuracyPart : "PRECISE");
    }
    else {
      autoTuneSetTargetCurveFromDue("FLAT");
      autoTuneSetRunModeFromDue("SEPARATE");
      autoTuneSetAccuracyModeFromDue("PRECISE");
    }

    bool ok = startTuningAfterTuneButtonFromDue();

    if (ok) {
      autoTuneStart();
      sendFrame('S', "TUNE_CMD_ACK,START");
      if (mixerMonitorEnabled()) Serial.println("[TUNE LINK] ACK START");
    } else {
      sendFrame('S', "TUNE_CMD_NACK,START");
      esp32DueLinkSendLoadError("TUNE_START");
    }

    return;
  }

  // Wybór wejścia mikrofonowego w programie Tuning.
  // Komendy przychodzą z ekranu GUI Tuning w DUE.
  //
  // UWAGA:
  // MIC_NONE nie jest już błędem krytycznym.
  // W bardzo cichym pomieszczeniu automatyka może nie wykryć mikrofonu.
  // Wtedy czekamy na ręczny wybór operatora: MIC_OUTSIDE albo MIC_INSIDE.

  if (strcmp(payload, "MIC_OUTSIDE") == 0 ||
      strcmp(payload, "TUNE_MIC_OUTSIDE") == 0 ||
      strcmp(payload, "Mic Outside") == 0) {

    if (!autoTuneIsRunning()) {
      sendFrame('S', "TUNE_CMD_NACK,MIC_OUTSIDE");
      Serial.println("[TUNE LINK] NACK MIC_OUTSIDE - AutoEQ nie jest uruchomiony");
      return;
    }

    if (gLastTuneMicAckKind == 'O' &&
        (uint32_t)(millis() - gLastTuneMicAckMs) < 2000UL) {
      sendFrame('S', "TUNE_CMD_ACK,MIC_OUTSIDE");
      if (mixerMonitorEnabled()) Serial.println("[TUNE LINK] Powtorny MIC_OUTSIDE -> ACK bez resetu timera");
      return;
    }

    bool ok = selectTuningMicOutsideFromDue();

    if (ok) {
      autoTuneMicReady("MIC_OUTSIDE");
      gLastTuneMicAckKind = 'O';
      gLastTuneMicAckMs = millis();
      sendFrame('S', "TUNE_CMD_ACK,MIC_OUTSIDE");
      if (mixerMonitorEnabled()) Serial.println("[TUNE LINK] ACK MIC_OUTSIDE");
    } else {
      sendFrame('S', "TUNE_CMD_NACK,MIC_OUTSIDE");
      esp32DueLinkSendLoadError("MIC_OUTSIDE");
    }

    return;
  }

  if (strcmp(payload, "MIC_INSIDE") == 0 ||
      strcmp(payload, "TUNE_MIC_INSIDE") == 0 ||
      strcmp(payload, "Mic Inside") == 0) {

    if (!autoTuneIsRunning()) {
      sendFrame('S', "TUNE_CMD_NACK,MIC_INSIDE");
      Serial.println("[TUNE LINK] NACK MIC_INSIDE - AutoEQ nie jest uruchomiony");
      return;
    }

    if (gLastTuneMicAckKind == 'I' &&
        (uint32_t)(millis() - gLastTuneMicAckMs) < 2000UL) {
      sendFrame('S', "TUNE_CMD_ACK,MIC_INSIDE");
      if (mixerMonitorEnabled()) Serial.println("[TUNE LINK] Powtorny MIC_INSIDE -> ACK bez resetu timera");
      return;
    }

    bool ok = selectTuningMicInsideFromDue();

    if (ok) {
      autoTuneMicReady("MIC_INSIDE");
      gLastTuneMicAckKind = 'I';
      gLastTuneMicAckMs = millis();
      sendFrame('S', "TUNE_CMD_ACK,MIC_INSIDE");
      if (mixerMonitorEnabled()) Serial.println("[TUNE LINK] ACK MIC_INSIDE");
    } else {
      sendFrame('S', "TUNE_CMD_NACK,MIC_INSIDE");
      esp32DueLinkSendLoadError("MIC_INSIDE");
    }

    return;
  }

  if (strcmp(payload, "MIC_NONE") == 0 ||
      strcmp(payload, "TUNE_MIC_NONE") == 0 ||
      strcmp(payload, "Mic None") == 0) {

    Serial.println("[MIC_NONE] Brak automatycznego wykrycia mikrofonu");
    Serial.println("[MIC_NONE] AutoTune NIE zostaje zatrzymany");
    Serial.println("[MIC_NONE] Czekam na reczny wybor operatora: MIC_OUTSIDE albo MIC_INSIDE");

    return;
  }

  if (payload[0] == 'M' && payload[1] == ',') {
    float db = atof(payload + 2);

    if (setMasterDbFromDue(db)) {
      sendMasterToDue(getMasterDbForDue());
      saveCurrentMixerState();
    } else {
      Serial.println("[ESP32] BLAD ustawiania MASTER z ramki CTRL");
    }
    return;
  }

  if (strncmp(payload, "MIC,", 4) == 0) {
    float db = atof(payload + 4);

    if (setMicGainDbFromDue(db)) {
      sendMicToDue(getMicGainDbForDue());
      saveCurrentMixerState();
    } else {
      Serial.println("[ESP32] BLAD ustawiania MIC z ramki CTRL");
    }
    return;
  }

  if (strncmp(payload, "MICF,", 5) == 0) {
    float val = atof(payload + 5);
    if (val < 0.0f) val = 0.0f;

    float db = 20.0f * log10f(val < 1.0e-9f ? 1.0e-9f : val);
    if (!setMicFaderDbFromDue(db)) {
      Serial.println("[ESP32] BLAD ustawiania MIC FADER z ramki CTRL");
    } else {
      sendStateDbToDue("MICFDB", getMicFaderDbForDue());
      saveCurrentMixerState();
    }
    return;
  }

  if (strncmp(payload, "BT,", 3) == 0) {
    float db = atof(payload + 3);

    if (setBluetoothDbFromDue(db)) {
      sendBluetoothToDue(getBluetoothDbForDue());
      saveCurrentMixerState();
    } else {
      Serial.println("[ESP32] BLAD ustawiania BLUETOOTH z ramki CTRL");
    }
    return;
  }

  if (strncmp(payload, "BTF,", 4) == 0) {
    float val = atof(payload + 4);
    if (val < 0.0f) val = 0.0f;

    float db = 20.0f * log10f(val < 1.0e-9f ? 1.0e-9f : val);
    if (!setBluetoothFaderDbFromDue(db)) {
      Serial.println("[ESP32] BLAD ustawiania BT FADER z ramki CTRL");
    } else {
      sendStateDbToDue("BTFDB", getBluetoothFaderDbForDue());
      saveCurrentMixerState();
    }
    return;
  }

  if (strncmp(payload, "LINE,", 5) == 0) {
    // Source-tagged gain command; stale commands cannot change the other memory.
    const char* p=payload+5;
    if((p[0]!='0' && p[0]!='1') || p[1]!=',') {
      sendFrame('S',"LINESRCERR,GAIN_FORMAT");return;
    }
    char* end=nullptr;
    const float val=strtof(p+2,&end);
    if(end==p+2 || *end!='\0' || !isfinite(val) || val<=0.0f) {
      sendFrame('S',"LINESRCERR,GAIN_FORMAT");return;
    }
    const bool digital=p[0]=='1';
    const float db=20.0f*log10f(val);
    if(!setLineGainForSourceFromDue(digital,db)) {
      sendFrame('S',"LINESRCERR,GAIN_WRITE");return;
    }
    char reply[48];snprintf(reply,sizeof(reply),"LINEGAINACK,%d,%.3f",digital?1:0,getLineGainDbForDue());
    sendFrame('S',reply);
    return; // RAM only, no NVS write
  }

  if (strncmp(payload, "LINEF,", 6) == 0) {
    float val = atof(payload + 6);
    if (val < 0.0f) val = 0.0f;

    float db = 20.0f * log10f(val < 1.0e-9f ? 1.0e-9f : val);
    if (!setLineFaderDbFromDue(db)) {
      Serial.println("[ESP32] BLAD ustawiania LINE FADER z ramki CTRL");
    } else {
      sendStateDbToDue("LINEFDB", getLineFaderDbForDue());
      saveCurrentMixerState();
    }
    return;
  }

  if (strncmp(payload, "AUXF,", 5) == 0) {
    float val = atof(payload + 5);
    if (val < 0.0f) val = 0.0f;

    float db = 20.0f * log10f(val < 1.0e-9f ? 1.0e-9f : val);
    if (!setAuxFaderDbFromDue(db)) {
      Serial.println("[ESP32] BLAD ustawiania AUX FADER z ramki CTRL");
    } else {
      sendStateDbToDue("AUXFDB", getAuxFaderDbForDue());
      saveCurrentMixerState();
    }
    return;
  }

  if (strncmp(payload, "MICSW,", 6) == 0) {
    bool on = (atoi(payload + 6) != 0);
    if (setMicSwitchFromDue(on)) {
      sendStateBoolToDue("MICSW", getMicSwitchForDue());
    }
    return;
  }

  if (strncmp(payload, "BTSW,", 5) == 0) {
    bool on = (atoi(payload + 5) != 0);
    if (setBluetoothSwitchFromDue(on)) {
      sendStateBoolToDue("BTSW", getBluetoothSwitchForDue());
    }
    return;
  }

  if (strncmp(payload, "LINESW,", 7) == 0) {
    bool on = (atoi(payload + 7) != 0);
    setLineSwitchFromDue(on);
    // Always return the last successfully written state, also on write failure.
    sendStateBoolToDue("LINESW", getLineSwitchForDue());
    return;
  }

  if (strncmp(payload, "AUXSW,", 6) == 0) {
    bool on = (atoi(payload + 6) != 0);
    if (setAuxSwitchFromDue(on)) {
      sendStateBoolToDue("AUXSW", getAuxSwitchForDue());
    }
    return;
  }

  if (strncmp(payload, "SUMSW,", 6) == 0) {
    bool on = (atoi(payload + 6) != 0);
    if (setSumSwitchFromDue(on)) {
      sendStateBoolToDue("SUMSW", getSumSwitchForDue());
    }
    return;
  }

  if (strncmp(payload, "MICLIM,", 7) == 0) {
    bool on = (atoi(payload + 7) != 0);
    if (setMicLimiterFromDue(on)) {
      sendStateBoolToDue("MICLIM", getMicLimiterForDue());
    }
    return;
  }


  if(strcmp(payload,"BTMEMGET")==0){btPresetState();return;}
  if(strncmp(payload,"BTMEMSAVE,",10)==0||strncmp(payload,"BTMEMLOAD,",10)==0){
   const char* p=payload+10;char* end=nullptr;errno=0;long slot=strtol(p,&end,10);
   if(end==p||*end!='\0'||errno||slot<1||slot>7){sendFrame('S',"BTMEMERR,FORMAT");return;}
   btPresetCommand(payload[5]=='S',(int)slot);return;
  }
  if(strcmp(payload,"BTCRGET")==0){btCurveState();return;}
  if(strncmp(payload,"BTCRSET,",8)==0){
    const char* p=payload+8;char* end=nullptr;errno=0;long id=strtol(p,&end,10);
    if(end==p||*end!=','||errno||id<0||id>3){sendFrame('S',"BTCRERR,FORMAT");return;}
    p=end+1;errno=0;double value=strtod(p,&end);
    if(end==p||*end!='\0'||errno||!isfinite(value)){sendFrame('S',"BTCRERR,FORMAT");return;}
    btCurveSet((int)id,value);return;
  }
  if(strcmp(payload,"BTSCRESET")==0){btScalarReset();return;}
  if(strcmp(payload,"BTSCGET")==0){btScalarState();return;}
  if(strncmp(payload,"BTSCSET,",8)==0){
    const char* p=payload+8;char* end=nullptr;errno=0;
    long id=strtol(p,&end,10);
    if(end==p || *end!=',' || errno || id<4 || id>7){sendFrame('S',"BTSCERR,FORMAT");return;}
    p=end+1;errno=0;double value=strtod(p,&end);
    if(end==p || *end!='\0' || errno || !isfinite(value)){sendFrame('S',"BTSCERR,FORMAT");return;}
    btScalarSet((int)id,value);return;
  }

  if(strcmp(payload,"LNMEMGET")==0){lnPresetState();return;}
  if(strncmp(payload,"LNMEMSAVE,",10)==0||strncmp(payload,"LNMEMLOAD,",10)==0){
   const char* p=payload+10;char* end=nullptr;errno=0;long slot=strtol(p,&end,10);
   if(end==p||*end!='\0'||errno||slot<1||slot>7){sendFrame('S',"LNMEMERR,FORMAT");return;}
   lnPresetCommand(payload[5]=='S',(int)slot);return;
  }
  if(strcmp(payload,"LNCRGET")==0){lnCurveState();return;}
  if(strncmp(payload,"LNCRSET,",8)==0){
    const char* p=payload+8;char* end=nullptr;errno=0;long id=strtol(p,&end,10);
    if(end==p||*end!=','||errno||id<0||id>3){sendFrame('S',"LNCRERR,FORMAT");return;}
    p=end+1;errno=0;double value=strtod(p,&end);
    if(end==p||*end!='\0'||errno||!isfinite(value)){sendFrame('S',"LNCRERR,FORMAT");return;}
    lnCurveSet((int)id,value);return;
  }
  if(strcmp(payload,"LNSCRESET")==0){lnScalarReset();return;}
  if(strcmp(payload,"LNSCGET")==0){lnScalarState();return;}
  if(strncmp(payload,"LNSCSET,",8)==0){
    const char* p=payload+8;char* end=nullptr;errno=0;
    long id=strtol(p,&end,10);
    if(end==p || *end!=',' || errno || id<4 || id>7){sendFrame('S',"LNSCERR,FORMAT");return;}
    p=end+1;errno=0;double value=strtod(p,&end);
    if(end==p || *end!='\0' || errno || !isfinite(value)){sendFrame('S',"LNSCERR,FORMAT");return;}
    lnScalarSet((int)id,value);return;
  }

  if(strcmp(payload,"SMMEMGET")==0){smPresetState();return;}
  if(strncmp(payload,"SMMEMSAVE,",10)==0||strncmp(payload,"SMMEMLOAD,",10)==0){
   const char* p=payload+10;char* end=nullptr;errno=0;long slot=strtol(p,&end,10);
   if(end==p||*end!='\0'||errno||slot<1||slot>7){sendFrame('S',"SMMEMERR,FORMAT");return;}
   smPresetCommand(payload[5]=='S',(int)slot);return;
  }
  if(strcmp(payload,"SMCRGET")==0){smCurveState();return;}
  if(strncmp(payload,"SMCRSET,",8)==0){
    const char* p=payload+8;char* end=nullptr;errno=0;long id=strtol(p,&end,10);
    if(end==p||*end!=','||errno||id<0||id>3){sendFrame('S',"SMCRERR,FORMAT");return;}
    p=end+1;errno=0;double value=strtod(p,&end);
    if(end==p||*end!='\0'||errno||!isfinite(value)){sendFrame('S',"SMCRERR,FORMAT");return;}
    smCurveSet((int)id,value);return;
  }
  if(strcmp(payload,"SMSCRESET")==0){smScalarReset();return;}
  if(strcmp(payload,"SMSCGET")==0){smScalarState();return;}
  if(strncmp(payload,"SMSCSET,",8)==0){
    const char* p=payload+8;char* end=nullptr;errno=0;
    long id=strtol(p,&end,10);
    if(end==p || *end!=',' || errno || id<4 || id>7){sendFrame('S',"SMSCERR,FORMAT");return;}
    p=end+1;errno=0;double value=strtod(p,&end);
    if(end==p || *end!='\0' || errno || !isfinite(value)){sendFrame('S',"SMSCERR,FORMAT");return;}
    smScalarSet((int)id,value);return;
  }

  if(strcmp(payload,"MCMEMGET")==0){mcPresetState();return;}
  if(strncmp(payload,"MCMEMSAVE,",10)==0||strncmp(payload,"MCMEMLOAD,",10)==0){
   const char* p=payload+10;char* end=nullptr;errno=0;long slot=strtol(p,&end,10);
   if(end==p||*end!='\0'||errno||slot<1||slot>7){sendFrame('S',"MCMEMERR,FORMAT");return;}
   mcPresetCommand(payload[5]=='S',(int)slot);return;
  }
  if(strcmp(payload,"MCCRGET")==0){mcCurveState();return;}
  if(strncmp(payload,"MCCRSET,",8)==0){
    const char* p=payload+8;char* end=nullptr;errno=0;long id=strtol(p,&end,10);
    if(end==p||*end!=','||errno||id<0||id>3){sendFrame('S',"MCCRERR,FORMAT");return;}
    p=end+1;errno=0;double value=strtod(p,&end);
    if(end==p||*end!='\0'||errno||!isfinite(value)){sendFrame('S',"MCCRERR,FORMAT");return;}
    mcCurveSet((int)id,value);return;
  }
  if(strcmp(payload,"MCSCRESET")==0){mcScalarReset();return;}
  if(strcmp(payload,"MCSCGET")==0){mcScalarState();return;}
  if(strncmp(payload,"MCSCSET,",8)==0){
    const char* p=payload+8;char* end=nullptr;errno=0;
    long id=strtol(p,&end,10);
    if(end==p || *end!=',' || errno || id<4 || id>7){sendFrame('S',"MCSCERR,FORMAT");return;}
    p=end+1;errno=0;double value=strtod(p,&end);
    if(end==p || *end!='\0' || errno || !isfinite(value)){sendFrame('S',"MCSCERR,FORMAT");return;}
    mcScalarSet((int)id,value);return;
  }

  if (strncmp(payload, "BTLIM,", 6) == 0) {
    bool on = (atoi(payload + 6) != 0);
    if (setBluetoothLimiterFromDue(on)) {
      sendStateBoolToDue("BTLIM", getBluetoothLimiterForDue());
    }
    return;
  }

  if (strncmp(payload, "LINELIM,", 8) == 0) {
    bool on = (atoi(payload + 8) != 0);
    if (setLineLimiterFromDue(on)) {
      sendStateBoolToDue("LINELIM", getLineLimiterForDue());
    }
    return;
  }

  if (strncmp(payload, "SUMLIM,", 7) == 0) {
    bool on = (atoi(payload + 7) != 0);
    if (setSumLimiterFromDue(on)) {
      sendStateBoolToDue("SUMLIM", getSumLimiterForDue());
    }
    return;
  }

  if (strncmp(payload, "AUXEQ20PP,", 10) == 0) {
    bool on = (atoi(payload + 10) != 0);

    if (setAuxEq20FromDue(on)) {
      sendStateBoolToDue("AUXEQ20PP", on);
      if (mixerMonitorEnabled()) {
        Serial.print("[ESP32] AUX EQ20 ");
        Serial.println(on ? "ON" : "OFF");
      }
    } else {
      Serial.println("[ESP32] BLAD ustawiania AUXEQ20PP");
    }

    return;
  }

  if (strncmp(payload, "SUMEQ20PP,", 10) == 0) {
    const bool eqOff = (atoi(payload + 10) != 0);  // DUE przesyla flage OFF

    if (setSumEq20FromDue(eqOff)) {
      sendStateBoolToDue("SUMEQ20PP", eqOff);
      if (mixerMonitorEnabled()) {
        Serial.print("[ESP32] SUM EQ20 ");
        Serial.println(eqOff ? "OFF" : "ON");
      }
    } else {
      Serial.println("[ESP32] BLAD ustawiania SUMEQ20PP");
    }

    return;
  }

  if (strncmp(payload, "MICDBL,", 7) == 0) {
    bool on = (atoi(payload + 7) != 0);
    if (setMicDoublerFromDue(on)) {
      sendStateBoolToDue("MICDBL", getMicDoublerForDue());
    }
    return;
  }

  if (strncmp(payload, "MICDBLG,", 8) == 0) {
    float db = atof(payload + 8);
    if (setMicDoublerStrengthDbFromDue(db)) {
      const float appliedDb = getMicDoublerStrengthDbForDue();
      if (mixerMonitorEnabled()) {
        Serial.print("[ESP32] MICDBLG db=");
        Serial.println(appliedDb, 1);
      }
      // Odeslij faktycznie zastosowana wartosc, aby GUI DUE bylo zawsze
      // zsynchronizowane z Gain_6 w ADAU1452.
      sendStateDbToDue("MICDBLG", appliedDb);
    } else {
      Serial.println("[ESP32] BLAD ustawiania MICDBLG");
    }
    return;
  }

  if (strncmp(payload, "MICEQ6,", 7) == 0) {
    const char *p = payload + 7;
    int band = atoi(p);
    const char *comma = strchr(p, ',');
    if (!comma) {
      Serial.println("[ESP32] MICEQ6 bez przecinka");
      return;
    }

    float db = atof(comma + 1);
    if (!setMicEq6BandDbFromDue((uint8_t)band, db)) {
      Serial.println("[ESP32] BLAD ustawiania MICEQ6 z ramki CTRL");
    } else {
      if (mixerMonitorEnabled()) {
        Serial.print("[ESP32] MICEQ6 band=");
        Serial.print(band);
        Serial.print(" db=");
        Serial.println(db, 1);
      }
      sendMicEq6StateToDue((uint8_t)band);
    }
    return;
  }

  if (strncmp(payload, "BTPEQ4,", 7) == 0) {
    const char *p = payload + 7;
    char *endPtr = nullptr;

    errno = 0;
    long band = strtol(p, &endPtr, 10);
    if (endPtr == p || errno == ERANGE || *endPtr != ',' || band < 0 || band > 3) {
      Serial.printf("[PEQ4 PARSER] REJECT BTPEQ4 | band musi byc liczba 0..3 | payload=%s\n", payload);
      return;
    }

    p = endPtr + 1;
    errno = 0;
    float freqHz = strtof(p, &endPtr);
    if (endPtr == p || errno == ERANGE || !isfinite(freqHz) || *endPtr != ',') {
      Serial.printf("[PEQ4 PARSER] REJECT BTPEQ4 | niepoprawne F | payload=%s\n", payload);
      return;
    }

    p = endPtr + 1;
    errno = 0;
    float q = strtof(p, &endPtr);
    if (endPtr == p || errno == ERANGE || !isfinite(q) || *endPtr != ',') {
      Serial.printf("[PEQ4 PARSER] REJECT BTPEQ4 | niepoprawne Q | payload=%s\n", payload);
      return;
    }

    p = endPtr + 1;
    errno = 0;
    float db = strtof(p, &endPtr);
    if (endPtr == p || errno == ERANGE || !isfinite(db) || *endPtr != '\0') {
      Serial.printf("[PEQ4 PARSER] REJECT BTPEQ4 | niepoprawny Gain albo dane po Gain | payload=%s\n", payload);
      return;
    }

    ++gPeq4DispatchCount;
    if (!setBtPeq4FromDue((uint8_t)band, freqHz, q, db)) {
      Serial.println("[ESP32] BLAD ustawiania BTPEQ4");
    } else {
      if (mixerMonitorEnabled()) Serial.printf("[ESP32] BTPEQ4 band=%ld F=%.1f Q=%.2f G=%.1f\n", band, freqHz, q, db);
      sendBtPeq4StateToDue((uint8_t)band);
    }
    return;
  }

  if (strncmp(payload, "LINEPEQ4,", 9) == 0) {
    const char *p = payload + 9;
    char *endPtr = nullptr;

    errno = 0;
    long band = strtol(p, &endPtr, 10);
    if (endPtr == p || errno == ERANGE || *endPtr != ',' || band < 0 || band > 3) {
      Serial.printf("[PEQ4 PARSER] REJECT LINEPEQ4 | band musi byc liczba 0..3 | payload=%s\n", payload);
      return;
    }

    p = endPtr + 1;
    errno = 0;
    float freqHz = strtof(p, &endPtr);
    if (endPtr == p || errno == ERANGE || !isfinite(freqHz) || *endPtr != ',') {
      Serial.printf("[PEQ4 PARSER] REJECT LINEPEQ4 | niepoprawne F | payload=%s\n", payload);
      return;
    }

    p = endPtr + 1;
    errno = 0;
    float q = strtof(p, &endPtr);
    if (endPtr == p || errno == ERANGE || !isfinite(q) || *endPtr != ',') {
      Serial.printf("[PEQ4 PARSER] REJECT LINEPEQ4 | niepoprawne Q | payload=%s\n", payload);
      return;
    }

    p = endPtr + 1;
    errno = 0;
    float db = strtof(p, &endPtr);
    if (endPtr == p || errno == ERANGE || !isfinite(db) || *endPtr != '\0') {
      Serial.printf("[PEQ4 PARSER] REJECT LINEPEQ4 | niepoprawny Gain albo dane po Gain | payload=%s\n", payload);
      return;
    }

    ++gPeq4DispatchCount;
    if (!setLinePeq4FromDue((uint8_t)band, freqHz, q, db)) {
      Serial.println("[ESP32] BLAD ustawiania LINEPEQ4");
    } else {
      if (mixerMonitorEnabled()) Serial.printf("[ESP32] LINEPEQ4 band=%ld F=%.1f Q=%.2f G=%.1f\n", band, freqHz, q, db);
      sendLinePeq4StateToDue((uint8_t)band);
    }
    return;
  }

  if (strncmp(payload, "BTEQ5,", 6) == 0) {
    const char *p = payload + 6;
    int legacyBand = atoi(p);
    const char *comma = strchr(p, ',');
    if (!comma) {
      Serial.println("[ESP32] BTEQ5 bez przecinka");
      return;
    }

    float db = atof(comma + 1);

    // Stare DUE ma: 0=100, 1=340, 2=1k, 3=3k3, 4=10k.
    // Nowy DSP ma:  0=80,  1=340,       2=3k3, 3=8k.
    // Dlatego pasmo 1 kHz ze starego GUI celowo pomijamy, a 3k3/10k
    // przesuwamy na nowe pasma 2/3. To jest tylko most kompatybilnosci
    // do czasu przebudowy DUE na prawdziwe PEQ4.
    int peqBand = -2;
    switch (legacyBand) {
      case 0: peqBand = 0; break;
      case 1: peqBand = 1; break;
      case 2: peqBand = -1; break; // stare 1 kHz - brak tego pasma w nowym DSP
      case 3: peqBand = 2; break;
      case 4: peqBand = 3; break;
      default: break;
    }

    if (peqBand == -1) {
      Serial.printf("[ESP32] BTEQ5 legacy band=%d (1kHz) pomijam: to pasmo usunieto w PEQ4\n", legacyBand);
      return;
    }
    if (peqBand < 0) {
      Serial.printf("[ESP32] BTEQ5 legacy band=%d poza zakresem\n", legacyBand);
      return;
    }

    if (!setBtEq5BandDbFromDue((uint8_t)peqBand, db)) {
      Serial.println("[ESP32] BLAD ustawiania BTEQ5 z ramki CTRL");
    } else {
      if (mixerMonitorEnabled()) Serial.printf("[ESP32] BTEQ5 legacy band=%d -> PEQ4 band=%d db=%.1f\n", legacyBand, peqBand, db);
      sendBtPeq4StateToDue((uint8_t)peqBand);
    }
    return;
  }

  if (strncmp(payload, "LINEEQ5,", 8) == 0) {
    const char *p = payload + 8;
    int legacyBand = atoi(p);
    const char *comma = strchr(p, ',');
    if (!comma) {
      Serial.println("[ESP32] LINEEQ5 bez przecinka");
      return;
    }

    float db = atof(comma + 1);

    // Stare DUE ma: 0=100, 1=340, 2=1k, 3=3k3, 4=10k.
    // Nowy DSP ma:  0=80,  1=340,       2=3k3, 3=8k.
    int peqBand = -2;
    switch (legacyBand) {
      case 0: peqBand = 0; break;
      case 1: peqBand = 1; break;
      case 2: peqBand = -1; break; // stare 1 kHz - brak tego pasma w nowym DSP
      case 3: peqBand = 2; break;
      case 4: peqBand = 3; break;
      default: break;
    }

    if (peqBand == -1) {
      Serial.printf("[ESP32] LINEEQ5 legacy band=%d (1kHz) pomijam: to pasmo usunieto w PEQ4\n", legacyBand);
      return;
    }
    if (peqBand < 0) {
      Serial.printf("[ESP32] LINEEQ5 legacy band=%d poza zakresem\n", legacyBand);
      return;
    }

    if (!setLineEq5BandDbFromDue((uint8_t)peqBand, db)) {
      Serial.println("[ESP32] BLAD ustawiania LINEEQ5 z ramki CTRL");
    } else {
      if (mixerMonitorEnabled()) Serial.printf("[ESP32] LINEEQ5 legacy band=%d -> PEQ4 band=%d db=%.1f\n", legacyBand, peqBand, db);
      sendLinePeq4StateToDue((uint8_t)peqBand);
    }
    return;
  }


  if (strncmp(payload, "SUBBASS,", 8) == 0) {
    const char *p = payload + 8;
    char *endPtr = nullptr;

    float freqHz = strtof(p, &endPtr);
    if (endPtr == p || *endPtr != ',') {
      Serial.println("[ESP32] SUBBASS bledny format Hz");
      return;
    }

    p = endPtr + 1;
    float db = strtof(p, &endPtr);
    if (endPtr == p) {
      Serial.println("[ESP32] SUBBASS bledny format dB");
      return;
    }

    if (!setSubBassFromDue(freqHz, db)) {
      Serial.println("[ESP32] BLAD ustawiania SUBBASS z ramki CTRL");
    } else {
      if (mixerMonitorEnabled()) {
        Serial.print("[ESP32] SUBBASS Hz=");
        Serial.print(freqHz, 0);
        Serial.print(" dB=");
        Serial.println(db, 1);
      }
      sendSubBassStateToDue();
    }
    return;
  }

  if (strncmp(payload, "EQ20,", 5) == 0) {
    const char *p = payload + 5;
    char channel = *p;

    if (channel == '\0' || p[1] != ',') {
      Serial.println("[ESP32] EQ20 bledny format kanalu");
      return;
    }

    p += 2;
    int band = atoi(p);
    const char *comma = strchr(p, ',');
    if (!comma) {
      Serial.println("[ESP32] EQ20 bez przecinka po band");
      return;
    }

    float db = atof(comma + 1);
    if (!setEq20BandDbFromDue(channel, (uint8_t)band, db)) {
      Serial.println("[ESP32] BLAD ustawiania EQ20 z ramki CTRL");
    } else {
      if (mixerMonitorEnabled()) {
        Serial.print("[ESP32] EQ20 channel=");
        Serial.print(channel);
        Serial.print(" band=");
        Serial.print(band);
        Serial.print(" db=");
        Serial.println(db, 1);
      }
      sendEq20StateToDue(channel, (uint8_t)band);
    }
    return;
  }

  if (strncmp(payload, "GEN440,", 7) == 0) {
    float db = atof(payload + 7);

    if (!setGenerator440DbFromDue(db)) {
      Serial.println("[ESP32] BLAD ustawiania GEN440 z ramki CTRL");
    } else {
      if (mixerMonitorEnabled()) {
        Serial.print("[ESP32] GEN440 ustawiony na ");
        Serial.print(getGenerator440DbForDue(), 1);
        Serial.println(" dB");
      }
    }
    return;
  }

  Serial.println("[ESP32] Nieznana komenda CTRL");
}

static void handleFrame(char type, const char *payload)
{
  if (mixerMonitorEnabled()) {
    Serial.print("[DUE->ESP32] type=");
    Serial.print(type);
    Serial.print(" payload=");
    Serial.println(payload);
  }

  if (type == 'H') {
    if (strcmp(payload, "HELLO") == 0) {
      sendFrame('H', "READY");
      if (mixerMonitorEnabled()) Serial.println("[ESP32] Odpowiedz: READY");
      // Punkt I: DUE samo potwierdzi gotowosc przez FILTERSYNC_READY.
      return;
    }
  }

  if (type == 'S') {
    if (strcmp(payload, "FILTERSYNC_READY") == 0) {
      beginMixerStateSyncFromDue();
      return;
    }
    if (strncmp(payload, "FILTERSYNC_ACK,", 15) == 0) {
      handleMixerStateSyncAck(payload);
      return;
    }
  }

  // Komendy sterujące z DUE.
  // Starsze ekrany wysyłały typ 'C', a ekran Tuning wysyła typ 'T'.
  // Oba typy mają trafiać do tej samej obsługi komend, m.in. LOAD_TUNE / LOAD_MIKSER.
  if (type == 'C' || type == 'T') {
    handleControlFrame(payload);
    return;
  }
}

void esp32DueLinkBegin()
{
  DuePort.begin(DUE_LINK_BAUD, SERIAL_8N1, DUE_RX_PIN, DUE_TX_PIN);
  Serial.printf("[ESP32] UART2 start, RX=%d TX=%d baud=%lu\n",
                DUE_RX_PIN, DUE_TX_PIN, (unsigned long)DUE_LINK_BAUD);

  Serial.print("[ESP32] ADAU addr = 0x");
  Serial.println(ADAU_7BIT, HEX);

  Serial.print("[ESP32] RB_SUM_L_ADDR = 0x");
  Serial.println(RB_SUM_L_ADDR, HEX);

  Serial.print("[ESP32] RB_SUM_R_ADDR = 0x");
  Serial.println(RB_SUM_R_ADDR, HEX);
}

void esp32DueLinkSendReady()
{
  sendFrame('H', "READY");
  Serial.println("[ESP32] Wyslano READY do DUE");
}

void esp32DueLinkSendTuneLoaded()
{
  sendFrame('S', "TUNE_LOADED");
  if (mixerMonitorEnabled()) Serial.println("[ESP32] Wyslano TUNE_LOADED do DUE");
}

void esp32DueLinkSendMixerLoaded()
{
  sendFrame('S', "MIKSER_LOADED");
  if (mixerMonitorEnabled()) Serial.println("[ESP32] Wyslano MIKSER_LOADED do DUE");
}

void esp32DueLinkSendLoadAttempt(const char* which, uint8_t attempt, uint8_t maxAttempts)
{
  char payload[48];
  snprintf(payload, sizeof(payload), "LOAD_ATTEMPT,%s,%u,%u",
           which ? which : "UNKNOWN",
           (unsigned)attempt,
           (unsigned)maxAttempts);
  sendFrame('S', payload);
  if (mixerMonitorEnabled()) {
    Serial.print("[ESP32] Wyslano ");
    Serial.println(payload);
  }
}

void esp32DueLinkSendLoadRetry(const char* which, uint8_t nextAttempt, uint8_t maxAttempts)
{
  char payload[48];
  snprintf(payload, sizeof(payload), "LOAD_RETRY,%s,%u,%u",
           which ? which : "UNKNOWN",
           (unsigned)nextAttempt,
           (unsigned)maxAttempts);
  sendFrame('S', payload);
  Serial.print("[ESP32] Wyslano ");
  Serial.println(payload);
}

void esp32DueLinkSendLoadError(const char* which)
{
  char payload[48];
  snprintf(payload, sizeof(payload), "LOAD_ERROR_FATAL,%s", which ? which : "UNKNOWN");
  sendFrame('S', payload);
  Serial.print("[ESP32] Wyslano ");
  Serial.println(payload);
}

void esp32DueLinkSendAutoEqStatus(const char* payload)
{
  if (payload == nullptr)
  {
    return;
  }

  // Typ ramki 'A' = AutoEQ / AutoTune status.
  // DUE moze pozniej parsowac te krotkie komunikaty do ekranu Tune.
  sendFrame('A', payload);

  Serial.print("[ESP32->DUE AUTOEQ] ");
  Serial.println(payload);
}

void esp32DueLinkUpdate()
{
  while (DuePort.available()) {
    char c = (char)DuePort.read();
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
      resetRxParser();
      continue;
    }

    if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
      rxBuf[rxLen] = '\0';
    } else {
      Serial.println("[ESP32] RX overflow - reset ramki");
      resetRxParser();
    }
  }

  if (rxInFrame && (millis() - lastRxByteMs > 100)) {
    Serial.println("[ESP32] RX timeout - reset parsera");
    resetRxParser();
  }

  // Punkt I: synchronizacja pelnego stanu jest porcjowana i ma pierwszenstwo
  // przed telemetria VU/Signal, zeby nie zalac bufora UART DUE.
  serviceMixerStateSync();

  // Telemetria SUM/AUX/BT/LINE/MIC korzysta z mapy programu MIXER.
  // W TUNING/LOADING/ERROR ani podczas pelnej synchronizacji nie wysylamy jej.
  if (!gMixerStateSyncActive && millis() - lastSendMs >= 40) {
    lastSendMs = millis();

    if (dspProgramIsMixerActive()) {
      sendSumReadbacks();
    }
  }
}

void esp32DueLinkRunModeGuardSelfTest()
{
  Serial.println("========== POINT F MODE GUARD SELF TEST ==========");
  Serial.printf("[FTEST] Aktywny tryb DSP: %s\n", dspProgramModeName());

  if (dspProgramIsMixerActive()) {
    Serial.println("[FTEST] Wysylam wewnetrznie bledna komende TUNING: TUNE_START,FLAT");
    Serial.println("[FTEST] Oczekiwane: MODE GUARD / TUNING_MAP_NOT_ACTIVE; brak zapisu do DSP.");
    handleControlFrame("TUNE_START,FLAT");
  }
  else if (dspProgramIsTuningActive()) {
    Serial.println("[FTEST] Wysylam wewnetrznie bledna komende MIXER: M,-12.0");
    Serial.println("[FTEST] Oczekiwane: MODE GUARD / MIXER_MAP_NOT_ACTIVE; brak zapisu MASTER do DSP.");
    handleControlFrame("M,-12.0");
  }
  else {
    Serial.println("[FTEST] Test wykonaj w trybie MIXER albo TUNING.");
  }

  Serial.println("==================================================");
}

void esp32DueLinkRunPeqParserSelfTest()
{
  Serial.println("========== POINT K PEQ4 PARSER SELF TEST ==========");
  Serial.printf("[KTEST] Aktywny tryb DSP: %s\n", dspProgramModeName());

  if (!dspProgramIsMixerActive()) {
    Serial.println("[KTEST] Test wykonaj w trybie MIXER.");
    Serial.println("===================================================");
    return;
  }

  const uint32_t before = gPeq4DispatchCount;

  const char* badFrames[] = {
    "BTPEQ4,256,80,1.41,0",
    "BTPEQ4,-256,80,1.41,0",
    "BTPEQ4,0,nan,1.41,0",
    "BTPEQ4,0,80,nan,0",
    "BTPEQ4,0,80,1.41,nan",
    "BTPEQ4,0,80,1.41,0XYZ",
    "LINEPEQ4,4,80,1.41,0",
    "LINEPEQ4,0,80,1.41,0,EXTRA",
    "LINEPEQ4,0,1e999,1.41,0"
  };

  const size_t count = sizeof(badFrames) / sizeof(badFrames[0]);
  for (size_t i = 0; i < count; ++i) {
    Serial.printf("[KTEST] %u/%u -> %s\n", (unsigned)(i + 1), (unsigned)count, badFrames[i]);
    handleControlFrame(badFrames[i]);
  }

  const uint32_t after = gPeq4DispatchCount;
  if (after == before) {
    Serial.println("[KTEST] PASS: wszystkie bledne ramki odrzucone przed setterem/I2C.");
  } else {
    Serial.printf("[KTEST] FAIL: licznik zaakceptowanych komend zmienil sie %lu -> %lu\n",
                  (unsigned long)before, (unsigned long)after);
  }
  Serial.println("===================================================");
}

void esp32DueLinkSendSignalMic(bool active)
{
  if (gMixerStateSyncActive) return;
  char payload[16];
  snprintf(payload, sizeof(payload), "SIGMIC,%d", active ? 1 : 0);
  sendFrame('S', payload);
}

void esp32DueLinkSendSignalBt(bool active) {
  if (gMixerStateSyncActive) return;
  char p[16];
  snprintf(p, sizeof(p), "SIGBT,%d", active ? 1 : 0);
  sendFrame('S', p);
}

void esp32DueLinkSendSignalLine(bool active) {
  if (gMixerStateSyncActive) return;
  char p[16];
  snprintf(p, sizeof(p), "SIGLINE,%d", active ? 1 : 0);
  sendFrame('S', p);
}

void esp32DueLinkSendTuningMicInsideReadback(bool readbackIsOne) {
  char p[24];
  snprintf(p, sizeof(p), "TUNEMICIN,%d", readbackIsOne ? 1 : 0);
  sendFrame('S', p);
}

void esp32DueLinkSendTuningMicOutsideReadback(bool readbackIsOne) {
  char p[24];
  snprintf(p, sizeof(p), "TUNEMICOUT,%d", readbackIsOne ? 1 : 0);
  sendFrame('S', p);
}

static void sendMasterToDue(float db)
{
  char payload[48];
  snprintf(payload, sizeof(payload), "MASTER,%.1f", db);
  sendFrame('M', payload);

  if (mixerMonitorEnabled()) {
    Serial.print("[ESP32] Wyslano MASTER: ");
    Serial.println(payload);
  }
}

static void sendBluetoothToDue(float db)
{
  char payload[48];
  snprintf(payload, sizeof(payload), "BT,%.1f", db);
  sendFrame('B', payload);

  if (mixerMonitorEnabled()) {
    Serial.print("[ESP32] Wyslano BLUETOOTH: ");
    Serial.println(payload);
  }
}

static void sendMicToDue(float db)
{
  char payload[48];
  snprintf(payload, sizeof(payload), "MIC,%.1f", db);
  sendFrame('I', payload);

  if (mixerMonitorEnabled()) {
    Serial.print("[ESP32] Wyslano MIC: ");
    Serial.println(payload);
  }
}
