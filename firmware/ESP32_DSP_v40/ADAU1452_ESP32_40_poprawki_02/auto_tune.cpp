#include "auto_tune.h"
#include "ADAU1452_Tuning_IC_1_PARAM.h"
#include <stdarg.h>
#include <SPIFFS.h>
#include <math.h>

// Punkt E audytu - tryb testowy rollbacku BEST.
// 0 = normalna praca
// 1 = wymus blad przywracania BEST (sprawdzenie: ERROR i bez DONE/kolejnego kanalu)
// 2 = wymus ponowne wpisanie BEST nawet gdy aktualny stan juz jest BEST
//     (sprawdzenie sciezki FINAL VERIFY)
#define AUTOEQ_POINT_E_TEST 0

// ============================================================================
// TEST PELNEGO AUTOEQ - skalibrowany tor pomiarowy
//
// PRE-X2:  Gen Filter2_x numerator B2/B1/B0 x4
//          (funkcjonalnie amplituda x4 miedzy filtrem pasmowym a X1_x = x*x)
//
// POST-X2: Gain1_3...Gain1_20 = wartosc bazowa x0.375
//
// Laczny idealny wzrost mocy ReadBack wzgledem starego toru:
//      4^2 * 0.375 = x6
//
// Dodatkowo analiza AutoEQ uzywa WNORM/ENBW tylko do ksztaltu widma
// (Reference / error / AVG / MAX / null-guard).
// RAW pozostaje do SNR, LOW_LEVEL i diagnostyki.
//
// Logika wariantu C, rollback, BEST, FINAL VERIFY 60 i limit 180 s
// pozostaja bez zmian.
// ============================================================================
#define AUTOEQ_PREX2_FULL_CAL_TEST 1
static const float AUTOEQ_PREX2_FULL_SCALE = 4.0f;
static const float AUTOEQ_POSTX2_FULL_SCALE = 0.375f;

// Funkcje z glownego pliku .ino
extern bool autoTuneReadParam4(uint16_t addr, uint8_t out4[4]);
extern void setAmplifierMuted(bool muted, const char* reason);
static bool autoTuneStopRecoveryRequired = false;
static void autoTuneResetFullCalibrationAfterLoad();

// Wywolywane tylko po skutecznym zaladowaniu calego programu Tuning.
void autoTuneOnTuningProgramLoaded()
{
  autoTuneStopRecoveryRequired = false;
  autoTuneResetFullCalibrationAfterLoad();
}
extern float autoTuneFix824ToFloat(const uint8_t b[4]);
extern bool autoTuneWriteLinear824(uint16_t addr, float linear, const char* label);
extern bool sigma_write_block(uint16_t addr, const uint8_t* data, size_t len);
extern void esp32DueLinkSendAutoEqStatus(const char* payload);
extern void esp32DueLinkSendTuneLoaded();
extern void esp32DueLinkUpdate();
static void autoTuneStartBandMeasure();
static void autoTunePrepareNextRampStep();
static void autoTuneComputeFirstProposedEqAfterStep6();
static bool autoTuneHandleSkippedBandsAfterStep7();
static void autoTunePrepareEqWriteAfterStep7();
static void autoTuneFinishAutoEqChannel(const char* reason);
static bool autoTuneRestoreTuningOutputForCurrentChannel();
static bool autoTuneWriteLinear824Quiet(uint16_t addr, float linear, const char* label);
static void autoTuneResetRuntimeStateForNewStart();
static bool autoTuneStopTestNoise();
static bool autoTuneRestoreNoiseFloorAutorangeGains();
static bool autoTuneApplyFullMeasurementCalibration();
static bool autoTuneRestoreFullMeasurementCalibration();
static bool autoTuneDelayWithStop(uint32_t delayMs);
static bool autoTuneDeadlineReachedNoLog();
static void autoTuneMarkTimeLimitPending(const char* where);
static void autoTuneHandlePendingTimeLimit(const char* where);
static void autoTuneStatus(const char* txt);
static void autoTuneStatusf(const char* fmt, ...);
static const char* autoTuneStateName(AutoTuneState s);
static void autoTuneDebugDumpRuntimeState(const char* label);
static float autoTuneTargetCurveOffsetForBand(uint8_t noiseIndex);
static uint32_t autoTuneRemainingOptimizationTimeMs();
static bool autoTuneIsMusicTargetReached();
static bool autoTuneIsFineTargetReached();
static bool autoTuneCanContinueFineTuning();
static void autoTuneClearMaxPriorityBandMask();
static bool autoTunePendingFinishReasonAllowsMaxPriorityResume(const char* reason);
static bool autoTuneStartMaxPriorityFineFromCurrentMeasure(const char* where);
const char* autoTuneGetAccuracyModeName();


// Funkcje wyboru wyjsc TUNING L/R z glownego pliku .ino
extern bool tuningOutputLeftOnly();
extern bool tuningOutputRightOnly();
extern bool tuningOutputBoth();
extern bool tuningOutputOff();

static AutoTuneState autoTuneState = AUTOTUNE_IDLE;
static bool autoTuneRunning = false;
static volatile bool autoTuneStopRequested = false;
static bool autoTuneStoppingNow = false;
// Punkt N: te flagi sa zadeklarowane wysoko, bo korzysta z nich rowniez
// autoTuneDelayWithStop(), zdefiniowane przed pozostala czescia stanu AutoEQ.
static bool autoTuneTimeLimitPending = false;
static bool autoTuneTimeLimitHandling = false;
// Wariant C: rozpoczęty FINAL VERIFY może dokończyć się nawet po przekroczeniu
// głównego limitu czasu. Deadline blokuje korekty, nie końcową weryfikację.
static bool autoTuneFinalVerifyDeadlineOverride = false;

enum AutoTuneChannel
{
  AUTOTUNE_CHANNEL_LEFT,
  AUTOTUNE_CHANNEL_RIGHT,
  AUTOTUNE_CHANNEL_BOTH
};

// Punkt C: dwa rozdzielone tryby strojenia.
// SEPARATE = L -> R -> koniec.
// LR_ONLY  = oba kanaly razem -> koniec.
enum AutoTuneRunMode
{
  AUTOTUNE_RUN_SEPARATE,
  AUTOTUNE_RUN_LR_ONLY
};

static AutoTuneChannel currentAutoTuneChannel = AUTOTUNE_CHANNEL_LEFT;
static AutoTuneRunMode currentAutoTuneRunMode = AUTOTUNE_RUN_SEPARATE;


enum AutoTuneTargetCurve
{
  AUTOTUNE_TARGET_FLAT,
  AUTOTUNE_TARGET_HOUSE,
  AUTOTUNE_TARGET_HARMAN,
  AUTOTUNE_TARGET_SPEECH,
  AUTOTUNE_TARGET_LIVE_PA,
  AUTOTUNE_TARGET_LIVE_PA_DEEP
};

static AutoTuneTargetCurve selectedTargetCurve = AUTOTUNE_TARGET_FLAT;

const char* autoTuneGetTargetCurveName()
{
  if (selectedTargetCurve == AUTOTUNE_TARGET_HOUSE)   return "HOUSE";
  if (selectedTargetCurve == AUTOTUNE_TARGET_HARMAN)  return "HARMAN";
  if (selectedTargetCurve == AUTOTUNE_TARGET_SPEECH)       return "SPEECH";
  if (selectedTargetCurve == AUTOTUNE_TARGET_LIVE_PA)      return "LIVE_PA";
  if (selectedTargetCurve == AUTOTUNE_TARGET_LIVE_PA_DEEP) return "LIVE_PA_DEEP";
  return "FLAT";
}

void autoTuneSetTargetCurveFromDue(const char* curveName)
{
  if (curveName == nullptr || curveName[0] == '\0')
  {
    selectedTargetCurve = AUTOTUNE_TARGET_FLAT;
  }
  else if (strcmp(curveName, "HOUSE") == 0)
  {
    selectedTargetCurve = AUTOTUNE_TARGET_HOUSE;
  }
  else if (strcmp(curveName, "HARMAN") == 0)
  {
    selectedTargetCurve = AUTOTUNE_TARGET_HARMAN;
  }
  else if (strcmp(curveName, "SPEECH") == 0)
  {
    selectedTargetCurve = AUTOTUNE_TARGET_SPEECH;
  }
  else if (strcmp(curveName, "LIVE_PA") == 0 || strcmp(curveName, "LIVEPA") == 0)
  {
    selectedTargetCurve = AUTOTUNE_TARGET_LIVE_PA;
  }
  else if (strcmp(curveName, "LIVE_PA_DEEP") == 0 ||
           strcmp(curveName, "LIVEPADEEP") == 0 ||
           strcmp(curveName, "LIVE_DEEP") == 0)
  {
    selectedTargetCurve = AUTOTUNE_TARGET_LIVE_PA_DEEP;
  }
  else
  {
    selectedTargetCurve = AUTOTUNE_TARGET_FLAT;
  }

  Serial.print("[AUTOTUNE] TARGET CURVE selected = ");
  Serial.println(autoTuneGetTargetCurveName());
}

void autoTuneSetRunModeFromDue(const char* modeName)
{
  if (modeName != nullptr &&
      (strcmp(modeName, "LR") == 0 ||
       strcmp(modeName, "L+R") == 0 ||
       strcmp(modeName, "BOTH") == 0))
  {
    currentAutoTuneRunMode = AUTOTUNE_RUN_LR_ONLY;
  }
  else
  {
    currentAutoTuneRunMode = AUTOTUNE_RUN_SEPARATE;
  }

  Serial.print("[AUTOTUNE] RUN MODE selected = ");
  Serial.println(currentAutoTuneRunMode == AUTOTUNE_RUN_LR_ONLY ? "LR_ONLY" : "SEPARATE_L_R");
}

const char* autoTuneGetRunModeName()
{
  return currentAutoTuneRunMode == AUTOTUNE_RUN_LR_ONLY ? "LR_ONLY" : "SEPARATE_L_R";
}


// Tryb dokladnosci wybierany recznie w GUI DUE.
// PRECISE = po potwierdzonym celu podstawowym uruchamia MAX PRIORITY FINE
//           i dazy do AVG<=0.80 / MAX<=1.50.
// COARSE  = konczy po potwierdzonym celu podstawowym AVG<=1.30 / MAX<=2.50.
enum AutoTuneAccuracyMode
{
  AUTOTUNE_ACCURACY_PRECISE,
  AUTOTUNE_ACCURACY_COARSE
};

static AutoTuneAccuracyMode selectedTuneAccuracyMode = AUTOTUNE_ACCURACY_PRECISE;

void autoTuneSetAccuracyModeFromDue(const char* modeName)
{
  if (modeName != nullptr &&
      (strcmp(modeName, "COARSE") == 0 ||
       strcmp(modeName, "ZGRUBNY") == 0 ||
       strcmp(modeName, "FAST") == 0))
  {
    selectedTuneAccuracyMode = AUTOTUNE_ACCURACY_COARSE;
  }
  else
  {
    // Brak pola albo nieznana wartosc = PRECISE.
    // Zachowuje to zgodnosc ze starszym DUE i obecna logike MAX PRIORITY FINE.
    selectedTuneAccuracyMode = AUTOTUNE_ACCURACY_PRECISE;
  }

  Serial.print("[AUTOTUNE] ACCURACY MODE selected = ");
  Serial.println(autoTuneGetAccuracyModeName());
}

const char* autoTuneGetAccuracyModeName()
{
  return selectedTuneAccuracyMode == AUTOTUNE_ACCURACY_COARSE ? "COARSE" : "PRECISE";
}





// Krotki logger AutoEQ do RAM + statusy dla DUE/TFT.
// Nie trzymamy calego monitora szeregowego w RAM, tylko najwazniejsze zdarzenia.
static const uint8_t AUTOEQ_STATUS_LOG_CAPACITY = 32;
// Ramki SUMMARY maja ponad 100 znakow. 96 ucinalo koncowke
// (m.in. BEST_ITER), co utrudnialo zapis/diagnostyke po stronie DUE.
static const uint8_t AUTOEQ_STATUS_TEXT_LEN = 128;
static char autoTuneStatusLog[AUTOEQ_STATUS_LOG_CAPACITY][AUTOEQ_STATUS_TEXT_LEN];
static uint8_t autoTuneStatusLogWriteIndex = 0;
static uint8_t autoTuneStatusLogCount = 0;

static const char* autoTuneChannelName()
{
  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT) return "R";
  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_BOTH)  return "LR";
  return "L";
}


static AutoTuneChannel autoTuneInitialChannelForRunMode()
{
  return (currentAutoTuneRunMode == AUTOTUNE_RUN_LR_ONLY)
    ? AUTOTUNE_CHANNEL_BOTH
    : AUTOTUNE_CHANNEL_LEFT;
}

static bool autoTuneShouldAdvanceLeftToRight()
{
  return currentAutoTuneRunMode == AUTOTUNE_RUN_SEPARATE &&
         currentAutoTuneChannel == AUTOTUNE_CHANNEL_LEFT;
}

static void autoTunePrintChannelTag(const char* tag)
{
  Serial.print("[");
  Serial.print(tag);
  Serial.print(" ");
  Serial.print(autoTuneChannelName());
  Serial.print("] ");
}

static void autoTuneStatusCurrentChannelTestSignal(const char* state)
{
  // Komunikat maszynowy tylko dla GUI DUE.
  // Nie zmienia przebiegu tuningu, ustawien ADAU ani zapisow SD.
  if (state == nullptr) return;

  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_LEFT)
  {
    autoTuneStatusf("STATE,L_TEST,%s", state);
  }
  else if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT)
  {
    autoTuneStatusf("STATE,R_TEST,%s", state);
  }
  else
  {
    autoTuneStatusf("STATE,LR_TEST,%s", state);
  }
}

static void autoTuneStatusCurrentChannelAnalysis(const char* state)
{
  // Komunikat maszynowy tylko dla GUI DUE.
  // Analysis oznacza etap analizy zmierzonego sygnalu: STEP 5 + STEP 6.
  // Nie zmienia przebiegu tuningu, ustawien ADAU ani zapisow SD.
  if (state == nullptr) return;

  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_LEFT)
  {
    autoTuneStatusf("STATE,L_ANALYSIS,%s", state);
  }
  else if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT)
  {
    autoTuneStatusf("STATE,R_ANALYSIS,%s", state);
  }
  else
  {
    autoTuneStatusf("STATE,LR_ANALYSIS,%s", state);
  }
}

static void autoTuneStatusCurrentChannelEqCalculation(const char* state)
{
  // Komunikat maszynowy tylko dla GUI DUE.
  // EQ calculation oznacza etap STEP 7: przeliczenie bledow na propozycje korekcji EQ.
  // Nie zapisuje filtrow do ADAU i nie zmienia przebiegu tuningu.
  if (state == nullptr) return;

  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_LEFT)
  {
    autoTuneStatusf("STATE,L_EQ_CALC,%s", state);
  }
  else if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT)
  {
    autoTuneStatusf("STATE,R_EQ_CALC,%s", state);
  }
  else
  {
    autoTuneStatusf("STATE,LR_EQ_CALC,%s", state);
  }
}

static void autoTuneStatusCurrentChannelSaveResults(const char* state)
{
  // Komunikat maszynowy tylko dla GUI DUE.
  // Save results oznacza etap wysylania/zapisywania podsumowania wyniku kanalu.
  // Nie zmienia przebiegu tuningu, ustawien ADAU ani zapisow filtrów.
  if (state == nullptr) return;

  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_LEFT)
  {
    autoTuneStatusf("STATE,L_SAVE,%s", state);
  }
  else if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT)
  {
    autoTuneStatusf("STATE,R_SAVE,%s", state);
  }
  else
  {
    autoTuneStatusf("STATE,LR_SAVE,%s", state);
  }
}

// AUTOEQ_LOG.TXT - krótki log diagnostyczny w pamięci ESP32.
// Zapisujemy tylko najważniejsze dane, nie pełny monitor szeregowy.
static const bool AUTOEQ_FILE_LOG_ENABLED = true;
static const char* AUTOEQ_FILE_LOG_PATH = "/AUTOEQ_LOG.TXT";
static bool autoTuneFileLogReady = false;

// Flagi szczegolowego debugowania.
// Normalnie zostaja wylaczone, zeby log AutoEQ byl czytelny.
// W razie problemow mozna wlaczyc tylko potrzebny zakres diagnostyki.
static const bool AUTOEQ_DEBUG_RAW_READBACK = false;     // surowe bajty ReadBack pasm/TOTAL
static const bool AUTOEQ_DEBUG_FILTER_COEFFS = false;    // adresy i wspolczynniki biquad
static const bool AUTOEQ_DEBUG_STEP_POINTS = false;      // szczegolowe punkty STEP8/I2C/SNAPSHOT
static const bool AUTOEQ_DEBUG_SIGNED_WRITES = false;    // surowe zapisy fix8.24 po I2C


static void autoTuneNotifyStopDoneAndTuneLoaded()
{
  // STOP zakonczony: najpierw informacja dla GUI STOP,
  // potem taki sam sygnal statusu jak po poprawnym Load Tune.
  // Nie wysylamy komendy LOAD_TUNE z powrotem do ESP32 i nie restartujemy algorytmu.
  autoTuneStatus("STATE,STOP,DONE");
  esp32DueLinkSendTuneLoaded();
}

static bool autoTuneInitFileLog()
{
  if (!AUTOEQ_FILE_LOG_ENABLED)
  {
    return false;
  }

  if (autoTuneFileLogReady)
  {
    return true;
  }

  autoTuneFileLogReady = SPIFFS.begin(true);

  if (!autoTuneFileLogReady)
  {
    Serial.println("[AUTOTUNE LOG] SPIFFS begin failed - plik AUTOEQ_LOG.TXT nieaktywny");
  }

  return autoTuneFileLogReady;
}

static void autoTuneFileLogLine(const char* txt)
{
  if (txt == nullptr) return;
  if (!autoTuneInitFileLog()) return;

  File f = SPIFFS.open(AUTOEQ_FILE_LOG_PATH, FILE_APPEND);
  if (!f)
  {
    Serial.println("[AUTOTUNE LOG] Nie moge otworzyc AUTOEQ_LOG.TXT do dopisania");
    return;
  }

  f.print(millis());
  f.print(" ms | ");
  f.println(txt);
  f.close();
}

static void autoTuneFileLogf(const char* fmt, ...)
{
  char buf[160];

  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  buf[sizeof(buf) - 1] = '\0';
  autoTuneFileLogLine(buf);
}

// Diagnostyka zawieszen STEP8 / I2C.
// Kazdy wazny punkt dostaje rosnacy numer, zeby w logu bylo widac
// dokladnie ostatnie wykonane miejsce przed ewentualnym zatrzymaniem.
static uint32_t autoTuneDebugSeq = 0;

static void autoTuneDebugPoint(const char* txt)
{
  if (!AUTOEQ_DEBUG_STEP_POINTS)
  {
    return;
  }

  autoTuneDebugSeq++;
  Serial.print("[AUTOTUNE DBG ");
  Serial.print(autoTuneDebugSeq);
  Serial.print("] ");
  Serial.println(txt ? txt : "-");
  autoTuneFileLogf("DBG %lu: %s", (unsigned long)autoTuneDebugSeq, txt ? txt : "-");
}

static void autoTuneStartNewFileLog()
{
  autoTuneDebugSeq = 0;
  if (!autoTuneInitFileLog()) return;

  File f = SPIFFS.open(AUTOEQ_FILE_LOG_PATH, FILE_WRITE);
  if (!f)
  {
    Serial.println("[AUTOTUNE LOG] Nie moge utworzyc AUTOEQ_LOG.TXT");
    return;
  }

  f.println("AUTO EQ - log strojenia");
  f.print("Kanal: ");
  f.println(autoTuneChannelName());
  f.println("----------------------------------------");
  f.close();
}

static void autoTuneStoreStatusLog(const char* txt)
{
  if (txt == nullptr) return;

  strncpy(autoTuneStatusLog[autoTuneStatusLogWriteIndex], txt, AUTOEQ_STATUS_TEXT_LEN - 1);
  autoTuneStatusLog[autoTuneStatusLogWriteIndex][AUTOEQ_STATUS_TEXT_LEN - 1] = '\0';

  autoTuneStatusLogWriteIndex++;
  if (autoTuneStatusLogWriteIndex >= AUTOEQ_STATUS_LOG_CAPACITY)
  {
    autoTuneStatusLogWriteIndex = 0;
  }

  if (autoTuneStatusLogCount < AUTOEQ_STATUS_LOG_CAPACITY)
  {
    autoTuneStatusLogCount++;
  }
}

static void autoTuneStatus(const char* txt)
{
  if (txt == nullptr) return;

  autoTuneStoreStatusLog(txt);
  esp32DueLinkSendAutoEqStatus(txt);

  // Ten sam krótki status trafia też do AUTOEQ_LOG.TXT.
  autoTuneFileLogf("STATUS: %s", txt);
}

static void autoTuneStatusf(const char* fmt, ...)
{
  char buf[AUTOEQ_STATUS_TEXT_LEN];

  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);

  buf[sizeof(buf) - 1] = '\0';
  autoTuneStatus(buf);
}

static bool autoTuneDelayWithStop(uint32_t delayMs)
{
  if (autoTuneStoppingNow)
  {
    delay(delayMs);
    return false;
  }

  uint32_t startMs = millis();

  while (millis() - startMs < delayMs)
  {
    esp32DueLinkUpdate();

    // Punkt N: STOP operatora ma wyzszy priorytet niz timeout.
    if (autoTuneStopRequested && !autoTuneStoppingNow)
    {
      return true;
    }

    if (!autoTuneStoppingNow &&
        !autoTuneTimeLimitHandling &&
        !autoTuneFinalVerifyDeadlineOverride &&
        autoTuneDeadlineReachedNoLog())
    {
      autoTuneMarkTimeLimitPending("WAIT/DELAY");
      return true;
    }

    delay(5);
  }

  if (autoTuneStopRequested && !autoTuneStoppingNow)
  {
    return true;
  }

  if (!autoTuneStoppingNow &&
      !autoTuneTimeLimitHandling &&
      !autoTuneFinalVerifyDeadlineOverride &&
      autoTuneDeadlineReachedNoLog())
  {
    autoTuneMarkTimeLimitPending("WAIT/DELAY_END");
    return true;
  }

  return false;
}

static void autoTuneResetStatusLog()
{
  autoTuneStatusLogWriteIndex = 0;
  autoTuneStatusLogCount = 0;

  for (uint8_t i = 0; i < AUTOEQ_STATUS_LOG_CAPACITY; i++)
  {
    autoTuneStatusLog[i][0] = '\0';
  }
}

static const uint32_t BACKGROUND_TIME_MS = 3000;
static const uint32_t BACKGROUND_SAMPLE_MS = 100;
static const uint32_t MIC_OPERATOR_CONFIRM_MS = 3000;

// Rampa szumu - lagodne narastanie poziomu.
// Wersja przyspieszona: zachowujemy pomiar po kazdym kroku,
// ale skracamy stabilizacje i pomiar pojedynczego kroku.
static const uint32_t NOISE_RAMP_SETTLE_MS = 250;
// Punkt diagnostyczny po testach O:
// 250 ms dawało zwykle tylko 2-3 odczyty TOTAL na krok, co jest zbyt mało dla szumu białego.
// 500 ms daje zwykle ok. 5 próbek i stabilniejszą decyzję o osiągnięciu targetu.
static const uint32_t NOISE_RAMP_MEASURE_MS = 500;
static const uint8_t  NOISE_RAMP_MAX_STEPS = 25;
static const uint8_t  NOISE_RAMP_TRIM_LOW = 1;
static const uint8_t  NOISE_RAMP_TRIM_HIGH = 1;

// Tolerancja osiagniecia docelowego poziomu szumu.
// Jesli pomiar podczas rampy jest maksymalnie 1.00 dB ponizej targetu,
// uznajemy poziom za osiagniety. Zapobiega to odrzuceniu calej sesji
// przy niewielkim niedoborze poziomu i niepotrzebnemu podnoszeniu glosnosci.
static const float NOISE_RAMP_TARGET_TOLERANCE_DB = 1.00f;

// Osobna, szybsza rampa tylko dla glownego dochodzenia do poziomu szumu.
// Nie dotyczy ponownych pomiarow STEP4 ani ramp SAFE MUTE.
static const uint8_t  NOISE_RAMP_SMOOTH_STEPS = 6;
static const uint32_t NOISE_RAMP_SMOOTH_STEP_DELAY_MS = 35;

// Pomiar pasm po ustawieniu poziomu szumu.
// Logika jak w Teensy: wiele probek, dopiero potem wynik.
static const uint32_t BAND_MEASURE_TIME_MS = 3000;
static const uint32_t BAND_MEASURE_SAMPLE_MS = 100;
// Stabilniejszy pomiar jak w kodzie Teensy:
// zbieramy wiele probek, sortujemy je i odrzucamy skrajne wartosci.
// Dzieki temu pojedynczy pik / dol w szumie nie powinien tak mocno zmieniac START_MAX.
static const uint8_t BAND_MEASURE_MAX_SAMPLES = 100; // zapas dla FINAL VERIFY 60 (~60 probek)
static const uint8_t BAND_MEASURE_TRIM_LOW = 2;
static const uint8_t BAND_MEASURE_TRIM_HIGH = 2;
// Punkt N audytu: pojedyncza poprawna probka nie moze stanowic wyniku pomiaru.
// Przy nominalnych ~30 probkach wymagamy co najmniej 20 poprawnych.
// Jesli jest ich mniej, powtarzamy caly STEP4 maksymalnie 2 razy bez zmiany poziomu szumu.
static const uint8_t BAND_MEASURE_MIN_VALID_SAMPLES = 20;
static const uint8_t BAND_SAMPLE_COUNT_RETRY_MAX = 2;
// Czas stabilizacji torow pomiarowych ADAU przed STEP4.
// Skrocony po testach: LPF / ReadBack dostaja jeszcze chwile na ustabilizowanie,
// ale nie blokujemy niepotrzebnie startu wlasciwego pomiaru pasm.
static const uint32_t BAND_PRE_MEASURE_SETTLE_MS = 1500;
// Osobna stabilizacja tylko po osiagnieciu poziomu szumu testowego.
// Ma poprawic powtarzalnosc pierwszego pomiaru pasm: BandPass -> x*x -> LPF 10 Hz -> ReadBack
// potrzebuja chwili zanim wynik bedzie stabilny.
static const uint32_t NOISE_LEVEL_STABILIZE_BEFORE_STEP4_MS = 1500;

// Kontrola jakosci pierwszego pomiaru pasm.
// Jesli za duzo pasm roboczych jest zbyt nisko, podnosimy poziom szumu o +3 dB
// i powtarzamy STEP 4 bez zmiany kanalu.
static const float BAND_MIN_VALID_DB = -80.0f;

// Diagnostyka pasma 185 Hz.
// Pasmo NIE jest wylaczane na stale z tuningu.
// Przy kazdym pomiarze STEP4 zapisujemy tylko, czy wynik byl wiarygodny wedlug Punktu M.
static const uint8_t AUTOEQ_WATCH_185_NOISE_INDEX = 3;

// STEP 7 - pierwszy bezpieczny przelicznik error -> korekcja EQ.
// Na razie tylko liczymy i pokazujemy w logu, NIE zapisujemy do ADAU.
static const float AUTOEQ_MIN_VALID_FOR_CORRECTION_DB = -80.0f;

// Punkt M: wiarygodnosc pasma na podstawie rzeczywistego SNR wzgledem
// zmierzonego tla tego samego pasma. ReadBack po x*x jest wartoscia mocy,
// dlatego SNR liczymy z mocy po odjeciu tla: 10*log10((Ppom-Ptla)/Ptla).
// 10 dB oznacza, ze udzial tla w wyniku jest juz na tyle maly, ze jego
// wplyw na odczyt poziomu jest rzedu ok. 0.4 dB lub mniej.
// Nie zmieniamy tutaj targetu szumu ani jego limitow - SNR jest dodatkowa
// warstwa kwalifikacji pomiaru.
static const float AUTOEQ_MIN_VALID_SNR_DB = 10.0f;
static const float AUTOEQ_SNR_MAX_REPORT_DB = 60.0f;

// Kompletność pomiaru 13/16 jest już wymuszana w STEP4 przez Punkt M:
// jeśli więcej niż 3 pasma robocze są LOW_LEVEL / LOW_SNR / SNR_UNCERTAIN,
// kod podnosi poziom szumu albo kończy pomiar błędem.
// Nie nakładamy drugiego progu 13/16 na maskę RELATIVE_24DB_MASK, bo ta maska
// celowo odrzuca głębokie nulle akustyczne mimo poprawnego SNR.

// Punkt M - autorange pomiaru tla.
// Gdy zwykly 3-sekundowy pomiar zwraca zero (ponizej 1 LSB 8.24),
// chwilowo zwiekszamy WSZYSTKIE Gain1_3...Gain1_20 tym samym mnoznikiem.
// Historyczny autorange pozostaje w kodzie, ale w PREX2 FULL jest wylaczony.
// Generator szumu jest w tym czasie OFF, wiec zmiana jest nieslyszalna i dotyczy
// wylacznie toru pomiarowego. Po pomiarze zawsze przywracamy oryginalne gainy.
static const bool  AUTOEQ_NOISE_FLOOR_AUTORANGE_ENABLE = false; // PREX2 FULL: staly efektywny x6 od tla do FINAL VERIFY
static const float AUTOEQ_NOISE_FLOOR_AUTORANGE_MAX_SCALE = 6.0f;
static const float AUTOEQ_NOISE_FLOOR_AUTORANGE_SAFE_GAIN = 120.0f;
static const uint32_t AUTOEQ_NOISE_FLOOR_AUTORANGE_SETTLE_MS = 500;
static const uint32_t AUTOEQ_NOISE_FLOOR_AUTORANGE_MEASURE_MS = 3000;
static const float AUTOEQ_READBACK_824_LSB_POWER = 0.000000059604644775390625f; // 2^-24

// Na razie zostają - funkcja STEP7 jeszcze ich używa.
static const float AUTOEQ_FIRST_STEP_FACTOR = 0.5f;
static const float AUTOEQ_FIRST_STEP_MAX_CHANGE_DB = 6.0f;
// Dodatkowy hamulec: maksymalna zmiana jednego filtra w jednej iteracji.
// Ogranicza efekt: ciemno -> ostro -> ciemno przy pierwszych korekcjach.
// Domyslny maksymalny skok pojedynczego filtra w jednej iteracji.
// Uzywany, gdy jestesmy jeszcze daleko od celu.
static const float AUTOEQ_MAX_SINGLE_ITERATION_CHANGE_DB = 3.0f;

// Fine tuning: gdy sredni blad calego pomiaru jest juz maly,
// nie pozwalamy algorytmowi wykonywac duzych skokow +/-3 dB.
// To nie zmienia rollbacku ani SAFE MUTE - zmienia tylko sufit pojedynczej zmiany filtra.
static const float AUTOEQ_FINE_TUNE_AVG_THRESHOLD_DB = 2.0f;
static const float AUTOEQ_FINE_TUNE_MAX_STEP_DB = 1.0f;

// Bardzo blisko celu przechodzimy na jeszcze mniejszy krok.
static const float AUTOEQ_ULTRA_FINE_TUNE_AVG_THRESHOLD_DB = 1.3f;
static const float AUTOEQ_ULTRA_FINE_TUNE_MAX_STEP_DB = 0.5f;

// Ochrona przed lokalnymi nullami / dolkami akustycznymi.
// To NIE wylacza pasma z pomiaru.
// Jesli pojedyncze pasmo wyglada jak lokalny dolek, a sasiednie pasma sa wyraznie lepsze,
// ograniczamy tylko dodatni krok podbijania tego pasma.
// Cel: nie pompowac agresywnie filtra w miejsce, ktore prawdopodobnie jest dziura akustyczna pokoju.
static const bool AUTOEQ_LOCAL_NULL_GUARD_ENABLE = true;
static const float AUTOEQ_LOCAL_NULL_MIN_BOOST_ERROR_DB = 4.0f;
static const float AUTOEQ_LOCAL_NULL_MIN_DEPTH_VS_NEIGHBORS_DB = 3.0f;
static const float AUTOEQ_LOCAL_NULL_MIN_ERROR_DIFF_VS_NEIGHBORS_DB = 2.0f;
static const float AUTOEQ_LOCAL_NULL_MAX_BOOST_STEP_DB = 0.5f;

// NULL GUARD v2.
// Jesli to samo pasmo kilka razy z rzedu wyglada jak lokalny dolek,
// przestajemy je dalej podbijac. Nadal pozwalamy je sciszac, jesli stanie sie za glosne.
static const uint8_t AUTOEQ_LOCAL_NULL_FREEZE_AFTER_COUNT = 5;
static const uint8_t AUTOEQ_LOCAL_NULL_CONFIRM_COUNT = 2;
static const uint8_t AUTOEQ_LOCAL_NULL_COUNTER_DECAY = 1;

static const float AUTOEQ_GAIN_LIMIT_DB = 12.0f;

// Numer iteracji AutoEQ.
static uint8_t autoTuneCorrectionStepCounter = 1;
// STEP 8 - przygotowanie zapisu korekcji EQ.
// Na razie NIE zapisujemy do ADAU. Najpierw sprawdzamy mapowanie i wspolczynniki w logu.
static const bool AUTOEQ_STEP8_WRITE_TO_ADAU = true;

// Przyjmujemy 48 kHz dla obliczen biquad.
static const float AUTOEQ_DSP_SAMPLE_RATE_HZ = 48000.0f;

// Q filtrow wykonawczych AutoEQ.
static const float AUTOEQ_EXEC_FILTER_Q = 2.0f;
// Wyciszenie toru szumu przed zapisem filtrow EQ.
// Chroni przed trzaskiem/chrobotem podczas zapisu wspolczynnikow.
static const uint8_t AUTOEQ_MUTE_RAMP_STEPS = 8;
static const uint32_t AUTOEQ_MUTE_RAMP_STEP_DELAY_MS = 25;
// Dodatkowe czasy bezpieczeństwa: po wyciszeniu czekamy, aż stany filtrów opadną,
// a przed ponownym otwarciem toru dajemy ADAU chwilę po zapisie współczynników.
static const uint32_t AUTOEQ_SAFE_SETTLE_AFTER_GAIN_ZERO_MS = 150;
static const uint32_t AUTOEQ_SAFE_SETTLE_AFTER_OUTPUT_OFF_MS = 80;
static const uint32_t AUTOEQ_SAFE_SETTLE_BEFORE_UNMUTE_MS = 150;
static const uint32_t AUTOEQ_SAFE_SETTLE_AFTER_OUTPUT_ON_MS = 80;
// Jesli STEP7 pominie pasma, ponawiamy pomiar do 3 razy.
// Po 3 probach dopuszczamy:
// - maksymalnie 1 pominiete pasmo w dowolnym miejscu, albo
// - maksymalnie 3 pominiete pasma tylko w niskim zakresie 100-250 Hz.
// Niskie pasma pominiete zostaja bez korekcji, a reszta pasm jest strojona dalej.
static const uint8_t AUTOEQ_SKIP_REMEASURE_MAX_ATTEMPTS = 3;
static const uint8_t AUTOEQ_MAX_SKIPPED_BANDS_AFTER_RETRY = 1;
static const uint8_t AUTOEQ_MAX_LOW_SKIPPED_BANDS_AFTER_RETRY = 3;

// STEP 10 - decyzja o kolejnej iteracji AutoEQ.
// Na razie pracujemy tylko na kanale L, ale licznik i progi sa przygotowane modulowo.
static const uint8_t AUTOEQ_MAX_CORRECTION_ITERATIONS = 30;

// Maksymalny czas WLASCIWEGO strojenia jednego kanalu L/R.
// Faza doboru poziomu przed tuningiem (LOW -6 dB, test pasm,
// ewentualny powrot do poziomu nominalnego) NIE jest do niego liczona.
// Timer startuje dopiero po zaakceptowaniu poziomu pomiarowego.
static const uint32_t AUTOEQ_MAX_TUNING_TIME_MS = 180000UL;

// Snapshoty jak w logice Teensy: zapamiętujemy najlepszy wynik
// i cofamy się do niego, jeśli kolejne korekcje pogarszają pomiar.
static const uint8_t AUTOEQ_MAX_CONSECUTIVE_WORSE = 2;
// Jesli przez wiele kolejnych iteracji nie pojawia sie nowy najlepszy wynik,
// nie krecimy do limitu czasu. Konczymy i zapisujemy najlepszy snapshot.
static const uint8_t AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT = 12;
// Po rollbacku nie konczymy strojenia. Wracamy do najlepszego snapshotu
// i kontynuujemy z mniejsza agresywnoscia korekcji.
static const float AUTOEQ_ROLLBACK_STEP_SCALE_MULT = 0.50f;
static const float AUTOEQ_MIN_CORRECTION_STEP_SCALE = 0.20f;
static const float AUTOEQ_BEST_EPS_DB = 0.05f;
// Martwa strefa tylko dla licznika KOLEJNYCH pogorszen.
// BEST nadal ma swoj niezalezny prog AUTOEQ_BEST_EPS_DB.
// 0.10 dB chroni przed traktowaniem drobnego rozrzutu pomiaru jako realnego pogorszenia.
static const float AUTOEQ_CONSECUTIVE_TREND_EPS_DB = 0.10f;
static const float AUTOEQ_TARGET_TIGHT_DB = 1.0f;
static const float AUTOEQ_TARGET_MEDIUM_DB = 1.5f;
// Punkt O audytu: jedyny normalny warunek SUKCESU AutoEQ.
// Sam niski MAX nie wystarcza; oba warunki musza byc spelnione jednoczesnie.
static const float AUTOEQ_TARGET_MUSIC_AVG_DB = 1.3f;
static const float AUTOEQ_TARGET_MUSIC_MAX_DB = 2.5f;

// Po osiagnieciu celu podstawowego nie konczymy od razu, jesli zostal jeszcze
// bezpieczny zapas czasu. Wchodzimy wtedy w dodatkowy etap FINE TUNING.
// Cel koncowy tego etapu jest ostrzejszy, ale BEST z celu podstawowego pozostaje
// caly czas zabezpieczeniem i moze zostac przywrocony przy pogorszeniu/timeout.
static const float AUTOEQ_FINE_TARGET_AVG_DB = 0.8f;
static const float AUTOEQ_FINE_TARGET_MAX_DB = 1.5f;

// MAX PRIORITY FINE:
// Po pierwszym potwierdzonym FINAL VERIFY celu podstawowego 1.3/2.5
// nie konczymy od razu, jezeli wynik nie spelnia jeszcze celu 0.8/1.5
// i zostal bezpieczny zapas czasu.
// W trybie tym korygujemy tylko 1-3 najgorsze pasma CORE 100...10000 Hz.
// Dobre pasma oraz EDGE 75/13500 pozostaja zamrozone, ale zachowuja
// dotychczas wypracowane gainy.
static const bool AUTOEQ_MAX_PRIORITY_FINE_ENABLE = true;
static const uint8_t AUTOEQ_MAX_PRIORITY_FINE_BAND_COUNT = 3;
static const float AUTOEQ_MAX_PRIORITY_FINE_MIN_ERROR_DB = 0.80f;
// Nie pozwalamy, aby pozny numer iteracji zredukowal ruch do niemal zera.
// Nadal obowiazuje sufit ULTRA FINE +/-0.5 dB.
static const float AUTOEQ_MAX_PRIORITY_ITERATION_FACTOR_MIN = 0.75f;

// Minimalny zapas przed limitem potrzebny, aby rozpoczac kolejna probe FINE TUNING.
// Po wprowadzeniu FINAL VERIFY 6 s musi zostac zapas nie tylko na kolejna korekcje,
// ale tez na 1.5 s stabilizacji i koncowa weryfikacje. 15 s to bezpieczne minimum.
static const uint32_t AUTOEQ_FINE_TUNE_MIN_REMAINING_MS = 15000UL;

static const uint8_t BAND_MAX_WEAK_WORK_BANDS = 3;
static const float BAND_REMEASURE_GAIN_DB = 3.0f;
static const float BAND_REMEASURE_GAIN_MULT = 1.4125375f; // +3 dB amplitudowo dla Gain1_21
static const uint8_t BAND_REMEASURE_MAX_ATTEMPTS = 6;
static const uint32_t BAND_REMEASURE_SETTLE_MS = 500;
// Lagodna rampa przy podnoszeniu szumu po zbyt slabym pomiarze STEP4.
// Zamiast jednego skoku +3 dB robimy kilka malych krokow.
static const uint8_t BAND_REMEASURE_RAMP_STEPS = 12;
static const uint32_t BAND_REMEASURE_RAMP_STEP_DELAY_MS = 60;

// Sprawdzenie, czy mikrofon faktycznie reaguje na szum z glosnika
static const float MIC_RESPONSE_MIN_DB = 2.0f;
static const uint8_t MIC_RESPONSE_CHECK_STEPS = 15;

// Cel AutoEQ: tlo + 34 dB, ale nie wyzej niz -20 dB
// i nie ciszej niz -30 dB.
// Te limity dotycza poziomu pomiarowego TOTAL odczytanego z ReadBack.
static const float TARGET_ABOVE_NOISE_DB = 34.0f;
static const float MAX_TEST_NOISE_DB = -20.0f;
static const float MIN_TEST_NOISE_DB = -30.0f;

// Cichy start AutoEQ:
// najpierw probujemy poziomu o 6 dB nizszego od dotychczasowego targetu.
// Jesli wszystkie AKTYWNIE KORYGOWANE pasma sa wiarygodne (poziom + SNR),
// zostajemy na tym nizszym poziomie przez cale strojenie.
// Jesli nie - wracamy do dotychczasowego targetu i dalej dziala stara
// logika kontroli jakosci STEP4.
//
// Cala faza doboru poziomu (niska rampa, test pasm i ewentualny powrot
// do poziomu nominalnego) NIE jest wliczana do limitu 180 s strojenia.
static const float AUTOEQ_LOW_NOISE_TRIAL_OFFSET_DB = 6.0f;
// Twardy limit fizycznego wzmocnienia generatora szumu Gain1_21.
// 0.125893f = -18.0 dB wzgledem 0 dB.
// Limit musi obowiazywac rowniez przy glownej rampie, powtorkach STEP4 i SAFE UNMUTE.
static const float AUTOEQ_MAX_NOISE_GAIN_DB = -18.0f;
static const float AUTOEQ_MAX_NOISE_GAIN = 0.125893f;

// Start rampy i mnoznik kroku.
// Mnoznik 1.35 daje szybsze dojscie do celu niz poprzednie 1.20,
// ale nadal nie robi jednorazowego skoku poziomu szumu.
static const float NOISE_RAMP_START_GAIN = 0.002f;
static const float NOISE_RAMP_MULTIPLIER = 1.35f;

// 18 pasm pomiarowych + 1 osobny pomiar energii calkowitej
static const uint8_t NOISE_BANDS = 18;

static const uint16_t noiseRbAddr[NOISE_BANDS] = {
  MOD_READBACK1_2_READBACKALGNEWSIGMA3002VALUE_ADDR,    // 75 Hz - EDGE
  MOD_READBACK1_3_READBACKALGNEWSIGMA3001VALUE_ADDR,    // 100 Hz
  MOD_READBACK1_4_READBACKALGNEWSIGMA3003VALUE_ADDR,    // 135 Hz
  MOD_READBACK1_5_READBACKALGNEWSIGMA3004VALUE_ADDR,    // 185 Hz
  MOD_READBACK1_6_READBACKALGNEWSIGMA3005VALUE_ADDR,    // 250 Hz
  MOD_READBACK1_7_READBACKALGNEWSIGMA3006VALUE_ADDR,    // 340 Hz
  MOD_READBACK1_8_READBACKALGNEWSIGMA3007VALUE_ADDR,    // 450 Hz
  MOD_READBACK1_9_READBACKALGNEWSIGMA3008VALUE_ADDR,    // 630 Hz
  MOD_READBACK1_10_READBACKALGNEWSIGMA3009VALUE_ADDR,   // 860 Hz
  MOD_READBACK1_11_READBACKALGNEWSIGMA30010VALUE_ADDR,  // 1200 Hz
  MOD_READBACK1_12_READBACKALGNEWSIGMA30011VALUE_ADDR,  // 1600 Hz
  MOD_READBACK1_13_READBACKALGNEWSIGMA30012VALUE_ADDR,  // 2200 Hz
  MOD_READBACK1_14_READBACKALGNEWSIGMA30013VALUE_ADDR,  // 3000 Hz
  MOD_READBACK1_15_READBACKALGNEWSIGMA30014VALUE_ADDR,  // 4000 Hz
  MOD_READBACK1_16_READBACKALGNEWSIGMA30015VALUE_ADDR,  // 5500 Hz
  MOD_READBACK1_17_READBACKALGNEWSIGMA30016VALUE_ADDR,  // 7400 Hz
  MOD_READBACK1_18_READBACKALGNEWSIGMA30017VALUE_ADDR,  // 10000 Hz
  MOD_READBACK1_19_READBACKALGNEWSIGMA30018VALUE_ADDR   // 13500 Hz - EDGE
};

// 18 gainow toru pomiarowego odpowiadajacych bankowi 18 pasm.
// Kolejnosc adresow nie musi odpowiadac kolejnosci czestotliwosci, bo autorange
// skaluje wszystkie gainy IDENTYCZNYM wspolczynnikiem.
static const uint16_t noiseFloorAutorangeGainAddr[NOISE_BANDS] = {
  MOD_GAIN1_3_ALG0_TARGET_ADDR,
  MOD_GAIN1_4_ALG0_TARGET_ADDR,
  MOD_GAIN1_5_ALG0_TARGET_ADDR,
  MOD_GAIN1_6_ALG0_TARGET_ADDR,
  MOD_GAIN1_7_ALG0_TARGET_ADDR,
  MOD_GAIN1_8_ALG0_TARGET_ADDR,
  MOD_GAIN1_9_ALG0_TARGET_ADDR,
  MOD_GAIN1_10_ALG0_TARGET_ADDR,
  MOD_GAIN1_11_ALG0_TARGET_ADDR,
  MOD_GAIN1_12_ALG0_TARGET_ADDR,
  MOD_GAIN1_13_ALG0_TARGET_ADDR,
  MOD_GAIN1_14_ALG0_TARGET_ADDR,
  MOD_GAIN1_15_ALG0_TARGET_ADDR,
  MOD_GAIN1_16_ALG0_TARGET_ADDR,
  MOD_GAIN1_17_ALG0_TARGET_ADDR,
  MOD_GAIN1_18_ALG0_TARGET_ADDR,
  MOD_GAIN1_19_ALG0_TARGET_ADDR,
  MOD_GAIN1_20_ALG0_TARGET_ADDR
};

// PRE-X2 FULL:
// Gen Filter2_x jest filtrem pasmowym PRZED X1_x (x*x).
// Mnozymy TYLKO B2/B1/B0 przez x4.
// A2/A1 pozostaja bez zmian, wiec Fc i BW pozostaja identyczne.
static const uint16_t autoEqMeasureBpNumeratorAddr[NOISE_BANDS][3] = {
  { MOD_GENFILTER2_ALG0_STAGE0_B2_ADDR,    MOD_GENFILTER2_ALG0_STAGE0_B1_ADDR,    MOD_GENFILTER2_ALG0_STAGE0_B0_ADDR    }, // 75
  { MOD_GENFILTER2_2_ALG0_STAGE0_B2_ADDR,  MOD_GENFILTER2_2_ALG0_STAGE0_B1_ADDR,  MOD_GENFILTER2_2_ALG0_STAGE0_B0_ADDR  }, // 100
  { MOD_GENFILTER2_3_ALG0_STAGE0_B2_ADDR,  MOD_GENFILTER2_3_ALG0_STAGE0_B1_ADDR,  MOD_GENFILTER2_3_ALG0_STAGE0_B0_ADDR  }, // 135
  { MOD_GENFILTER2_4_ALG0_STAGE0_B2_ADDR,  MOD_GENFILTER2_4_ALG0_STAGE0_B1_ADDR,  MOD_GENFILTER2_4_ALG0_STAGE0_B0_ADDR  }, // 185
  { MOD_GENFILTER2_5_ALG0_STAGE0_B2_ADDR,  MOD_GENFILTER2_5_ALG0_STAGE0_B1_ADDR,  MOD_GENFILTER2_5_ALG0_STAGE0_B0_ADDR  }, // 250
  { MOD_GENFILTER2_6_ALG0_STAGE0_B2_ADDR,  MOD_GENFILTER2_6_ALG0_STAGE0_B1_ADDR,  MOD_GENFILTER2_6_ALG0_STAGE0_B0_ADDR  }, // 340
  { MOD_GENFILTER2_7_ALG0_STAGE0_B2_ADDR,  MOD_GENFILTER2_7_ALG0_STAGE0_B1_ADDR,  MOD_GENFILTER2_7_ALG0_STAGE0_B0_ADDR  }, // 450
  { MOD_GENFILTER2_8_ALG0_STAGE0_B2_ADDR,  MOD_GENFILTER2_8_ALG0_STAGE0_B1_ADDR,  MOD_GENFILTER2_8_ALG0_STAGE0_B0_ADDR  }, // 630
  { MOD_GENFILTER2_9_ALG0_STAGE0_B2_ADDR,  MOD_GENFILTER2_9_ALG0_STAGE0_B1_ADDR,  MOD_GENFILTER2_9_ALG0_STAGE0_B0_ADDR  }, // 860
  { MOD_GENFILTER2_10_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_10_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_10_ALG0_STAGE0_B0_ADDR }, // 1200
  { MOD_GENFILTER2_11_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_11_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_11_ALG0_STAGE0_B0_ADDR }, // 1600
  { MOD_GENFILTER2_12_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_12_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_12_ALG0_STAGE0_B0_ADDR }, // 2200
  { MOD_GENFILTER2_13_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_13_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_13_ALG0_STAGE0_B0_ADDR }, // 3000
  { MOD_GENFILTER2_14_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_14_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_14_ALG0_STAGE0_B0_ADDR }, // 4000
  { MOD_GENFILTER2_15_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_15_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_15_ALG0_STAGE0_B0_ADDR }, // 5500
  { MOD_GENFILTER2_16_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_16_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_16_ALG0_STAGE0_B0_ADDR }, // 7400
  { MOD_GENFILTER2_17_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_17_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_17_ALG0_STAGE0_B0_ADDR }, // 10000
  { MOD_GENFILTER2_18_ALG0_STAGE0_B2_ADDR, MOD_GENFILTER2_18_ALG0_STAGE0_B1_ADDR, MOD_GENFILTER2_18_ALG0_STAGE0_B0_ADDR }  // 13500
};

// Snapshot bazowego toru TUNING. Uzywany tylko do bezpiecznego przywrocenia
// po DONE / STOP / ERROR / zmianie programu.
static float autoTuneFullCalOriginalNumerator[NOISE_BANDS][3];
static float autoTuneFullCalOriginalPostGain[NOISE_BANDS];
static bool autoTuneFullCalSnapshotValid = false;
static bool autoTuneFullCalActive = false;
static bool autoTuneFullCalRestorePending = false;

static void autoTuneResetFullCalibrationAfterLoad()
{
  // Dopiero udany pelny Load Tune ustanawia nowa baze w DSP.
  autoTuneFullCalSnapshotValid = false;
  autoTuneFullCalActive = false;
  autoTuneFullCalRestorePending = false;
}


static const char* noiseBandName[NOISE_BANDS] = {
  "75Hz",
  "100Hz",
  "135Hz",
  "185Hz",
  "250Hz",
  "340Hz",
  "450Hz",
  "630Hz",
  "860Hz",
  "1200Hz",
  "1600Hz",
  "2200Hz",
  "3000Hz",
  "4000Hz",
  "5500Hz",
  "7400Hz",
  "10000Hz",
  "13500Hz"
};

// WNORM / ENBW:
// RAW ReadBack mierzy zintegrowana moc bialego szumu w filtrze 0.30 oct.
// Szerokosc w Hz rosnie z czestotliwoscia, dlatego bez tej kompensacji
// bialy szum tworzy sztuczny przechyl widma.
// Ta tablica NIE uczestniczy w SNR ani LOW_LEVEL - tylko w analizie widma.
static const float AUTOEQ_WNORM_COMP_DB[NOISE_BANDS] = {
  +10.969f, // 75 Hz EDGE
  +10.009f, // 100
   +8.708f, // 135
   +7.343f, // 185
   +6.039f, // 250
   +4.709f, // 340
   +3.507f, // 450
   +2.030f, // 630
   +0.709f, // 860
   -0.709f, // 1200
   -1.935f, // 1600
   -3.293f, // 2200
   -4.603f, // 3000
   -5.787f, // 4000
   -7.122f, // 5500
   -8.352f, // 7400
   -9.619f, // 10000
  -11.123f  // 13500 EDGE
};


static const bool noiseBandIsWork[NOISE_BANDS] = {
  false, // 75 Hz - obserwacyjne
  true,  // 100 Hz
  true,  // 135 Hz
  true,  // 185 Hz
  true,  // 250 Hz
  true,  // 340 Hz
  true,  // 450 Hz
  true,  // 630 Hz
  true,  // 860 Hz
  true,  // 1200 Hz
  true,  // 1600 Hz
  true,  // 2200 Hz
  true,  // 3000 Hz
  true,  // 4000 Hz
  true,  // 5500 Hz
  true,  // 7400 Hz
  true,  // 10000 Hz
  false  // 13500 Hz - obserwacyjne
};
// 16 pasm roboczych AutoEQ: indeksy w tablicach noiseBand*.
// 75 Hz i 13500 Hz sa tylko obserwacyjne.
static const uint8_t AUTOEQ_WORK_BAND_COUNT = 16;

static const uint8_t autoEqWorkNoiseIndex[AUTOEQ_WORK_BAND_COUNT] = {
  1,  // 100 Hz
  2,  // 135 Hz
  3,  // 185 Hz
  4,  // 250 Hz
  5,  // 340 Hz
  6,  // 450 Hz
  7,  // 630 Hz
  8,  // 860 Hz
  9,  // 1200 Hz
  10, // 1600 Hz
  11, // 2200 Hz
  12, // 3000 Hz
  13, // 4000 Hz
  14, // 5500 Hz
  15, // 7400 Hz
  16  // 10000 Hz
};

static const float autoEqWorkFreqHz[AUTOEQ_WORK_BAND_COUNT] = {
  100.0f,
  135.0f,
  185.0f,
  250.0f,
  340.0f,
  450.0f,
  630.0f,
  860.0f,
  1200.0f,
  1600.0f,
  2200.0f,
  3000.0f,
  4000.0f,
  5500.0f,
  7400.0f,
  10000.0f
};


// ============================================================================
// EDGE18 TEST
//
// CORE pozostaje bez zmian:
//   Reference / AVG / MAX / BEST / FINAL VERIFY = tylko 100...10000 Hz.
//
// Dwa skrajne pasma:
//   75 Hz oraz 13500 Hz
// moga byc korygowane RAZEM z normalna petla, ale ich wlasny blad NIE wchodzi
// do Reference ani do warunku zakonczenia strojenia.
//
// Bezpieczenstwo testu:
// - aktywne tylko dla MIC_OUTSIDE,
// - aktywne tylko dla FLAT (dla innych krzywych nie definiujemy jeszcze celu EDGE),
// - max krok EDGE = +/-0.50 dB / iteracje,
// - max laczny gain EDGE = +/-3.00 dB,
// - wymagany normalny SNR/LOW_LEVEL check.
// ============================================================================
static const bool  AUTOEQ_EDGE18_ENABLE = true;
static const float AUTOEQ_EDGE_MAX_STEP_DB = 0.50f;
static const float AUTOEQ_EDGE_GAIN_LIMIT_DB = 3.00f;

static const uint8_t AUTOEQ_CORRECTION_BAND_COUNT = 18;
static const uint8_t autoEqCorrectionNoiseIndex[AUTOEQ_CORRECTION_BAND_COUNT] = {
  0,  // 75
  1,  // 100
  2,  // 135
  3,  // 185
  4,  // 250
  5,  // 340
  6,  // 450
  7,  // 630
  8,  // 860
  9,  // 1200
  10, // 1600
  11, // 2200
  12, // 3000
  13, // 4000
  14, // 5500
  15, // 7400
  16, // 10000
  17  // 13500
};

static const float autoEqCorrectionFreqHz[AUTOEQ_CORRECTION_BAND_COUNT] = {
  75.0f,
  100.0f,
  135.0f,
  185.0f,
  250.0f,
  340.0f,
  450.0f,
  630.0f,
  860.0f,
  1200.0f,
  1600.0f,
  2200.0f,
  3000.0f,
  4000.0f,
  5500.0f,
  7400.0f,
  10000.0f,
  13500.0f
};


static float autoTuneTargetCurveOffsetForBandForCurve(AutoTuneTargetCurve curve, uint8_t noiseIndex)
{
  // Zwraca docelowe odchylenie danego pasma wzgledem Reference Level.
  // Dodatnia wartosc oznacza, ze pasmo ma byc celowo wyzej niz linia odniesienia.
  // Ujemna wartosc oznacza, ze pasmo ma byc celowo nizej.
  // EDGE 75 Hz i 13.5 kHz nadal pozostaja informacyjne, bo nie sa pasmami WORK.

  int8_t workIndex = -1;

  for (uint8_t i = 0; i < AUTOEQ_WORK_BAND_COUNT; i++)
  {
    if (autoEqWorkNoiseIndex[i] == noiseIndex)
    {
      workIndex = (int8_t)i;
      break;
    }
  }

  if (workIndex < 0)
  {
    return 0.0f;
  }

  static const float flat[AUTOEQ_WORK_BAND_COUNT] = {
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f
  };

  // House/Home: bas zostaje podbity, a gora od 3 kHz rosnie do +3 dB przy 10 kHz.
  // Dane zgodne z podgladem krzywej w GUI DUE.
  static const float house[AUTOEQ_WORK_BAND_COUNT] = {
    +4.0f, +3.5f, +3.0f, +2.5f,
    +2.0f, +1.5f, +1.0f, +0.5f,
     0.0f, -0.5f, -1.0f,  0.0f,
    +0.8f, +1.5f, +2.2f, +3.0f
  };

  // Harman: mocniejszy bas i lagodna gora.
  static const float harman[AUTOEQ_WORK_BAND_COUNT] = {
    +5.5f, +5.0f, +4.5f, +3.8f,
    +3.0f, +2.2f, +1.5f, +0.8f,
     0.0f, -0.3f, -0.6f, -0.9f,
    -1.1f, -1.2f, -1.3f, -1.5f
  };

  // Speech: mniej dolu, wyrazniejszy srodek pasma mowy.
  static const float speech[AUTOEQ_WORK_BAND_COUNT] = {
    -2.0f, -1.5f, -1.0f, -0.5f,
     0.0f, +0.5f, +1.0f, +1.5f,
    +2.0f, +2.0f, +1.5f, +1.0f,
    +0.5f,  0.0f, -0.5f, -1.0f
  };

  // Live PA: lekki usmiech, ale bez agresywnego podbijania skrajow.
  static const float livePa[AUTOEQ_WORK_BAND_COUNT] = {
    +3.0f, +3.0f, +2.5f, +2.0f,
    +1.2f, +0.5f,  0.0f,  0.0f,
     0.0f,  0.0f, +0.3f, +0.6f,
    +0.8f, +1.0f, +1.0f, +0.8f
  };

  // Live PA Deep: wiecej dolu, kontrolowany dolek ok. 3 kHz
  // i lekko otwarta gora. Dane zgodne z wyborem w GUI DUE.
  static const float livePaDeep[AUTOEQ_WORK_BAND_COUNT] = {
    +6.0f, +4.0f, +3.0f, +2.0f,
    +1.0f,  0.0f,  0.0f,  0.0f,
     0.0f,  0.0f,  0.0f, -3.0f,
    -1.0f, +1.0f, +2.0f, +3.0f
  };

  switch (curve)
  {
    case AUTOTUNE_TARGET_HOUSE:        return house[workIndex];
    case AUTOTUNE_TARGET_HARMAN:       return harman[workIndex];
    case AUTOTUNE_TARGET_SPEECH:       return speech[workIndex];
    case AUTOTUNE_TARGET_LIVE_PA:      return livePa[workIndex];
    case AUTOTUNE_TARGET_LIVE_PA_DEEP: return livePaDeep[workIndex];
    case AUTOTUNE_TARGET_FLAT:
    default:                           return flat[workIndex];
  }
}

static float autoTuneTargetCurveOffsetForBand(uint8_t noiseIndex)
{
  return autoTuneTargetCurveOffsetForBandForCurve(selectedTargetCurve, noiseIndex);
}


// WSTEPNE mapowanie filtrow wykonawczych w programie TUNING.
// Zakladamy:
// MidFilter1_48 = 75 Hz EDGE
// MidFilter1_49 ... MidFilter1_64 = 100 Hz ... 10000 Hz
// MidFilter1_65 = 13500 Hz EDGE
//
// Uwaga: STEP8 domyslnie jest DRY RUN.
// Do ADAU nic nie zapisuje, dopoki AUTOEQ_STEP8_WRITE_TO_ADAU = false.
static const uint16_t autoEqFilterCoeffAddr[AUTOEQ_WORK_BAND_COUNT][5] = {
  { MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB210_ADDR,
    MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB211_ADDR,
    MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB212_ADDR,
    MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB213_ADDR,
    MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB214_ADDR },

  { MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB210_ADDR,
    MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB211_ADDR,
    MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB212_ADDR,
    MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB213_ADDR,
    MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB214_ADDR },

  { MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB210_ADDR,
    MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB211_ADDR,
    MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB212_ADDR,
    MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB213_ADDR,
    MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB214_ADDR },

  { MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB210_ADDR,
    MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB211_ADDR,
    MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB212_ADDR,
    MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB213_ADDR,
    MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB214_ADDR },

  { MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB210_ADDR,
    MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB211_ADDR,
    MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB212_ADDR,
    MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB213_ADDR,
    MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB214_ADDR },

  { MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB210_ADDR,
    MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB211_ADDR,
    MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB212_ADDR,
    MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB213_ADDR,
    MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB214_ADDR },

  { MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB210_ADDR,
    MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB211_ADDR,
    MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB212_ADDR,
    MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB213_ADDR,
    MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB214_ADDR },

  { MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB210_ADDR,
    MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB211_ADDR,
    MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB212_ADDR,
    MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB213_ADDR,
    MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB214_ADDR },

  { MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB210_ADDR,
    MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB211_ADDR,
    MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB212_ADDR,
    MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB213_ADDR,
    MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB214_ADDR },

  { MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB210_ADDR,
    MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB211_ADDR,
    MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB212_ADDR,
    MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB213_ADDR,
    MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB214_ADDR },

  { MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB210_ADDR,
    MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB211_ADDR,
    MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB212_ADDR,
    MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB213_ADDR,
    MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB214_ADDR },

  { MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB210_ADDR,
    MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB211_ADDR,
    MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB212_ADDR,
    MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB213_ADDR,
    MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB214_ADDR },

  { MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB210_ADDR,
    MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB211_ADDR,
    MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB212_ADDR,
    MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB213_ADDR,
    MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB214_ADDR },

  { MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB210_ADDR,
    MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB211_ADDR,
    MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB212_ADDR,
    MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB213_ADDR,
    MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB214_ADDR },

  { MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB210_ADDR,
    MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB211_ADDR,
    MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB212_ADDR,
    MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB213_ADDR,
    MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB214_ADDR },

  { MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB210_ADDR,
    MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB211_ADDR,
    MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB212_ADDR,
    MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB213_ADDR,
    MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB214_ADDR }
};

// EDGE18: pelna mapa filtrow wykonawczych TUNING.
// Kolejnosc odpowiada autoEqCorrectionNoiseIndex[]:
// 75, 100, 135, ... 10000, 13500 Hz.
static const uint16_t autoEqCorrectionFilterCoeffAddr[AUTOEQ_CORRECTION_BAND_COUNT][5] = {
  { MOD_MIDFILTER1_48_ALG0_EQS300MULTISPHWSLEWP1ALG3TARGB210_ADDR,
    MOD_MIDFILTER1_48_ALG0_EQS300MULTISPHWSLEWP1ALG3TARGB211_ADDR,
    MOD_MIDFILTER1_48_ALG0_EQS300MULTISPHWSLEWP1ALG3TARGB212_ADDR,
    MOD_MIDFILTER1_48_ALG0_EQS300MULTISPHWSLEWP1ALG3TARGB213_ADDR,
    MOD_MIDFILTER1_48_ALG0_EQS300MULTISPHWSLEWP1ALG3TARGB214_ADDR },

  { MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB210_ADDR,
    MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB211_ADDR,
    MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB212_ADDR,
    MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB213_ADDR,
    MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB214_ADDR },

  { MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB210_ADDR,
    MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB211_ADDR,
    MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB212_ADDR,
    MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB213_ADDR,
    MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB214_ADDR },

  { MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB210_ADDR,
    MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB211_ADDR,
    MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB212_ADDR,
    MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB213_ADDR,
    MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB214_ADDR },

  { MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB210_ADDR,
    MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB211_ADDR,
    MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB212_ADDR,
    MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB213_ADDR,
    MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB214_ADDR },

  { MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB210_ADDR,
    MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB211_ADDR,
    MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB212_ADDR,
    MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB213_ADDR,
    MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB214_ADDR },

  { MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB210_ADDR,
    MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB211_ADDR,
    MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB212_ADDR,
    MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB213_ADDR,
    MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB214_ADDR },

  { MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB210_ADDR,
    MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB211_ADDR,
    MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB212_ADDR,
    MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB213_ADDR,
    MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB214_ADDR },

  { MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB210_ADDR,
    MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB211_ADDR,
    MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB212_ADDR,
    MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB213_ADDR,
    MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG11TARGB214_ADDR },

  { MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB210_ADDR,
    MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB211_ADDR,
    MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB212_ADDR,
    MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB213_ADDR,
    MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG12TARGB214_ADDR },

  { MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB210_ADDR,
    MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB211_ADDR,
    MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB212_ADDR,
    MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB213_ADDR,
    MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB214_ADDR },

  { MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB210_ADDR,
    MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB211_ADDR,
    MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB212_ADDR,
    MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB213_ADDR,
    MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB214_ADDR },

  { MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB210_ADDR,
    MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB211_ADDR,
    MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB212_ADDR,
    MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB213_ADDR,
    MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB214_ADDR },

  { MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB210_ADDR,
    MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB211_ADDR,
    MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB212_ADDR,
    MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB213_ADDR,
    MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB214_ADDR },

  { MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB210_ADDR,
    MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB211_ADDR,
    MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB212_ADDR,
    MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB213_ADDR,
    MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB214_ADDR },

  { MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB210_ADDR,
    MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB211_ADDR,
    MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB212_ADDR,
    MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB213_ADDR,
    MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB214_ADDR },

  { MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB210_ADDR,
    MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB211_ADDR,
    MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB212_ADDR,
    MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB213_ADDR,
    MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB214_ADDR },

  { MOD_MIDFILTER1_65_ALG0_EQS300MULTISPHWSLEWP1ALG20TARGB210_ADDR,
    MOD_MIDFILTER1_65_ALG0_EQS300MULTISPHWSLEWP1ALG20TARGB211_ADDR,
    MOD_MIDFILTER1_65_ALG0_EQS300MULTISPHWSLEWP1ALG20TARGB212_ADDR,
    MOD_MIDFILTER1_65_ALG0_EQS300MULTISPHWSLEWP1ALG20TARGB213_ADDR,
    MOD_MIDFILTER1_65_ALG0_EQS300MULTISPHWSLEWP1ALG20TARGB214_ADDR }
};


// Tuning2_XLR sumuje oba banki EQ przed wyborem wyjscia L/R.
// Kazda korekcja/reset/BEST musi obejmowac obie galezie.
static const uint16_t autoEqParallelFilterCoeffAddr[AUTOEQ_CORRECTION_BAND_COUNT][5] = {
  { MOD_MIDFILTER1_66_ALG0_EQS300MULTISPHWSLEWP1ALG1TARGB210_ADDR, MOD_MIDFILTER1_66_ALG0_EQS300MULTISPHWSLEWP1ALG1TARGB211_ADDR, MOD_MIDFILTER1_66_ALG0_EQS300MULTISPHWSLEWP1ALG1TARGB212_ADDR, MOD_MIDFILTER1_66_ALG0_EQS300MULTISPHWSLEWP1ALG1TARGB213_ADDR, MOD_MIDFILTER1_66_ALG0_EQS300MULTISPHWSLEWP1ALG1TARGB214_ADDR },
  { MOD_MIDFILTER1_67_ALG0_EQS300MULTISPHWSLEWP1ALG2TARGB210_ADDR, MOD_MIDFILTER1_67_ALG0_EQS300MULTISPHWSLEWP1ALG2TARGB211_ADDR, MOD_MIDFILTER1_67_ALG0_EQS300MULTISPHWSLEWP1ALG2TARGB212_ADDR, MOD_MIDFILTER1_67_ALG0_EQS300MULTISPHWSLEWP1ALG2TARGB213_ADDR, MOD_MIDFILTER1_67_ALG0_EQS300MULTISPHWSLEWP1ALG2TARGB214_ADDR },
  { MOD_MIDFILTER1_68_ALG0_EQS300MULTISPHWSLEWP1ALG21TARGB210_ADDR, MOD_MIDFILTER1_68_ALG0_EQS300MULTISPHWSLEWP1ALG21TARGB211_ADDR, MOD_MIDFILTER1_68_ALG0_EQS300MULTISPHWSLEWP1ALG21TARGB212_ADDR, MOD_MIDFILTER1_68_ALG0_EQS300MULTISPHWSLEWP1ALG21TARGB213_ADDR, MOD_MIDFILTER1_68_ALG0_EQS300MULTISPHWSLEWP1ALG21TARGB214_ADDR },
  { MOD_MIDFILTER1_69_ALG0_EQS300MULTISPHWSLEWP1ALG22TARGB210_ADDR, MOD_MIDFILTER1_69_ALG0_EQS300MULTISPHWSLEWP1ALG22TARGB211_ADDR, MOD_MIDFILTER1_69_ALG0_EQS300MULTISPHWSLEWP1ALG22TARGB212_ADDR, MOD_MIDFILTER1_69_ALG0_EQS300MULTISPHWSLEWP1ALG22TARGB213_ADDR, MOD_MIDFILTER1_69_ALG0_EQS300MULTISPHWSLEWP1ALG22TARGB214_ADDR },
  { MOD_MIDFILTER1_70_ALG0_EQS300MULTISPHWSLEWP1ALG23TARGB210_ADDR, MOD_MIDFILTER1_70_ALG0_EQS300MULTISPHWSLEWP1ALG23TARGB211_ADDR, MOD_MIDFILTER1_70_ALG0_EQS300MULTISPHWSLEWP1ALG23TARGB212_ADDR, MOD_MIDFILTER1_70_ALG0_EQS300MULTISPHWSLEWP1ALG23TARGB213_ADDR, MOD_MIDFILTER1_70_ALG0_EQS300MULTISPHWSLEWP1ALG23TARGB214_ADDR },
  { MOD_MIDFILTER1_71_ALG0_EQS300MULTISPHWSLEWP1ALG24TARGB210_ADDR, MOD_MIDFILTER1_71_ALG0_EQS300MULTISPHWSLEWP1ALG24TARGB211_ADDR, MOD_MIDFILTER1_71_ALG0_EQS300MULTISPHWSLEWP1ALG24TARGB212_ADDR, MOD_MIDFILTER1_71_ALG0_EQS300MULTISPHWSLEWP1ALG24TARGB213_ADDR, MOD_MIDFILTER1_71_ALG0_EQS300MULTISPHWSLEWP1ALG24TARGB214_ADDR },
  { MOD_MIDFILTER1_72_ALG0_EQS300MULTISPHWSLEWP1ALG25TARGB210_ADDR, MOD_MIDFILTER1_72_ALG0_EQS300MULTISPHWSLEWP1ALG25TARGB211_ADDR, MOD_MIDFILTER1_72_ALG0_EQS300MULTISPHWSLEWP1ALG25TARGB212_ADDR, MOD_MIDFILTER1_72_ALG0_EQS300MULTISPHWSLEWP1ALG25TARGB213_ADDR, MOD_MIDFILTER1_72_ALG0_EQS300MULTISPHWSLEWP1ALG25TARGB214_ADDR },
  { MOD_MIDFILTER1_73_ALG0_EQS300MULTISPHWSLEWP1ALG26TARGB210_ADDR, MOD_MIDFILTER1_73_ALG0_EQS300MULTISPHWSLEWP1ALG26TARGB211_ADDR, MOD_MIDFILTER1_73_ALG0_EQS300MULTISPHWSLEWP1ALG26TARGB212_ADDR, MOD_MIDFILTER1_73_ALG0_EQS300MULTISPHWSLEWP1ALG26TARGB213_ADDR, MOD_MIDFILTER1_73_ALG0_EQS300MULTISPHWSLEWP1ALG26TARGB214_ADDR },
  { MOD_MIDFILTER1_74_ALG0_EQS300MULTISPHWSLEWP1ALG27TARGB210_ADDR, MOD_MIDFILTER1_74_ALG0_EQS300MULTISPHWSLEWP1ALG27TARGB211_ADDR, MOD_MIDFILTER1_74_ALG0_EQS300MULTISPHWSLEWP1ALG27TARGB212_ADDR, MOD_MIDFILTER1_74_ALG0_EQS300MULTISPHWSLEWP1ALG27TARGB213_ADDR, MOD_MIDFILTER1_74_ALG0_EQS300MULTISPHWSLEWP1ALG27TARGB214_ADDR },
  { MOD_MIDFILTER1_75_ALG0_EQS300MULTISPHWSLEWP1ALG28TARGB210_ADDR, MOD_MIDFILTER1_75_ALG0_EQS300MULTISPHWSLEWP1ALG28TARGB211_ADDR, MOD_MIDFILTER1_75_ALG0_EQS300MULTISPHWSLEWP1ALG28TARGB212_ADDR, MOD_MIDFILTER1_75_ALG0_EQS300MULTISPHWSLEWP1ALG28TARGB213_ADDR, MOD_MIDFILTER1_75_ALG0_EQS300MULTISPHWSLEWP1ALG28TARGB214_ADDR },
  { MOD_MIDFILTER1_76_ALG0_EQS300MULTISPHWSLEWP1ALG29TARGB210_ADDR, MOD_MIDFILTER1_76_ALG0_EQS300MULTISPHWSLEWP1ALG29TARGB211_ADDR, MOD_MIDFILTER1_76_ALG0_EQS300MULTISPHWSLEWP1ALG29TARGB212_ADDR, MOD_MIDFILTER1_76_ALG0_EQS300MULTISPHWSLEWP1ALG29TARGB213_ADDR, MOD_MIDFILTER1_76_ALG0_EQS300MULTISPHWSLEWP1ALG29TARGB214_ADDR },
  { MOD_MIDFILTER1_77_ALG0_EQS300MULTISPHWSLEWP1ALG30TARGB210_ADDR, MOD_MIDFILTER1_77_ALG0_EQS300MULTISPHWSLEWP1ALG30TARGB211_ADDR, MOD_MIDFILTER1_77_ALG0_EQS300MULTISPHWSLEWP1ALG30TARGB212_ADDR, MOD_MIDFILTER1_77_ALG0_EQS300MULTISPHWSLEWP1ALG30TARGB213_ADDR, MOD_MIDFILTER1_77_ALG0_EQS300MULTISPHWSLEWP1ALG30TARGB214_ADDR },
  { MOD_MIDFILTER1_78_ALG0_EQS300MULTISPHWSLEWP1ALG31TARGB210_ADDR, MOD_MIDFILTER1_78_ALG0_EQS300MULTISPHWSLEWP1ALG31TARGB211_ADDR, MOD_MIDFILTER1_78_ALG0_EQS300MULTISPHWSLEWP1ALG31TARGB212_ADDR, MOD_MIDFILTER1_78_ALG0_EQS300MULTISPHWSLEWP1ALG31TARGB213_ADDR, MOD_MIDFILTER1_78_ALG0_EQS300MULTISPHWSLEWP1ALG31TARGB214_ADDR },
  { MOD_MIDFILTER1_79_ALG0_EQS300MULTISPHWSLEWP1ALG32TARGB210_ADDR, MOD_MIDFILTER1_79_ALG0_EQS300MULTISPHWSLEWP1ALG32TARGB211_ADDR, MOD_MIDFILTER1_79_ALG0_EQS300MULTISPHWSLEWP1ALG32TARGB212_ADDR, MOD_MIDFILTER1_79_ALG0_EQS300MULTISPHWSLEWP1ALG32TARGB213_ADDR, MOD_MIDFILTER1_79_ALG0_EQS300MULTISPHWSLEWP1ALG32TARGB214_ADDR },
  { MOD_MIDFILTER1_80_ALG0_EQS300MULTISPHWSLEWP1ALG33TARGB210_ADDR, MOD_MIDFILTER1_80_ALG0_EQS300MULTISPHWSLEWP1ALG33TARGB211_ADDR, MOD_MIDFILTER1_80_ALG0_EQS300MULTISPHWSLEWP1ALG33TARGB212_ADDR, MOD_MIDFILTER1_80_ALG0_EQS300MULTISPHWSLEWP1ALG33TARGB213_ADDR, MOD_MIDFILTER1_80_ALG0_EQS300MULTISPHWSLEWP1ALG33TARGB214_ADDR },
  { MOD_MIDFILTER1_81_ALG0_EQS300MULTISPHWSLEWP1ALG34TARGB210_ADDR, MOD_MIDFILTER1_81_ALG0_EQS300MULTISPHWSLEWP1ALG34TARGB211_ADDR, MOD_MIDFILTER1_81_ALG0_EQS300MULTISPHWSLEWP1ALG34TARGB212_ADDR, MOD_MIDFILTER1_81_ALG0_EQS300MULTISPHWSLEWP1ALG34TARGB213_ADDR, MOD_MIDFILTER1_81_ALG0_EQS300MULTISPHWSLEWP1ALG34TARGB214_ADDR },
  { MOD_MIDFILTER1_82_ALG0_EQS300MULTISPHWSLEWP1ALG35TARGB210_ADDR, MOD_MIDFILTER1_82_ALG0_EQS300MULTISPHWSLEWP1ALG35TARGB211_ADDR, MOD_MIDFILTER1_82_ALG0_EQS300MULTISPHWSLEWP1ALG35TARGB212_ADDR, MOD_MIDFILTER1_82_ALG0_EQS300MULTISPHWSLEWP1ALG35TARGB213_ADDR, MOD_MIDFILTER1_82_ALG0_EQS300MULTISPHWSLEWP1ALG35TARGB214_ADDR },
  { MOD_MIDFILTER1_83_ALG0_EQS300MULTISPHWSLEWP1ALG36TARGB210_ADDR, MOD_MIDFILTER1_83_ALG0_EQS300MULTISPHWSLEWP1ALG36TARGB211_ADDR, MOD_MIDFILTER1_83_ALG0_EQS300MULTISPHWSLEWP1ALG36TARGB212_ADDR, MOD_MIDFILTER1_83_ALG0_EQS300MULTISPHWSLEWP1ALG36TARGB213_ADDR, MOD_MIDFILTER1_83_ALG0_EQS300MULTISPHWSLEWP1ALG36TARGB214_ADDR }
};

static const uint16_t noiseTotalAddr =
  MOD_READBACK1_20_READBACKALGNEWSIGMA30019VALUE_ADDR;
static float noiseSum[NOISE_BANDS];
static float noiseFloor[NOISE_BANDS];
// true = wartosc noiseFloor[i] jest konserwatywnym GORNYM ograniczeniem tla,
// bo nawet po autorange ReadBack pozostawal zerowy. SNR liczony z takiego tla
// jest wtedy dolnym (bezpiecznym) ograniczeniem rzeczywistego SNR.
static bool autoTuneBandNoiseFloorUpperBound[NOISE_BANDS];

static bool autoTuneNoiseFloorAutorangeActive = false;
static bool autoTuneNoiseFloorAutorangeAttempted = false;
static float autoTuneNoiseFloorAutorangeOriginalGain[NOISE_BANDS];
static float autoTuneNoiseFloorAutorangeSum[NOISE_BANDS];
static uint16_t autoTuneNoiseFloorAutorangeSamples = 0;
static float autoTuneNoiseFloorAutorangeScaleApplied = 1.0f;
static uint32_t autoTuneNoiseFloorAutorangeStartMs = 0;
static uint32_t autoTuneNoiseFloorAutorangeLastSampleMs = 0;

static float noiseTotalSum = 0.0f;
static float noiseTotal = 0.0f;
// Surowe próbki TOTAL z pełnych, poprawnych cykli pomiarowych.
// Używane do średniej obciętej, żeby pojedynczy skok szumu nie ustalał błędnego targetu.
static float noiseTotalSamplesRaw[BAND_MEASURE_MAX_SAMPLES];

static bool noiseFloorValid = false;
static float noiseTotalDb = -120.0f;
static float targetNoiseDb = -120.0f;

// Dobor poziomu przed rozpoczeciem licznika 180 s.
static float autoTuneNominalTargetNoiseDb = -120.0f;
static bool autoTuneLevelSelectionActive = false;
static bool autoTuneLowNoiseTrialActive = false;

// KROK 7: wspolny docelowy poziom testu dla L, R i L+R.
// Pomiar tla dla R oraz L+R nadal jest wykonywany i logowany, ale sam target
// nie jest liczony od nowa z ich tla, tylko jest taki sam jak target ustalony dla L.
static bool autoTuneLeftTargetNoiseValid = false;
static float autoTuneLeftTargetNoiseDb = -120.0f;
static float autoTuneLeftNoiseTotalDb = -120.0f;

static uint16_t noiseSamples = 0;
static uint32_t backgroundStartMs = 0;
static uint32_t lastSampleMs = 0;

static uint32_t micConfirmStartMs = 0;
static char selectedMicName[16] = "";

static bool autoTuneIsEdgeNoiseIndex(uint8_t noiseIndex)
{
  return (noiseIndex == 0 || noiseIndex == 17);
}

static bool autoTuneEdgeCorrectionSessionEnabled()
{
  if (!AUTOEQ_EDGE18_ENABLE) return false;

  // Na tym etapie EDGE ma zdefiniowany cel tylko dla FLAT.
  if (selectedTargetCurve != AUTOTUNE_TARGET_FLAT) return false;

  // Zakres 75...13500 dopuszczamy tylko dla mikrofonu zewnetrznego.
  return (strcmp(selectedMicName, "MIC_OUTSIDE") == 0);
}

static bool autoTuneBandIsCorrectionActive(uint8_t noiseIndex)
{
  if (noiseIndex >= NOISE_BANDS) return false;
  if (noiseBandIsWork[noiseIndex]) return true;
  return autoTuneIsEdgeNoiseIndex(noiseIndex) && autoTuneEdgeCorrectionSessionEnabled();
}

static uint32_t rampSettleStartMs = 0;
static uint32_t rampMeasureStartMs = 0;
static uint32_t lastRampSampleMs = 0;

static float rampGain = 0.0f;
static uint8_t rampStep = 0;
static float rampTotalSum = 0.0f;
static float rampTotal = 0.0f;
static float rampTotalDb = -120.0f;
static uint16_t rampSamples = 0;
static float rampTotalSamplesRaw[BAND_MEASURE_MAX_SAMPLES];

// Najlepsza reakcja mikrofonu podczas rampy.
// Nie wolno konczyc procesu po jednym slabym odczycie.
static float rampBestMicResponseDb = -120.0f;

// Wynik pierwszego pomiaru pasm po rampie.
// Na razie zapisujemy kanal aktualnie strojony, czyli LEFT.
static float measuredBandSum[NOISE_BANDS];
static float measuredBandValue[NOISE_BANDS];
static float measuredBandDb[NOISE_BANDS];          // RAW - do SNR / LOW_LEVEL
static float measuredBandAnalysisDb[NOISE_BANDS];  // CAL = RAW + WNORM - do strojenia

// Punkt M: diagnostyka wiarygodnosci kazdego pasma.
// noiseFloorDb = tlo tego konkretnego pasma.
// Dla floorType=MEASURED bandSnrDb jest rzeczywistym SNR.
// Dla floorType=UPPER_BOUND bandSnrDb jest DOLNA GRANICA rzeczywistego SNR
// (rzeczywiste tlo jest nizsze od zapisanej wartosci granicznej).
enum AutoTuneBandSnrState : uint8_t
{
  AUTOEQ_SNR_UNKNOWN = 0,
  AUTOEQ_SNR_VALID,
  AUTOEQ_SNR_LOW,
  AUTOEQ_SNR_UNCERTAIN
};

static float autoTuneBandNoiseFloorDb[NOISE_BANDS];
static float autoTuneBandSnrDb[NOISE_BANDS];
static bool autoTuneBandSnrReliable[NOISE_BANDS];
static AutoTuneBandSnrState autoTuneBandSnrState[NOISE_BANDS];

// Bufory probek STEP4 jak w logice Teensy.
// Zamiast liczyc prosta srednia ze wszystkiego, na koncu sortujemy probki
// i odrzucamy 2 najnizsze oraz 2 najwyzsze.
static float measuredBandSamplesRaw[NOISE_BANDS][BAND_MEASURE_MAX_SAMPLES];
static float measuredTotalSamplesRaw[BAND_MEASURE_MAX_SAMPLES];

static float measuredTotalSum = 0.0f;
static float measuredTotalValue = 0.0f;
static float measuredTotalDb = -120.0f;

// Wynik nastepnego etapu po STEP 4.
// Liczony wedlug logiki starego Teensy.
static float autoTuneReferenceLevelDb = -120.0f;

// STEP 6 - bledy pasm wzgledem Reference Level.
// error dodatni = pasmo jest za cicho i bedzie wymagalo podbicia.
// error ujemny = pasmo jest za glosno i bedzie wymagalo sciszenia.
static float autoTuneBandErrorDb[NOISE_BANDS];

// Diagnostyka EDGE18. Nie steruje TARGET_MUSIC/BEST.
// avg/max18 liczymy tylko informacyjnie dla aktywnych i wiarygodnych pasm
// korekcyjnych; CORE 16 nadal pozostaje jedynym kryterium algorytmu.
static float autoTuneAvgAbsError18Db = 0.0f;
static float autoTuneMaxAbsError18Db = 0.0f;
static uint8_t autoTuneValidCorrectionBandCount = 0;
// Punkt B: wspolna maska wiarygodnych pasm dla Reference Level i oceny bledu.
static bool autoTuneAnalysisBandValid[NOISE_BANDS];
static uint8_t autoTuneAnalysisValidWorkBandCount = 0;
// Statystyki bledu - potrzebne do porownania przed/po korekcji.
static float autoTuneMaxAbsErrorDb = 0.0f;
static float autoTuneAvgAbsErrorDb = 0.0f;

static float autoTuneBeforeMaxAbsErrorDb = 0.0f;
static float autoTuneBeforeAvgAbsErrorDb = 0.0f;
static bool autoTuneBeforeErrorSaved = false;

// Pierwszy wynik po ustawieniu poziomu szumu, przed pierwsza korekcja.
// Sluzy do ludzkiego podsumowania: jak bylo na poczatku i jak jest po strojeniu.
static float autoTuneInitialMaxAbsErrorDb = 0.0f;
static float autoTuneInitialAvgAbsErrorDb = 0.0f;
static bool autoTuneInitialErrorSaved = false;

// Liczniki diagnostyczne dla 185 Hz.
// Pomagaja sprawdzic, czy 185 Hz jest martwe caly czas, czy tylko zdarzaja sie pojedyncze bledne pomiary.
static uint16_t autoTune185OkMeasureCount = 0;
static uint16_t autoTune185InvalidMeasureCount = 0;
static uint16_t autoTune185TotalMeasureCount = 0;
static float autoTune185LastDb = -120.0f;

// STEP 9 - ponowny pomiar po zapisaniu filtrow EQ.
static bool autoTuneStep9Mode = false;
static bool autoTuneStep9Requested = false;

// Pomiar po rollbacku jest specjalnym przypadkiem.
// Po nim NIE konczymy strojenia i NIE oceniamy wyniku jako STEP9.
// Traktujemy go jako nowy punkt startowy do kolejnej, ostrozniejszej korekcji.
static bool autoTuneRollbackResumeMeasureMode = false;

// FINAL VERIFY po przywroceniu snapshotu BEST.
// Jezeli konczymy kanal w stanie innym niz BEST, najpierw odtwarzamy BEST,
// a potem wykonujemy jeszcze jeden rzeczywisty pomiar. Dopiero ten pomiar
// jest raportowany jako wynik koncowy.
static bool autoTuneFinalVerifyMeasureMode = false;
static bool autoTuneFinalVerifyCompletedForChannel = false;
// Docelowy FINAL VERIFY: jeden pomiar 6 s (nominalnie ok. 60 probek).
// Na jego podstawie zapada ostateczna decyzja, czy wynik spelnia TARGET_MUSIC.
static const uint32_t AUTOEQ_FINAL_VERIFY_TIME_MS = 6000UL;
static char autoTunePendingFinishReason[64] = {0};

// STEP 7 - proponowane gainy EQ po pierwszym ruchu.
// Od STEP10 wartosci sa liczone narastajaco: aktualny gain + kolejna korekcja.
static float autoTuneProposedEqGainDb[NOISE_BANDS];
static float autoTuneCurrentEqGainDb[NOISE_BANDS];

// Najlepszy snapshot aktualnego kanału.
// Na razie trzymamy go w RAM ESP32. Później ten zestaw będzie przekazywany
// do programu MIXER / EQ20 i zapisywany w pamięci trwałej.
static float autoTuneBestEqGainDb[NOISE_BANDS];
// Dodatkowe dane tylko do czytelnego podsumowania koncowego.
// Nie wplywaja na algorytm korekcji - sa kopia pomiaru z najlepszego snapshotu.
static float autoTuneBestBandErrorDb[NOISE_BANDS];
static float autoTuneBestMeasuredBandDb[NOISE_BANDS];
static float autoTuneBestBandGainDb[NOISE_BANDS];
static float autoTuneBestReferenceLevelDb = -120.0f;
static float autoTuneBestMeasuredTotalDb = -120.0f;
static float autoTuneBestTargetNoiseDb = -120.0f;
static float autoTuneBestNoiseTotalDb = -120.0f;
static float autoTuneBestRampGain = 0.0f;
static float autoTuneBestRampTotalDb = -120.0f;
static float autoTuneBestAvgAbsErrorDb = 999.0f;
static float autoTuneBestMaxAbsErrorDb = 999.0f;
static uint8_t autoTuneBestIteration = 0;
static uint8_t autoTuneConsecutiveWorseCount = 0;
static uint8_t autoTuneIterationsWithoutBestImprovement = 0;
static bool autoTuneBestSnapshotValid = false;

// START_FALLBACK: zachowuje stan poczatkowy EQ=0, ale NIE uczestniczy
// w normalnym wyborze BEST ani w rollbacku podczas optymalizacji.
// Dzieki temu pierwsze naturalne przejscie (czasem chwilowo z gorszym MAX)
// nie jest cofane do FLAT. Fallback moze zostac uzyty tylko awaryjnie,
// gdy kanal konczy sie bez zadnego zwyklego snapshotu BEST.
static float autoTuneStartFallbackEqGainDb[NOISE_BANDS];
static float autoTuneStartFallbackBandErrorDb[NOISE_BANDS];
static float autoTuneStartFallbackMeasuredBandDb[NOISE_BANDS];
static float autoTuneStartFallbackBandGainDb[NOISE_BANDS];
static float autoTuneStartFallbackReferenceLevelDb = -120.0f;
static float autoTuneStartFallbackMeasuredTotalDb = -120.0f;
static float autoTuneStartFallbackTargetNoiseDb = -120.0f;
static float autoTuneStartFallbackNoiseTotalDb = -120.0f;
static float autoTuneStartFallbackRampGain = 0.0f;
static float autoTuneStartFallbackRampTotalDb = -120.0f;
static float autoTuneStartFallbackAvgAbsErrorDb = 999.0f;
static float autoTuneStartFallbackMaxAbsErrorDb = 999.0f;
static bool autoTuneStartFallbackValid = false;

// Liczba rollbackow oraz aktualna agresywnosc kolejnych korekcji.
// 1.0 = normalny krok. Po rollbacku wartosc maleje, np. 0.50, 0.25.
static uint8_t autoTuneRollbackCount = 0;
static float autoTuneCorrectionStepScale = 1.0f;

// true od chwili, gdy po osiagnieciu celu podstawowego (AVG<=1.3 / MAX<=2.5)
// decydujemy sie wykorzystac pozostaly czas na lagodne dopracowanie wyniku.
// W tym trybie krok korekcji pozostaje ograniczony do ULTRA FINE (0.5 dB),
// nawet jesli pojedynczy pomiar chwilowo wyjdzie odrobine ponad AVG=1.3 dB.
static bool autoTuneExtendedFineTuneActive = false;

// Aktywny dopiero po POTWIERDZONYM (6 s) TARGET_MUSIC.
// To rozroznia MAX PRIORITY FINE od dotychczasowego lagodnego resume
// po nieudanym FINAL VERIFY.
static bool autoTuneMaxPriorityFineActive = false;
static bool autoTuneMaxPriorityBandMask[NOISE_BANDS];

static uint32_t autoTuneChannelStartMs = 0;
// Punkt N: licznik lokalnych powtorek STEP4 z powodu zbyt malej liczby probek.
static uint8_t bandSampleCountRetryCount = 0;

static bool autoTuneBandSampleCountIsValid(uint16_t count)
{
  return count >= BAND_MEASURE_MIN_VALID_SAMPLES;
}

static bool autoTuneLowSampleRetryAvailable(uint8_t retriesAlreadyUsed)
{
  return retriesAlreadyUsed < BAND_SAMPLE_COUNT_RETRY_MAX;
}

static bool autoTuneElapsedLimitReached(uint32_t elapsedMs)
{
  return elapsedMs >= AUTOEQ_MAX_TUNING_TIME_MS;
}

static bool autoTuneBandCanBeCorrected[NOISE_BANDS];

// Licznik powtarzajacych sie podejrzen lokalnego nulla dla kazdego pasma.
// 0 = brak podejrzenia.
// 1-2 = ograniczamy podbicie do +0.5 dB.
// >=3 = zamrazamy dalsze podbijanie tego pasma, ale nadal wolno je sciszac.
static uint8_t autoTuneLocalNullHitCount[NOISE_BANDS];

static uint8_t autoTuneStep7SkippedBands = 0;
static uint8_t autoTuneStep7CorrectedBands = 0;
static uint8_t autoTuneSkippedBandRetryCount = 0;
static bool autoTuneRepeatBandMeasureRequested = false;

static uint16_t measuredBandSamples = 0;
static uint32_t bandMeasureStartMs = 0;
static uint32_t lastBandMeasureSampleMs = 0;
static uint8_t bandMeasureRetryCount = 0;

// Licznik pomiarow pasm w jednej sesji AutoEQ.
// To nie jest liczba korekcji EQ, tylko liczba zakonczonych pomiarow STEP4/STEP9/rollback.
// Pomaga ocenic, ile razy algorytm realnie mierzyl pasmo po rampie, zapisie EQ lub rollbacku.
static uint16_t autoTuneCompletedBandMeasureCount = 0;
static uint32_t autoTuneTotalValidBandSamples = 0;

static float autoTuneLinToDb(float v)
{
  if (v <= 0.000000000001f)
    return -120.0f;

  return 10.0f * log10f(v);
}

// Punkt M: prawdziwy SNR dla wartosci mocy.
// measuredPower zawiera sygnal testowy + tlo. Po odjeciu tla zostaje
// oszacowana moc sygnalu testowego w danym pasmie.
static float autoTuneComputeBandSnrDb(float measuredPower, float backgroundPower)
{
  const float eps = 0.000000000001f;

  if (!isfinite(measuredPower) || measuredPower <= eps)
  {
    return -120.0f;
  }

  if (!isfinite(backgroundPower) || backgroundPower <= eps)
  {
    // Po wdrozeniu autorange normalna sesja nie powinna juz tu trafic.
    // Brak tla nie moze byc interpretowany jako automatyczne 60 dB SNR.
    return -120.0f;
  }

  const float signalPower = measuredPower - backgroundPower;
  if (!isfinite(signalPower) || signalPower <= eps)
  {
    return -120.0f;
  }

  float snrDb = 10.0f * log10f(signalPower / backgroundPower);
  if (!isfinite(snrDb))
  {
    return -120.0f;
  }

  if (snrDb > AUTOEQ_SNR_MAX_REPORT_DB)
  {
    snrDb = AUTOEQ_SNR_MAX_REPORT_DB;
  }

  return snrDb;
}

static void autoTuneUpdateBandSnr(uint8_t bandIndex)
{
  if (bandIndex >= NOISE_BANDS)
  {
    return;
  }

  autoTuneBandNoiseFloorDb[bandIndex] = autoTuneLinToDb(noiseFloor[bandIndex]);

  if (!noiseFloorValid)
  {
    // Tryb awaryjny / testy deterministyczne: zachowujemy stara logike
    // poziomu absolutnego i nie blokujemy pasma samym brakiem tla.
    autoTuneBandSnrDb[bandIndex] = AUTOEQ_SNR_MAX_REPORT_DB;
    autoTuneBandSnrReliable[bandIndex] = true;
    autoTuneBandSnrState[bandIndex] = AUTOEQ_SNR_VALID;
    return;
  }

  autoTuneBandSnrDb[bandIndex] = autoTuneComputeBandSnrDb(
                                      measuredBandValue[bandIndex],
                                      noiseFloor[bandIndex]);

  if (autoTuneBandNoiseFloorUpperBound[bandIndex])
  {
    // noiseFloor[] jest GORNA granica tla, wiec obliczony SNR jest
    // DOLNA granica rzeczywistego SNR.
    // Jesli nawet dolna granica przekracza prog - pasmo jest na pewno wiarygodne.
    // Jesli nie - NIE wolno nazywac go LOW_SNR, bo prawdziwy SNR moze byc wyzszy.
    if (autoTuneBandSnrDb[bandIndex] >= AUTOEQ_MIN_VALID_SNR_DB)
    {
      autoTuneBandSnrReliable[bandIndex] = true;
      autoTuneBandSnrState[bandIndex] = AUTOEQ_SNR_VALID;
    }
    else
    {
      autoTuneBandSnrReliable[bandIndex] = false;
      autoTuneBandSnrState[bandIndex] = AUTOEQ_SNR_UNCERTAIN;
    }
  }
  else
  {
    // Tlo zmierzone rzeczywiscie - tu mozemy rozstrzygnac LOW_SNR/VALID.
    if (autoTuneBandSnrDb[bandIndex] >= AUTOEQ_MIN_VALID_SNR_DB)
    {
      autoTuneBandSnrReliable[bandIndex] = true;
      autoTuneBandSnrState[bandIndex] = AUTOEQ_SNR_VALID;
    }
    else
    {
      autoTuneBandSnrReliable[bandIndex] = false;
      autoTuneBandSnrState[bandIndex] = AUTOEQ_SNR_LOW;
    }
  }
}

static const char* autoTuneBandSnrRelation(uint8_t bandIndex)
{
  if (bandIndex >= NOISE_BANDS) return "=";
  return autoTuneBandNoiseFloorUpperBound[bandIndex] ? ">=" : "=";
}

static bool autoTuneBandPassesBasicReliability(uint8_t bandIndex)
{
  if (bandIndex >= NOISE_BANDS)
  {
    return false;
  }

  if (!isfinite(measuredBandDb[bandIndex]))
  {
    return false;
  }

  if (measuredBandDb[bandIndex] < AUTOEQ_MIN_VALID_FOR_CORRECTION_DB)
  {
    return false;
  }

  // Jesli tlo nie bylo jeszcze mierzone (np. self-test), pozostawiamy
  // zachowanie starego kodu. W normalnym AutoEQ noiseFloorValid jest TRUE.
  if (!noiseFloorValid)
  {
    return true;
  }

  return autoTuneBandSnrReliable[bandIndex];
}

static const char* autoTuneBandReliabilityReason(uint8_t bandIndex)
{
  if (bandIndex >= NOISE_BANDS) return "BAD_INDEX";
  if (!isfinite(measuredBandDb[bandIndex])) return "NONFINITE";
  if (measuredBandDb[bandIndex] < AUTOEQ_MIN_VALID_FOR_CORRECTION_DB) return "LOW_LEVEL";

  if (noiseFloorValid)
  {
    if (autoTuneBandSnrState[bandIndex] == AUTOEQ_SNR_LOW) return "LOW_SNR";
    if (autoTuneBandSnrState[bandIndex] == AUTOEQ_SNR_UNCERTAIN) return "SNR_UNCERTAIN";
    if (autoTuneBandSnrState[bandIndex] == AUTOEQ_SNR_UNKNOWN) return "SNR_UNKNOWN";
  }

  return "VALID";
}

static const char* autoTuneStateName(AutoTuneState s)
{
  switch (s)
  {
    case AUTOTUNE_IDLE:                  return "IDLE";
    case AUTOTUNE_WAIT_MIC:              return "WAIT_MIC";
    case AUTOTUNE_WAIT_OPERATOR_CONFIRM: return "WAIT_OPERATOR_CONFIRM";
    case AUTOTUNE_BACKGROUND_MEASURE:    return "BACKGROUND_MEASURE";
    case AUTOTUNE_NOISE_RAMP_SETTLE:     return "NOISE_RAMP_SETTLE";
    case AUTOTUNE_NOISE_RAMP_MEASURE:    return "NOISE_RAMP_MEASURE";
    case AUTOTUNE_BAND_MEASURE:          return "BAND_MEASURE";
    case AUTOTUNE_BACKGROUND_DONE:       return "BACKGROUND_DONE";
    default:                             return "UNKNOWN";
  }
}

static void autoTuneDebugDumpRuntimeState(const char* label)
{
  const char* tag = label ? label : "STATE";

  Serial.println("========== AUTOTUNE STATE DUMP ==========");
  Serial.print("Label.................... "); Serial.println(tag);
  Serial.print("State.................... "); Serial.println(autoTuneStateName(autoTuneState));
  Serial.print("Running.................. "); Serial.println(autoTuneRunning ? 1 : 0);
  Serial.print("Channel.................. "); Serial.println(autoTuneChannelName());
  Serial.print("RunMode.................. "); Serial.println(autoTuneGetRunModeName());
  Serial.print("TargetCurve.............. "); Serial.println(autoTuneGetTargetCurveName());
  Serial.print("SelectedMic.............. "); Serial.println(selectedMicName[0] ? selectedMicName : "-");
  Serial.print("StopRequested............ "); Serial.println(autoTuneStopRequested ? 1 : 0);
  Serial.print("StoppingNow.............. "); Serial.println(autoTuneStoppingNow ? 1 : 0);
  Serial.print("Step9Mode................ "); Serial.println(autoTuneStep9Mode ? 1 : 0);
  Serial.print("Step9Requested........... "); Serial.println(autoTuneStep9Requested ? 1 : 0);
  Serial.print("RollbackResume........... "); Serial.println(autoTuneRollbackResumeMeasureMode ? 1 : 0);
  Serial.print("RepeatBandMeasure........ "); Serial.println(autoTuneRepeatBandMeasureRequested ? 1 : 0);
  Serial.print("BestSnapshotValid........ "); Serial.println(autoTuneBestSnapshotValid ? 1 : 0);
  Serial.print("RollbackCount............ "); Serial.println(autoTuneRollbackCount);
  Serial.print("ExtendedFineTune......... "); Serial.println(autoTuneExtendedFineTuneActive ? 1 : 0);
  Serial.print("MaxPriorityFine.......... "); Serial.println(autoTuneMaxPriorityFineActive ? 1 : 0);
  Serial.print("ConsecutiveWorse......... "); Serial.println(autoTuneConsecutiveWorseCount);
  Serial.print("IterationsNoImprove...... "); Serial.println(autoTuneIterationsWithoutBestImprovement);
  Serial.print("CorrectionStep........... "); Serial.println(autoTuneCorrectionStepCounter);
  Serial.print("BestIteration............ "); Serial.println(autoTuneBestIteration);
  Serial.print("RampGain................. "); Serial.println(rampGain, 6);
  Serial.print("RampStep................. "); Serial.println(rampStep);
  Serial.print("NoiseSamples............. "); Serial.println(noiseSamples);
  Serial.print("MeasuredBandSamples...... "); Serial.println(measuredBandSamples);
  Serial.print("CompletedBandMeasures.... "); Serial.println(autoTuneCompletedBandMeasureCount);
  Serial.print("BandMeasureRetry......... "); Serial.println(bandMeasureRetryCount);
  Serial.print("SkippedBandRetry......... "); Serial.println(autoTuneSkippedBandRetryCount);
  Serial.print("AvgAbsError.............. "); Serial.println(autoTuneAvgAbsErrorDb, 2);
  Serial.print("MaxAbsError.............. "); Serial.println(autoTuneMaxAbsErrorDb, 2);
  Serial.print("BestAvgAbsError.......... "); Serial.println(autoTuneBestAvgAbsErrorDb, 2);
  Serial.print("BestMaxAbsError.......... "); Serial.println(autoTuneBestMaxAbsErrorDb, 2);
  Serial.println("=========================================");

  autoTuneFileLogf(
    "STATE_DUMP %s: state=%s running=%u ch=%s curve=%s stop=%u stopping=%u step9=%u step9req=%u rollback=%u repeat=%u best=%u rb=%u fine=%u maxFine=%u worse=%u noImprove=%u corrStep=%u bestIter=%u ramp=%.6f rampStep=%u noiseSamples=%u bandSamples=%u completed=%u retry=%u skipRetry=%u avg=%.2f max=%.2f bestAvg=%.2f bestMax=%.2f",
    tag,
    autoTuneStateName(autoTuneState),
    autoTuneRunning ? 1 : 0,
    autoTuneChannelName(),
    autoTuneGetTargetCurveName(),
    autoTuneStopRequested ? 1 : 0,
    autoTuneStoppingNow ? 1 : 0,
    autoTuneStep9Mode ? 1 : 0,
    autoTuneStep9Requested ? 1 : 0,
    autoTuneRollbackResumeMeasureMode ? 1 : 0,
    autoTuneRepeatBandMeasureRequested ? 1 : 0,
    autoTuneBestSnapshotValid ? 1 : 0,
    autoTuneRollbackCount,
    autoTuneExtendedFineTuneActive ? 1 : 0,
    autoTuneMaxPriorityFineActive ? 1 : 0,
    autoTuneConsecutiveWorseCount,
    autoTuneIterationsWithoutBestImprovement,
    autoTuneCorrectionStepCounter,
    autoTuneBestIteration,
    rampGain,
    rampStep,
    noiseSamples,
    measuredBandSamples,
    autoTuneCompletedBandMeasureCount,
    bandMeasureRetryCount,
    autoTuneSkippedBandRetryCount,
    autoTuneAvgAbsErrorDb,
    autoTuneMaxAbsErrorDb,
    autoTuneBestAvgAbsErrorDb,
    autoTuneBestMaxAbsErrorDb
  );
}

// Koniec strojenia nie powinien ucinać szumu nagle.
// Najpierw łagodnie schodzimy Gain1_21 do zera przez ok. 1 s,
// dopiero potem wyłączamy sam generator WNoise.
static const uint8_t AUTOEQ_NOISE_STOP_RAMP_STEPS = 20;
static const uint32_t AUTOEQ_NOISE_STOP_RAMP_DELAY_MS = 50;

// Krótki sygnał sinus Tone1 po zakończeniu AutoEQ.
// WAŻNE:
// Nx1-1_3 ma dwa wejścia. W projekcie TUNING start toru szumu był
// dotąd ustawiany jako Value 1, czyli bajty: 01 00 00 00 | 00 00 00 00.
// Ten stan daje działający tor WNoise.
// Dlatego dla Tone1 trzeba przełączyć mux na stan przeciwny:
// 00 00 00 00 | 01 00 00 00.
// Głośność sygnału końcowego robimy przez Gain1_21: 0 = cisza, 1 = sygnał.
static const uint32_t AUTOEQ_RESULT_TONE_ON_MS = 500;
static const uint32_t AUTOEQ_RESULT_TONE_GAP_MS = 500;

// Sciszenie koncowych sygnalow jakosci pomiaru o -8 dB.
// -8 dB = 10^(-8/20) = 0.398107.
static const float AUTOEQ_RESULT_TONE_GAIN_DB = -8.0f;
static const float AUTOEQ_RESULT_TONE_GAIN = 0.398107f;
// Krótkie rampy na zboczach Tone1 zapobiegają skokowi próbki przy włączeniu/wyłączeniu sinusoidy.
static const uint8_t AUTOEQ_RESULT_TONE_RAMP_STEPS = 8;
static const uint32_t AUTOEQ_RESULT_TONE_RAMP_STEP_MS = 5;
static const uint32_t AUTOEQ_CHANNEL_SWITCH_MUTE_SETTLE_MS = 180;

// Nx1-1_3: Pink Flt1 / W Noise1 / Tone1. Pink pozostaje wylaczony.
static const uint8_t AUTOEQ_NX1_1_3_WNOISE_BYTES[12] = {
  0x00, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00
};

// Nx1-1_3: Pink Flt1 / W Noise1 / Tone1. Pink pozostaje wylaczony.
static const uint8_t AUTOEQ_NX1_1_3_TONE1_BYTES[12] = {
  0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x00, 0x00
};

static const uint8_t AUTOEQ_TONE1_SWITCH_SLEW_BYTES[4] = {
  0x00, 0x00, 0x20, 0x8A
};

static bool autoTuneRampNoiseGainToZeroForStop()
{
  float startGain = rampGain;

  if (startGain < 0.000001f)
  {
    return autoTuneWriteLinear824Quiet(
             MOD_GAIN1_21_ALG0_TARGET_ADDR,
             0.0f,
             "AUTOTUNE_GAIN1_21_ZERO"
           );
  }

  Serial.print("[AUTOTUNE] Lagodne wylaczanie szumu: Gain1_21 ");
  Serial.print(startGain, 6);
  Serial.println(" -> 0.000000  czas ok. 1 s");

  for (uint8_t s = 1; s <= AUTOEQ_NOISE_STOP_RAMP_STEPS; s++)
  {
    float t = (float)s / (float)AUTOEQ_NOISE_STOP_RAMP_STEPS;
    float g = startGain * (1.0f - t);

    if (!autoTuneWriteLinear824Quiet(
          MOD_GAIN1_21_ALG0_TARGET_ADDR,
          g,
          "AUTOTUNE_NOISE_STOP_RAMP"
        ))
    {
      return false;
    }

    if (autoTuneDelayWithStop(AUTOEQ_NOISE_STOP_RAMP_DELAY_MS)) return false;
  }

  return autoTuneWriteLinear824Quiet(
           MOD_GAIN1_21_ALG0_TARGET_ADDR,
           0.0f,
           "AUTOTUNE_GAIN1_21_ZERO"
         );
}

static bool autoTuneStopTestNoise()
{
  Serial.println("[AUTOTUNE] Lagodnie wylaczam generator szumu");

  bool ok = true;

  // Jezeli STOP/ERROR wypadl podczas podwyzszonego zakresu pomiaru tla,
  // najpierw przywracamy Gain1_3...Gain1_20. Nie wolno zostawic DSP na x6.
  if (!autoTuneRestoreNoiseFloorAutorangeGains())
  {
    ok = false;
  }

  if (!autoTuneRampNoiseGainToZeroForStop())
  {
    Serial.println("[AUTOTUNE] WARN: blad rampy wylaczania szumu - wymuszam zero");
    ok = false;

    if (!autoTuneWriteLinear824Quiet(
          MOD_GAIN1_21_ALG0_TARGET_ADDR,
          0.0f,
          "AUTOTUNE_GAIN1_21_FORCE_ZERO"
        ))
    {
      ok = false;
    }
  }

  if (!autoTuneWriteLinear824Quiet(
        MOD_WNOISE1_ENABLENOISE_ADDR,
        0.0f,
        "AUTOTUNE_WNOISE1_OFF"
      ))
  {
    ok = false;
  }

  rampGain = 0.0f;
  return ok;
}

static bool autoTuneSetTone1Switch(bool toneOn, const char* label)
{
  bool ok = true;

  ok = sigma_write_block(
         MOD_NX1_1_3_ALG0_MONOMUXS300SLEW2VOL00_ADDR,
         toneOn ? AUTOEQ_NX1_1_3_TONE1_BYTES : AUTOEQ_NX1_1_3_WNOISE_BYTES,
         sizeof(AUTOEQ_NX1_1_3_WNOISE_BYTES)
       ) && ok;

  ok = sigma_write_block(
         MOD_NX1_1_3_ALG0_SLEW_MODE_ADDR,
         AUTOEQ_TONE1_SWITCH_SLEW_BYTES,
         4
       ) && ok;

  Serial.print("[AUTOTUNE] ");
  Serial.print(label ? label : "TONE1");
  Serial.print(": Nx1-1_3 = ");
  Serial.println(toneOn ? "TONE1" : "WNOISE");

  return ok;
}

static uint8_t autoTuneResultToneCountFromFinalMax(float finalMax)
{
  // Sygnał końcowy oceniamy po MAX, czyli po najgorszym paśmie.
  // 1 sygnał: pełny cel +/-1 dB.
  // 2 sygnały: wynik bardzo blisko celu, do +/-1.5 dB.
  // 3 sygnały: wynik poza zakresem +/-1.5 dB.
  if (finalMax <= AUTOEQ_TARGET_TIGHT_DB)
  {
    return 1;
  }

  if (finalMax <= AUTOEQ_TARGET_MEDIUM_DB)
  {
    return 2;
  }

  return 3;
}

static const char* autoTuneResultToneText(uint8_t count)
{
  if (count == 1) return "cel osiagniety +/-1 dB - 1 sygnal 0.5 s";
  if (count == 2) return "wynik bardzo blisko celu, do +/-1.5 dB - 2 sygnaly 0.5 s";
  return "wynik poza +/-1.5 dB - 3 sygnaly 0.5 s";
}

static bool autoTuneRampResultToneGain(float fromGain, float toGain, const char* label)
{
  if (AUTOEQ_RESULT_TONE_RAMP_STEPS == 0)
  {
    return autoTuneWriteLinear824Quiet(
             MOD_GAIN1_21_ALG0_TARGET_ADDR,
             toGain,
             label
           );
  }

  for (uint8_t s = 1; s <= AUTOEQ_RESULT_TONE_RAMP_STEPS; s++)
  {
    float t = (float)s / (float)AUTOEQ_RESULT_TONE_RAMP_STEPS;
    float g = fromGain + (toGain - fromGain) * t;

    if (!autoTuneWriteLinear824Quiet(
          MOD_GAIN1_21_ALG0_TARGET_ADDR,
          g,
          label
        ))
    {
      return false;
    }

    if (autoTuneDelayWithStop(AUTOEQ_RESULT_TONE_RAMP_STEP_MS)) return false;
  }

  return true;
}

static void autoTunePlayResultTone(uint8_t count)
{
  if (count < 1) count = 1;
  if (count > 3) count = 3;

  Serial.print("[AUTOTUNE] SYGNAL KONCA: ");
  Serial.println(autoTuneResultToneText(count));

  // Po koncu AutoEQ Gain1_21 jest celowo ustawiony na 0,
  // bo tym samym gainem lagodnie wylaczamy generator szumu.
  // Dlatego sygnal Tone1 robimy tak:
  // 1. upewniamy sie, ze Gain1_21 = 0,
  // 2. przelaczamy Nx1-1_3 na Tone1,
  // 3. podajemy krotki impuls przez Gain1_21: 0 -> AUTOEQ_RESULT_TONE_GAIN -> 0.

  Serial.println("[AUTOTUNE] SYGNAL KONCA: otwieram tor TUNING dla aktualnego kanalu");
  if (!autoTuneRestoreTuningOutputForCurrentChannel())
  {
    Serial.println("[AUTOTUNE] WARN: nie udalo sie otworzyc toru TUNING przed Tone1");
  }

  if (autoTuneDelayWithStop(100)) return;

  // Stan poczatkowy pewny: cisza na Gain1_21 i Tone1 wybrany na muxie.
  autoTuneWriteLinear824Quiet(
    MOD_GAIN1_21_ALG0_TARGET_ADDR,
    0.0f,
    "AUTOEQ_TONE1_GAIN_ZERO_START"
  );

  autoTuneSetTone1Switch(true, "AUTOEQ_TONE1_SELECT");
  if (autoTuneDelayWithStop(50)) return;

  Serial.print("[AUTOTUNE] SYGNAL KONCA: glosnosc Tone1 = ");
  Serial.print(AUTOEQ_RESULT_TONE_GAIN, 6);
  Serial.print(" (");
  Serial.print(AUTOEQ_RESULT_TONE_GAIN_DB, 1);
  Serial.println(" dB)");

  for (uint8_t i = 0; i < count; i++)
  {
    Serial.print("[AUTOTUNE] SYGNAL KONCA: Tone1 impuls ");
    Serial.print(i + 1);
    Serial.print("/");
    Serial.println(count);

    if (!autoTuneRampResultToneGain(
          0.0f,
          AUTOEQ_RESULT_TONE_GAIN,
          "AUTOEQ_TONE1_GAIN_RAMP_UP"
        ))
    {
      Serial.println("[AUTOTUNE] WARN: blad rampy Tone1 UP - wymuszam zero");
      autoTuneWriteLinear824Quiet(
        MOD_GAIN1_21_ALG0_TARGET_ADDR,
        0.0f,
        "AUTOEQ_TONE1_GAIN_FORCE_ZERO_AFTER_UP_ERROR"
      );
      return;
    }

    if (autoTuneDelayWithStop(AUTOEQ_RESULT_TONE_ON_MS)) return;

    if (!autoTuneRampResultToneGain(
          AUTOEQ_RESULT_TONE_GAIN,
          0.0f,
          "AUTOEQ_TONE1_GAIN_RAMP_DOWN"
        ))
    {
      Serial.println("[AUTOTUNE] WARN: blad rampy Tone1 DOWN - wymuszam zero");
      autoTuneWriteLinear824Quiet(
        MOD_GAIN1_21_ALG0_TARGET_ADDR,
        0.0f,
        "AUTOEQ_TONE1_GAIN_FORCE_ZERO_AFTER_DOWN_ERROR"
      );
      return;
    }

    if (i + 1 < count)
    {
      if (autoTuneDelayWithStop(AUTOEQ_RESULT_TONE_GAP_MS)) return;
    }
  }

  // Zostawiamy stan bezpieczny: Gain1_21 = 0 i Tone1 odlaczony.
  autoTuneWriteLinear824Quiet(
    MOD_GAIN1_21_ALG0_TARGET_ADDR,
    0.0f,
    "AUTOEQ_TONE1_GAIN_FINAL_ZERO"
  );

  autoTuneSetTone1Switch(false, "AUTOEQ_TONE1_FINAL_WNOISE_OFF");
}


static bool autoTunePrepareSilentChannelTransition()
{
  Serial.println("[AUTOTUNE] CHANNEL SWITCH SAFE MUTE: Gain=0 -> WNoise OFF -> TUNING OFF");

  bool ok = true;

  ok = autoTuneWriteLinear824Quiet(
         MOD_GAIN1_21_ALG0_TARGET_ADDR,
         0.0f,
         "AUTOEQ_CHANNEL_SWITCH_GAIN_ZERO"
       ) && ok;

  ok = autoTuneWriteLinear824Quiet(
         MOD_WNOISE1_ENABLENOISE_ADDR,
         0.0f,
         "AUTOEQ_CHANNEL_SWITCH_WNOISE_OFF"
       ) && ok;

  ok = tuningOutputOff() && ok;
  rampGain = 0.0f;

  if (!ok)
  {
    Serial.println("[AUTOTUNE] CHANNEL SWITCH SAFE MUTE: ERROR");
    return false;
  }

  if (autoTuneDelayWithStop(AUTOEQ_CHANNEL_SWITCH_MUTE_SETTLE_MS)) return false;

  Serial.println("[AUTOTUNE] CHANNEL SWITCH SAFE MUTE: OK");
  return true;
}


static void autoTuneFinishWithError(const char* msg)
{
  // Jesli operacja przerwala sie dlatego, ze w blokujacym oczekiwaniu
  // osiagnelismy deadline, nie zamieniamy timeoutu w przypadkowy blad STEP8/rampy.
  // Glowna maszyna stanow obsluzy wtedy MAX_TIME na najblizszym obrocie.
  if (autoTuneTimeLimitPending && !autoTuneTimeLimitHandling)
  {
    Serial.print("[AUTOTUNE] TIME LIMIT pending - odraczam zwykly ERROR: ");
    Serial.println(msg ? msg : "UNKNOWN");
    return;
  }

  Serial.print("[AUTOTUNE] ERROR: ");
  Serial.println(msg);
  autoTuneStatusf("ERROR,%s", msg ? msg : "UNKNOWN");

  autoTuneStopTestNoise();
#if AUTOEQ_PREX2_FULL_CAL_TEST
  autoTuneRestoreFullMeasurementCalibration();
#endif

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneRollbackResumeMeasureMode = false;
  autoTuneFinalVerifyMeasureMode = false;
  autoTuneFinalVerifyDeadlineOverride = false;
  autoTuneFinalVerifyCompletedForChannel = false;
  autoTunePendingFinishReason[0] = '\0';
  autoTuneChannelStartMs = 0;
  autoTuneTimeLimitPending = false;
  autoTuneTimeLimitHandling = false;
  bandSampleCountRetryCount = 0;
  autoTuneStopRequested = false;
  autoTuneStoppingNow = false;

  autoTuneState = AUTOTUNE_IDLE;
  autoTuneRunning = false;
  autoTuneStopRequested = false;
  autoTuneStoppingNow = false;

  autoTuneDebugDumpRuntimeState("ERROR_CLEANUP_DONE");
}

static bool autoTuneWriteSigned824(uint16_t addr, float value, const char* label)
{
  int32_t raw = (int32_t)(value * 16777216.0f);  // 2^24

  uint8_t data[4];
  data[0] = (raw >> 24) & 0xFF;
  data[1] = (raw >> 16) & 0xFF;
  data[2] = (raw >> 8) & 0xFF;
  data[3] = raw & 0xFF;

  if (AUTOEQ_DEBUG_SIGNED_WRITES)
  {
    Serial.print("[WR ] ");
    Serial.print(label);
    Serial.print(" @0x");
    if (addr < 0x1000) Serial.print("0");
    if (addr < 0x0100) Serial.print("0");
    if (addr < 0x0010) Serial.print("0");
    Serial.print(addr, HEX);
    Serial.print(" | val=");
    Serial.print(value, 6);
    Serial.print(" | fix8.24=0x");
    Serial.print((uint32_t)raw, HEX);
    Serial.print(" | bytes=");
    if (data[0] < 16) Serial.print("0");
    Serial.print(data[0], HEX);
    Serial.print(" ");
    if (data[1] < 16) Serial.print("0");
    Serial.print(data[1], HEX);
    Serial.print(" ");
    if (data[2] < 16) Serial.print("0");
    Serial.print(data[2], HEX);
    Serial.print(" ");
    if (data[3] < 16) Serial.print("0");
    Serial.println(data[3], HEX);
  }

  return sigma_write_block(addr, data, 4);
}



static bool autoTuneWriteCorrectionPair(uint8_t band, uint8_t coeff, float value, const char* label)
{
  if (band >= AUTOEQ_CORRECTION_BAND_COUNT || coeff >= 5) return false;
  if (!autoTuneWriteSigned824(autoEqCorrectionFilterCoeffAddr[band][coeff], value, label)) return false;
  return autoTuneWriteSigned824(autoEqParallelFilterCoeffAddr[band][coeff], value, label);
}

static bool autoTuneWriteLinear824Quiet(uint16_t addr, float linear, const char* label)
{
  (void)label;

  if (linear < 0.0f)
  {
    linear = 0.0f;
  }

  uint32_t raw = (uint32_t)(linear * 16777216.0f);  // 2^24

  uint8_t data[4];
  data[0] = (raw >> 24) & 0xFF;
  data[1] = (raw >> 16) & 0xFF;
  data[2] = (raw >> 8) & 0xFF;
  data[3] = raw & 0xFF;

  return sigma_write_block(addr, data, 4);
}

static bool autoTuneApplyRampGain(float gain)
{
  return autoTuneWriteLinear824Quiet(
           MOD_GAIN1_21_ALG0_TARGET_ADDR,
           gain,
           "AUTOTUNE_GAIN1_21_RAMP"
         );
}

static bool autoTuneSmoothRampGain(float fromGain, float toGain, const char* label)
{
  if (BAND_REMEASURE_RAMP_STEPS == 0)
  {
    return autoTuneApplyRampGain(toGain);
  }

  Serial.print("[AUTOTUNE] Lagodna zmiana Gain1_21: ");
  Serial.print(fromGain, 6);
  Serial.print(" -> ");
  Serial.print(toGain, 6);
  Serial.print("  kroki=");
  Serial.println(BAND_REMEASURE_RAMP_STEPS);

  for (uint8_t s = 1; s <= BAND_REMEASURE_RAMP_STEPS; s++)
  {
    float t = (float)s / (float)BAND_REMEASURE_RAMP_STEPS;
    float g = fromGain + (toGain - fromGain) * t;

    if (!autoTuneWriteLinear824Quiet(
          MOD_GAIN1_21_ALG0_TARGET_ADDR,
          g,
          label
        ))
    {
      return false;
    }

    if (autoTuneDelayWithStop(BAND_REMEASURE_RAMP_STEP_DELAY_MS)) return false;
  }

  return true;
}

static bool autoTuneSmoothMainNoiseRampGain(float fromGain, float toGain, const char* label)
{
  if (NOISE_RAMP_SMOOTH_STEPS == 0)
  {
    return autoTuneApplyRampGain(toGain);
  }

  Serial.print("[AUTOTUNE] Szybka rampa szumu Gain1_21: ");
  Serial.print(fromGain, 6);
  Serial.print(" -> ");
  Serial.print(toGain, 6);
  Serial.print("  kroki=");
  Serial.println(NOISE_RAMP_SMOOTH_STEPS);

  for (uint8_t s = 1; s <= NOISE_RAMP_SMOOTH_STEPS; s++)
  {
    float t = (float)s / (float)NOISE_RAMP_SMOOTH_STEPS;
    float g = fromGain + (toGain - fromGain) * t;

    if (!autoTuneWriteLinear824Quiet(
          MOD_GAIN1_21_ALG0_TARGET_ADDR,
          g,
          label
        ))
    {
      return false;
    }

    if (autoTuneDelayWithStop(NOISE_RAMP_SMOOTH_STEP_DELAY_MS)) return false;
  }

  return true;
}

static bool autoTuneSmoothRampGain1s(float fromGain, float toGain, const char* label)
{
  Serial.print("[AUTOTUNE] Rampa 1s Gain1_21: ");
  Serial.print(fromGain, 6);
  Serial.print(" -> ");
  Serial.println(toGain, 6);

  for (uint8_t s = 1; s <= AUTOEQ_MUTE_RAMP_STEPS; s++)
  {
    float t = (float)s / (float)AUTOEQ_MUTE_RAMP_STEPS;
    float g = fromGain + (toGain - fromGain) * t;

    if (!autoTuneWriteLinear824Quiet(
          MOD_GAIN1_21_ALG0_TARGET_ADDR,
          g,
          label
        ))
    {
      return false;
    }

    if (autoTuneDelayWithStop(AUTOEQ_MUTE_RAMP_STEP_DELAY_MS)) return false;
  }

  return true;
}


static bool autoTuneRestoreTuningOutputForCurrentChannel()
{
  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT)
  {
    return tuningOutputRightOnly();
  }

  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_BOTH)
  {
    return tuningOutputBoth();
  }

  return tuningOutputLeftOnly();
}

static bool autoTuneMuteAudioPathBeforeEqWrite(const char* reason)
{
  autoTuneDebugPoint("SAFE MUTE START");
  Serial.print("[AUTOTUNE] ");
  Serial.print(reason);
  Serial.println(": SAFE MUTE - najpierw Gain1_21 do zera, potem TUNING OFF");

  autoTuneFileLogf("SAFE MUTE: %s - Gain1_21 -> 0", reason ? reason : "EQ_WRITE");

  autoTuneDebugPoint("SAFE MUTE: rampa Gain1_21 -> 0 START");
  if (!autoTuneSmoothRampGain1s(rampGain, 0.0f, "AUTOEQ_MUTE_BEFORE_EQ_WRITE"))
  {
    autoTuneDebugPoint("SAFE MUTE: rampa Gain1_21 -> 0 ERROR");
    return false;
  }
  autoTuneDebugPoint("SAFE MUTE: rampa Gain1_21 -> 0 END");

  // Twarde potwierdzenie zera. To pomaga, gdy ostatni krok rampy nie dotrze do ADAU.
  autoTuneDebugPoint("SAFE MUTE: HARD ZERO START");
  if (!autoTuneWriteLinear824Quiet(MOD_GAIN1_21_ALG0_TARGET_ADDR,
                              0.0f,
                              "AUTOEQ_MUTE_HARD_ZERO"))
  {
    autoTuneDebugPoint("SAFE MUTE: HARD ZERO ERROR");
    return false;
  }
  autoTuneDebugPoint("SAFE MUTE: HARD ZERO END");

  if (autoTuneDelayWithStop(AUTOEQ_SAFE_SETTLE_AFTER_GAIN_ZERO_MS)) return false;

  Serial.print("[AUTOTUNE] ");
  Serial.print(reason);
  Serial.println(": SAFE MUTE - odcinam TUNING LR/OFF");

  autoTuneDebugPoint("SAFE MUTE: TUNING OFF START");
  if (!tuningOutputOff())
  {
    autoTuneDebugPoint("SAFE MUTE: TUNING OFF ERROR");
    return false;
  }
  autoTuneDebugPoint("SAFE MUTE: TUNING OFF END");

  if (autoTuneDelayWithStop(AUTOEQ_SAFE_SETTLE_AFTER_OUTPUT_OFF_MS)) return false;
  autoTuneFileLogf("SAFE MUTE: %s - TUNING OFF", reason ? reason : "EQ_WRITE");
  autoTuneDebugPoint("SAFE MUTE END");
  return true;
}

static bool autoTuneUnmuteAudioPathAfterEqWrite(const char* reason)
{
  autoTuneDebugPoint("SAFE UNMUTE START");
  Serial.print("[AUTOTUNE] ");
  Serial.print(reason);
  Serial.println(": SAFE UNMUTE - przywracam TUNING, potem rampa Gain1_21");

  autoTuneFileLogf("SAFE UNMUTE: %s - czekam po zapisie EQ", reason ? reason : "EQ_WRITE");
  if (autoTuneDelayWithStop(AUTOEQ_SAFE_SETTLE_BEFORE_UNMUTE_MS)) return false;

  autoTuneDebugPoint("SAFE UNMUTE: restore TUNING output START");
  if (!autoTuneRestoreTuningOutputForCurrentChannel())
  {
    autoTuneDebugPoint("SAFE UNMUTE: restore TUNING output ERROR");
    return false;
  }
  autoTuneDebugPoint("SAFE UNMUTE: restore TUNING output END");

  if (autoTuneDelayWithStop(AUTOEQ_SAFE_SETTLE_AFTER_OUTPUT_ON_MS)) return false;

  if (rampGain > AUTOEQ_MAX_NOISE_GAIN)
  {
    Serial.print("[AUTOTUNE] SAFE UNMUTE: Limit AUTOEQ_MAX_NOISE_GAIN obcina rampGain ");
    Serial.print(rampGain, 6);
    Serial.print(" -> ");
    Serial.println(AUTOEQ_MAX_NOISE_GAIN, 6);
    rampGain = AUTOEQ_MAX_NOISE_GAIN;
  }

  autoTuneDebugPoint("SAFE UNMUTE: rampa Gain1_21 UP START");
  if (!autoTuneSmoothRampGain1s(0.0f, rampGain, "AUTOEQ_UNMUTE_AFTER_EQ_WRITE"))
  {
    autoTuneDebugPoint("SAFE UNMUTE: rampa Gain1_21 UP ERROR");
    return false;
  }
  autoTuneDebugPoint("SAFE UNMUTE: rampa Gain1_21 UP END");

  autoTuneFileLogf("SAFE UNMUTE: %s - tor otwarty, Gain1_21=%.6f", reason ? reason : "EQ_WRITE", rampGain);
  autoTuneDebugPoint("SAFE UNMUTE END");
  return true;
}

static bool autoTuneIncreaseNoiseForBandMeasure()
{
  if (bandMeasureRetryCount >= BAND_REMEASURE_MAX_ATTEMPTS)
  {
    Serial.println("[AUTOTUNE] STEP 4: Limit powtorzen pomiaru pasm osiagniety");
    return false;
  }

  if ((measuredTotalDb + BAND_REMEASURE_GAIN_DB) > MAX_TEST_NOISE_DB)
  {
    Serial.println("[AUTOTUNE] STEP 4: Nie podnosze szumu, bo przekroczyloby to limit MAX_TEST_NOISE_DB");
    return false;
  }

  float oldGain = rampGain;
  float newGain = rampGain * BAND_REMEASURE_GAIN_MULT;

  if (newGain > AUTOEQ_MAX_NOISE_GAIN)
  {
    Serial.print("[AUTOTUNE] STEP 4: Limit AUTOEQ_MAX_NOISE_GAIN obcina Gain1_21 ");
    Serial.print(newGain, 6);
    Serial.print(" -> ");
    Serial.println(AUTOEQ_MAX_NOISE_GAIN, 6);
    newGain = AUTOEQ_MAX_NOISE_GAIN;
  }

  if (newGain <= oldGain + 0.000001f)
  {
    Serial.print("[AUTOTUNE] STEP 4: Gain1_21 jest juz na limicie ");
    Serial.print(AUTOEQ_MAX_NOISE_GAIN, 6);
    Serial.print(" (");
    Serial.print(AUTOEQ_MAX_NOISE_GAIN_DB, 1);
    Serial.println(" dB) - nie podnosze szumu dalej");
    return false;
  }

  bandMeasureRetryCount++;

  Serial.print("[AUTOTUNE] STEP 4: Podnosze Gain1_21 o max +");
  Serial.print(BAND_REMEASURE_GAIN_DB, 1);
  Serial.print(" dB, powtorzenie ");
  Serial.print(bandMeasureRetryCount);
  Serial.print("/");
  Serial.print(BAND_REMEASURE_MAX_ATTEMPTS);
  Serial.print(", Gain1_21 ");
  Serial.print(oldGain, 6);
  Serial.print(" -> ");
  Serial.println(newGain, 6);

  if (!autoTuneSmoothRampGain(oldGain, newGain, "AUTOTUNE_GAIN1_21_REMEASURE_RAMP"))
  {
    autoTuneFinishWithError("Nie udalo sie lagodnie podniesc Gain1_21 przed powtorka STEP 4");
    return false;
  }

  rampGain = newGain;

  if (autoTuneDelayWithStop(BAND_REMEASURE_SETTLE_MS)) return false;
  return true;
}


static const char* autoTuneTargetCurveNameForEnum(AutoTuneTargetCurve curve)
{
  switch (curve)
  {
    case AUTOTUNE_TARGET_HOUSE:        return "HOUSE";
    case AUTOTUNE_TARGET_HARMAN:       return "HARMAN";
    case AUTOTUNE_TARGET_SPEECH:       return "SPEECH";
    case AUTOTUNE_TARGET_LIVE_PA:      return "LIVE_PA";
    case AUTOTUNE_TARGET_LIVE_PA_DEEP: return "LIVE_PA_DEEP";
    case AUTOTUNE_TARGET_FLAT:
    default:                           return "FLAT";
  }
}

static bool autoTuneComputeReferenceFromMeasurements(
  const float measuredDb[NOISE_BANDS],
  AutoTuneTargetCurve curve,
  bool validMask[NOISE_BANDS],
  float* outReferenceDb,
  float* outAbsoluteMaxDb,
  float* outMinCorrectedDb,
  float* outMaxCorrectedDb,
  uint8_t* outValidBands,
  bool applySnrGate)
{
  if (measuredDb == nullptr || validMask == nullptr || outReferenceDb == nullptr)
  {
    return false;
  }

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    validMask[i] = false;
  }

  float absoluteMax = -9999.0f;

  // Najpierw ustalamy najsilniejsze rzeczywiste pasmo robocze.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (!noiseBandIsWork[i]) continue;
    if (!isfinite(measuredDb[i])) continue;
    if (measuredDb[i] < AUTOEQ_MIN_VALID_FOR_CORRECTION_DB) continue;
    if (applySnrGate && noiseFloorValid && !autoTuneBandSnrReliable[i]) continue;

    if (measuredDb[i] > absoluteMax)
    {
      absoluteMax = measuredDb[i];
    }
  }

  if (absoluteMax < -9990.0f)
  {
    return false;
  }

  float correctedLevels[AUTOEQ_WORK_BAND_COUNT];
  uint8_t correctedCount = 0;

  // Punkt B:
  // dla krzywej innej niz Flat najpierw odejmujemy ksztalt celu:
  // corrected = measured - curve.
  // Dopiero z corrected wyznaczamy wspolny poziom odniesienia.
  //
  // Ta sama maska wiarygodnosci jest potem uzywana przy liczeniu AVG/MAX:
  // - tylko WORK,
  // - wartosc skonczona,
  // - nie ponizej absolutnego progu korekcji,
  // - nie slabsza niz 24 dB od najmocniejszego pasma roboczego.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (!noiseBandIsWork[i]) continue;

    const float measured = measuredDb[i];
    if (!isfinite(measured)) continue;
    if (measured < AUTOEQ_MIN_VALID_FOR_CORRECTION_DB) continue;

    // Punkt M: do Reference/AVG/MAX wpuszczamy tylko pasma z wystarczajacym
    // SNR. Self-test przekazuje applySnrGate=false i zachowuje czysta matematyke.
    if (applySnrGate && noiseFloorValid && !autoTuneBandSnrReliable[i]) continue;

    if (measured < (absoluteMax - 24.0f)) continue;

    const float curveOffset = autoTuneTargetCurveOffsetForBandForCurve(curve, i);
    const float corrected = measured - curveOffset;

    if (!isfinite(corrected)) continue;

    validMask[i] = true;
    correctedLevels[correctedCount++] = corrected;
  }

  if (correctedCount == 0)
  {
    return false;
  }

  // Mediana correctedLevel jest odporna na pojedyncze odstajace pasmo i,
  // w przeciwienstwie do (min+max)/2 z surowego pomiaru, nie przesuwa
  // Reference Level przez sam ksztalt wybranej krzywej celu.
  for (uint8_t i = 1; i < correctedCount; i++)
  {
    float key = correctedLevels[i];
    int j = (int)i - 1;

    while (j >= 0 && correctedLevels[j] > key)
    {
      correctedLevels[j + 1] = correctedLevels[j];
      j--;
    }
    correctedLevels[j + 1] = key;
  }

  float referenceDb = 0.0f;
  if ((correctedCount & 1U) != 0U)
  {
    referenceDb = correctedLevels[correctedCount / 2U];
  }
  else
  {
    const uint8_t hi = correctedCount / 2U;
    referenceDb = 0.5f * (correctedLevels[hi - 1U] + correctedLevels[hi]);
  }

  *outReferenceDb = referenceDb;

  if (outAbsoluteMaxDb)   *outAbsoluteMaxDb = absoluteMax;
  if (outMinCorrectedDb)  *outMinCorrectedDb = correctedLevels[0];
  if (outMaxCorrectedDb)  *outMaxCorrectedDb = correctedLevels[correctedCount - 1U];
  if (outValidBands)      *outValidBands = correctedCount;

  return true;
}

static bool autoTuneComputeReferenceLevelAfterStep4()
{
  Serial.println("[AUTOTUNE] STEP 5: Liczenie Reference Level po odjeciu wybranej krzywej celu");

  // Komunikat tylko dla GUI DUE.
  // Kazde wejscie w STEP 5/STEP 6 oznacza nowa analize,
  // rowniez po rollbacku albo po kolejnym pomiarze.
  autoTuneStatusCurrentChannelAnalysis("START");

  float absoluteMax = -9999.0f;
  float minCorrected = 9999.0f;
  float maxCorrected = -9999.0f;
  uint8_t validBands = 0;

  bool ok = autoTuneComputeReferenceFromMeasurements(
    measuredBandAnalysisDb,
    selectedTargetCurve,
    autoTuneAnalysisBandValid,
    &autoTuneReferenceLevelDb,
    &absoluteMax,
    &minCorrected,
    &maxCorrected,
    &validBands,
    true);

  if (!ok)
  {
    Serial.println("[AUTOTUNE] STEP 5: ERROR - nie mozna ustalic Reference Level");
    autoTuneReferenceLevelDb = -20.0f;
    autoTuneAnalysisValidWorkBandCount = 0;
    return false;
  }

  autoTuneAnalysisValidWorkBandCount = validBands;

  // UWAGA: validBands oznacza maskę analizy po regule RELATIVE_24DB_MASK.
  // Może być mniejsze niż liczba wiarygodnych pomiarowo pasm.
  // Punkt M wcześniej wymusza maksymalnie 3 niewiarygodne pasma (czyli >=13/16).

  if (absoluteMax < -40.0f)
  {
    Serial.println("[AUTOTUNE] STEP 5: UWAGA - najwyzsze pasmo robocze jest bardzo nisko");
  }

  Serial.print("[AUTOTUNE] STEP 5: curve=");
  Serial.print(autoTuneGetTargetCurveName());
  Serial.print(" absoluteMax=");
  Serial.print(absoluteMax, 2);
  Serial.print(" dB, correctedMin=");
  Serial.print(minCorrected, 2);
  Serial.print(" dB, correctedMax=");
  Serial.print(maxCorrected, 2);
  Serial.print(" dB, validBands=");
  Serial.println(validBands);

  Serial.print("[AUTOTUNE] STEP 5: REFERENCE LEVEL (median measured-curve) = ");
  Serial.print(autoTuneReferenceLevelDb, 2);
  Serial.println(" dB");
  autoTuneStatusf("REF,%s,%.2f", autoTuneChannelName(), autoTuneReferenceLevelDb);

  return true;
}

static void autoTuneComputeBandErrorsAfterStep5()
{
  Serial.println("[AUTOTUNE] STEP 6: Liczenie error[i] wzgledem Reference Level i wybranej krzywej celu");
  Serial.print("[AUTOTUNE] STEP 6: TARGET CURVE = ");
  Serial.println(autoTuneGetTargetCurveName());

  const bool edgeActive = autoTuneEdgeCorrectionSessionEnabled();

  Serial.print("[AUTOTUNE] EDGE18: ");
  if (edgeActive)
  {
    Serial.println("AKTYWNE 75 Hz + 13500 Hz (MIC_OUTSIDE + FLAT)");
  }
  else
  {
    Serial.println("NIEAKTYWNE - EDGE tylko obserwacyjne");
  }

  float maxAbsError = 0.0f;
  float sumAbsError = 0.0f;
  uint8_t validWorkBands = 0;

  float maxAbsError18 = 0.0f;
  float sumAbsError18 = 0.0f;
  uint8_t validCorrectionBands = 0;

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneBandErrorDb[i] = 0.0f;

    const bool isCore = noiseBandIsWork[i];
    const bool isActiveEdge = edgeActive && autoTuneIsEdgeNoiseIndex(i);

    if (!isCore && !isActiveEdge)
    {
      continue;
    }

    bool bandValid = false;

    if (isCore)
    {
      // CORE: dokladnie ta sama maska, z ktorej policzono Reference.
      bandValid = autoTuneAnalysisBandValid[i];
    }
    else
    {
      // EDGE: nie uczestniczy w Reference/24dB mask CORE.
      // Wymagamy jednak normalnego LOW_LEVEL/SNR.
      bandValid = autoTuneBandPassesBasicReliability(i);
    }

    if (!bandValid)
    {
      autoTunePrintChannelTag(isCore ? "ERROR" : "EDGE ERROR");
      Serial.print(noiseBandName[i]);
      Serial.print(" CAL=");
      Serial.print(measuredBandAnalysisDb[i], 2);
      Serial.print(" RAW=");
      Serial.print(measuredBandDb[i], 2);
      Serial.print(" dB floor=");
      Serial.print(autoTuneBandNoiseFloorDb[i], 2);
      Serial.print(" dB SNR");
      Serial.print(autoTuneBandSnrRelation(i));
      Serial.print(autoTuneBandSnrDb[i], 2);
      Serial.print(" dB ref=");
      Serial.print(autoTuneReferenceLevelDb, 2);
      Serial.print(" dB SKIP reason=");

      if (isCore && autoTuneBandPassesBasicReliability(i))
      {
        Serial.println("RELATIVE_24DB_MASK");
      }
      else
      {
        Serial.println(autoTuneBandReliabilityReason(i));
      }
      continue;
    }

    // EDGE18 jest obecnie dopuszczony tylko dla FLAT, wiec offset EDGE = 0 dB.
    // CORE nadal korzysta z normalnej wybranej krzywej celu.
    float targetCurveOffsetDb = isCore ? autoTuneTargetCurveOffsetForBand(i) : 0.0f;
    float targetBandDb = autoTuneReferenceLevelDb + targetCurveOffsetDb;

    autoTuneBandErrorDb[i] = targetBandDb - measuredBandAnalysisDb[i];
    float absError = fabsf(autoTuneBandErrorDb[i]);

    // Diagnostyczne 18 pasm.
    if (absError > maxAbsError18) maxAbsError18 = absError;
    sumAbsError18 += absError;
    validCorrectionBands++;

    // Oficjalne AVG/MAX pozostaja TYLKO z 16 CORE.
    if (isCore)
    {
      if (absError > maxAbsError) maxAbsError = absError;
      sumAbsError += absError;
      validWorkBands++;
    }

    autoTunePrintChannelTag(isCore ? "ERROR" : "EDGE ERROR");
    Serial.print(noiseBandName[i]);
    Serial.print(" CAL=");
    Serial.print(measuredBandAnalysisDb[i], 2);
    Serial.print(" RAW=");
    Serial.print(measuredBandDb[i], 2);
    Serial.print(" dB ref=");
    Serial.print(autoTuneReferenceLevelDb, 2);
    Serial.print(" dB target=");
    Serial.print(targetBandDb, 2);
    Serial.print(" dB curve=");
    if (targetCurveOffsetDb >= 0.0f) Serial.print("+");
    Serial.print(targetCurveOffsetDb, 2);
    Serial.print(" dB error=");
    if (autoTuneBandErrorDb[i] >= 0.0f) Serial.print("+");
    Serial.print(autoTuneBandErrorDb[i], 2);

    if (isCore)
    {
      Serial.println(" dB [CORE]");
    }
    else
    {
      Serial.println(" dB [EDGE_ACTIVE, NIE LICZY SIE DO AVG/MAX]");
    }
  }

  float avgAbsError = 0.0f;
  if (validWorkBands > 0)
  {
    avgAbsError = sumAbsError / (float)validWorkBands;
  }

  autoTuneMaxAbsErrorDb = maxAbsError;
  autoTuneAvgAbsErrorDb = avgAbsError;

  autoTuneValidCorrectionBandCount = validCorrectionBands;
  autoTuneMaxAbsError18Db = maxAbsError18;
  autoTuneAvgAbsError18Db = (validCorrectionBands > 0)
                          ? (sumAbsError18 / (float)validCorrectionBands)
                          : 0.0f;

  Serial.print("[AUTOTUNE] STEP 6 CORE: maxAbsError=");
  Serial.print(autoTuneMaxAbsErrorDb, 2);
  Serial.print(" dB, avgAbsError=");
  Serial.print(autoTuneAvgAbsErrorDb, 2);
  Serial.println(" dB");
  autoTuneStatusf("ERR,%s,MAX=%.2f,AVG=%.2f",
                  autoTuneChannelName(),
                  autoTuneMaxAbsErrorDb,
                  autoTuneAvgAbsErrorDb);

  if (edgeActive)
  {
    Serial.print("[AUTOTUNE] EDGE18 DIAG: AVG18=");
    Serial.print(autoTuneAvgAbsError18Db, 2);
    Serial.print(" MAX18=");
    Serial.print(autoTuneMaxAbsError18Db, 2);
    Serial.print(" N=");
    Serial.print(autoTuneValidCorrectionBandCount);
    Serial.print(" | 75 err=");
    Serial.print(autoTuneBandErrorDb[0], 2);
    Serial.print(" gain=");
    Serial.print(autoTuneCurrentEqGainDb[0], 2);
    Serial.print(" | 13500 err=");
    Serial.print(autoTuneBandErrorDb[17], 2);
    Serial.print(" gain=");
    Serial.println(autoTuneCurrentEqGainDb[17], 2);

    autoTuneStatusf("EDGE,%s,E75=%.2f,G75=%.2f,E13=%.2f,G13=%.2f,A18=%.2f,M18=%.2f,N=%u",
                    autoTuneChannelName(),
                    autoTuneBandErrorDb[0],
                    autoTuneCurrentEqGainDb[0],
                    autoTuneBandErrorDb[17],
                    autoTuneCurrentEqGainDb[17],
                    autoTuneAvgAbsError18Db,
                    autoTuneMaxAbsError18Db,
                    autoTuneValidCorrectionBandCount);
  }

  // Komunikat tylko dla GUI DUE.
  autoTuneStatusCurrentChannelAnalysis("DONE");

  Serial.println("[AUTOTUNE] STEP 6: CORE steruje decyzja; EDGE18 jest korygowane, ale nie steruje zakonczeniem");
}

static float autoTuneLimitFloat(float v, float minVal, float maxVal)
{
  if (v < minVal) return minVal;
  if (v > maxVal) return maxVal;
  return v;
}

static float autoTuneGetDynamicMaxSingleIterationChangeDb()
{
  // Aktualny autoTuneAvgAbsErrorDb pochodzi z ostatniego pomiaru pasm.
  // Gdy wynik jest juz dobry, zmniejszamy maksymalny dozwolony skok filtra.
  // Dzieki temu rollback moze dalej zmniejszac agresywnosc,
  // ale dodatkowo obnizamy sam sufit zmiany z +/-3 dB na +/-1 dB lub +/-0.5 dB.
  //
  // Po wejsciu w rozszerzony FINE TUNING nie wracamy juz do wiekszych krokow
  // tylko dlatego, ze jeden losowy pomiar wyszedl np. AVG=1.31 dB.
  if (autoTuneExtendedFineTuneActive)
  {
    return AUTOEQ_ULTRA_FINE_TUNE_MAX_STEP_DB;
  }

  if (autoTuneAvgAbsErrorDb <= AUTOEQ_ULTRA_FINE_TUNE_AVG_THRESHOLD_DB)
  {
    return AUTOEQ_ULTRA_FINE_TUNE_MAX_STEP_DB;
  }

  if (autoTuneAvgAbsErrorDb <= AUTOEQ_FINE_TUNE_AVG_THRESHOLD_DB)
  {
    return AUTOEQ_FINE_TUNE_MAX_STEP_DB;
  }

  return AUTOEQ_MAX_SINGLE_ITERATION_CHANGE_DB;
}

static bool autoTuneFindValidWorkNeighbor(uint8_t bandIndex, int8_t direction, uint8_t* outIndex)
{
  if (outIndex == nullptr)
  {
    return false;
  }

  int16_t j = (int16_t)bandIndex + (int16_t)direction;

  while (j >= 0 && j < (int16_t)NOISE_BANDS)
  {
    uint8_t idx = (uint8_t)j;

    if (noiseBandIsWork[idx] && autoTuneBandPassesBasicReliability(idx))
    {
      *outIndex = idx;
      return true;
    }

    j += (int16_t)direction;
  }

  return false;
}

static bool autoTuneIsLocalNullCandidate(
  uint8_t bandIndex,
  float correction,
  float* neighborAvgDb,
  float* neighborAvgAbsErrorDb,
  float* depthVsNeighborsDb
)
{
  if (neighborAvgDb) *neighborAvgDb = -120.0f;
  if (neighborAvgAbsErrorDb) *neighborAvgAbsErrorDb = 999.0f;
  if (depthVsNeighborsDb) *depthVsNeighborsDb = 0.0f;

  if (!AUTOEQ_LOCAL_NULL_GUARD_ENABLE)
  {
    return false;
  }

  // Interesuje nas tylko sytuacja, w ktorej algorytm chce mocno PODBIC pasmo.
  // Dla tlumienia pasma nie stosujemy null-guarda.
  if (correction < AUTOEQ_LOCAL_NULL_MIN_BOOST_ERROR_DB)
  {
    return false;
  }

  uint8_t leftIndex = 0;
  uint8_t rightIndex = 0;
  bool hasLeft = autoTuneFindValidWorkNeighbor(bandIndex, -1, &leftIndex);
  bool hasRight = autoTuneFindValidWorkNeighbor(bandIndex, 1, &rightIndex);

  if (!hasLeft && !hasRight)
  {
    return false;
  }

  float sumDb = 0.0f;
  float sumAbsError = 0.0f;
  uint8_t count = 0;

  if (hasLeft)
  {
    sumDb += measuredBandAnalysisDb[leftIndex];
    sumAbsError += fabsf(autoTuneBandErrorDb[leftIndex]);
    count++;
  }

  if (hasRight)
  {
    sumDb += measuredBandAnalysisDb[rightIndex];
    sumAbsError += fabsf(autoTuneBandErrorDb[rightIndex]);
    count++;
  }

  if (count == 0)
  {
    return false;
  }

  float avgDb = sumDb / (float)count;
  float avgAbsErr = sumAbsError / (float)count;
  float depthDb = avgDb - measuredBandAnalysisDb[bandIndex];
  float errorDiffDb = fabsf(correction) - avgAbsErr;

  if (neighborAvgDb) *neighborAvgDb = avgDb;
  if (neighborAvgAbsErrorDb) *neighborAvgAbsErrorDb = avgAbsErr;
  if (depthVsNeighborsDb) *depthVsNeighborsDb = depthDb;

  if (depthDb >= AUTOEQ_LOCAL_NULL_MIN_DEPTH_VS_NEIGHBORS_DB &&
      errorDiffDb >= AUTOEQ_LOCAL_NULL_MIN_ERROR_DIFF_VS_NEIGHBORS_DB)
  {
    return true;
  }

  return false;
}

static void autoTuneCalcPeakingBiquad(
  float freqHz,
  float q,
  float gainDb,
  float* outB2,
  float* outB1,
  float* outB0,
  float* outA2,
  float* outA1
)
{
  float A = powf(10.0f, gainDb / 40.0f);
  float w0 = 2.0f * PI * freqHz / AUTOEQ_DSP_SAMPLE_RATE_HZ;
  float sn = sinf(w0);
  float cs = cosf(w0);
  float alpha = sn / (2.0f * q);

  float b0 = 1.0f + alpha * A;
  float b1 = -2.0f * cs;
  float b2 = 1.0f - alpha * A;
  float a0 = 1.0f + alpha / A;
  float a1 = -2.0f * cs;
  float a2 = 1.0f - alpha / A;

  b0 /= a0;
  b1 /= a0;
  b2 /= a0;
  a1 /= a0;
  a2 /= a0;

  *outB2 = b2;
  *outB1 = b1;
  *outB0 = b0;
  *outA2 = -a2;
  *outA1 = -a1;
}

static bool autoTuneWriteOneEqFilterDryRunOrApply(uint8_t correctionIndex, float gainDb)
{
  float b2, b1, b0, a2, a1;
  float freqHz = autoEqCorrectionFreqHz[correctionIndex];

  autoTuneCalcPeakingBiquad(
    freqHz,
    AUTOEQ_EXEC_FILTER_Q,
    gainDb,
    &b2, &b1, &b0, &a2, &a1
  );

  Serial.print("[AUTOTUNE] STEP 8 ");

  if (!AUTOEQ_STEP8_WRITE_TO_ADAU)
  {
    Serial.print("DRY RUN ");
  }
  else
  {
    Serial.print("WRITE ");
  }

  Serial.print("EQ ");
  Serial.print(freqHz, 0);
  Serial.print("Hz gain=");

  if (gainDb >= 0.0f)
  {
    Serial.print("+");
  }

  Serial.print(gainDb, 2);

  if (AUTOEQ_DEBUG_FILTER_COEFFS)
  {
    Serial.print(" dB | addr B2/B1/B0/A2/A1=");
    Serial.print(autoEqCorrectionFilterCoeffAddr[correctionIndex][0]);
    Serial.print("/");
    Serial.print(autoEqCorrectionFilterCoeffAddr[correctionIndex][1]);
    Serial.print("/");
    Serial.print(autoEqCorrectionFilterCoeffAddr[correctionIndex][2]);
    Serial.print("/");
    Serial.print(autoEqCorrectionFilterCoeffAddr[correctionIndex][3]);
    Serial.print("/");
    Serial.print(autoEqCorrectionFilterCoeffAddr[correctionIndex][4]);
    Serial.print(" | coeff=");
    Serial.print(b2, 6);
    Serial.print(", ");
    Serial.print(b1, 6);
    Serial.print(", ");
    Serial.print(b0, 6);
    Serial.print(", ");
    Serial.print(a2, 6);
    Serial.print(", ");
    Serial.println(a1, 6);
  }
  else
  {
    Serial.println(" dB");
  }

  if (!AUTOEQ_STEP8_WRITE_TO_ADAU)
  {
    return true;
  }

  char dbg[96];

  snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: B2 START", (unsigned)(correctionIndex + 1), freqHz);
  autoTuneDebugPoint(dbg);
  if (!autoTuneWriteCorrectionPair(correctionIndex, 0, b2, "AUTOEQ_EQ_B2"))
  {
    snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: B2 ERROR", (unsigned)(correctionIndex + 1), freqHz);
    autoTuneDebugPoint(dbg);
    return false;
  }

  snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: B1 START", (unsigned)(correctionIndex + 1), freqHz);
  autoTuneDebugPoint(dbg);
  if (!autoTuneWriteCorrectionPair(correctionIndex, 1, b1, "AUTOEQ_EQ_B1"))
  {
    snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: B1 ERROR", (unsigned)(correctionIndex + 1), freqHz);
    autoTuneDebugPoint(dbg);
    return false;
  }

  snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: B0 START", (unsigned)(correctionIndex + 1), freqHz);
  autoTuneDebugPoint(dbg);
  if (!autoTuneWriteCorrectionPair(correctionIndex, 2, b0, "AUTOEQ_EQ_B0"))
  {
    snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: B0 ERROR", (unsigned)(correctionIndex + 1), freqHz);
    autoTuneDebugPoint(dbg);
    return false;
  }

  snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: A2 START", (unsigned)(correctionIndex + 1), freqHz);
  autoTuneDebugPoint(dbg);
  if (!autoTuneWriteCorrectionPair(correctionIndex, 3, a2, "AUTOEQ_EQ_A2"))
  {
    snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: A2 ERROR", (unsigned)(correctionIndex + 1), freqHz);
    autoTuneDebugPoint(dbg);
    return false;
  }

  snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: A1 START", (unsigned)(correctionIndex + 1), freqHz);
  autoTuneDebugPoint(dbg);
  if (!autoTuneWriteCorrectionPair(correctionIndex, 4, a1, "AUTOEQ_EQ_A1"))
  {
    snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: A1 ERROR", (unsigned)(correctionIndex + 1), freqHz);
    autoTuneDebugPoint(dbg);
    return false;
  }

  snprintf(dbg, sizeof(dbg), "STEP8 FILTER %u %.0fHz: WRITE END", (unsigned)(correctionIndex + 1), freqHz);
  autoTuneDebugPoint(dbg);
  return true;
}

static void autoTunePrepareEqWriteAfterStep7()
{
autoTuneDebugPoint("STEP8 START");
Serial.print("[AUTOTUNE] STEP 8: Przygotowanie zapisu korekcji do filtrow EQ kanalu ");
Serial.println(autoTuneChannelName());

if (!AUTOEQ_STEP8_WRITE_TO_ADAU)
{
  Serial.println("[AUTOTUNE] STEP 8: DRY RUN - ADAU bez zmian");
}
else
{
  Serial.println("[AUTOTUNE] STEP 8: REALNY ZAPIS - wyciszam tor przed zapisem filtrow");

  if (!autoTuneMuteAudioPathBeforeEqWrite("STEP 8"))
  {
    autoTuneFinishWithError("STEP8: nie udalo sie bezpiecznie wyciszyc toru przed zapisem EQ");
    return;
  }
}

  uint8_t prepared = 0;
  uint8_t skipped = 0;

  for (uint8_t w = 0; w < AUTOEQ_CORRECTION_BAND_COUNT; w++)
  {
    uint8_t noiseIndex = autoEqCorrectionNoiseIndex[w];
    char step8Dbg[96];
    snprintf(step8Dbg, sizeof(step8Dbg), "STEP8 LOOP FILTER %u/%u %s START", (unsigned)(w + 1), (unsigned)AUTOEQ_CORRECTION_BAND_COUNT, noiseBandName[noiseIndex]);
    autoTuneDebugPoint(step8Dbg);

    if (!autoTuneBandIsCorrectionActive(noiseIndex))
    {
      skipped++;
      Serial.print("[AUTOTUNE] STEP 8 SKIP ");
      Serial.print(noiseBandName[noiseIndex]);
      Serial.println(" - EDGE nieaktywny w tej sesji");
      continue;
    }

    if (!autoTuneBandCanBeCorrected[noiseIndex])
    {
      skipped++;

      Serial.print("[AUTOTUNE] STEP 8 SKIP ");
      Serial.print(noiseBandName[noiseIndex]);
      Serial.println(" - brak bezpiecznej korekcji z STEP7");
      snprintf(step8Dbg, sizeof(step8Dbg), "STEP8 LOOP FILTER %u/%u %s SKIP", (unsigned)(w + 1), (unsigned)AUTOEQ_CORRECTION_BAND_COUNT, noiseBandName[noiseIndex]);
      autoTuneDebugPoint(step8Dbg);

      continue;
    }

    float gainDb = autoTuneProposedEqGainDb[noiseIndex];

    if (!autoTuneWriteOneEqFilterDryRunOrApply(w, gainDb))
    {
      autoTuneFinishWithError("STEP8: blad przygotowania/zapisu filtru EQ");
      return;
    }

    // Zapis udany albo DRY RUN udany - zapamietujemy gain jako aktualny stan algorytmu.
    // Przy DRY RUN to tylko informacja testowa; przy WRITE=true to stan realnie wpisany do ADAU.
    autoTuneCurrentEqGainDb[noiseIndex] = gainDb;

    prepared++;
    snprintf(step8Dbg, sizeof(step8Dbg), "STEP8 LOOP FILTER %u/%u %s END", (unsigned)(w + 1), (unsigned)AUTOEQ_CORRECTION_BAND_COUNT, noiseBandName[noiseIndex]);
    autoTuneDebugPoint(step8Dbg);
  }

  Serial.print("[AUTOTUNE] STEP 8: Przygotowane pasma = ");
  Serial.println(prepared);

  Serial.print("[AUTOTUNE] STEP 8: Pominiete pasma = ");
  Serial.println(skipped);
  autoTuneStatusf("WRITE,%s,PREP=%u,SKIP=%u,MODE=%s", autoTuneChannelName(), prepared, skipped, AUTOEQ_STEP8_WRITE_TO_ADAU ? "REAL" : "DRY");

  if (!AUTOEQ_STEP8_WRITE_TO_ADAU)
  {
    Serial.println("[AUTOTUNE] STEP 8: DRY RUN zakonczony - ADAU nadal bez zmian");
    Serial.println("[AUTOTUNE] STEP 8: Po potwierdzeniu mapowania wlaczymy realny zapis");
  }
  else
  {
  
  autoTuneDebugPoint("STEP8 ALL FILTERS WRITE END");
  Serial.println("[AUTOTUNE] STEP 8: Zapis do ADAU wykonany");
  Serial.println("[AUTOTUNE] STEP 8: Otwieram tor po zapisie filtrow");

  autoTuneDebugPoint("STEP8 UNMUTE CALL START");
  if (!autoTuneUnmuteAudioPathAfterEqWrite("STEP 8"))
  {
    autoTuneFinishWithError("STEP8: nie udalo sie bezpiecznie otworzyc toru po zapisie EQ");
    return;
  }

  autoTuneDebugPoint("STEP8 UNMUTE CALL END");
  Serial.println("[AUTOTUNE] STEP 8: Tor ponownie otwarty");

  Serial.println("[AUTOTUNE] STEP 8 -> STEP 9");
  Serial.print("[AUTOTUNE] STEP 9: Stabilizacja po zapisie EQ ");
  Serial.print(BAND_PRE_MEASURE_SETTLE_MS);
  Serial.println(" ms");

  if (autoTuneDelayWithStop(BAND_PRE_MEASURE_SETTLE_MS)) return;

  autoTuneStep9Mode = true;
  autoTuneStep9Requested = true;

  autoTuneDebugPoint("STEP8 START STEP9 MEASURE");
  autoTuneStartBandMeasure();
  autoTuneDebugPoint("STEP8 END - STEP9 MEASURE STARTED");
 }
}


static bool autoTuneIsCurrentResultBetterThanBest()
{
  if (!autoTuneBestSnapshotValid)
  {
    return true;
  }

  // v27: najlepszy snapshot wybieramy najpierw po MAX.
  // Powod: wynik z bardzo ladnym AVG, ale jednym duzym odchyleniem,
  // brzmi gorzej i psuje sygnal koncowy. AVG jest dopiero kryterium pomocniczym.
  if (autoTuneMaxAbsErrorDb < (autoTuneBestMaxAbsErrorDb - AUTOEQ_BEST_EPS_DB))
  {
    return true;
  }

  if (fabsf(autoTuneMaxAbsErrorDb - autoTuneBestMaxAbsErrorDb) <= AUTOEQ_BEST_EPS_DB &&
      autoTuneAvgAbsErrorDb < (autoTuneBestAvgAbsErrorDb - AUTOEQ_BEST_EPS_DB))
  {
    return true;
  }

  return false;
}

enum AutoTuneResultTrend : int8_t
{
  AUTOEQ_TREND_WORSE   = -1,
  AUTOEQ_TREND_SIMILAR = 0,
  AUTOEQ_TREND_BETTER  = 1
};

// Ocena trendu dla licznika rollbacku: porownujemy NOWY pomiar z pomiarem
// bezposrednio poprzedzajacym, a NIE ze snapshotem BEST.
//
// Priorytet pozostaje taki sam jak przy wyborze BEST: najpierw MAX, potem AVG.
// Roznica do +/-0.10 dB jest traktowana jako martwa strefa pomiarowa.
// Dzieki temu np. MAX 6.68 -> 6.73 dB nie jest pogorszeniem, jezeli AVG
// wyraznie sie poprawil. Natomiast MAX gorszy o >0.10 dB nadal ma priorytet.
static AutoTuneResultTrend autoTuneCompareCurrentToPrevious(float previousAvgDb,
                                                            float previousMaxDb,
                                                            float currentAvgDb,
                                                            float currentMaxDb)
{
  const float maxDelta = currentMaxDb - previousMaxDb;
  const float avgDelta = currentAvgDb - previousAvgDb;

  if (maxDelta > AUTOEQ_CONSECUTIVE_TREND_EPS_DB)
  {
    return AUTOEQ_TREND_WORSE;
  }

  if (maxDelta < -AUTOEQ_CONSECUTIVE_TREND_EPS_DB)
  {
    return AUTOEQ_TREND_BETTER;
  }

  // MAX jest w martwej strefie - rozstrzyga AVG.
  if (avgDelta > AUTOEQ_CONSECUTIVE_TREND_EPS_DB)
  {
    return AUTOEQ_TREND_WORSE;
  }

  if (avgDelta < -AUTOEQ_CONSECUTIVE_TREND_EPS_DB)
  {
    return AUTOEQ_TREND_BETTER;
  }

  return AUTOEQ_TREND_SIMILAR;
}

// Punkt O: licznik ma znaczyc naprawde KOLEJNE gorsze wyniki.
// BETTER lub SIMILAR wzgledem POPRZEDNIEGO pomiaru przerywa serie i zeruje licznik.
static uint8_t autoTuneNextConsecutiveWorseCount(uint8_t currentCount, bool currentIsWorse)
{
  if (!currentIsWorse)
  {
    return 0;
  }

  if (currentCount < 255)
  {
    currentCount++;
  }
  return currentCount;
}

static void autoTuneSaveBestSnapshot(const char* reason)
{
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneBestEqGainDb[i] = autoTuneCurrentEqGainDb[i];
    autoTuneBestBandGainDb[i] = autoTuneCurrentEqGainDb[i];
    autoTuneBestBandErrorDb[i] = autoTuneBandErrorDb[i];
    autoTuneBestMeasuredBandDb[i] = measuredBandAnalysisDb[i];
  }

  autoTuneBestReferenceLevelDb = autoTuneReferenceLevelDb;
  autoTuneBestMeasuredTotalDb = measuredTotalDb;
  autoTuneBestTargetNoiseDb = targetNoiseDb;
  autoTuneBestNoiseTotalDb = noiseTotalDb;
  autoTuneBestRampGain = rampGain;
  autoTuneBestRampTotalDb = rampTotalDb;

  autoTuneBestAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
  autoTuneBestMaxAbsErrorDb = autoTuneMaxAbsErrorDb;
  autoTuneBestIteration = autoTuneCorrectionStepCounter;
  autoTuneBestSnapshotValid = true;
  autoTuneConsecutiveWorseCount = 0;
  autoTuneIterationsWithoutBestImprovement = 0;

  Serial.print("[AUTOTUNE] SNAPSHOT: zapisano najlepszy wynik z iteracji ");
  Serial.print(autoTuneBestIteration);
  Serial.print(" | avgAbsError=");
  Serial.print(autoTuneBestAvgAbsErrorDb, 2);
  Serial.print(" dB, maxAbsError=");
  Serial.print(autoTuneBestMaxAbsErrorDb, 2);
  Serial.print(" dB | reason=");
  Serial.println(reason ? reason : "BEST");

  autoTuneFileLogf("NAJLEPSZY WYNIK: iteracja=%u, sredni blad=%.2f dB, maksymalny blad=%.2f dB, powod=%s",
                   autoTuneBestIteration,
                   autoTuneBestAvgAbsErrorDb,
                   autoTuneBestMaxAbsErrorDb,
                   reason ? reason : "BEST");

  autoTuneStatusf("BEST,%s,ITER=%u,AVG=%.2f,MAX=%.2f",
                  autoTuneChannelName(),
                  autoTuneBestIteration,
                  autoTuneBestAvgAbsErrorDb,
                  autoTuneBestMaxAbsErrorDb);
}

static void autoTuneSaveStartFallbackSnapshot()
{
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneStartFallbackEqGainDb[i] = autoTuneCurrentEqGainDb[i];
    autoTuneStartFallbackBandGainDb[i] = autoTuneCurrentEqGainDb[i];
    autoTuneStartFallbackBandErrorDb[i] = autoTuneBandErrorDb[i];
    autoTuneStartFallbackMeasuredBandDb[i] = measuredBandAnalysisDb[i];
  }

  autoTuneStartFallbackReferenceLevelDb = autoTuneReferenceLevelDb;
  autoTuneStartFallbackMeasuredTotalDb = measuredTotalDb;
  autoTuneStartFallbackTargetNoiseDb = targetNoiseDb;
  autoTuneStartFallbackNoiseTotalDb = noiseTotalDb;
  autoTuneStartFallbackRampGain = rampGain;
  autoTuneStartFallbackRampTotalDb = rampTotalDb;
  autoTuneStartFallbackAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
  autoTuneStartFallbackMaxAbsErrorDb = autoTuneMaxAbsErrorDb;
  autoTuneStartFallbackValid = true;

  Serial.print("[AUTOTUNE] START_FALLBACK: zapisano stan poczatkowy EQ=0 | AVG=");
  Serial.print(autoTuneStartFallbackAvgAbsErrorDb, 2);
  Serial.print(" dB, MAX=");
  Serial.print(autoTuneStartFallbackMaxAbsErrorDb, 2);
  Serial.println(" dB - nie uczestniczy w rollbacku");

  autoTuneFileLogf("START_FALLBACK: analysisBands=%u/16 avg=%.2f max=%.2f",
                   autoTuneAnalysisValidWorkBandCount,
                   autoTuneStartFallbackAvgAbsErrorDb,
                   autoTuneStartFallbackMaxAbsErrorDb);
}

static bool autoTunePromoteStartFallbackToBestIfNeeded(const char* reason)
{
  if (autoTuneBestSnapshotValid || !autoTuneStartFallbackValid)
  {
    return false;
  }

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneBestEqGainDb[i] = autoTuneStartFallbackEqGainDb[i];
    autoTuneBestBandGainDb[i] = autoTuneStartFallbackBandGainDb[i];
    autoTuneBestBandErrorDb[i] = autoTuneStartFallbackBandErrorDb[i];
    autoTuneBestMeasuredBandDb[i] = autoTuneStartFallbackMeasuredBandDb[i];
  }

  autoTuneBestReferenceLevelDb = autoTuneStartFallbackReferenceLevelDb;
  autoTuneBestMeasuredTotalDb = autoTuneStartFallbackMeasuredTotalDb;
  autoTuneBestTargetNoiseDb = autoTuneStartFallbackTargetNoiseDb;
  autoTuneBestNoiseTotalDb = autoTuneStartFallbackNoiseTotalDb;
  autoTuneBestRampGain = autoTuneStartFallbackRampGain;
  autoTuneBestRampTotalDb = autoTuneStartFallbackRampTotalDb;
  autoTuneBestAvgAbsErrorDb = autoTuneStartFallbackAvgAbsErrorDb;
  autoTuneBestMaxAbsErrorDb = autoTuneStartFallbackMaxAbsErrorDb;
  autoTuneBestIteration = 0;
  autoTuneBestSnapshotValid = true;

  Serial.print("[AUTOTUNE] START_FALLBACK: brak zwyklego BEST - awaryjnie promuje START do BEST | reason=");
  Serial.println(reason ? reason : "UNKNOWN");
  autoTuneFileLogf("START_FALLBACK_PROMOTE: avg=%.2f max=%.2f reason=%s",
                   autoTuneBestAvgAbsErrorDb,
                   autoTuneBestMaxAbsErrorDb,
                   reason ? reason : "UNKNOWN");
  autoTuneStatusf("BEST,%s,ITER=0,AVG=%.2f,MAX=%.2f",
                  autoTuneChannelName(),
                  autoTuneBestAvgAbsErrorDb,
                  autoTuneBestMaxAbsErrorDb);
  return true;
}

static bool autoTuneWriteGainSnapshotToEq(const float gainDbByNoiseIndex[NOISE_BANDS], const char* reason)
{
  autoTuneDebugPoint("SNAPSHOT RESTORE START");
  Serial.print("[AUTOTUNE] SNAPSHOT: wpisuje snapshot do filtrow EQ | ");
  Serial.println(reason ? reason : "RESTORE");

  if (AUTOEQ_STEP8_WRITE_TO_ADAU)
  {
    if (!autoTuneMuteAudioPathBeforeEqWrite("SNAPSHOT RESTORE"))
    {
      return false;
    }
  }

  for (uint8_t w = 0; w < AUTOEQ_CORRECTION_BAND_COUNT; w++)
  {
    uint8_t noiseIndex = autoEqCorrectionNoiseIndex[w];
    char step8Dbg[96];
    snprintf(step8Dbg, sizeof(step8Dbg), "SNAPSHOT RESTORE FILTER %u/%u %s START", (unsigned)(w + 1), (unsigned)AUTOEQ_CORRECTION_BAND_COUNT, noiseBandName[noiseIndex]);
    autoTuneDebugPoint(step8Dbg);
    float gainDb = gainDbByNoiseIndex[noiseIndex];

    if (!autoTuneWriteOneEqFilterDryRunOrApply(w, gainDb))
    {
      return false;
    }

    autoTuneCurrentEqGainDb[noiseIndex] = gainDb;
  }

  if (AUTOEQ_STEP8_WRITE_TO_ADAU)
  {
    if (!autoTuneUnmuteAudioPathAfterEqWrite("SNAPSHOT RESTORE"))
    {
      return false;
    }
  }

  autoTuneDebugPoint("SNAPSHOT RESTORE END");
  return true;
}

static bool autoTuneRestoreBestSnapshotIfNeeded(const char* reason, bool* restoredOut)
{
  if (restoredOut != nullptr)
  {
    *restoredOut = false;
  }

  if (!autoTuneBestSnapshotValid)
  {
    Serial.println("[AUTOTUNE] SNAPSHOT: brak najlepszego snapshotu - nic nie przywracam");
    return true;
  }

#if AUTOEQ_POINT_E_TEST == 1
  Serial.println("[AUTOTUNE POINT E TEST] Wymuszam blad przywracania BEST");
  autoTuneFinishWithError("POINT E TEST: wymuszony blad przywracania BEST");
  return false;
#endif

  bool different = false;

  for (uint8_t w = 0; w < AUTOEQ_CORRECTION_BAND_COUNT; w++)
  {
    uint8_t noiseIndex = autoEqCorrectionNoiseIndex[w];

    if (fabsf(autoTuneCurrentEqGainDb[noiseIndex] - autoTuneBestEqGainDb[noiseIndex]) > 0.01f)
    {
      different = true;
      break;
    }
  }

#if AUTOEQ_POINT_E_TEST == 2
  if (!different)
  {
    Serial.println("[AUTOTUNE POINT E TEST] Wymuszam ponowne wpisanie BEST + FINAL VERIFY");
    different = true;
  }
#endif

  if (!different)
  {
    Serial.println("[AUTOTUNE] SNAPSHOT: aktualny stan juz jest najlepszy - bez rollbacku");
    return true;
  }

  Serial.print("[AUTOTUNE] SNAPSHOT: rollback do najlepszego wyniku z iteracji ");
  Serial.print(autoTuneBestIteration);
  Serial.print(" | avgAbsError=");
  Serial.print(autoTuneBestAvgAbsErrorDb, 2);
  Serial.print(" dB, maxAbsError=");
  Serial.print(autoTuneBestMaxAbsErrorDb, 2);
  Serial.print(" dB | reason=");
  Serial.println(reason ? reason : "ROLLBACK");

  autoTuneStatusf("ROLLBACK,%s,ITER=%u,AVG=%.2f,MAX=%.2f",
                  autoTuneChannelName(),
                  autoTuneBestIteration,
                  autoTuneBestAvgAbsErrorDb,
                  autoTuneBestMaxAbsErrorDb);

  if (!autoTuneWriteGainSnapshotToEq(autoTuneBestEqGainDb, "BEST"))
  {
    autoTuneFinishWithError("SNAPSHOT: nie udalo sie przywrocic najlepszego ustawienia EQ");
    return false;
  }

  if (restoredOut != nullptr)
  {
    *restoredOut = true;
  }

  Serial.println("[AUTOTUNE] SNAPSHOT: BEST przywrocony poprawnie");
  return true;
}


static const char* autoTuneHumanQualityLabel(float avgErr, float maxErr)
{
  if (avgErr <= 1.0f && maxErr <= 2.0f) return "BARDZO DOBRA";
  if (avgErr <= 1.5f && maxErr <= 3.0f) return "DOBRA";
  if (avgErr <= 2.5f && maxErr <= 5.0f) return "DOSTATECZNA";
  return "WYMAGA DALSZEJ KOREKCJI";
}

static void autoTunePrintHumanTuningSummary(const char* reason)
{
  float startAvg = autoTuneInitialErrorSaved ? autoTuneInitialAvgAbsErrorDb : autoTuneBeforeAvgAbsErrorDb;
  float startMax = autoTuneInitialErrorSaved ? autoTuneInitialMaxAbsErrorDb : autoTuneBeforeMaxAbsErrorDb;
  float finalAvg = autoTuneAvgAbsErrorDb;
  float finalMax = autoTuneMaxAbsErrorDb;

  float improvement = 0.0f;

  if (startAvg > 0.01f)
  {
    improvement = 100.0f * (startAvg - finalAvg) / startAvg;
    improvement = autoTuneLimitFloat(improvement, 0.0f, 100.0f);
  }

  const char* goalText = "NIE OSIAGNIETY";

  // Cel +/-XdB oznacza, ze NAJGORSZE pasmo miesci sie w progu X dB.
  // Nie wolno oceniac celu po srednim bledzie, bo wtedy AVG moze byc <=1 dB,
  // a pojedyncze pasmo nadal moze odstawac np. o 2.5 dB.
  if (finalMax <= AUTOEQ_TARGET_TIGHT_DB)
  {
   goalText = "CEL OSIAGNIETY: +/-1.0 dB";
  }
  else if (finalMax <= AUTOEQ_TARGET_MEDIUM_DB)
  {
   goalText = "BARDZO BLISKO CELU: MAX <= 1.5 dB";
  }
  else
  {
   goalText = "CEL NIEOSIAGNIETY: MAX > 1.5 dB";
  }

  Serial.println();
  Serial.println("=================================");
  Serial.println("WYNIK STROJENIA AUTO EQ");
  Serial.println("=================================");
  Serial.println();
  Serial.println("Przed korekcja:");
  Serial.println();
  Serial.println("Pasmo bylo nierowne.");
  Serial.println("Najwieksze odchylenie od celu:");
  Serial.print(startMax, 2);
  Serial.println(" dB");
  Serial.println();
  Serial.println("Srednie odchylenie od celu:");
  Serial.print(startAvg, 2);
  Serial.println(" dB");
  Serial.println();
  Serial.println("---------------------------------");
  Serial.println();
  Serial.println("Po korekcji:");
  Serial.println();
  Serial.println("Pasmo zostalo poprawione.");
  Serial.println("Najwieksze odchylenie od celu:");
  Serial.print(finalMax, 2);
  Serial.println(" dB");
  Serial.println();
  Serial.println("Srednie odchylenie od celu:");
  Serial.print(finalAvg, 2);
  Serial.println(" dB");
  Serial.println();
  Serial.println("---------------------------------");
  Serial.println();
  Serial.println("Poprawa jakosci pasma:");
  Serial.print(improvement, 0);
  Serial.println(" %");
  Serial.println();
  Serial.println("Liczba wykonanych krokow korekcji EQ:");
  Serial.println(autoTuneCorrectionStepCounter);
  Serial.println();
  Serial.println("Liczba wykonanych pomiarow pasm STEP4/STEP9:");
  Serial.println(autoTuneCompletedBandMeasureCount);
  Serial.println();
  Serial.println("Laczna liczba poprawnych probek pomiarowych:");
  Serial.println(autoTuneTotalValidBandSamples);
  Serial.println();
  Serial.println("Liczba rollbackow:");
  Serial.println(autoTuneRollbackCount);
  Serial.println();
  Serial.println("Najlepszy wynik uzyskano w iteracji:");
  Serial.println(autoTuneBestIteration);
  Serial.println();
  Serial.println("Cel podstawowy strojenia:");
  Serial.println("+/-1.0 dB");
  Serial.println();
  Serial.println("Ocena wyniku:");
  Serial.println(goalText);
  Serial.println();
  Serial.println("Jakosc wyniku:");
  Serial.println(autoTuneHumanQualityLabel(finalAvg, finalMax));
  Serial.println();
  Serial.print("Powod zakonczenia: ");
  Serial.println(reason ? reason : "UNKNOWN");
  Serial.println();
  Serial.println("Opis wyniku:");
  Serial.println("MAX = najwiekszy blad pojedynczego pasma wzgledem celu.");
  Serial.println("AVG = sredni blad wszystkich pasm roboczych.");
  Serial.print("Sygnal koncowy: ");
  Serial.println(autoTuneResultToneText(autoTuneResultToneCountFromFinalMax(finalMax)));
  Serial.println();
  Serial.println("Podsumowanie pasm najlepszego snapshotu:");
  Serial.println("PASMO | POMIAR dB | BLAD dB | GAIN EQ dB");

  for (uint8_t w = 0; w < AUTOEQ_CORRECTION_BAND_COUNT; w++)
  {
    uint8_t noiseIndex = autoEqCorrectionNoiseIndex[w];

    if (!autoTuneBandIsCorrectionActive(noiseIndex)) continue;

    Serial.print(noiseBandName[noiseIndex]);
    Serial.print(" | ");
    Serial.print(autoTuneBestSnapshotValid ? autoTuneBestMeasuredBandDb[noiseIndex] : measuredBandAnalysisDb[noiseIndex], 2);
    Serial.print(" | ");

    float err = autoTuneBestSnapshotValid ? autoTuneBestBandErrorDb[noiseIndex] : autoTuneBandErrorDb[noiseIndex];
    if (err >= 0.0f) Serial.print("+");
    Serial.print(err, 2);
    Serial.print(" | ");

    float gain = autoTuneBestSnapshotValid ? autoTuneBestBandGainDb[noiseIndex] : autoTuneCurrentEqGainDb[noiseIndex];
    if (gain >= 0.0f) Serial.print("+");
    Serial.println(gain, 2);

    autoTuneStatusf("BESTBAND,%s,MEAS=%.2f,ERR=%.2f,GAIN=%.2f",
                    noiseBandName[noiseIndex],
                    autoTuneBestSnapshotValid ? autoTuneBestMeasuredBandDb[noiseIndex] : measuredBandAnalysisDb[noiseIndex],
                    err,
                    gain);
  }

  Serial.println("=================================");
  Serial.println();

  autoTuneStatusf("SUMMARY,%s,START_AVG=%.2f,START_MAX=%.2f,FINAL_AVG=%.2f,FINAL_MAX=%.2f,IMPROVE=%.0f,ROLLBACKS=%u,BEST_ITER=%u",
                  autoTuneChannelName(),
                  startAvg,
                  startMax,
                  finalAvg,
                  finalMax,
                  improvement,
                  autoTuneRollbackCount,
                  autoTuneBestIteration);

  autoTuneStatusf("MEASURE,%s,EQ_STEPS=%u,BAND_MEAS=%u,SAMPLES=%lu",
                  autoTuneChannelName(),
                  autoTuneCorrectionStepCounter,
                  autoTuneCompletedBandMeasureCount,
                  (unsigned long)autoTuneTotalValidBandSamples);
}

static void autoTuneFinalizeAutoEqChannel(const char* reason)
{
  autoTuneDebugDumpRuntimeState("FINALIZE_CHANNEL_ENTRY");

  // Dopiero tutaj wynik jest naprawde koncowy. FINAL VERIFY i ewentualne
  // poprawki po nim sa liczone do limitu 180 s.
  uint32_t finishElapsedMs = (autoTuneChannelStartMs != 0)
                           ? (uint32_t)(millis() - autoTuneChannelStartMs)
                           : 0;
  autoTuneChannelStartMs = 0;
  autoTuneTimeLimitPending = false;
  autoTuneTimeLimitHandling = false;
  Serial.printf("[AUTOTUNE] FINALIZE: zatrzymuje licznik 180 s przy %lu ms | reason=%s\n",
                (unsigned long)finishElapsedMs,
                reason ? reason : "UNKNOWN");
  autoTuneFileLogf("FINALIZE_TIMER_STOP: elapsed=%lu reason=%s",
                   (unsigned long)finishElapsedMs,
                   reason ? reason : "UNKNOWN");

  // Zanim wyslemy BEST/DONE, generator musi dac sie bezpiecznie wylaczyc.
  // Jesli to sie nie uda, wynik nie moze byc raportowany jako sukces.
  if (!autoTuneStopTestNoise())
  {
    autoTuneFinishWithError("FINAL: nie udalo sie bezpiecznie wylaczyc generatora szumu");
    return;
  }

  // Komunikat tylko dla GUI DUE: zaczyna sie etap przekazania/zapisu wynikow kanalu.
  // Nie zmienia algorytmu AutoEQ ani danych wyniku.
  autoTuneStatusCurrentChannelSaveResults("START");

  autoTunePrintHumanTuningSummary(reason);

  // Komunikat tylko dla GUI DUE: wyniki kanalu zostaly przekazane.
  autoTuneStatusCurrentChannelSaveResults("DONE");

  // Generator zostal juz poprawnie wylaczony przed raportowaniem DONE.
  uint8_t resultToneCount = autoTuneResultToneCountFromFinalMax(autoTuneMaxAbsErrorDb);
  autoTunePlayResultTone(resultToneCount);

  // Po sygnale końcowym NIE zostawiamy otwartego toru poprzedniego kanału.
  // Przejście L->R i R->LR zawsze odbywa się z Gain=0 i oboma wyjściami TUNING OFF.
  if (!autoTunePrepareSilentChannelTransition())
  {
    autoTuneFinishWithError("FINAL: nie udalo sie bezpiecznie wyciszyc toru przed zmiana kanalu");
    return;
  }

  autoTuneFileLogf("KONIEC: kanal=%s, wykonane iteracje=%u, najlepsza iteracja=%u, sredni blad=%.2f dB, maksymalny blad=%.2f dB, powod=%s",
                   autoTuneChannelName(),
                   autoTuneCorrectionStepCounter,
                   autoTuneBestIteration,
                   autoTuneAvgAbsErrorDb,
                   autoTuneMaxAbsErrorDb,
                   reason);

  autoTuneStatusf("DONE,%s,ITER=%u,BEST_ITER=%u,AVG=%.2f,MAX=%.2f,REASON=%s",
                  autoTuneChannelName(),
                  autoTuneCorrectionStepCounter,
                  autoTuneBestIteration,
                  autoTuneAvgAbsErrorDb,
                  autoTuneMaxAbsErrorDb,
                  reason);

  // Punkt C: po zakonczeniu L przechodzimy tylko do R.
  // Po R konczymy. Tryb LR_ONLY zaczyna od BOTH i po nim rowniez konczymy.
  if (autoTuneShouldAdvanceLeftToRight())
  {
    char micNameCopy[sizeof(selectedMicName)];
    strncpy(micNameCopy, selectedMicName, sizeof(micNameCopy) - 1);
    micNameCopy[sizeof(micNameCopy) - 1] = '\0';

    Serial.println("[AUTOTUNE] CHANNEL: L zakonczony - przygotowuje strojenie R");

    currentAutoTuneChannel = AUTOTUNE_CHANNEL_RIGHT;

    autoTuneResetRuntimeStateForNewStart();
    strncpy(selectedMicName, micNameCopy, sizeof(selectedMicName) - 1);
    selectedMicName[sizeof(selectedMicName) - 1] = '\0';

    autoTuneRunning = true;
    autoTuneState = AUTOTUNE_WAIT_OPERATOR_CONFIRM;
    micConfirmStartMs = millis();

    autoTuneDebugDumpRuntimeState("START_RIGHT_AFTER_RESET");
    Serial.println("[AUTOTUNE] CHANNEL: RIGHT bedzie strojony tym samym mikrofonem");
    Serial.println("[AUTOTUNE] CHANNEL: czekam 3 s i rozpoczynam pomiar tla dla R");
    return;
  }

#if AUTOEQ_PREX2_FULL_CAL_TEST
  if (!autoTuneRestoreFullMeasurementCalibration())
  {
    autoTuneFinishWithError("FINAL: nie udalo sie przywrocic bazowego toru pomiarowego");
    return;
  }
#endif

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneRollbackResumeMeasureMode = false;
  autoTuneFinalVerifyMeasureMode = false;
  autoTuneFinalVerifyDeadlineOverride = false;
  autoTuneFinalVerifyCompletedForChannel = false;
  autoTunePendingFinishReason[0] = '\0';
  autoTuneChannelStartMs = 0;
  autoTuneTimeLimitPending = false;
  autoTuneTimeLimitHandling = false;
  bandSampleCountRetryCount = 0;

  autoTuneState = AUTOTUNE_BACKGROUND_DONE;
  autoTuneRunning = false;
  autoTuneDebugDumpRuntimeState("FINISH_ALL_CHANNELS_DONE");
}


static void autoTuneContinueAfterFinalVerifyMeasure()
{
  Serial.printf("[AUTOTUNE] FINAL VERIFY: pomiar 6 s zakonczony, SAMPLES=%u\n",
                measuredBandSamples);

  bool refOk = autoTuneComputeReferenceLevelAfterStep4();
  if (!refOk)
  {
    autoTuneFinishWithError("FINAL VERIFY: nie udalo sie policzyc Reference Level");
    return;
  }

  autoTuneComputeBandErrorsAfterStep5();

  uint8_t maxBand = 0;
  float maxAbsErr = -1.0f;
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (!noiseBandIsWork[i] || !autoTuneAnalysisBandValid[i]) continue;
    float a = fabsf(autoTuneBandErrorDb[i]);
    if (a > maxAbsErr)
    {
      maxAbsErr = a;
      maxBand = i;
    }
  }

  Serial.printf("[AUTOTUNE] FINAL VERIFY 60: SAMPLES=%u AVG=%.2f MAX=%.2f REF=%.2f TOTAL=%.2f MAX_BAND=%s ERR=%+.2f SNR=%.2f\n",
                measuredBandSamples,
                autoTuneAvgAbsErrorDb,
                autoTuneMaxAbsErrorDb,
                autoTuneReferenceLevelDb,
                measuredTotalDb,
                noiseBandName[maxBand],
                autoTuneBandErrorDb[maxBand],
                autoTuneBandSnrDb[maxBand]);

  autoTuneFileLogf("FINAL VERIFY 60: kanal=%s samples=%u AVG=%.2f MAX=%.2f REF=%.2f TOTAL=%.2f MAX_BAND=%s ERR=%+.2f SNR=%.2f",
                   autoTuneChannelName(),
                   measuredBandSamples,
                   autoTuneAvgAbsErrorDb,
                   autoTuneMaxAbsErrorDb,
                   autoTuneReferenceLevelDb,
                   measuredTotalDb,
                   noiseBandName[maxBand],
                   autoTuneBandErrorDb[maxBand],
                   autoTuneBandSnrDb[maxBand]);

  autoTuneStatusf("FINAL_VERIFY,%s,N=%u,AVG=%.2f,MAX=%.2f",
                  autoTuneChannelName(),
                  measuredBandSamples,
                  autoTuneAvgAbsErrorDb,
                  autoTuneMaxAbsErrorDb);

  // Ten pomiar dotyczy fizycznie tego samego snapshotu BEST, ale jest dluzszy
  // i bardziej wiarygodny niz pomiar 3 s. Aktualizujemy wiec METRYKI snapshotu,
  // nie jego gainy EQ.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneBestBandErrorDb[i] = autoTuneBandErrorDb[i];
    autoTuneBestMeasuredBandDb[i] = measuredBandAnalysisDb[i];
  }
  autoTuneBestReferenceLevelDb = autoTuneReferenceLevelDb;
  autoTuneBestMeasuredTotalDb = measuredTotalDb;
  autoTuneBestAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
  autoTuneBestMaxAbsErrorDb = autoTuneMaxAbsErrorDb;

  const bool verifyPassed = autoTuneIsMusicTargetReached();

  if (verifyPassed)
  {
    Serial.println("[AUTOTUNE] FINAL VERIFY: PASS - wynik 6 s spelnia TARGET_MUSIC");
    autoTuneFileLogf("FINAL_VERIFY_PASS: avg=%.2f max=%.2f", autoTuneAvgAbsErrorDb, autoTuneMaxAbsErrorDb);
    autoTuneStatusf("FINAL_VERIFY_PASS,%s,AVG=%.2f,MAX=%.2f",
                    autoTuneChannelName(), autoTuneAvgAbsErrorDb, autoTuneMaxAbsErrorDb);

    autoTuneFinalVerifyMeasureMode = false;
    autoTuneFinalVerifyDeadlineOverride = false;

    char reasonCopy[sizeof(autoTunePendingFinishReason)];
    strncpy(reasonCopy, autoTunePendingFinishReason, sizeof(reasonCopy) - 1);
    reasonCopy[sizeof(reasonCopy) - 1] = '\0';
    autoTunePendingFinishReason[0] = '\0';

    // NOWE: potwierdzenie 1.3/2.5 jest bezpiecznym punktem startowym FINE,
    // a nie automatycznym DONE. Jesli 0.8/1.5 nie jest jeszcze osiagniete
    // i mamy czas, przechodzimy do MAX PRIORITY FINE.
    if (selectedTuneAccuracyMode == AUTOTUNE_ACCURACY_PRECISE &&
        !autoTuneIsFineTargetReached() &&
        autoTunePendingFinishReasonAllowsMaxPriorityResume(reasonCopy) &&
        autoTuneCanContinueFineTuning())
    {
      autoTuneFinalVerifyCompletedForChannel = false;

      Serial.println("[AUTOTUNE] FINAL VERIFY: BASE PASS, ale FINE 0.8/1.5 jeszcze nie - MAX PRIORITY FINE");
      autoTuneFileLogf("FINAL_VERIFY_BASE_PASS_TO_MAX_FINE: reason=%s remaining=%lu avg=%.2f max=%.2f",
                       reasonCopy[0] ? reasonCopy : "FINAL_VERIFY_PASS",
                       (unsigned long)autoTuneRemainingOptimizationTimeMs(),
                       autoTuneAvgAbsErrorDb,
                       autoTuneMaxAbsErrorDb);

      if (autoTuneStartMaxPriorityFineFromCurrentMeasure("FINAL_VERIFY_PASS"))
      {
        return;
      }
    }

    if (selectedTuneAccuracyMode == AUTOTUNE_ACCURACY_COARSE)
    {
      Serial.println("[AUTOTUNE] COARSE: FINAL VERIFY potwierdzil 1.30/2.50 -> DONE bez MAX PRIORITY FINE");
      autoTuneFileLogf("COARSE_DONE: avg=%.2f max=%.2f",
                       autoTuneAvgAbsErrorDb,
                       autoTuneMaxAbsErrorDb);
      autoTuneStatusf("COARSE_DONE,%s,AVG=%.2f,MAX=%.2f",
                      autoTuneChannelName(),
                      autoTuneAvgAbsErrorDb,
                      autoTuneMaxAbsErrorDb);
    }

    autoTuneFinalVerifyCompletedForChannel = true;
    autoTuneMaxPriorityFineActive = false;

    // FINAL VERIFY jest pomiarem rozstrzygajacym. Jezeli krotszy pomiar
    // zakonczyl strojenie jako TARGET_FINE, ale 60-probkowy verify
    // potwierdza juz tylko TARGET_MUSIC, nie zostawiamy mylacej etykiety FINE.
    const bool finalVerifyFinePassed = autoTuneIsFineTargetReached();
    const bool pendingReasonClaimsFine =
      (strcmp(reasonCopy, "TARGET_FINE") == 0 ||
       strcmp(reasonCopy, "TARGET_FINE_AFTER_ROLLBACK") == 0 ||
       strcmp(reasonCopy, "TARGET_FINE_START") == 0);

    if (!finalVerifyFinePassed && pendingReasonClaimsFine)
    {
      Serial.printf("[AUTOTUNE] FINAL VERIFY: korekta reason %s -> TARGET_MUSIC_VERIFIED (FINE niepotwierdzone)\n",
                    reasonCopy);
      autoTuneFileLogf("FINAL_VERIFY_REASON_DOWNGRADE: from=%s to=TARGET_MUSIC_VERIFIED avg=%.2f max=%.2f",
                       reasonCopy,
                       autoTuneAvgAbsErrorDb,
                       autoTuneMaxAbsErrorDb);
      strncpy(reasonCopy, "TARGET_MUSIC_VERIFIED", sizeof(reasonCopy) - 1);
      reasonCopy[sizeof(reasonCopy) - 1] = '\0';
    }

    autoTuneFinalizeAutoEqChannel(reasonCopy[0] ? reasonCopy : "FINAL_VERIFY_PASS");
    return;
  }

  Serial.printf("[AUTOTUNE] FINAL VERIFY: FAIL - TARGET_MUSIC niepotwierdzony, AVG=%.2f MAX=%.2f\n",
                autoTuneAvgAbsErrorDb, autoTuneMaxAbsErrorDb);
  autoTuneFileLogf("FINAL_VERIFY_FAIL: avg=%.2f max=%.2f remaining=%lu iter=%u",
                   autoTuneAvgAbsErrorDb,
                   autoTuneMaxAbsErrorDb,
                   (unsigned long)autoTuneRemainingOptimizationTimeMs(),
                   autoTuneCorrectionStepCounter);
  autoTuneStatusf("FINAL_VERIFY_FAIL,%s,AVG=%.2f,MAX=%.2f",
                  autoTuneChannelName(), autoTuneAvgAbsErrorDb, autoTuneMaxAbsErrorDb);

  autoTuneFinalVerifyMeasureMode = false;
  autoTuneFinalVerifyDeadlineOverride = false;
  autoTuneFinalVerifyCompletedForChannel = false;
  autoTunePendingFinishReason[0] = '\0';

  // FINAL VERIFY jest teraz wiarygodnym pomiarem PRZED kolejna korekcja.
  autoTuneBeforeAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
  autoTuneBeforeMaxAbsErrorDb = autoTuneMaxAbsErrorDb;
  autoTuneBeforeErrorSaved = true;
  autoTuneConsecutiveWorseCount = 0;

  const uint32_t remaining = autoTuneRemainingOptimizationTimeMs();
  const bool canCorrectAgain =
      (autoTuneCorrectionStepCounter < AUTOEQ_MAX_CORRECTION_ITERATIONS) &&
      (remaining >= AUTOEQ_FINE_TUNE_MIN_REMAINING_MS);

  if (!canCorrectAgain)
  {
    Serial.printf("[AUTOTUNE] FINAL VERIFY: FAIL, ale brak zapasu na dalsza korekcje (remaining=%lu ms, iter=%u/%u)\n",
                  (unsigned long)remaining,
                  autoTuneCorrectionStepCounter,
                  AUTOEQ_MAX_CORRECTION_ITERATIONS);
    autoTuneFileLogf("FINAL_VERIFY_FAIL_STOP: remaining=%lu iter=%u/%u",
                     (unsigned long)remaining,
                     autoTuneCorrectionStepCounter,
                     AUTOEQ_MAX_CORRECTION_ITERATIONS);
    autoTuneFinalizeAutoEqChannel("FINAL_VERIFY_FAIL_NO_ROOM");
    return;
  }

  // Cel podstawowy nie zostal potwierdzony. Wracamy do korekcji na tym samym BEST,
  // uzywajac aktualnego, 6-sekundowego pomiaru jako punktu startowego.
  autoTuneExtendedFineTuneActive = true;
  autoTuneCorrectionStepCounter++;

  Serial.printf("[AUTOTUNE] FINAL VERIFY: FAIL -> dalsza korekcja, iteracja %u, remaining=%lu ms\n",
                autoTuneCorrectionStepCounter,
                (unsigned long)remaining);
  autoTuneFileLogf("FINAL_VERIFY_RESUME: nextIter=%u remaining=%lu",
                   autoTuneCorrectionStepCounter,
                   (unsigned long)remaining);
  autoTuneStatusf("FINAL_VERIFY_RESUME,%s,N=%u,REMAIN=%lu",
                  autoTuneChannelName(),
                  autoTuneCorrectionStepCounter,
                  (unsigned long)remaining);

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneRollbackResumeMeasureMode = false;

  autoTuneComputeFirstProposedEqAfterStep6();
  if (!autoTuneHandleSkippedBandsAfterStep7())
  {
    return;
  }

  autoTunePrepareEqWriteAfterStep7();
}

static void autoTuneFinishAutoEqChannel(const char* reason)
{
  autoTuneDebugDumpRuntimeState("FINISH_CHANNEL_ENTRY");

  Serial.print("[AUTOTUNE] STEP 10: KONIEC strojenia kanalu ");
  Serial.print(autoTuneChannelName());
  Serial.print(" - ");
  Serial.println(reason ? reason : "UNKNOWN");

  // START_FALLBACK nie bierze udzialu w normalnym strojeniu ani rollbacku.
  // Promujemy go dopiero awaryjnie, jesli kanal konczy sie bez zadnego
  // zwyklego snapshotu BEST (np. START od razu spelnil cel).
  autoTunePromoteStartFallbackToBestIfNeeded(reason);

  bool restoredBest = false;
  if (!autoTuneRestoreBestSnapshotIfNeeded(reason, &restoredBest))
  {
    // autoTuneRestoreBestSnapshotIfNeeded() juz wywolalo autoTuneFinishWithError().
    // Bezwzglednie NIE wolno isc dalej do BEST/DONE ani uruchamiac kolejnego kanalu.
    return;
  }

  // Wariant C: MAX_TIME nie omija FINAL VERIFY. Po upływie 180 s nie wolno już
  // rozpoczynać korekt, ale końcowy BEST ma zostać obowiązkowo sprawdzony 6 s.
  const bool terminalNoMoreCorrection =
      (reason && (strcmp(reason, "MAX_ITERATIONS") == 0 || strcmp(reason, "MAX_ITERATIONS_AFTER_ROLLBACK") == 0));

  if (autoTuneBestSnapshotValid && !autoTuneFinalVerifyCompletedForChannel && !terminalNoMoreCorrection)
  {
    // FINAL VERIFY wykonujemy ZAWSZE na koncowym BEST, niezaleznie od tego,
    // czy BEST trzeba bylo teraz fizycznie przywrocic (restoredBest=true),
    // czy aktualny stan DSP juz jest snapshotem BEST (restoredBest=false).
    strncpy(autoTunePendingFinishReason,
            reason ? reason : "FINAL_VERIFY",
            sizeof(autoTunePendingFinishReason) - 1);
    autoTunePendingFinishReason[sizeof(autoTunePendingFinishReason) - 1] = '\0';

    autoTuneFinalVerifyMeasureMode = true;
    autoTuneFinalVerifyDeadlineOverride = true;
    autoTuneStep9Mode = false;
    autoTuneStep9Requested = false;
    autoTuneRepeatBandMeasureRequested = false;
    autoTuneRollbackResumeMeasureMode = false;

    Serial.printf("[AUTOTUNE] FINAL VERIFY: start na koncowym BEST (restoredBest=%s) - jeden pomiar 6 s przed decyzja DONE/CONTINUE\n",
                  restoredBest ? "TRUE" : "FALSE");
    autoTuneStatusf("FINAL_VERIFY,%s,START", autoTuneChannelName());

    if (autoTuneDelayWithStop(BAND_PRE_MEASURE_SETTLE_MS))
    {
      return;
    }

    autoTuneStartBandMeasure();
    return;
  }

  // Jezeli nie bylo rollbacku, aktualny pomiar dotyczy juz aktualnego (BEST) stanu DSP.
  // Nie ma potrzeby wykonywac drugiego identycznego pomiaru.
  if (autoTuneBestSnapshotValid)
  {
    autoTuneAvgAbsErrorDb = autoTuneBestAvgAbsErrorDb;
    autoTuneMaxAbsErrorDb = autoTuneBestMaxAbsErrorDb;
  }

  autoTuneFinalizeAutoEqChannel(reason);
}


static bool autoTuneMusicTargetReachedForValues(float avgAbsErrorDb, float maxAbsErrorDb)
{
  return (avgAbsErrorDb <= AUTOEQ_TARGET_MUSIC_AVG_DB &&
          maxAbsErrorDb <= AUTOEQ_TARGET_MUSIC_MAX_DB);
}

static bool autoTuneIsMusicTargetReached()
{
  return autoTuneMusicTargetReachedForValues(autoTuneAvgAbsErrorDb, autoTuneMaxAbsErrorDb);
}

static bool autoTuneFineTargetReachedForValues(float avgAbsErrorDb, float maxAbsErrorDb)
{
  return (avgAbsErrorDb <= AUTOEQ_FINE_TARGET_AVG_DB &&
          maxAbsErrorDb <= AUTOEQ_FINE_TARGET_MAX_DB);
}

static bool autoTuneIsFineTargetReached()
{
  return autoTuneFineTargetReachedForValues(autoTuneAvgAbsErrorDb, autoTuneMaxAbsErrorDb);
}

static uint32_t autoTuneRemainingOptimizationTimeMs()
{
  if (autoTuneChannelStartMs == 0)
  {
    return 0;
  }

  uint32_t elapsed = (uint32_t)(millis() - autoTuneChannelStartMs);
  if (elapsed >= AUTOEQ_MAX_TUNING_TIME_MS)
  {
    return 0;
  }

  return AUTOEQ_MAX_TUNING_TIME_MS - elapsed;
}

static bool autoTuneCanContinueFineTuning()
{
  if (autoTuneCorrectionStepCounter >= AUTOEQ_MAX_CORRECTION_ITERATIONS)
  {
    return false;
  }

  return autoTuneRemainingOptimizationTimeMs() >= AUTOEQ_FINE_TUNE_MIN_REMAINING_MS;
}

static void autoTuneEnterOrContinueFineTuning(const char* where)
{
  uint32_t remaining = autoTuneRemainingOptimizationTimeMs();

  if (!autoTuneExtendedFineTuneActive)
  {
    autoTuneExtendedFineTuneActive = true;

    Serial.print("[AUTOTUNE] FINE TUNING: cel podstawowy osiagniety - wykorzystuje pozostaly czas. remaining=");
    Serial.print(remaining);
    Serial.print(" ms, cel fine AVG<=");
    Serial.print(AUTOEQ_FINE_TARGET_AVG_DB, 2);
    Serial.print(" dB, MAX<=");
    Serial.print(AUTOEQ_FINE_TARGET_MAX_DB, 2);
    Serial.println(" dB");

    autoTuneFileLogf("FINE_TUNING_START: where=%s remaining=%lu avg=%.2f max=%.2f fineAvg=%.2f fineMax=%.2f",
                     where ? where : "UNKNOWN",
                     (unsigned long)remaining,
                     autoTuneAvgAbsErrorDb,
                     autoTuneMaxAbsErrorDb,
                     AUTOEQ_FINE_TARGET_AVG_DB,
                     AUTOEQ_FINE_TARGET_MAX_DB);

  }
  else
  {
    Serial.print("[AUTOTUNE] FINE TUNING: kontynuacja, remaining=");
    Serial.print(remaining);
    Serial.println(" ms");

    autoTuneFileLogf("FINE_TUNING_CONTINUE: where=%s remaining=%lu avg=%.2f max=%.2f",
                     where ? where : "UNKNOWN",
                     (unsigned long)remaining,
                     autoTuneAvgAbsErrorDb,
                     autoTuneMaxAbsErrorDb);
  }
}

static bool autoTuneNoBestLimitReached(uint8_t iterationsWithoutBest)
{
  return iterationsWithoutBest >= AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT;
}

static void autoTuneContinueAfterRollbackMeasure()
{
  Serial.println("[AUTOTUNE] ROLLBACK RESUME: pomiar po rollbacku zakonczony");
  Serial.println("[AUTOTUNE] ROLLBACK RESUME: licze nowy Reference Level i bledy");

  bool refOk = autoTuneComputeReferenceLevelAfterStep4();

  if (!refOk)
  {
    autoTuneFinishWithError("ROLLBACK: nie udalo sie policzyc Reference Level po pomiarze kontrolnym");
    return;
  }

  autoTuneComputeBandErrorsAfterStep5();

  // Ten pomiar jest teraz nowym punktem startowym dalszej korekcji.
  // Nie konczymy strojenia, tylko liczymy kolejny krok, juz z mniejsza agresywnoscia.
  autoTuneBeforeMaxAbsErrorDb = autoTuneMaxAbsErrorDb;
  autoTuneBeforeAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
  autoTuneBeforeErrorSaved = true;

  Serial.print("[AUTOTUNE] ROLLBACK RESUME: punkt startowy po rollbacku maxAbsError=");
  Serial.print(autoTuneBeforeMaxAbsErrorDb, 2);
  Serial.print(" dB, avgAbsError=");
  Serial.print(autoTuneBeforeAvgAbsErrorDb, 2);
  Serial.println(" dB");

  autoTuneFileLogf("ROLLBACK RESUME: iteracja=%u, sredni blad=%.2f dB, maksymalny blad=%.2f dB, scale=%.2f",
                   autoTuneCorrectionStepCounter,
                   autoTuneBeforeAvgAbsErrorDb,
                   autoTuneBeforeMaxAbsErrorDb,
                   autoTuneCorrectionStepScale);

  autoTuneStatusf("ROLLBACK_RESUME,%s,N=%u,AVG=%.2f,MAX=%.2f,SCALE=%.2f",
                  autoTuneChannelName(),
                  autoTuneCorrectionStepCounter,
                  autoTuneBeforeAvgAbsErrorDb,
                  autoTuneBeforeMaxAbsErrorDb,
                  autoTuneCorrectionStepScale);

  // Po rollbacku stosujemy te same zasady co w zwyklym STEP10:
  // 1) jesli osiagnelismy cel FINE - konczymy,
  // 2) jesli osiagnelismy cel podstawowy i jest >=10 s zapasu - stroimy dalej,
  // 3) jesli zapasu juz nie ma - konczymy na bezpiecznym BEST.
  if (autoTuneIsFineTargetReached())
  {
    Serial.println("[AUTOTUNE] ROLLBACK RESUME: osiagnieto cel FINE (AVG<=0.8 dB i MAX<=1.5 dB)");
    autoTuneFileLogf("FINE_TARGET_AFTER_ROLLBACK: avg=%.2f max=%.2f",
                     autoTuneAvgAbsErrorDb,
                     autoTuneMaxAbsErrorDb);
    // Zachowujemy dotychczasowy protokol do DUE - nie dodajemy nowego typu statusu.
    autoTuneStatusf("TARGET_MUSIC,%s,AVG=%.2f,MAX=%.2f",
                    autoTuneChannelName(),
                    autoTuneAvgAbsErrorDb,
                    autoTuneMaxAbsErrorDb);
    autoTuneFinishAutoEqChannel("TARGET_FINE_AFTER_ROLLBACK");
    return;
  }

  if (autoTuneIsMusicTargetReached())
  {
    if (autoTuneMaxPriorityFineActive && autoTuneCanContinueFineTuning())
    {
      Serial.println("[AUTOTUNE] ROLLBACK RESUME: MAX PRIORITY aktywny - CORE PASS, kontynuuje FINE bez posredniego FINAL VERIFY");
      autoTuneEnterOrContinueFineTuning("ROLLBACK_RESUME_MAX_PRIORITY");
    }
    else
    {
      Serial.println("[AUTOTUNE] ROLLBACK RESUME: cel podstawowy osiagniety -> natychmiast FINAL VERIFY 60");
      autoTuneFileLogf("TARGET_MUSIC_AFTER_ROLLBACK_EARLY_VERIFY: remaining=%lu avg=%.2f max=%.2f",
                       (unsigned long)autoTuneRemainingOptimizationTimeMs(),
                       autoTuneAvgAbsErrorDb,
                       autoTuneMaxAbsErrorDb);
      autoTuneStatusf("TARGET_MUSIC,%s,AVG=%.2f,MAX=%.2f",
                      autoTuneChannelName(),
                      autoTuneAvgAbsErrorDb,
                      autoTuneMaxAbsErrorDb);
      autoTuneFinishAutoEqChannel("TARGET_MUSIC_AFTER_ROLLBACK_EARLY_VERIFY");
      return;
    }
  }

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneRollbackResumeMeasureMode = false;

  Serial.println("[AUTOTUNE] ROLLBACK RESUME -> STEP 7: licze kolejna, lagodniejsza korekcje");

  autoTuneComputeFirstProposedEqAfterStep6();

  if (!autoTuneHandleSkippedBandsAfterStep7())
  {
    return;
  }

  Serial.println("[AUTOTUNE] ROLLBACK RESUME: STEP 7 -> STEP 8");
  autoTunePrepareEqWriteAfterStep7();
}

static bool autoTuneDeadlineReachedNoLog()
{
  if (autoTuneChannelStartMs == 0)
  {
    return false;
  }

  return autoTuneElapsedLimitReached((uint32_t)(millis() - autoTuneChannelStartMs));
}

static void autoTuneMarkTimeLimitPending(const char* where)
{
  if (autoTuneTimeLimitPending || autoTuneTimeLimitHandling)
  {
    return;
  }

  autoTuneTimeLimitPending = true;

  uint32_t elapsed = (autoTuneChannelStartMs != 0)
                   ? (uint32_t)(millis() - autoTuneChannelStartMs)
                   : 0;

  Serial.print("[AUTOTUNE] HARD TIME LIMIT: wykryty w ");
  Serial.print(where ? where : "UNKNOWN");
  Serial.print(" | ");
  Serial.print(elapsed);
  Serial.print(" ms / ");
  Serial.print(AUTOEQ_MAX_TUNING_TIME_MS);
  Serial.println(" ms");

  autoTuneFileLogf("HARD TIME LIMIT: where=%s elapsed=%lu limit=%lu",
                   where ? where : "UNKNOWN",
                   (unsigned long)elapsed,
                   (unsigned long)AUTOEQ_MAX_TUNING_TIME_MS);

  autoTuneStatusf("TIME_LIMIT,%s,ELAPSED=%lu,LIMIT=%lu",
                  autoTuneChannelName(),
                  (unsigned long)elapsed,
                  (unsigned long)AUTOEQ_MAX_TUNING_TIME_MS);
}

static void autoTuneHandlePendingTimeLimit(const char* where)
{
  if (!autoTuneRunning || autoTuneTimeLimitHandling)
  {
    return;
  }

  if (!autoTuneTimeLimitPending && !autoTuneDeadlineReachedNoLog())
  {
    return;
  }

  autoTuneMarkTimeLimitPending(where);
  autoTuneTimeLimitHandling = true;
  autoTuneTimeLimitPending = false;

  Serial.println("[AUTOTUNE] HARD TIME LIMIT: zatrzymuje dalsze strojenie");

  if (autoTuneBestSnapshotValid)
  {
    Serial.println("[AUTOTUNE] HARD TIME LIMIT: koncze na najlepszym snapshotcie BEST");
    autoTuneFinishAutoEqChannel("MAX_TIME");
  }
  else
  {
    Serial.println("[AUTOTUNE] HARD TIME LIMIT: brak snapshotu BEST - koncze ERROR");
    autoTuneFinishWithError("Przekroczono limit 180 s przed uzyskaniem poprawnego snapshotu BEST");
  }
}

static bool autoTuneIsChannelTimeLimitExceeded()
{
  if (!autoTuneDeadlineReachedNoLog())
  {
    return false;
  }

  autoTuneMarkTimeLimitPending("STEP10");
  return true;
}

static void autoTuneHandleStep10DecisionAfterStep9(float avgImprovement, float maxImprovement)
{
  Serial.println("[AUTOTUNE] STEP 10: Decyzja po ponownym pomiarze");

  Serial.print("[AUTOTUNE] STEP 10: Iteracja ");
  Serial.print(autoTuneCorrectionStepCounter);
  Serial.print("/");
  Serial.println(AUTOEQ_MAX_CORRECTION_ITERATIONS);

  Serial.print("[AUTOTUNE] STEP 10: Cel sukcesu AVG<=");
  Serial.print(AUTOEQ_TARGET_MUSIC_AVG_DB, 1);
  Serial.print(" dB AND MAX<=");
  Serial.print(AUTOEQ_TARGET_MUSIC_MAX_DB, 1);
  Serial.println(" dB");

  if (autoTuneChannelStartMs != 0)
  {
    uint32_t elapsed = millis() - autoTuneChannelStartMs;
    Serial.print("[AUTOTUNE] STEP 10: Czas strojenia kanalu = ");
    Serial.print(elapsed);
    Serial.print(" ms / ");
    Serial.print(AUTOEQ_MAX_TUNING_TIME_MS);
    Serial.println(" ms");
  }

  bool currentResultBetterThanBest = autoTuneIsCurrentResultBetterThanBest();

  // Rollback po "2 kolejnych pogorszeniach" musi patrzec na kolejnosc pomiarow,
  // nie na odleglosc od historycznego BEST. autoTuneBefore* zawiera wynik
  // bezposrednio sprzed aktualnej korekcji (STEP 9: BEFORE).
  AutoTuneResultTrend trendVsPrevious = autoTuneCompareCurrentToPrevious(
    autoTuneBeforeAvgAbsErrorDb,
    autoTuneBeforeMaxAbsErrorDb,
    autoTuneAvgAbsErrorDb,
    autoTuneMaxAbsErrorDb);

  const char* trendName = "SIMILAR";
  if (trendVsPrevious == AUTOEQ_TREND_BETTER) trendName = "BETTER";
  else if (trendVsPrevious == AUTOEQ_TREND_WORSE) trendName = "WORSE";

  Serial.print("[AUTOTUNE] STEP 10: TREND vs POPRZEDNI pomiar = ");
  Serial.print(trendName);
  Serial.print(" | PREV AVG/MAX=");
  Serial.print(autoTuneBeforeAvgAbsErrorDb, 2);
  Serial.print("/");
  Serial.print(autoTuneBeforeMaxAbsErrorDb, 2);
  Serial.print(" dB -> NOW AVG/MAX=");
  Serial.print(autoTuneAvgAbsErrorDb, 2);
  Serial.print("/");
  Serial.print(autoTuneMaxAbsErrorDb, 2);
  Serial.print(" dB | eps=");
  Serial.println(AUTOEQ_CONSECUTIVE_TREND_EPS_DB, 2);

  if (currentResultBetterThanBest)
  {
    autoTuneSaveBestSnapshot("STEP10_BETTER_RESULT");
  }
  else
  {
    autoTuneIterationsWithoutBestImprovement++;

    Serial.print("[AUTOTUNE] STEP 10: Brak nowego najlepszego wyniku przez iteracji=");
    Serial.print(autoTuneIterationsWithoutBestImprovement);
    Serial.print("/");
    Serial.println(AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT);

    autoTuneStatusf("NO_BEST,%s,COUNT=%u,LIMIT=%u",
                    autoTuneChannelName(),
                    autoTuneIterationsWithoutBestImprovement,
                    AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT);

    const bool currentResultWorseThanPrevious = (trendVsPrevious == AUTOEQ_TREND_WORSE);

    autoTuneConsecutiveWorseCount =
      autoTuneNextConsecutiveWorseCount(autoTuneConsecutiveWorseCount, currentResultWorseThanPrevious);

    if (currentResultWorseThanPrevious)
    {
      Serial.print("[AUTOTUNE] STEP 10: Wynik gorszy od POPRZEDNIEGO pomiaru, licznik KOLEJNYCH pogorszen=");
      Serial.print(autoTuneConsecutiveWorseCount);
      Serial.print("/");
      Serial.println(AUTOEQ_MAX_CONSECUTIVE_WORSE);
    }
    else if (trendVsPrevious == AUTOEQ_TREND_BETTER)
    {
      Serial.println("[AUTOTUNE] STEP 10: Wynik lepszy od POPRZEDNIEGO (ale nie nowy BEST) - seria pogorszen przerwana, licznik=0");
    }
    else
    {
      Serial.println("[AUTOTUNE] STEP 10: Wynik podobny do POPRZEDNIEGO - seria pogorszen przerwana, licznik=0");
    }
  }

  // Rozszerzony FINE TUNING:
  // - cel podstawowy 1.3/2.5 nadal oznacza, ze mamy juz bezpieczny wynik,
  // - ale jesli zostalo co najmniej 10 s, nie marnujemy reszty limitu 180 s,
  // - kontynuujemy malymi krokami (max 0.5 dB), caly czas zachowujac BEST,
  // - konczymy natychmiast po osiagnieciu celu FINE 0.8/1.5.
  if (autoTuneIsFineTargetReached())
  {
    Serial.println("[AUTOTUNE] STEP 10: Cel FINE osiagniety (AVG<=0.8 dB i MAX<=1.5 dB) - koncze strojenie");
    autoTuneFileLogf("FINE_TARGET: avg=%.2f dB, max=%.2f dB, avgLimit=%.2f dB, maxLimit=%.2f dB",
                     autoTuneAvgAbsErrorDb,
                     autoTuneMaxAbsErrorDb,
                     AUTOEQ_FINE_TARGET_AVG_DB,
                     AUTOEQ_FINE_TARGET_MAX_DB);
    // Zachowujemy dotychczasowy protokol do DUE - nie dodajemy nowego typu statusu.
    autoTuneStatusf("TARGET_MUSIC,%s,AVG=%.2f,MAX=%.2f",
                    autoTuneChannelName(),
                    autoTuneAvgAbsErrorDb,
                    autoTuneMaxAbsErrorDb);
    autoTuneFinishAutoEqChannel("TARGET_FINE");
    return;
  }

  if (autoTuneIsMusicTargetReached())
  {
    if (autoTuneMaxPriorityFineActive)
    {
      // Obowiazkowy FINAL VERIFY celu podstawowego byl juz wykonany PRZED
      // wejsciem do MAX PRIORITY. Nie marnujemy teraz ~7.5 s po kazdym
      // malym ruchu. Kontynuujemy do 0.8/1.5, braku czasu albo zabezpieczenia BEST.
      if (!autoTuneCanContinueFineTuning())
      {
        Serial.println("[AUTOTUNE] MAX PRIORITY FINE: CORE nadal PASS, ale brak czasu na kolejny ruch -> koncze na BEST");
        autoTuneFileLogf("MAX_PRIORITY_STOP_NO_ROOM: remaining=%lu avg=%.2f max=%.2f",
                         (unsigned long)autoTuneRemainingOptimizationTimeMs(),
                         autoTuneAvgAbsErrorDb,
                         autoTuneMaxAbsErrorDb);
        autoTuneFinishAutoEqChannel("MAX_FINE_NO_ROOM");
        return;
      }

      autoTuneEnterOrContinueFineTuning("STEP10_MAX_PRIORITY");
      Serial.println("[AUTOTUNE] MAX PRIORITY FINE: CORE PASS - kontynuuje bez posredniego FINAL VERIFY");
    }
    else
    {
      // Wariant C pozostaje bez zmian dla pierwszego osiagniecia celu podstawowego:
      // najpierw obowiazkowo FINAL VERIFY 60.
      Serial.println("[AUTOTUNE] STEP 10: Cel podstawowy osiagniety -> natychmiast FINAL VERIFY 60");
      autoTuneFileLogf("TARGET_MUSIC_EARLY_VERIFY: avg=%.2f max=%.2f remaining=%lu",
                       autoTuneAvgAbsErrorDb,
                       autoTuneMaxAbsErrorDb,
                       (unsigned long)autoTuneRemainingOptimizationTimeMs());
      autoTuneStatusf("TARGET_MUSIC,%s,AVG=%.2f,MAX=%.2f",
                      autoTuneChannelName(),
                      autoTuneAvgAbsErrorDb,
                      autoTuneMaxAbsErrorDb);
      autoTuneFinishAutoEqChannel("TARGET_MUSIC_EARLY_VERIFY");
      return;
    }
  }

  if (autoTuneNoBestLimitReached(autoTuneIterationsWithoutBestImprovement))
  {
    Serial.println("[AUTOTUNE] STEP 10: Brak poprawy najlepszego snapshotu przez 12 iteracji - koncze na najlepszym wyniku");
    autoTuneFileLogf("STOP_NO_BEST_IMPROVEMENT: count=%u, limit=%u, bestIter=%u, bestAvg=%.2f, bestMax=%.2f",
                     autoTuneIterationsWithoutBestImprovement,
                     AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT,
                     autoTuneBestIteration,
                     autoTuneBestAvgAbsErrorDb,
                     autoTuneBestMaxAbsErrorDb);
    autoTuneStatusf("STOP_NO_BEST,%s,COUNT=%u,LIMIT=%u,BEST_ITER=%u",
                    autoTuneChannelName(),
                    autoTuneIterationsWithoutBestImprovement,
                    AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT,
                    autoTuneBestIteration);
    autoTuneFinishAutoEqChannel("NO_BEST_IMPROVEMENT_12_ITER");
    return;
  }

  if (autoTuneIsChannelTimeLimitExceeded())
  {
    Serial.println("[AUTOTUNE] STEP 10: Przekroczono limit czasu strojenia - uruchamiam wspolna obsluge HARD TIME LIMIT");
    autoTuneHandlePendingTimeLimit("STEP10");
    return;
  }

  if (autoTuneConsecutiveWorseCount >= AUTOEQ_MAX_CONSECUTIVE_WORSE)
  {
    Serial.println("[AUTOTUNE] STEP 10: Dwa kolejne pomiary sa realnie gorsze od swoich poprzednikow - rollback i kontynuacja");

    autoTuneRollbackCount++;
    autoTuneCorrectionStepScale *= AUTOEQ_ROLLBACK_STEP_SCALE_MULT;

    if (autoTuneCorrectionStepScale < AUTOEQ_MIN_CORRECTION_STEP_SCALE)
    {
      autoTuneCorrectionStepScale = AUTOEQ_MIN_CORRECTION_STEP_SCALE;
    }

    Serial.print("[AUTOTUNE] STEP 10: Rollback nr ");
    Serial.print(autoTuneRollbackCount);
    Serial.print(" - nowa agresywnosc kolejnych korekcji = ");
    Serial.println(autoTuneCorrectionStepScale, 2);

    autoTuneStatusf("ROLLBACK_CONTINUE,%s,COUNT=%u,SCALE=%.2f",
                    autoTuneChannelName(),
                    autoTuneRollbackCount,
                    autoTuneCorrectionStepScale);

    bool rollbackRestored = false;
    if (!autoTuneRestoreBestSnapshotIfNeeded("ROLLBACK_CONTINUE_AFTER_2_CONSECUTIVE_WORSE", &rollbackRestored))
    {
      // Blad przywracania BEST jest stanem krytycznym dla AutoEQ.
      // Funkcja przywracajaca juz wykonala ERROR cleanup.
      return;
    }

    if (!autoTuneRunning)
    {
      return;
    }

    autoTuneConsecutiveWorseCount = 0;

    if (autoTuneBestSnapshotValid)
    {
      autoTuneBeforeAvgAbsErrorDb = autoTuneBestAvgAbsErrorDb;
      autoTuneBeforeMaxAbsErrorDb = autoTuneBestMaxAbsErrorDb;
      autoTuneBeforeErrorSaved = true;
    }

    if (autoTuneCorrectionStepCounter >= AUTOEQ_MAX_CORRECTION_ITERATIONS)
    {
      Serial.println("[AUTOTUNE] STEP 10: Rollback wykonany, ale osiagnieto limit iteracji - koncze na najlepszym snapshotcie");
      autoTuneFinishAutoEqChannel("MAX_ITERATIONS_AFTER_ROLLBACK");
      return;
    }

    autoTuneCorrectionStepCounter++;

    Serial.print("[AUTOTUNE] STEP 10: Po rollbacku nie koncze strojenia. Uruchamiam pomiar kontrolny przed iteracja nr ");
    Serial.println(autoTuneCorrectionStepCounter);

    autoTuneFileLogf("ROLLBACK_CONTINUE: count=%u, nextIter=%u, scale=%.2f",
                     autoTuneRollbackCount,
                     autoTuneCorrectionStepCounter,
                     autoTuneCorrectionStepScale);

    // Po rollbacku aktualne ustawienia filtrow sa z najlepszego snapshotu.
    // Musimy ponownie zmierzyc pasmo w tym stanie, zeby kolejna korekcja
    // byla liczona od prawdziwego, aktualnego pomiaru, a nie od zlego wyniku.
    autoTuneStep9Mode = false;
    autoTuneStep9Requested = false;
    autoTuneRepeatBandMeasureRequested = false;
    autoTuneRollbackResumeMeasureMode = true;

    Serial.print("[AUTOTUNE] STEP 10: Stabilizacja po rollbacku ");
    Serial.print(BAND_PRE_MEASURE_SETTLE_MS);
    Serial.println(" ms");
    if (autoTuneDelayWithStop(BAND_PRE_MEASURE_SETTLE_MS)) return;

    autoTuneStartBandMeasure();
    return;
  }

  if (autoTuneCorrectionStepCounter >= AUTOEQ_MAX_CORRECTION_ITERATIONS)
  {
    // Limit iteracji jest warunkiem STOP, a nie alternatywnym kryterium sukcesu.
    // autoTuneFinishAutoEqChannel() przywroci BEST, jesli aktualny wynik nie jest najlepszy.
    Serial.println("[AUTOTUNE] STEP 10: Osiagnieto maksymalna liczbe iteracji - STOP na najlepszym snapshotcie");
    autoTuneFinishAutoEqChannel("MAX_ITERATIONS");
    return;
  }

  autoTuneCorrectionStepCounter++;

  Serial.print("[AUTOTUNE] STEP 10: Uruchamiam kolejna iteracje AutoEQ nr ");
  Serial.println(autoTuneCorrectionStepCounter);

  autoTuneFileLogf("ITERACJA %u: sredni blad=%.2f dB, maksymalny blad=%.2f dB, poprawa=%.2f dB",
                   autoTuneCorrectionStepCounter,
                   autoTuneAvgAbsErrorDb,
                   autoTuneMaxAbsErrorDb,
                   avgImprovement);

  autoTuneStatusf("ITER,%s,N=%u,AVG=%.2f,MAX=%.2f,IMPROVE=%.2f",
                  autoTuneChannelName(),
                  autoTuneCorrectionStepCounter,
                  autoTuneAvgAbsErrorDb,
                  autoTuneMaxAbsErrorDb,
                  avgImprovement);

  // Pomiar po STEP9 staje sie punktem startowym nastepnej iteracji.
  autoTuneBeforeMaxAbsErrorDb = autoTuneMaxAbsErrorDb;
  autoTuneBeforeAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
  autoTuneBeforeErrorSaved = true;

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRepeatBandMeasureRequested = false;

  Serial.print("[AUTOTUNE] STEP 10: Blad PRZED kolejna korekcja: maxAbsError=");
  Serial.print(autoTuneBeforeMaxAbsErrorDb, 2);
  Serial.print(" dB, avgAbsError=");
  Serial.print(autoTuneBeforeAvgAbsErrorDb, 2);
  Serial.println(" dB");

  Serial.println("[AUTOTUNE] STEP 10 -> STEP 7");

  autoTuneComputeFirstProposedEqAfterStep6();

  if (!autoTuneHandleSkippedBandsAfterStep7())
  {
    return;
  }

  Serial.println("[AUTOTUNE] STEP 7 -> STEP 8");

  autoTunePrepareEqWriteAfterStep7();
}

static void autoTuneHandleStep9AfterCorrectionMeasure()
{
  Serial.println("[AUTOTUNE] STEP 9: Ponowny pomiar po zapisaniu EQ");

  bool refOk = autoTuneComputeReferenceLevelAfterStep4();

  if (!refOk)
  {
    autoTuneFinishWithError("STEP9: nie udalo sie policzyc Reference Level po korekcji");
    return;
  }

  Serial.println("[AUTOTUNE] STEP 9: Reference Level po korekcji policzony poprawnie");

  autoTuneComputeBandErrorsAfterStep5();

  Serial.print("[AUTOTUNE] STEP 9: BEFORE maxAbsError=");
  Serial.print(autoTuneBeforeMaxAbsErrorDb, 2);
  Serial.print(" dB, avgAbsError=");
  Serial.print(autoTuneBeforeAvgAbsErrorDb, 2);
  Serial.println(" dB");

  Serial.print("[AUTOTUNE] STEP 9: AFTER  maxAbsError=");
  Serial.print(autoTuneMaxAbsErrorDb, 2);
  Serial.print(" dB, avgAbsError=");
  Serial.print(autoTuneAvgAbsErrorDb, 2);
  Serial.println(" dB");

  float avgImprovement = autoTuneBeforeAvgAbsErrorDb - autoTuneAvgAbsErrorDb;
  float maxImprovement = autoTuneBeforeMaxAbsErrorDb - autoTuneMaxAbsErrorDb;

  Serial.print("[AUTOTUNE] STEP 9: Poprawa avgAbsError = ");
  Serial.print(avgImprovement, 2);
  Serial.println(" dB");

  Serial.print("[AUTOTUNE] STEP 9: Poprawa maxAbsError = ");
  Serial.print(maxImprovement, 2);
  Serial.println(" dB");

  if (avgImprovement > 0.0f)
  {
    Serial.println("[AUTOTUNE] STEP 9: WYNIK OK - korekcja zmniejszyla sredni blad");
  }
  else
  {
    Serial.println("[AUTOTUNE] STEP 9: UWAGA - korekcja NIE zmniejszyla sredniego bledu");
  }

  autoTuneStatusf("RESULT,%s,AVG_B=%.2f,AVG_A=%.2f,MAX_B=%.2f,MAX_A=%.2f,OK=%u",
                  autoTuneChannelName(),
                  autoTuneBeforeAvgAbsErrorDb,
                  autoTuneAvgAbsErrorDb,
                  autoTuneBeforeMaxAbsErrorDb,
                  autoTuneMaxAbsErrorDb,
                  (avgImprovement > 0.0f) ? 1 : 0);

  Serial.println("[AUTOTUNE] STEP 9: Koniec pomiaru kontrolnego po korekcji");
  Serial.println("[AUTOTUNE] STEP 9 -> STEP 10");

  autoTuneHandleStep10DecisionAfterStep9(avgImprovement, maxImprovement);
}


static void autoTuneClearMaxPriorityBandMask()
{
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneMaxPriorityBandMask[i] = false;
  }
}

static uint8_t autoTuneBuildMaxPriorityBandMask()
{
  autoTuneClearMaxPriorityBandMask();

  if (!autoTuneMaxPriorityFineActive)
  {
    return 0;
  }

  uint8_t selected = 0;

  for (uint8_t slot = 0; slot < AUTOEQ_MAX_PRIORITY_FINE_BAND_COUNT; slot++)
  {
    int8_t bestIndex = -1;
    float bestAbsError = -1.0f;

    for (uint8_t i = 0; i < NOISE_BANDS; i++)
    {
      // MAX PRIORITY dotyczy wylacznie oficjalnego CORE.
      if (!noiseBandIsWork[i]) continue;
      if (!autoTuneAnalysisBandValid[i]) continue;
      if (autoTuneMaxPriorityBandMask[i]) continue;

      float a = fabsf(autoTuneBandErrorDb[i]);

      // Pasma juz wyraznie lepsze od celu sredniego zostawiamy w spokoju.
      if (a < AUTOEQ_MAX_PRIORITY_FINE_MIN_ERROR_DB) continue;

      if (a > bestAbsError)
      {
        bestAbsError = a;
        bestIndex = (int8_t)i;
      }
    }

    if (bestIndex < 0)
    {
      break;
    }

    autoTuneMaxPriorityBandMask[(uint8_t)bestIndex] = true;
    selected++;
  }

  Serial.print("[AUTOTUNE] MAX PRIORITY FINE: aktywne pasma=");
  Serial.print(selected);
  Serial.print(" [");

  bool first = true;
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (!autoTuneMaxPriorityBandMask[i]) continue;
    if (!first) Serial.print(", ");
    first = false;
    Serial.print(noiseBandName[i]);
    Serial.print(" ");
    if (autoTuneBandErrorDb[i] >= 0.0f) Serial.print("+");
    Serial.print(autoTuneBandErrorDb[i], 2);
    Serial.print("dB");
  }
  Serial.println("]");

  autoTuneFileLogf("MAX_PRIORITY_MASK: count=%u max=%.2f avg=%.2f",
                   selected,
                   autoTuneMaxAbsErrorDb,
                   autoTuneAvgAbsErrorDb);

  return selected;
}

static bool autoTunePendingFinishReasonAllowsMaxPriorityResume(const char* reason)
{
  if (reason == nullptr || reason[0] == '\0') return true;

  // Te powody oznaczaja, ze algorytm swiadomie zakonczyl dalsze szukanie.
  if (strcmp(reason, "MAX_TIME") == 0) return false;
  if (strcmp(reason, "MAX_ITERATIONS") == 0) return false;
  if (strcmp(reason, "MAX_ITERATIONS_AFTER_ROLLBACK") == 0) return false;
  if (strcmp(reason, "NO_BEST_IMPROVEMENT_12_ITER") == 0) return false;
  if (strcmp(reason, "FINAL_VERIFY_FAIL_NO_ROOM") == 0) return false;
  if (strcmp(reason, "MAX_FINE_NO_ROOM") == 0) return false;

  return true;
}

static bool autoTuneStartMaxPriorityFineFromCurrentMeasure(const char* where)
{
  if (!AUTOEQ_MAX_PRIORITY_FINE_ENABLE) return false;
  if (selectedTuneAccuracyMode != AUTOTUNE_ACCURACY_PRECISE) return false;
  if (autoTuneIsFineTargetReached()) return false;
  if (!autoTuneCanContinueFineTuning()) return false;

  autoTuneExtendedFineTuneActive = true;
  autoTuneMaxPriorityFineActive = true;

  autoTuneEnterOrContinueFineTuning(where ? where : "MAX_PRIORITY");
  autoTuneClearMaxPriorityBandMask();

  // Aktualny pomiar (najczesciej FINAL VERIFY 60) staje sie punktem
  // odniesienia dla pierwszego ruchu MAX PRIORITY.
  autoTuneBeforeAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
  autoTuneBeforeMaxAbsErrorDb = autoTuneMaxAbsErrorDb;
  autoTuneBeforeErrorSaved = true;
  autoTuneConsecutiveWorseCount = 0;

  if (autoTuneCorrectionStepCounter >= AUTOEQ_MAX_CORRECTION_ITERATIONS)
  {
    return false;
  }

  autoTuneCorrectionStepCounter++;

  Serial.print("[AUTOTUNE] MAX PRIORITY FINE: START/RESUME, iteracja ");
  Serial.print(autoTuneCorrectionStepCounter);
  Serial.print(", remaining=");
  Serial.print(autoTuneRemainingOptimizationTimeMs());
  Serial.println(" ms");

  autoTuneFileLogf("MAX_PRIORITY_START: where=%s nextIter=%u remaining=%lu avg=%.2f max=%.2f",
                   where ? where : "UNKNOWN",
                   autoTuneCorrectionStepCounter,
                   (unsigned long)autoTuneRemainingOptimizationTimeMs(),
                   autoTuneAvgAbsErrorDb,
                   autoTuneMaxAbsErrorDb);

  autoTuneStatusf("MAX_FINE,%s,START,N=%u,AVG=%.2f,MAX=%.2f",
                  autoTuneChannelName(),
                  autoTuneCorrectionStepCounter,
                  autoTuneAvgAbsErrorDb,
                  autoTuneMaxAbsErrorDb);

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneRollbackResumeMeasureMode = false;
  autoTuneFinalVerifyCompletedForChannel = false;

  autoTuneComputeFirstProposedEqAfterStep6();

  if (!autoTuneHandleSkippedBandsAfterStep7())
  {
    return true; // obsluga retry/error przejela sterowanie
  }

  autoTunePrepareEqWriteAfterStep7();
  return true;
}

static void autoTuneComputeFirstProposedEqAfterStep6()
{
  Serial.println("[AUTOTUNE] STEP 7: Przeliczenie error[i] na propozycje korekcji EQ wedlug logiki Teensy");
  Serial.println("[AUTOTUNE] STEP 7: Na tym etapie NIE zapisujemy jeszcze filtrow do ADAU");

  // Komunikat tylko dla GUI DUE.
  // Kazde wejscie w STEP 7 oznacza nowe przeliczenie EQ,
  // rowniez po rollbacku albo po kolejnym pomiarze.
  autoTuneStatusCurrentChannelEqCalculation("START");

  uint8_t correctedBands = 0;
  uint8_t skippedBands = 0;

  uint8_t maxPrioritySelected = 0;
  if (autoTuneMaxPriorityFineActive)
  {
    maxPrioritySelected = autoTuneBuildMaxPriorityBandMask();
    Serial.print("[AUTOTUNE] STEP 7: MAX PRIORITY FINE - zamrazam pozostale pasma CORE oraz EDGE, wybrane=");
    Serial.println(maxPrioritySelected);
  }
  else
  {
    autoTuneClearMaxPriorityBandMask();
  }

  float dynamicMaxStepDbForThisIteration = autoTuneGetDynamicMaxSingleIterationChangeDb();

  Serial.print("[AUTOTUNE] STEP 7: dynamiczny limit zmiany filtra maxStep=+/-");
  Serial.print(dynamicMaxStepDbForThisIteration, 1);
  Serial.print(" dB przy AVG=");
  Serial.print(autoTuneAvgAbsErrorDb, 2);
  Serial.println(" dB");

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneProposedEqGainDb[i] = 0.0f;
    autoTuneBandCanBeCorrected[i] = false;

    if (!autoTuneBandIsCorrectionActive(i))
    {
      continue;
    }

    const bool isEdgeBand = autoTuneIsEdgeNoiseIndex(i);

    // MAX PRIORITY: korygujemy tylko 1-3 najgorsze pasma CORE.
    // EDGE oraz pozostale dobre pasma zachowuja aktualne gainy i nie sa
    // liczone jako "skipped", bo jest to celowe zamrozenie.
    if (autoTuneMaxPriorityFineActive &&
        (isEdgeBand || !autoTuneMaxPriorityBandMask[i]))
    {
      continue;
    }

    if (!autoTuneBandPassesBasicReliability(i))
    {
      // EDGE nie moze blokowac ani wydluzac strojenia CORE.
      // Dla EDGE tylko logujemy brak korekcji; retry/error pozostaje domena CORE.
      if (!isEdgeBand)
      {
        skippedBands++;
      }

      autoTunePrintChannelTag("EQ PROPOSE");
      Serial.print(noiseBandName[i]);
      Serial.print(" SKIP CAL=");
      Serial.print(measuredBandAnalysisDb[i], 2);
      Serial.print(" RAW=");
      Serial.print(measuredBandDb[i], 2);
      Serial.print(" dB floor=");
      Serial.print(autoTuneBandNoiseFloorDb[i], 2);
      Serial.print(" dB SNR");
      Serial.print(autoTuneBandSnrRelation(i));
      Serial.print(autoTuneBandSnrDb[i], 2);
      Serial.print(" dB reason=");
      Serial.println(autoTuneBandReliabilityReason(i));

      autoTuneFileLogf("M_SNR_SKIP: %s measured=%.2f floor=%.2f floorType=%s snr%s%.2f reason=%s",
                       noiseBandName[i],
                       measuredBandDb[i],
                       autoTuneBandNoiseFloorDb[i],
                       autoTuneBandNoiseFloorUpperBound[i] ? "UPPER_BOUND" : "MEASURED",
                       autoTuneBandSnrRelation(i),
                       autoTuneBandSnrDb[i],
                       autoTuneBandReliabilityReason(i));

      continue;
    }

    autoTuneBandCanBeCorrected[i] = true;

    float correction = autoTuneBandErrorDb[i];

    float baseFactor = 0.5f;

    if (fabsf(correction) > 6.0f)
    {
      baseFactor = 1.0f;
    }
    else if (fabsf(correction) > 3.0f)
    {
      baseFactor = 0.75f;
    }

    float iterationFactor = 1.0f / (1.0f + 0.05f * (float)autoTuneCorrectionStepCounter);

    if (fabsf(correction) > 6.0f)
    {
      iterationFactor = 1.0f;
    }

    if (autoTuneMaxPriorityFineActive &&
        iterationFactor < AUTOEQ_MAX_PRIORITY_ITERATION_FACTOR_MIN)
    {
      iterationFactor = AUTOEQ_MAX_PRIORITY_ITERATION_FACTOR_MIN;
    }

    float factor = baseFactor * iterationFactor * autoTuneCorrectionStepScale;

    float currentGain = autoTuneCurrentEqGainDb[i];

    // Jak w logice Teensy: nie wykonujemy pelnego skoku naraz.
    // Dodatkowo ograniczamy maksymalna zmiane jednego filtra w jednej iteracji,
    // zeby uniknac sluchowego efektu: ciemno -> ostro -> ciemno.
    float rawDeltaGain = factor * 0.5f * correction;
    float dynamicMaxStepDb = autoTuneGetDynamicMaxSingleIterationChangeDb();
    if (isEdgeBand && dynamicMaxStepDb > AUTOEQ_EDGE_MAX_STEP_DB)
    {
      dynamicMaxStepDb = AUTOEQ_EDGE_MAX_STEP_DB;
    }

    float limitedDeltaGain = autoTuneLimitFloat(
                             rawDeltaGain,
                             -dynamicMaxStepDb,
                              dynamicMaxStepDb
                           );

    float nullNeighborAvgDb = -120.0f;
    float nullNeighborAvgAbsErrorDb = 999.0f;
    float nullDepthVsNeighborsDb = 0.0f;
    bool localNullCandidate = autoTuneIsLocalNullCandidate(
                                i,
                                correction,
                                &nullNeighborAvgDb,
                                &nullNeighborAvgAbsErrorDb,
                                &nullDepthVsNeighborsDb
                              );

    if (localNullCandidate)
    {
      if (autoTuneLocalNullHitCount[i] < 250)
      {
        autoTuneLocalNullHitCount[i]++;
      }
    }
    else
    {
      // Jesli pasmo przestaje wygladac jak null, licznik powoli wygaszamy.
      // Nie zerujemy go natychmiast, bo lokalne dolki potrafia "migac" miedzy pomiarami.
      if (autoTuneLocalNullHitCount[i] > AUTOEQ_LOCAL_NULL_COUNTER_DECAY)
      {
        autoTuneLocalNullHitCount[i] -= AUTOEQ_LOCAL_NULL_COUNTER_DECAY;
      }
      else
      {
        autoTuneLocalNullHitCount[i] = 0;
      }
    }

    bool localNullBoostFrozen = false;
    bool localNullBoostLimited = false;

    if (localNullCandidate && autoTuneLocalNullHitCount[i] >= AUTOEQ_LOCAL_NULL_CONFIRM_COUNT && limitedDeltaGain > 0.0f)
    {
      Serial.print("[AUTOTUNE] NULL GUARD v27: ");
      Serial.print(noiseBandName[i]);
      Serial.print(" wyglada jak lokalny dolek: count=");
      Serial.print(autoTuneLocalNullHitCount[i]);
      Serial.print(" CAL=");
      Serial.print(measuredBandAnalysisDb[i], 2);
      Serial.print(" RAW=");
      Serial.print(measuredBandDb[i], 2);
      Serial.print(" dB, sasiednie CAL avg=");
      Serial.print(nullNeighborAvgDb, 2);
      Serial.print(" dB, roznica=");
      Serial.print(nullDepthVsNeighborsDb, 2);
      Serial.print(" dB, error=");
      if (correction >= 0.0f) Serial.print("+");
      Serial.print(correction, 2);
      Serial.print(" dB, sasiednie avgAbsError=");
      Serial.print(nullNeighborAvgAbsErrorDb, 2);

      bool localNullEdgeWorkBand = (i == 1 || i == 16); // 100 Hz i 10000 Hz - pasma skrajne robocze

      if (!localNullEdgeWorkBand && autoTuneLocalNullHitCount[i] >= AUTOEQ_LOCAL_NULL_FREEZE_AFTER_COUNT)
      {
        Serial.print(" dB -> FREEZE BOOST: dodatni krok z +");
        Serial.print(limitedDeltaGain, 2);
        Serial.println(" dB do +0.00 dB");

        limitedDeltaGain = 0.0f;
        localNullBoostFrozen = true;
      }
      else if (limitedDeltaGain > AUTOEQ_LOCAL_NULL_MAX_BOOST_STEP_DB)
      {
        Serial.print(" dB -> ograniczam dodatni krok z +");
        Serial.print(limitedDeltaGain, 2);
        Serial.print(" dB do +");
        Serial.print(AUTOEQ_LOCAL_NULL_MAX_BOOST_STEP_DB, 2);
        Serial.println(" dB");

        limitedDeltaGain = AUTOEQ_LOCAL_NULL_MAX_BOOST_STEP_DB;
        localNullBoostLimited = true;
      }
      else
      {
        Serial.println(" dB -> dodatni krok jest juz maly, bez dodatkowego ograniczenia");
      }
    }

    float proposedGain = currentGain + limitedDeltaGain;

    if (isEdgeBand)
    {
      proposedGain = autoTuneLimitFloat(
                       proposedGain,
                       -AUTOEQ_EDGE_GAIN_LIMIT_DB,
                        AUTOEQ_EDGE_GAIN_LIMIT_DB
                     );
    }
    else
    {
      proposedGain = autoTuneLimitFloat(
                       proposedGain,
                       -AUTOEQ_GAIN_LIMIT_DB,
                        AUTOEQ_GAIN_LIMIT_DB
                     );
    }

    autoTuneProposedEqGainDb[i] = proposedGain;

    correctedBands++;

    autoTunePrintChannelTag("EQ PROPOSE");
    Serial.print(noiseBandName[i]);
    Serial.print(" measured=");
    Serial.print(measuredBandDb[i], 2);
    Serial.print(" dB currentGain=");

    if (currentGain >= 0.0f)
    {
      Serial.print("+");
    }

    Serial.print(currentGain, 2);
    Serial.print(" dB correction=");

    if (correction >= 0.0f)
    {
      Serial.print("+");
    }

    Serial.print(correction, 2);
    Serial.print(" dB baseFactor=");
    Serial.print(baseFactor, 2);
    Serial.print(" iterationFactor=");
    Serial.print(iterationFactor, 2);
    Serial.print(" stepScale=");
    Serial.print(autoTuneCorrectionStepScale, 2);
    Serial.print(" factor=");
    Serial.print(factor, 2);
    Serial.print(" rawDelta=");
    if (rawDeltaGain >= 0.0f) Serial.print("+");
    Serial.print(rawDeltaGain, 2);
    Serial.print(" limitedDelta=");
    if (limitedDeltaGain >= 0.0f) Serial.print("+");
    Serial.print(limitedDeltaGain, 2);
    Serial.print(" maxStep=");
    Serial.print(dynamicMaxStepDb, 1);
    if (isEdgeBand)
    {
      Serial.print(" EDGE_LIMIT=+/-");
      Serial.print(AUTOEQ_EDGE_GAIN_LIMIT_DB, 1);
    }
    if (localNullCandidate)
    {
      Serial.print(" NULL_GUARD=YES count=");
      Serial.print(autoTuneLocalNullHitCount[i]);
      Serial.print(" nullDepth=");
      Serial.print(nullDepthVsNeighborsDb, 2);
      Serial.print(" neighAvgErr=");
      Serial.print(nullNeighborAvgAbsErrorDb, 2);
      if (localNullBoostFrozen)
      {
        Serial.print(" action=FREEZE_BOOST");
      }
      else if (localNullBoostLimited)
      {
        Serial.print(" action=LIMIT_BOOST");
      }
      else
      {
        Serial.print(" action=OBSERVE");
      }
    }
    else
    {
      Serial.print(" NULL_GUARD=NO count=");
      Serial.print(autoTuneLocalNullHitCount[i]);
    }
    Serial.print(" proposedGain=");

    if (proposedGain >= 0.0f)
    {
      Serial.print("+");
    }

    Serial.print(proposedGain, 2);
    Serial.println(" dB");
  }

  Serial.print("[AUTOTUNE] STEP 7: correctionStepCounter=");
  Serial.println(autoTuneCorrectionStepCounter);
  
  autoTuneStep7CorrectedBands = correctedBands;
  autoTuneStep7SkippedBands = skippedBands;

  if (autoTuneMaxPriorityFineActive && correctedBands == 0)
  {
    Serial.println("[AUTOTUNE] MAX PRIORITY FINE: brak pasm >=0.80 dB do korekcji");
    autoTuneFileLogf("MAX_PRIORITY_EMPTY: avg=%.2f max=%.2f",
                     autoTuneAvgAbsErrorDb,
                     autoTuneMaxAbsErrorDb);
  }
  
  Serial.print("[AUTOTUNE] STEP 7: Pasma z propozycja korekcji = ");
  Serial.println(correctedBands);

  Serial.print("[AUTOTUNE] STEP 7: Pasma pominiete = ");
  Serial.println(skippedBands);
  autoTuneStatusf("PROP,%s,CORR=%u,SKIP=%u", autoTuneChannelName(), correctedBands, skippedBands);

  // Komunikat tylko dla GUI DUE.
  // STEP 7 zakonczyl wyliczenie propozycji korekcji EQ.
  autoTuneStatusCurrentChannelEqCalculation("DONE");

  Serial.println("[AUTOTUNE] STEP 7: Koniec etapu testowego - ADAU bez zmian");
}


static bool autoTuneIsLowBandAllowedToSkip(uint8_t noiseIndex)
{
  // Akceptujemy tylko niski zakres roboczy, ktory w praktyce najczesciej
  // robi nulle pokojowe przy pomiarze z 3 m: 100, 135, 185, 250 Hz.
  // Nie podbijamy tych filtrow na sile - zostaja bez zmian.
  return (noiseIndex >= 1 && noiseIndex <= 4);
}

static bool autoTuneSkippedBandsAreOnlyLowBands(uint8_t* skippedCountOut)
{
  uint8_t skipped = 0;

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (!noiseBandIsWork[i])
    {
      continue;
    }

    if (!autoTuneBandPassesBasicReliability(i))
    {
      skipped++;

      if (!autoTuneIsLowBandAllowedToSkip(i))
      {
        if (skippedCountOut != nullptr)
        {
          *skippedCountOut = skipped;
        }
        return false;
      }
    }
  }

  if (skippedCountOut != nullptr)
  {
    *skippedCountOut = skipped;
  }

  return (skipped > 0 && skipped <= AUTOEQ_MAX_LOW_SKIPPED_BANDS_AFTER_RETRY);
}

static bool autoTuneHandleSkippedBandsAfterStep7()
{
  autoTuneRepeatBandMeasureRequested = false;

  if (autoTuneStep7SkippedBands == 0)
  {
    autoTuneSkippedBandRetryCount = 0;
    Serial.println("[AUTOTUNE] STEP 7: Brak pominiętych pasm - mozna isc dalej");
    return true;
  }

  Serial.print("[AUTOTUNE] STEP 7: Wykryto pominiete pasma = ");
  Serial.println(autoTuneStep7SkippedBands);

  if (autoTuneSkippedBandRetryCount < AUTOEQ_SKIP_REMEASURE_MAX_ATTEMPTS)
  {
    autoTuneSkippedBandRetryCount++;

    Serial.print("[AUTOTUNE] STEP 7: Ponawiam STEP4 bez zmiany Gain1_21, proba ");
    Serial.print(autoTuneSkippedBandRetryCount);
    Serial.print("/");
    Serial.println(AUTOEQ_SKIP_REMEASURE_MAX_ATTEMPTS);

    Serial.print("[AUTOTUNE] STEP 7: Stabilizacja przed ponownym pomiarem ");
    Serial.print(BAND_PRE_MEASURE_SETTLE_MS);
    Serial.println(" ms");
    autoTuneStatusf("RETRY_SKIP,%s,TRY=%u,SKIP=%u", autoTuneChannelName(), autoTuneSkippedBandRetryCount, autoTuneStep7SkippedBands);

    if (autoTuneDelayWithStop(BAND_PRE_MEASURE_SETTLE_MS)) return false;

    autoTuneRepeatBandMeasureRequested = true;
    autoTuneStartBandMeasure();

    return false;
  }

  if (autoTuneStep7SkippedBands <= AUTOEQ_MAX_SKIPPED_BANDS_AFTER_RETRY)
  {
    Serial.println("[AUTOTUNE] STEP 7: Po 3 probach zostalo maksymalnie 1 pominiete pasmo");
    Serial.println("[AUTOTUNE] STEP 7: Dopuszczam dalsza korekcje bez tego filtru");
    Serial.println("[AUTOTUNE] STEP 7: Pominiety filtr zostaje bez zmian");
    autoTuneStatusf("ACCEPT_SKIP,%s,SKIP=%u", autoTuneChannelName(), autoTuneStep7SkippedBands);
    return true;
  }

  uint8_t lowSkippedCount = 0;
  if (autoTuneSkippedBandsAreOnlyLowBands(&lowSkippedCount))
  {
    Serial.print("[AUTOTUNE] STEP 7: Po 3 probach zostaly tylko niskie pominiete pasma = ");
    Serial.println(lowSkippedCount);
    Serial.println("[AUTOTUNE] STEP 7: Akceptuje niskie pominiete pasma 100-250 Hz");
    Serial.println("[AUTOTUNE] STEP 7: Te filtry zostaja bez zmian, stroje dalej pozostale pasma");

    for (uint8_t i = 0; i < NOISE_BANDS; i++)
    {
      if (noiseBandIsWork[i] && !autoTuneBandPassesBasicReliability(i))
      {
        Serial.print("[AUTOTUNE] STEP 7: ACCEPT LOW SKIP ");
        Serial.print(noiseBandName[i]);
        Serial.print(" measured=");
        Serial.print(measuredBandDb[i], 2);
        Serial.print(" dB floor=");
        Serial.print(autoTuneBandNoiseFloorDb[i], 2);
        Serial.print(" dB SNR");
        Serial.print(autoTuneBandSnrRelation(i));
        Serial.print(autoTuneBandSnrDb[i], 2);
        Serial.print(" dB reason=");
        Serial.print(autoTuneBandReliabilityReason(i));
        Serial.println(" - filtr bez zmian");
      }
    }

    autoTuneStatusf("ACCEPT_LOW_SKIP,%s,SKIP=%u", autoTuneChannelName(), lowSkippedCount);
    return true;
  }

  autoTuneFinishWithError("Problemy z odczytem danych. Czy zwiekszyc poziom szumu?");
  return false;
}

static void autoTuneAfterStep4()
{
  if (autoTuneFinalVerifyMeasureMode)
  {
    autoTuneContinueAfterFinalVerifyMeasure();
    return;
  }

  if (autoTuneRollbackResumeMeasureMode)
  {
    autoTuneContinueAfterRollbackMeasure();
    return;
  }

  if (autoTuneStep9Mode)
  {
    autoTuneHandleStep9AfterCorrectionMeasure();
    return;
  }

  Serial.println("[AUTOTUNE] STEP 4 -> STEP 5");

  bool refOk = autoTuneComputeReferenceLevelAfterStep4();

  if (!refOk)
  {
    // To miejsce nie moze juz tylko "returnowac".
    // Jesli po pomiarze pasm nie umiemy policzyc Reference Level,
    // trzeba bezpiecznie zakonczyc AutoEQ i wylaczyc generator szumu.
    autoTuneFinishWithError("STEP5: nie udalo sie policzyc Reference Level po pomiarze pasm");
    return;
  }

  Serial.println("[AUTOTUNE] STEP 5: Reference Level policzony poprawnie");

  Serial.println("[AUTOTUNE] STEP 5 -> STEP 6");

  autoTuneComputeBandErrorsAfterStep5();

  autoTuneBeforeMaxAbsErrorDb = autoTuneMaxAbsErrorDb;
  autoTuneBeforeAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
  autoTuneBeforeErrorSaved = true;

  Serial.print("[AUTOTUNE] STEP 6: Zapamietano blad PRZED korekcja: maxAbsError=");
  Serial.print(autoTuneBeforeMaxAbsErrorDb, 2);
  Serial.print(" dB, avgAbsError=");
  Serial.print(autoTuneBeforeAvgAbsErrorDb, 2);
  Serial.println(" dB");
  autoTuneStatusf("BEFORE,%s,MAX=%.2f,AVG=%.2f", autoTuneChannelName(), autoTuneBeforeMaxAbsErrorDb, autoTuneBeforeAvgAbsErrorDb);

  const bool firstValidatedStartResult = !autoTuneInitialErrorSaved;

  if (firstValidatedStartResult)
  {
    autoTuneInitialMaxAbsErrorDb = autoTuneMaxAbsErrorDb;
    autoTuneInitialAvgAbsErrorDb = autoTuneAvgAbsErrorDb;
    autoTuneInitialErrorSaved = true;

    Serial.print("[AUTOTUNE] START RESULT: zapamietano wynik poczatkowy: maxAbsError=");
    Serial.print(autoTuneInitialMaxAbsErrorDb, 2);
    Serial.print(" dB, avgAbsError=");
    Serial.print(autoTuneInitialAvgAbsErrorDb, 2);
    Serial.print(" dB, analysisBands=");
    Serial.print(autoTuneAnalysisValidWorkBandCount);
    Serial.println("/16");

    // START zapisujemy osobno jako awaryjny fallback, ale NIE jako zwykly BEST.
    // To zachowuje dynamike pierwotnego BOUND: pierwsza iteracja moze chwilowo
    // pogorszyc MAX bez natychmiastowego rollbacku do EQ=0.
    autoTuneSaveStartFallbackSnapshot();

    // Sprawdzamy cel ZANIM wykonamy pierwszy ruch EQ.
    if (autoTuneIsFineTargetReached())
    {
      Serial.println("[AUTOTUNE] START RESULT: juz spelnia cel FINE - nie zmieniam EQ, koncze na stanie poczatkowym");
      autoTuneFileLogf("START_TARGET_FINE: avg=%.2f max=%.2f analysisBands=%u",
                       autoTuneAvgAbsErrorDb,
                       autoTuneMaxAbsErrorDb,
                       autoTuneAnalysisValidWorkBandCount);
      autoTuneStatusf("TARGET_MUSIC,%s,AVG=%.2f,MAX=%.2f",
                      autoTuneChannelName(),
                      autoTuneAvgAbsErrorDb,
                      autoTuneMaxAbsErrorDb);
      autoTuneFinishAutoEqChannel("TARGET_FINE_START");
      return;
    }

    if (autoTuneIsMusicTargetReached())
    {
      Serial.println("[AUTOTUNE] START RESULT: cel podstawowy juz osiagniety -> natychmiast FINAL VERIFY 60, bez pierwszej korekcji EQ");
      autoTuneFileLogf("TARGET_MUSIC_START_EARLY_VERIFY: avg=%.2f max=%.2f remaining=%lu",
                       autoTuneAvgAbsErrorDb,
                       autoTuneMaxAbsErrorDb,
                       (unsigned long)autoTuneRemainingOptimizationTimeMs());
      autoTuneStatusf("TARGET_MUSIC,%s,AVG=%.2f,MAX=%.2f",
                      autoTuneChannelName(),
                      autoTuneAvgAbsErrorDb,
                      autoTuneMaxAbsErrorDb);
      autoTuneFinishAutoEqChannel("TARGET_MUSIC_START_EARLY_VERIFY");
      return;
    }
  }

  Serial.println("[AUTOTUNE] STEP 6 -> STEP 7");

  autoTuneComputeFirstProposedEqAfterStep6();

if (!autoTuneHandleSkippedBandsAfterStep7())
{
  return;
}

Serial.println("[AUTOTUNE] STEP 7 -> STEP 8");

autoTunePrepareEqWriteAfterStep7();
}


static float autoTuneAverageTrimmedSamples(const float* samples,
                                           uint8_t count,
                                           uint8_t trimLow,
                                           uint8_t trimHigh)
{
  if (samples == nullptr || count == 0)
  {
    return 0.0f;
  }

  float tmp[BAND_MEASURE_MAX_SAMPLES];

  if (count > BAND_MEASURE_MAX_SAMPLES)
  {
    count = BAND_MEASURE_MAX_SAMPLES;
  }

  for (uint8_t i = 0; i < count; i++)
  {
    tmp[i] = samples[i];
  }

  // Proste sortowanie rosnaco - malo probek, wiec wystarczy.
  for (uint8_t i = 1; i < count; i++)
  {
    float key = tmp[i];
    int8_t j = (int8_t)i - 1;

    while (j >= 0 && tmp[j] > key)
    {
      tmp[j + 1] = tmp[j];
      j--;
    }

    tmp[j + 1] = key;
  }

  uint8_t start = trimLow;
  uint8_t end = count;

  if (trimLow + trimHigh >= count)
  {
    start = 0;
    end = count;
  }
  else
  {
    end = count - trimHigh;
  }

  float sum = 0.0f;
  uint8_t used = 0;

  for (uint8_t i = start; i < end; i++)
  {
    sum += tmp[i];
    used++;
  }

  if (used == 0)
  {
    return 0.0f;
  }

  return sum / (float)used;
}

static void autoTuneStartOptimizationTimerAfterLevelSelection(const char* reason)
{
  if (autoTuneChannelStartMs != 0)
  {
    return;
  }

  autoTuneChannelStartMs = millis();
  autoTuneLevelSelectionActive = false;
  autoTuneLowNoiseTrialActive = false;

  Serial.print("[AUTOTUNE] LEVEL SELECT: poziom zaakceptowany - START timera 180 s | ");
  Serial.println(reason ? reason : "OK");
  Serial.print("[AUTOTUNE] LEVEL SELECT: finalny poziom testu TOTAL = ");
  Serial.print(measuredTotalDb, 2);
  Serial.print(" dB, Gain1_21 = ");
  Serial.println(rampGain, 6);

  autoTuneFileLogf("LEVEL_SELECT_ACCEPT: reason=%s total=%.2f gain=%.6f timerStart=%lu",
                   reason ? reason : "OK",
                   measuredTotalDb,
                   rampGain,
                   (unsigned long)autoTuneChannelStartMs);
}

static void autoTuneStartBandMeasure()
{
  Serial.println("[AUTOTUNE] STEP 4: START pomiaru 18 pasm + TOTAL");
  autoTuneStatusCurrentChannelTestSignal("START");
  Serial.println("[AUTOTUNE] STEP 4: Kanal bez zmian, Gain1_21 bez zmian, generator dalej ON");

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    measuredBandSum[i] = 0.0f;
    measuredBandValue[i] = 0.0f;
    measuredBandDb[i] = -120.0f;
    measuredBandAnalysisDb[i] = -120.0f;

    for (uint8_t s = 0; s < BAND_MEASURE_MAX_SAMPLES; s++)
    {
      measuredBandSamplesRaw[i][s] = 0.0f;
    }
  }

  for (uint8_t s = 0; s < BAND_MEASURE_MAX_SAMPLES; s++)
  {
    measuredTotalSamplesRaw[s] = 0.0f;
  }

  measuredTotalSum = 0.0f;
  measuredTotalValue = 0.0f;
  measuredTotalDb = -120.0f;

  measuredBandSamples = 0;
  bandMeasureStartMs = millis();
  lastBandMeasureSampleMs = 0;

  autoTuneState = AUTOTUNE_BAND_MEASURE;
}

static void autoTuneUpdateBandMeasure()
{
  uint32_t now = millis();

  if (now - lastBandMeasureSampleMs >= BAND_MEASURE_SAMPLE_MS)
  {
    lastBandMeasureSampleMs = now;

    bool allOk = true;
    float bandTmp[NOISE_BANDS];

    for (uint8_t i = 0; i < NOISE_BANDS; i++)
    {
      bandTmp[i] = 0.0f;

      uint8_t b[4];

      if (autoTuneReadParam4(noiseRbAddr[i], b))
      {
        float v = autoTuneFix824ToFloat(b);
        bandTmp[i] = v;

        // Szczegolowy debug surowych bajtow ReadBack - normalnie wylaczony.
        if (AUTOEQ_DEBUG_RAW_READBACK && measuredBandSamples == 0)
        {
          if (i == 0 || i == 1 || i == 2 || i == 16 || i == 17)
          {
            Serial.printf(
              "[DBG BAND] %s addr=%u bytes=%02X %02X %02X %02X value=%.12f\n",
              noiseBandName[i],
              noiseRbAddr[i],
              b[0], b[1], b[2], b[3],
              v
            );
          }
        }
      }
      else
      {
        allOk = false;
      }
    }

    uint8_t totalBytes[4];
    float totalV = 0.0f;

    if (autoTuneReadParam4(noiseTotalAddr, totalBytes))
    {
      totalV = autoTuneFix824ToFloat(totalBytes);

      if (AUTOEQ_DEBUG_RAW_READBACK && measuredBandSamples == 0)
      {
        Serial.printf(
          "[DBG TOTAL] addr=%u bytes=%02X %02X %02X %02X value=%.12f\n",
          noiseTotalAddr,
          totalBytes[0], totalBytes[1], totalBytes[2], totalBytes[3],
          totalV
        );
      }
    }
    else
    {
      allOk = false;
    }

    if (allOk)
    {
      if (measuredBandSamples < BAND_MEASURE_MAX_SAMPLES)
      {
        for (uint8_t i = 0; i < NOISE_BANDS; i++)
        {
          measuredBandSamplesRaw[i][measuredBandSamples] = bandTmp[i];
          measuredBandSum[i] += bandTmp[i];
        }

        measuredTotalSamplesRaw[measuredBandSamples] = totalV;
        measuredTotalSum += totalV;
        measuredBandSamples++;
      }
      else
      {
        // Nie powinno sie zdarzyc przy obecnych czasach, ale zabezpiecza bufor.
        Serial.println("[AUTOTUNE] WARN: bufor probek STEP4 pelny - pomijam nadmiarowa probke");
      }
    }
    else
    {
      Serial.println("[AUTOTUNE] WARN: blad odczytu pasma albo TOTAL podczas STEP 4 - probka odrzucona");
    }
  }

  uint32_t bandMeasureDurationMs = BAND_MEASURE_TIME_MS;
  if (autoTuneFinalVerifyMeasureMode)
  {
    bandMeasureDurationMs = AUTOEQ_FINAL_VERIFY_TIME_MS;
  }

  if (now - bandMeasureStartMs >= bandMeasureDurationMs)
  {
    // Punkt N: wynik pomiaru jest wiarygodny dopiero po zebraniu minimum 20
    // poprawnych, kompletnych probek wszystkich pasm + TOTAL.
    if (!autoTuneBandSampleCountIsValid(measuredBandSamples))
    {
      Serial.print("[AUTOTUNE] STEP 4: ZA MALO poprawnych probek = ");
      Serial.print(measuredBandSamples);
      Serial.print("/");
      Serial.println(BAND_MEASURE_MIN_VALID_SAMPLES);

      // FINAL VERIFY moze dokonczyc swoj pomiar 6 s po limicie kanalu.
      // Przy zbyt malej liczbie probek nie odraczamy wtedy MAX_TIME:
      // deadline override blokuje jego obsluge i pozostawilby nas w STEP4.
      // Konczymy istniejaca sciezka ERROR, bez uznawania BEST za zweryfikowany.
      // Przed limitem zachowujemy dotychczasowe ponowienia pomiaru.
      if (autoTuneFinalVerifyMeasureMode && autoTuneDeadlineReachedNoLog())
      {
        // Usuwamy ewentualne oczekujace MAX_TIME, aby ERROR nie byl odroczony.
        autoTuneTimeLimitPending = false;
        autoTuneFinishWithError("Za malo poprawnych probek FINAL VERIFY po limicie czasu");
        return;
      }

      if (autoTuneLowSampleRetryAvailable(bandSampleCountRetryCount) &&
          !autoTuneDeadlineReachedNoLog())
      {
        bandSampleCountRetryCount++;

        Serial.print("[AUTOTUNE] STEP 4: Powtarzam pomiar bez zmiany poziomu szumu, proba ");
        Serial.print(bandSampleCountRetryCount);
        Serial.print("/");
        Serial.println(BAND_SAMPLE_COUNT_RETRY_MAX);

        autoTuneStatusf("SAMPLE_RETRY,%s,COUNT=%u,MIN=%u,TRY=%u/%u",
                        autoTuneChannelName(),
                        measuredBandSamples,
                        BAND_MEASURE_MIN_VALID_SAMPLES,
                        bandSampleCountRetryCount,
                        BAND_SAMPLE_COUNT_RETRY_MAX);

        autoTuneStartBandMeasure();
        return;
      }

      if (autoTuneDeadlineReachedNoLog())
      {
        autoTuneMarkTimeLimitPending("STEP4_LOW_SAMPLE_COUNT");
        return;
      }

      autoTuneFinishWithError("Za malo poprawnych probek STEP4 po 2 ponowieniach");
      return;
    }

    // Udany pomiar zeruje lokalny licznik powtorek z powodu liczby probek.
    bandSampleCountRetryCount = 0;

    uint8_t weakWorkBands = 0;
    uint8_t weakLevelWorkBands = 0;
    uint8_t lowSnrWorkBands = 0;
    uint8_t uncertainSnrWorkBands = 0;

    Serial.println("[AUTOTUNE] STEP 4: KONIEC pomiaru pasm");
    Serial.print("[AUTOTUNE] STEP 4: Liczba poprawnych probek = ");
    Serial.println(measuredBandSamples);

    autoTuneCompletedBandMeasureCount++;
    autoTuneTotalValidBandSamples += measuredBandSamples;

    Serial.print("[AUTOTUNE] STEP 4: Pomiar pasm nr ");
    Serial.print(autoTuneCompletedBandMeasureCount);
    Serial.print(", laczna liczba poprawnych probek = ");
    Serial.println(autoTuneTotalValidBandSamples);
    autoTuneStatusf("STEP4,%s,MEASURE=%u,SAMPLES=%lu",
                    autoTuneChannelName(),
                    autoTuneCompletedBandMeasureCount,
                    (unsigned long)autoTuneTotalValidBandSamples);

    uint8_t usedSamples = measuredBandSamples;

    if (usedSamples > (BAND_MEASURE_TRIM_LOW + BAND_MEASURE_TRIM_HIGH))
    {
      usedSamples = usedSamples - BAND_MEASURE_TRIM_LOW - BAND_MEASURE_TRIM_HIGH;
    }

    Serial.print("[AUTOTUNE] STEP 4: Pomiar odporny jak Teensy: odrzucam ");
    Serial.print(BAND_MEASURE_TRIM_LOW);
    Serial.print(" najnizsze i ");
    Serial.print(BAND_MEASURE_TRIM_HIGH);
    Serial.print(" najwyzsze probki, uzyte probki = ");
    Serial.println(usedSamples);

    for (uint8_t i = 0; i < NOISE_BANDS; i++)
    {
      measuredBandValue[i] = autoTuneAverageTrimmedSamples(
                               measuredBandSamplesRaw[i],
                               measuredBandSamples,
                               BAND_MEASURE_TRIM_LOW,
                               BAND_MEASURE_TRIM_HIGH
                             );

      measuredBandDb[i] = autoTuneLinToDb(measuredBandValue[i]);

      if (!isfinite(measuredBandDb[i]) || measuredBandDb[i] <= -119.99f)
      {
        measuredBandAnalysisDb[i] = -120.0f;
      }
      else
      {
        measuredBandAnalysisDb[i] =
          measuredBandDb[i] + AUTOEQ_WNORM_COMP_DB[i];
      }

      autoTuneUpdateBandSnr(i);

      if (noiseBandIsWork[i])
      {
        const bool lowLevel = (measuredBandDb[i] < BAND_MIN_VALID_DB);
        const bool lowSnr = (noiseFloorValid && autoTuneBandSnrState[i] == AUTOEQ_SNR_LOW);
        const bool uncertainSnr = (noiseFloorValid && autoTuneBandSnrState[i] == AUTOEQ_SNR_UNCERTAIN);
        const bool snrNotReliable = lowSnr || uncertainSnr;

        if (lowLevel) weakLevelWorkBands++;
        if (lowSnr) lowSnrWorkBands++;
        if (uncertainSnr) uncertainSnrWorkBands++;
        if (lowLevel || snrNotReliable) weakWorkBands++;
      }

      autoTunePrintChannelTag("BAND");
      Serial.print(noiseBandName[i]);

      if (noiseBandIsWork[i])
      {
        Serial.print(" WORK ");
      }
      else
      {
        Serial.print(" EDGE ");
      }

      Serial.print(" value=");
      Serial.print(measuredBandValue[i], 12);
      Serial.print(" RAW_dB=");
      Serial.print(measuredBandDb[i], 2);
      Serial.print(" CAL_dB=");
      Serial.print(measuredBandAnalysisDb[i], 2);
      Serial.print(" floor=");
      Serial.print(autoTuneBandNoiseFloorDb[i], 2);
      Serial.print(" dB SNR");
      Serial.print(autoTuneBandSnrRelation(i));
      Serial.print(autoTuneBandSnrDb[i], 2);
      Serial.print(" dB status=");
      Serial.println(autoTuneBandReliabilityReason(i));

      autoTuneFileLogf("M_SNR: %s type=%s measured=%.2f floor=%.2f floorType=%s snr%s%.2f status=%s",
                       noiseBandName[i],
                       noiseBandIsWork[i] ? "WORK" : "EDGE",
                       measuredBandDb[i],
                       autoTuneBandNoiseFloorDb[i],
                       autoTuneBandNoiseFloorUpperBound[i] ? "UPPER_BOUND" : "MEASURED",
                       autoTuneBandSnrRelation(i),
                       autoTuneBandSnrDb[i],
                       autoTuneBandReliabilityReason(i));

      autoTuneStatusf("BAND,%s,%s,%s,%.2f",
                      autoTuneChannelName(),
                      noiseBandName[i],
                      noiseBandIsWork[i] ? "WORK" : "EDGE",
                      measuredBandAnalysisDb[i]);
    }

    // Diagnostyka 185 Hz: nie usuwamy pasma z tuningu na stale.
    // Sprawdzamy tylko, czy ten konkretny pomiar jest wiarygodny.
    autoTune185TotalMeasureCount++;
    autoTune185LastDb = measuredBandDb[AUTOEQ_WATCH_185_NOISE_INDEX];

    if (!autoTuneBandPassesBasicReliability(AUTOEQ_WATCH_185_NOISE_INDEX))
    {
      autoTune185InvalidMeasureCount++;
      Serial.print("[AUTOTUNE] WATCH 185Hz: INVALID dB=");
      Serial.print(autoTune185LastDb, 2);
      Serial.print(" floor=");
      Serial.print(autoTuneBandNoiseFloorDb[AUTOEQ_WATCH_185_NOISE_INDEX], 2);
      Serial.print(" SNR");
      Serial.print(autoTuneBandSnrRelation(AUTOEQ_WATCH_185_NOISE_INDEX));
      Serial.print(autoTuneBandSnrDb[AUTOEQ_WATCH_185_NOISE_INDEX], 2);
      Serial.print(" reason=");
      Serial.print(autoTuneBandReliabilityReason(AUTOEQ_WATCH_185_NOISE_INDEX));
      Serial.print(" | invalid=");
      Serial.print(autoTune185InvalidMeasureCount);
      Serial.print("/");
      Serial.println(autoTune185TotalMeasureCount);
      autoTuneFileLogf("WATCH 185Hz: INVALID dB=%.2f floor=%.2f snr%s%.2f reason=%s invalid=%u/%u",
                       autoTune185LastDb,
                       autoTuneBandNoiseFloorDb[AUTOEQ_WATCH_185_NOISE_INDEX],
                       autoTuneBandSnrRelation(AUTOEQ_WATCH_185_NOISE_INDEX),
                       autoTuneBandSnrDb[AUTOEQ_WATCH_185_NOISE_INDEX],
                       autoTuneBandReliabilityReason(AUTOEQ_WATCH_185_NOISE_INDEX),
                       autoTune185InvalidMeasureCount,
                       autoTune185TotalMeasureCount);
    }
    else
    {
      autoTune185OkMeasureCount++;
      Serial.print("[AUTOTUNE] WATCH 185Hz: OK dB=");
      Serial.print(autoTune185LastDb, 2);
      Serial.print(" floor=");
      Serial.print(autoTuneBandNoiseFloorDb[AUTOEQ_WATCH_185_NOISE_INDEX], 2);
      Serial.print(" SNR");
      Serial.print(autoTuneBandSnrRelation(AUTOEQ_WATCH_185_NOISE_INDEX));
      Serial.print(autoTuneBandSnrDb[AUTOEQ_WATCH_185_NOISE_INDEX], 2);
      Serial.print(" | ok=");
      Serial.print(autoTune185OkMeasureCount);
      Serial.print("/");
      Serial.println(autoTune185TotalMeasureCount);
      autoTuneFileLogf("WATCH 185Hz: OK dB=%.2f floor=%.2f snr%s%.2f ok=%u/%u",
                       autoTune185LastDb,
                       autoTuneBandNoiseFloorDb[AUTOEQ_WATCH_185_NOISE_INDEX],
                       autoTuneBandSnrRelation(AUTOEQ_WATCH_185_NOISE_INDEX),
                       autoTuneBandSnrDb[AUTOEQ_WATCH_185_NOISE_INDEX],
                       autoTune185OkMeasureCount,
                       autoTune185TotalMeasureCount);
    }

    measuredTotalValue = autoTuneAverageTrimmedSamples(
                           measuredTotalSamplesRaw,
                           measuredBandSamples,
                           BAND_MEASURE_TRIM_LOW,
                           BAND_MEASURE_TRIM_HIGH
                         );
    measuredTotalDb = autoTuneLinToDb(measuredTotalValue);

    autoTunePrintChannelTag("BAND");
    Serial.print("TOTAL value=");
    Serial.print(measuredTotalValue, 12);
    Serial.print(" dB=");
    Serial.println(measuredTotalDb, 2);

    Serial.print("[AUTOTUNE] STEP 4: Punkt M - pasma niewiarygodne lacznie = ");
    Serial.print(weakWorkBands);
    Serial.print(" (LOW_LEVEL=");
    Serial.print(weakLevelWorkBands);
    Serial.print(", LOW_SNR=");
    Serial.print(lowSnrWorkBands);
    Serial.print(", SNR_UNCERTAIN=");
    Serial.print(uncertainSnrWorkBands);
    Serial.print(", prog SNR=");
    Serial.print(AUTOEQ_MIN_VALID_SNR_DB, 1);
    Serial.println(" dB)");

    autoTuneFileLogf("M_SNR_SUMMARY: unreliable=%u lowLevel=%u lowSnr=%u snrUncertain=%u minSnr=%.1f",
                     weakWorkBands,
                     weakLevelWorkBands,
                     lowSnrWorkBands,
                     uncertainSnrWorkBands,
                     AUTOEQ_MIN_VALID_SNR_DB);

    // ------------------------------------------------------------
    // PRE-TUNE LEVEL SELECT - DWUPOZIOMOWA RAMPA
    // ------------------------------------------------------------
    // Nowy jest TYLKO dodatkowy, cichszy poziom LOW (-6 dB).
    // Kryterium dopuszczenia pomiaru pozostaje DOKLADNIE takie jak w
    // dotychczasowej logice jednego poziomu:
    //
    //   - oceniamy tylko 16 pasm CORE 100...10000 Hz,
    //   - pasma EDGE 75 Hz i 13500 Hz NIE decyduja o podniesieniu poziomu,
    //   - dopuszczamy maksymalnie BAND_MAX_WEAK_WORK_BANDS (=3)
    //     niewiarygodne pasma CORE, czyli minimum 13/16 wiarygodnych.
    //
    // Jesli LOW spelnia stary warunek 13/16 -> tuning zaczyna sie na LOW.
    // Jesli LOW go nie spelnia -> przechodzimy do dotychczasowego targetu
    // NOMINAL i dalej obowiazuje bez zmian stara automatyka STEP4:
    // ewentualne +3 dB, retry, limity i pozniejsze zasady pomijania pasm.
    //
    // Timer 180 s nie biegnie podczas calego doboru poziomu.
    if (autoTuneLevelSelectionActive)
    {
      const uint8_t reliableCoreBands =
        (weakWorkBands <= AUTOEQ_WORK_BAND_COUNT)
          ? (uint8_t)(AUTOEQ_WORK_BAND_COUNT - weakWorkBands)
          : 0;

      Serial.print("[AUTOTUNE] LEVEL SELECT: wiarygodne CORE = ");
      Serial.print(reliableCoreBands);
      Serial.print("/");
      Serial.print(AUTOEQ_WORK_BAND_COUNT);
      Serial.print(" | niewiarygodne CORE=");
      Serial.print(weakWorkBands);
      Serial.print("/");
      Serial.print(BAND_MAX_WEAK_WORK_BANDS);
      Serial.print(" | EDGE nie steruje poziomem | tryb=");
      Serial.println(autoTuneLowNoiseTrialActive ? "LOW_-6dB" : "NOMINAL");

      autoTuneFileLogf("LEVEL_SELECT_CHECK: mode=%s reliableCore=%u/%u weakCore=%u maxWeak=%u total=%.2f target=%.2f",
                       autoTuneLowNoiseTrialActive ? "LOW_-6dB" : "NOMINAL",
                       (unsigned)reliableCoreBands,
                       (unsigned)AUTOEQ_WORK_BAND_COUNT,
                       (unsigned)weakWorkBands,
                       (unsigned)BAND_MAX_WEAK_WORK_BANDS,
                       measuredTotalDb,
                       targetNoiseDb);

      if (autoTuneLowNoiseTrialActive)
      {
        // Dokladnie ten sam prog co w starym STEP4:
        // <=3 slabe CORE = pomiar wystarczajacy do dalszej pracy.
        if (weakWorkBands <= BAND_MAX_WEAK_WORK_BANDS)
        {
          Serial.println("[AUTOTUNE] LEVEL SELECT: LOW -6 dB ZALICZONY na starych zasadach (min. 13/16 CORE)");
          Serial.println("[AUTOTUNE] LEVEL SELECT: EDGE 75/13500 nie wymusza podniesienia poziomu");
          autoTuneStartOptimizationTimerAfterLevelSelection("LOW_-6dB_LEGACY_13_OF_16_CORE_OK");
          // Dalej wykorzystujemy TEN pomiar jako pierwszy pomiar tuningu.
        }
        else
        {
          Serial.println("[AUTOTUNE] LEVEL SELECT: LOW -6 dB NIE ZALICZONY na starych zasadach (>3 slabe CORE)");
          Serial.println("[AUTOTUNE] LEVEL SELECT: podnosze szum do dotychczasowego poziomu nominalnego");

          autoTuneLowNoiseTrialActive = false;
          targetNoiseDb = autoTuneNominalTargetNoiseDb;

          Serial.print("[AUTOTUNE] LEVEL SELECT: nowy target nominalny = ");
          Serial.print(targetNoiseDb, 2);
          Serial.println(" dB");
          autoTuneFileLogf("LEVEL_SELECT_LOW_FAIL: weakCore=%u maxWeak=%u -> nominalTarget=%.2f",
                           (unsigned)weakWorkBands,
                           (unsigned)BAND_MAX_WEAK_WORK_BANDS,
                           targetNoiseDb);

          // Wracamy do tej samej rampy od AKTUALNEGO Gain1_21.
          // Nie zrzucamy szumu do zera i nie resetujemy EQ.
          rampStep = 0;
          rampTotalSum = 0.0f;
          rampTotal = 0.0f;
          rampTotalDb = -120.0f;
          rampSamples = 0;

          autoTunePrepareNextRampStep();
          return;
        }
      }
      else
      {
        // NOMINAL (lub poziom podniesiony pozniej przez stara automatyke STEP4):
        // dokladnie stary warunek akceptacji <=3 slabe pasma CORE.
        if (weakWorkBands <= BAND_MAX_WEAK_WORK_BANDS)
        {
          autoTuneStartOptimizationTimerAfterLevelSelection("NOMINAL_OR_ADAPTIVE_LEGACY_13_OF_16_CORE_OK");
        }
      }
    }

    if (weakWorkBands <= BAND_MAX_WEAK_WORK_BANDS)
    {
      Serial.print("[AUTOTUNE] STEP 4: Kompletnosc pomiarowa OK - wiarygodne co najmniej ");
      Serial.print((unsigned)(AUTOEQ_WORK_BAND_COUNT - weakWorkBands));
      Serial.println("/16 pasm roboczych (Punkt M)");
    }

    if (weakWorkBands > BAND_MAX_WEAK_WORK_BANDS)
    {
      Serial.println("[AUTOTUNE] STEP 4: Pomiar pasm za slaby - probuje podniesc szum i powtorzyc STEP 4");

      if (autoTuneIncreaseNoiseForBandMeasure())
      {
        Serial.print("[AUTOTUNE] STEP 4: Stabilizacja po podniesieniu szumu ");
        Serial.print(BAND_PRE_MEASURE_SETTLE_MS);
        Serial.println(" ms");

        if (autoTuneDelayWithStop(BAND_PRE_MEASURE_SETTLE_MS)) return;

        autoTuneStartBandMeasure();
        return;
      }

      Serial.println("[AUTOTUNE] STEP 4: Nie moge juz podniesc szumu - pomiar pasm nadal za slaby");
      Serial.print("[AUTOTUNE] STEP 4: Gain1_21 = ");
      Serial.print(rampGain, 6);
      Serial.print(" / limit ");
      Serial.print(AUTOEQ_MAX_NOISE_GAIN, 6);
      Serial.print(" (");
      Serial.print(AUTOEQ_MAX_NOISE_GAIN_DB, 1);
      Serial.println(" dB)");
      Serial.print("[AUTOTUNE] STEP 4: TOTAL = ");
      Serial.print(measuredTotalDb, 2);
      Serial.print(" dB, limit celu pomiarowego = ");
      Serial.print(MAX_TEST_NOISE_DB, 1);
      Serial.println(" dB");
      autoTuneStatusf("LEVEL_LIMIT_BANDS,%s,WEAK=%u,GAIN=%.6f,TOTAL=%.2f", autoTuneChannelName(), weakWorkBands, rampGain, measuredTotalDb);
      autoTuneFinishWithError("Osiagnieto limit poziomu szumu, a pomiar pasm nadal za slaby");
      return;
    }

    Serial.println("[AUTOTUNE] STEP 4: Wyniki zapisane: 18 pasm + TOTAL");
    autoTuneStatusCurrentChannelTestSignal("DONE");
    Serial.println("[AUTOTUNE] STEP 4: Generator zostaje ON, Gain1_21 bez zmian");

    autoTuneAfterStep4();

    // Po autoTuneAfterStep4() dalsza decyzja moze byc jedna z kilku:
    // - powtorzenie STEP4,
    // - STEP8/STEP9 po zapisaniu EQ,
    // - prawidlowe DONE,
    // - ERROR,
    // - specjalny tryb ROLLBACK_RESUME.
    // Nie wymuszamy tutaj dodatkowego bledu, bo po rollbacku powodowalo to
    // przedwczesne przerwanie strojenia i urwanie szumu.
    return;
  }
}


static bool autoTuneResetExecEqToFlatBeforeNoise()
{
  Serial.println("[AUTOTUNE] EQ RESET: zeruje filtry wykonawcze do 0 dB przed rampa szumu");
  autoTuneFileLogLine("EQ RESET: filtry wykonawcze -> 0 dB przed rampa szumu");
  autoTuneStatusf("EQRESET,%s,FLAT", autoTuneChannelName());

  for (uint8_t w = 0; w < AUTOEQ_CORRECTION_BAND_COUNT; w++)
  {
    uint8_t noiseIndex = autoEqCorrectionNoiseIndex[w];

    Serial.print("[AUTOTUNE] EQ RESET: filtr ");
    Serial.print(w + 1);
    Serial.print("/");
    Serial.print(AUTOEQ_CORRECTION_BAND_COUNT);
    Serial.print(" ");
    Serial.print(noiseBandName[noiseIndex]);
    Serial.println(" -> 0.00 dB");

    if (!autoTuneWriteOneEqFilterDryRunOrApply(w, 0.0f))
    {
      Serial.println("[AUTOTUNE] EQ RESET: blad zapisu filtru 0 dB");
      return false;
    }

    autoTuneCurrentEqGainDb[noiseIndex] = 0.0f;
    autoTuneProposedEqGainDb[noiseIndex] = 0.0f;
  }

  Serial.println("[AUTOTUNE] EQ RESET: zakonczony");
  return true;
}

static bool autoTuneSelectOutputForCurrentChannel()
{
  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_LEFT)
  {
    Serial.println("[AUTOTUNE] CHANNEL: LEFT ONLY");
    return tuningOutputLeftOnly();
  }

  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT)
  {
    Serial.println("[AUTOTUNE] CHANNEL: RIGHT ONLY");
    return tuningOutputRightOnly();
  }

  Serial.println("[AUTOTUNE] CHANNEL: LEFT + RIGHT");
  return tuningOutputBoth();
}

static bool autoTuneStartNoiseRamp()
{
  Serial.println("[AUTOTUNE] STEP 3C: START rampy szumu");
  Serial.println("[AUTOTUNE] STEP 3C: Rampa jak w starym Tune - lagodne narastanie i pomiar mikrofonem");
  autoTuneResetStatusLog();
  autoTuneStopRequested = false;
  autoTuneStoppingNow = false;
  autoTuneStartNewFileLog();

  // Od tej wersji limit 180 s zaczyna sie dopiero PO zakonczeniu doboru
  // poziomu szumu. Niska rampa + test pasm + ewentualny powrot do poziomu
  // nominalnego nie zuzywaja czasu przeznaczonego na wlasciwe strojenie.
  autoTuneChannelStartMs = 0;
  autoTuneFileLogLine("START doboru poziomu AutoEQ - timer 180 s jeszcze NIEAKTYWNY");
  autoTuneFileLogf("M_SNR_POLICY: minSnr=%.1f dB, minLevel=%.1f dB",
                   AUTOEQ_MIN_VALID_SNR_DB,
                   AUTOEQ_MIN_VALID_FOR_CORRECTION_DB);
  autoTuneFileLogf("LIMIT: max iteracji=%u, max czas=%lu ms",
                   AUTOEQ_MAX_CORRECTION_ITERATIONS,
                   (unsigned long)AUTOEQ_MAX_TUNING_TIME_MS);
  autoTuneStatusf("START,%s", autoTuneChannelName());

  rampGain = NOISE_RAMP_START_GAIN;
  rampStep = 1;
  rampTotalSum = 0.0f;
  rampTotal = 0.0f;
  rampTotalDb = -120.0f;
  rampSamples = 0;
  rampBestMicResponseDb = -120.0f;
  bandMeasureRetryCount = 0;
  autoTuneSkippedBandRetryCount = 0;
  autoTuneStep7SkippedBands = 0;
  autoTuneStep7CorrectedBands = 0;
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneBeforeErrorSaved = false;
  autoTuneBeforeMaxAbsErrorDb = 0.0f;
  autoTuneBeforeAvgAbsErrorDb = 0.0f;
  autoTuneAnalysisValidWorkBandCount = 0;
  autoTuneMaxAbsErrorDb = 0.0f;
  autoTuneAvgAbsErrorDb = 0.0f;
  autoTuneInitialMaxAbsErrorDb = 0.0f;
  autoTuneInitialAvgAbsErrorDb = 0.0f;
  autoTuneInitialErrorSaved = false;

  autoTune185OkMeasureCount = 0;
  autoTune185InvalidMeasureCount = 0;
  autoTune185TotalMeasureCount = 0;
  autoTune185LastDb = -120.0f;

  autoTuneBestAvgAbsErrorDb = 999.0f;
  autoTuneBestMaxAbsErrorDb = 999.0f;
  autoTuneBestIteration = 0;
  autoTuneConsecutiveWorseCount = 0;
  autoTuneIterationsWithoutBestImprovement = 0;
  autoTuneBestSnapshotValid = false;
  autoTuneStartFallbackValid = false;
  autoTuneRollbackCount = 0;
  autoTuneCorrectionStepScale = 1.0f;
  autoTuneExtendedFineTuneActive = false;
  autoTuneMaxPriorityFineActive = false;
  autoTuneClearMaxPriorityBandMask();

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneCurrentEqGainDb[i] = 0.0f;
    autoTuneProposedEqGainDb[i] = 0.0f;
    autoTuneBestEqGainDb[i] = 0.0f;
    autoTuneStartFallbackEqGainDb[i] = 0.0f;
    autoTuneStartFallbackBandErrorDb[i] = 0.0f;
    autoTuneStartFallbackMeasuredBandDb[i] = -120.0f;
    autoTuneStartFallbackBandGainDb[i] = 0.0f;
    autoTuneBandCanBeCorrected[i] = false;
  }

  bool ok = true;

  // Bezpieczna kolejność startu nowego kanału:
  // 1) Gain=0, 2) generator OFF, 3) oba wyjścia TUNING OFF,
  // 4) zmiana routingu kanału, 5) reset EQ w ciszy, 6) generator ON, 7) rampa.
  ok = autoTuneWriteLinear824Quiet(
         MOD_GAIN1_21_ALG0_TARGET_ADDR,
         0.0f,
         "AUTOTUNE_GAIN1_21_PRE_ZERO"
       ) && ok;

  ok = autoTuneWriteLinear824Quiet(
         MOD_WNOISE1_ENABLENOISE_ADDR,
         0.0f,
         "AUTOTUNE_WNOISE1_PRE_OFF"
       ) && ok;

  ok = tuningOutputOff() && ok;

  if (autoTuneDelayWithStop(AUTOEQ_CHANNEL_SWITCH_MUTE_SETTLE_MS)) return false;

  // Dopiero w ciszy wybieramy właściwy kanał.
  ok = autoTuneSelectOutputForCurrentChannel() && ok;

  if (ok && currentAutoTuneChannel == AUTOTUNE_CHANNEL_LEFT)
  {
    autoTuneStatus("STATE,L,START");
  }
  else if (ok && currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT)
  {
    autoTuneStatus("STATE,R,START");
  }
  else if (ok && currentAutoTuneChannel == AUTOTUNE_CHANNEL_BOTH)
  {
    autoTuneStatus("STATE,LR,START");
  }

  if (autoTuneDelayWithStop(80)) return false;

  // Przed każdym nowym strojeniem zaczynamy od płaskiego EQ, nadal przy Gain=0.
  if (ok)
  {
    ok = autoTuneResetExecEqToFlatBeforeNoise() && ok;
  }

  if (autoTuneDelayWithStop(80)) return false;

  // Dopiero teraz włączamy generator szumu.
  ok = autoTuneWriteLinear824Quiet(
         MOD_WNOISE1_ENABLENOISE_ADDR,
         1.0f,
         "AUTOTUNE_WNOISE1_ON"
       ) && ok;

  if (autoTuneDelayWithStop(80)) return false;

  // Pierwszy poziom rampy jest bardzo niski.
  ok = autoTuneApplyRampGain(rampGain) && ok;

  if (!ok)
  {
    autoTuneFinishWithError("Nie udalo sie wlaczyc rampy szumu");
    return false;
  }

  Serial.print("[AUTOTUNE] STEP 3C: Krok ");
  Serial.print(rampStep);
  Serial.print("/");
  Serial.print(NOISE_RAMP_MAX_STEPS);
  Serial.print("  Gain1_21=");
  Serial.println(rampGain, 6);

  rampSettleStartMs = millis();
  autoTuneState = AUTOTUNE_NOISE_RAMP_SETTLE;

  return true;
}

static void autoTunePrepareNextRampStep()
{
  float oldGain = rampGain;

  rampStep++;

  float nextGain = rampGain * NOISE_RAMP_MULTIPLIER;

  if (nextGain > AUTOEQ_MAX_NOISE_GAIN)
  {
    nextGain = AUTOEQ_MAX_NOISE_GAIN;
  }

  rampGain = nextGain;

  Serial.print("[AUTOTUNE] STEP 3C: Lagodnie podnosze szum, krok ");
  Serial.print(rampStep);
  Serial.print("/");
  Serial.print(NOISE_RAMP_MAX_STEPS);
  Serial.print("  Gain1_21 ");
  Serial.print(oldGain, 6);
  Serial.print(" -> ");
  Serial.println(rampGain, 6);

  if (rampGain >= AUTOEQ_MAX_NOISE_GAIN)
  {
    Serial.print("[AUTOTUNE] STEP 3C: UWAGA - osiagnieto twardy limit Gain1_21 = ");
    Serial.println(AUTOEQ_MAX_NOISE_GAIN, 6);
  }

  if (!autoTuneSmoothMainNoiseRampGain(
        oldGain,
        rampGain,
        "AUTOTUNE_GAIN1_21_MAIN_RAMP"
      ))
  {
    autoTuneFinishWithError("Nie udalo sie lagodnie ustawic kolejnego poziomu Gain1_21");
    return;
  }

  rampSettleStartMs = millis();
  autoTuneState = AUTOTUNE_NOISE_RAMP_SETTLE;
}

static void autoTuneUpdateNoiseRampSettle()
{
  uint32_t now = millis();

  if (now - rampSettleStartMs >= NOISE_RAMP_SETTLE_MS)
  {
    rampMeasureStartMs = now;
    lastRampSampleMs = 0;
    rampTotalSum = 0.0f;
    rampSamples = 0;
    for (uint8_t i = 0; i < BAND_MEASURE_MAX_SAMPLES; i++)
    {
      rampTotalSamplesRaw[i] = 0.0f;
    }

    Serial.println("[AUTOTUNE] STEP 3C: START pomiaru kroku rampy");

    autoTuneState = AUTOTUNE_NOISE_RAMP_MEASURE;
  }
}

static void autoTuneUpdateNoiseRampMeasure()
{
  uint32_t now = millis();

  if (now - lastRampSampleMs >= BACKGROUND_SAMPLE_MS)
  {
    lastRampSampleMs = now;

    uint8_t b[4];

    if (autoTuneReadParam4(noiseTotalAddr, b))
    {
      float vt = autoTuneFix824ToFloat(b);
      rampTotalSum += vt;

      if (rampSamples < BAND_MEASURE_MAX_SAMPLES)
      {
        rampTotalSamplesRaw[rampSamples] = vt;
      }

      rampSamples++;
    }
    else
    {
      Serial.println("[AUTOTUNE] WARN: blad odczytu TOTAL podczas rampy szumu");
    }
  }

  if (now - rampMeasureStartMs >= NOISE_RAMP_MEASURE_MS)
  {
    if (rampSamples == 0)
    {
      autoTuneStatus("STATE,NOISE,ERROR");
      autoTuneFinishWithError("brak probek podczas rampy szumu");
      return;
    }

    uint8_t rampCountForAverage = (rampSamples > BAND_MEASURE_MAX_SAMPLES)
                                    ? BAND_MEASURE_MAX_SAMPLES
                                    : (uint8_t)rampSamples;

    rampTotal = autoTuneAverageTrimmedSamples(
                  rampTotalSamplesRaw,
                  rampCountForAverage,
                  NOISE_RAMP_TRIM_LOW,
                  NOISE_RAMP_TRIM_HIGH
                );
    rampTotalDb = autoTuneLinToDb(rampTotal);

    float missingDb = targetNoiseDb - rampTotalDb;
    float micResponseDb = rampTotalDb - noiseTotalDb;

    Serial.print("[RAMP] step=");
    Serial.print(rampStep);
    Serial.print(" gain=");
    Serial.print(rampGain, 6);
    Serial.print(" total=");
    Serial.print(rampTotal, 12);
    Serial.print(" dB=");
    Serial.print(rampTotalDb, 2);
    Serial.print(" target=");
    Serial.print(targetNoiseDb, 2);
    Serial.print(" missing=");
    Serial.print(missingDb, 2);
    Serial.print(" micResponse=");
    Serial.print(micResponseDb, 2);
    Serial.println(" dB");

    if (micResponseDb > rampBestMicResponseDb)
    {
      rampBestMicResponseDb = micResponseDb;
    }

    Serial.print("[RAMP] bestMicResponse=");
    Serial.print(rampBestMicResponseDb, 2);
    Serial.println(" dB");

    if (rampStep >= MIC_RESPONSE_CHECK_STEPS && rampBestMicResponseDb < MIC_RESPONSE_MIN_DB)
    {
      Serial.println("[AUTOTUNE] MIC CHECK: mikrofon nie reaguje na rosnacy szum");
      Serial.println("[AUTOTUNE] Sprawdz mikrofon / wybrane wejscie / wzmacniacz / glosnik");
      autoTuneStatus("STATE,NOISE,ERROR");
      autoTuneFinishWithError("brak odpowiedzi mikrofonu podczas rampy");
      return;
    }

    // TOL jest twardym oknem +/- wokol targetu.
    // Wczesniej warunek sprawdzal tylko dolna granice, wiec dowolne
    // przekroczenie targetu (MISSING < 0) bylo uznawane za sukces.
    const bool rampTargetReached =
      (fabsf(missingDb) <= NOISE_RAMP_TARGET_TOLERANCE_DB);

    if (rampTargetReached)
    {
      Serial.print("[AUTOTUNE] STEP 3C: Poziom w twardej tolerancji targetu | MISSING=");
      Serial.print(missingDb, 2);
      Serial.print(" dB | TOL=+/-");
      Serial.print(NOISE_RAMP_TARGET_TOLERANCE_DB, 2);
      Serial.println(" dB");

      Serial.print("[AUTOTUNE] STEP 3C: Finalny Gain1_21 = ");
      Serial.println(rampGain, 6);
      Serial.print("[AUTOTUNE] STEP 3C: Finalny poziom = ");
      Serial.print(rampTotalDb, 2);
      Serial.println(" dB");
      autoTuneStatusf("LEVEL,%s,GAIN=%.6f,TOTAL=%.2f,MISSING=%.2f,TOL=%.2f",
                      autoTuneChannelName(),
                      rampGain,
                      rampTotalDb,
                      missingDb,
                      NOISE_RAMP_TARGET_TOLERANCE_DB);
      autoTuneStatus("STATE,NOISE,DONE");

      // Po rampie NIE zmieniamy kanalu, NIE zmieniamy Gain1_21,
      // NIE wylaczamy generatora.
      // Czekamy chwile, aby LPF / ReadBack w ADAU sie ustabilizowaly.
      Serial.print("[AUTOTUNE] STEP 3C -> STEP 4: Stabilizacja po osiagnieciu poziomu szumu ");
      Serial.print(NOISE_LEVEL_STABILIZE_BEFORE_STEP4_MS);
      Serial.println(" ms");

      if (autoTuneDelayWithStop(NOISE_LEVEL_STABILIZE_BEFORE_STEP4_MS)) return;

      autoTuneStartBandMeasure();
      return;
    }

    // Jesli krok rampy przestrzelil target o wiecej niz TOL, nie wolno
    // zaakceptowac poziomu ani dalej zwiekszac Gain. Cofamy Gain o tyle,
    // ile wynika z pomierzonego overshootu (dla gainu amplitudowego
    // zmiana poziomu ~= 20*log10(gain ratio)), po czym mierzymy ponownie.
    if (missingDb < -NOISE_RAMP_TARGET_TOLERANCE_DB)
    {
      if (rampStep >= NOISE_RAMP_MAX_STEPS)
      {
        Serial.println("[AUTOTUNE] STEP 3C ERROR: brak kroku na korekte overshootu do twardej tolerancji");
        autoTuneStatusf("LEVEL_FAIL,%s,REASON=TOL_OVERSHOOT_MAX_STEPS,GAIN=%.6f,TOTAL=%.2f,TARGET=%.2f,MISSING=%.2f,TOL=%.2f",
                        autoTuneChannelName(),
                        rampGain,
                        rampTotalDb,
                        targetNoiseDb,
                        missingDb,
                        NOISE_RAMP_TARGET_TOLERANCE_DB);
        autoTuneStatus("STATE,NOISE,ERROR");
        autoTuneFinishWithError("Nie udalo sie ustawic poziomu szumu w tolerancji +/-1 dB");
        return;
      }

      float oldGain = rampGain;
      float correctionRatio = powf(10.0f, missingDb / 20.0f);
      float refinedGain = oldGain * correctionRatio;

      if (refinedGain < NOISE_RAMP_START_GAIN)
      {
        refinedGain = NOISE_RAMP_START_GAIN;
      }
      if (refinedGain > AUTOEQ_MAX_NOISE_GAIN)
      {
        refinedGain = AUTOEQ_MAX_NOISE_GAIN;
      }

      rampStep++;
      rampGain = refinedGain;

      Serial.print("[AUTOTUNE] STEP 3C: Overshoot poza TOL, koryguje Gain1_21 ");
      Serial.print(oldGain, 6);
      Serial.print(" -> ");
      Serial.print(rampGain, 6);
      Serial.print(" | MISSING=");
      Serial.print(missingDb, 2);
      Serial.print(" dB | TOL=+/-");
      Serial.print(NOISE_RAMP_TARGET_TOLERANCE_DB, 2);
      Serial.println(" dB");

      autoTuneStatusf("LEVEL_REFINE,%s,GAIN_OLD=%.6f,GAIN_NEW=%.6f,MISSING=%.2f,TOL=%.2f",
                      autoTuneChannelName(),
                      oldGain,
                      rampGain,
                      missingDb,
                      NOISE_RAMP_TARGET_TOLERANCE_DB);

      if (!autoTuneSmoothMainNoiseRampGain(
            oldGain,
            rampGain,
            "AUTOTUNE_GAIN1_21_TOL_REFINE"
          ))
      {
        autoTuneFinishWithError("Nie udalo sie skorygowac poziomu szumu do tolerancji");
        return;
      }

      rampSettleStartMs = millis();
      autoTuneState = AUTOTUNE_NOISE_RAMP_SETTLE;
      return;
    }

    if (rampGain >= AUTOEQ_MAX_NOISE_GAIN - 0.000001f)
    {
      Serial.println("[AUTOTUNE] STEP 3C ERROR: twardy limit Gain1_21 osiagniety PRZED targetem");
      Serial.print("[AUTOTUNE] STEP 3C: Limit Gain1_21 = ");
      Serial.print(AUTOEQ_MAX_NOISE_GAIN, 6);
      Serial.print(" (");
      Serial.print(AUTOEQ_MAX_NOISE_GAIN_DB, 1);
      Serial.println(" dB)");
      Serial.print("[AUTOTUNE] STEP 3C: Ostatni poziom = ");
      Serial.print(rampTotalDb, 2);
      Serial.print(" dB, target = ");
      Serial.print(targetNoiseDb, 2);
      Serial.print(" dB, brakuje = ");
      Serial.print(missingDb, 2);
      Serial.println(" dB");

      autoTuneStatusf("LEVEL_FAIL,%s,REASON=GAIN_LIMIT,GAIN=%.6f,TOTAL=%.2f,TARGET=%.2f,MISSING=%.2f",
                      autoTuneChannelName(), rampGain, rampTotalDb, targetNoiseDb, missingDb);
      autoTuneStatus("STATE,NOISE,ERROR");
      autoTuneFinishWithError("Nie osiagnieto docelowego poziomu szumu - zwieksz glosnosc wzmacniacza i uruchom strojenie ponownie");
      return;
    }

    if (rampStep >= NOISE_RAMP_MAX_STEPS)
    {
      Serial.println("[AUTOTUNE] STEP 3C ERROR: maksymalna liczba krokow rampy, target nieosiagniety");
      Serial.print("[AUTOTUNE] STEP 3C: Ostatni Gain1_21 = ");
      Serial.println(rampGain, 6);
      Serial.print("[AUTOTUNE] STEP 3C: Ostatni poziom = ");
      Serial.print(rampTotalDb, 2);
      Serial.print(" dB, target = ");
      Serial.print(targetNoiseDb, 2);
      Serial.print(" dB, brakuje = ");
      Serial.print(missingDb, 2);
      Serial.println(" dB");

      autoTuneStatusf("LEVEL_FAIL,%s,REASON=MAX_STEPS,GAIN=%.6f,TOTAL=%.2f,TARGET=%.2f,MISSING=%.2f",
                      autoTuneChannelName(), rampGain, rampTotalDb, targetNoiseDb, missingDb);
      autoTuneStatus("STATE,NOISE,ERROR");
      autoTuneFinishWithError("Nie osiagnieto docelowego poziomu szumu - zwieksz glosnosc wzmacniacza i uruchom strojenie ponownie");
      return;
    }

    autoTunePrepareNextRampStep();
  }
}


static bool autoTuneRestoreFullMeasurementCalibration()
{
#if !AUTOEQ_PREX2_FULL_CAL_TEST
  return true;
#else
  if (!autoTuneFullCalSnapshotValid)
  {
    autoTuneFullCalActive = false;
    return true;
  }

  bool ok = true;

  // Najpierw wracamy z PRE x4 do bazowego filtra.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    for (uint8_t c = 0; c < 3; c++)
    {
      if (!autoTuneWriteSigned824(
            autoEqMeasureBpNumeratorAddr[i][c],
            autoTuneFullCalOriginalNumerator[i][c],
            "PREX2_FULL_NUM_RESTORE"))
      {
        ok = false;
      }
    }
  }

  // Potem przywracamy bazowe post-x2 Gain1_x.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (!autoTuneWriteLinear824Quiet(
          noiseFloorAutorangeGainAddr[i],
          autoTuneFullCalOriginalPostGain[i],
          "PREX2_FULL_GAIN_RESTORE"))
    {
      ok = false;
    }
  }

  autoTuneFullCalActive = false;
  if (ok)
  {
    autoTuneFullCalSnapshotValid = false;
    autoTuneFullCalRestorePending = false;
  }
  else
  {
    // Zachowujemy cala oryginalna kopie: ponowienie zapisuje ponownie
    // wartosci bazowe, a nie skaluje czesciowo przywroconych parametrow.
    autoTuneFullCalRestorePending = true;
    autoTuneStopRecoveryRequired = true;
    setAmplifierMuted(true, "AutoEQ: blad przywracania kalibracji, wymagany Load Tune");
    autoTuneStatus("ERROR,CAL restore failure - kopia zachowana, wymagany Load Tune");
    autoTuneStatus("STATE,STOP,ERROR");
  }

  Serial.println(ok
    ? "[PREX2-FULL] Tor pomiarowy przywrocony do bazy Sigma19"
    : "[PREX2-FULL] WARN: blad przywracania toru pomiarowego");

  return ok;
#endif
}

static bool autoTuneApplyFullMeasurementCalibration()
{
#if !AUTOEQ_PREX2_FULL_CAL_TEST
  return true;
#else
  if (autoTuneFullCalRestorePending || autoTuneStopRecoveryRequired)
  {
    // Nie nadpisujemy snapshotu odczytem niepewnego stanu DSP.
    return false;
  }

  if (autoTuneFullCalActive)
  {
    return true;
  }

  uint8_t b[4];

  // Pełny snapshot przed jakimkolwiek zapisem.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    for (uint8_t c = 0; c < 3; c++)
    {
      if (!autoTuneReadParam4(autoEqMeasureBpNumeratorAddr[i][c], b))
      {
        Serial.printf("[PREX2-FULL] ERROR snapshot coeff %s c=%u\n",
                      noiseBandName[i], (unsigned)c);
        return false;
      }

      autoTuneFullCalOriginalNumerator[i][c] = autoTuneFix824ToFloat(b);
    }

    if (!autoTuneReadParam4(noiseFloorAutorangeGainAddr[i], b))
    {
      Serial.printf("[PREX2-FULL] ERROR snapshot Gain1_x %s\n", noiseBandName[i]);
      return false;
    }

    autoTuneFullCalOriginalPostGain[i] = autoTuneFix824ToFloat(b);

    if (!isfinite(autoTuneFullCalOriginalPostGain[i]) ||
        autoTuneFullCalOriginalPostGain[i] <= 0.0f)
    {
      Serial.printf("[PREX2-FULL] ERROR invalid Gain1_x %s = %.6f\n",
                    noiseBandName[i],
                    autoTuneFullCalOriginalPostGain[i]);
      return false;
    }
  }

  autoTuneFullCalSnapshotValid = true;

  // Najpierw zmniejszamy POST gain do 0.375 bazowej wartosci.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    const float post = autoTuneFullCalOriginalPostGain[i] *
                       AUTOEQ_POSTX2_FULL_SCALE;

    if (!autoTuneWriteLinear824Quiet(
          noiseFloorAutorangeGainAddr[i],
          post,
          "PREX2_FULL_POST_X0375"))
    {
      Serial.printf("[PREX2-FULL] ERROR POST x0.375 %s\n", noiseBandName[i]);
      autoTuneRestoreFullMeasurementCalibration();
      return false;
    }
  }

  // Potem podnosimy amplitude filtra pasmowego PRZED x*x przez numerator x4.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    for (uint8_t c = 0; c < 3; c++)
    {
      const float scaled =
        autoTuneFullCalOriginalNumerator[i][c] * AUTOEQ_PREX2_FULL_SCALE;

      if (!autoTuneWriteSigned824(
            autoEqMeasureBpNumeratorAddr[i][c],
            scaled,
            "PREX2_FULL_NUM_X4"))
      {
        Serial.printf("[PREX2-FULL] ERROR PRE x4 %s c=%u\n",
                      noiseBandName[i], (unsigned)c);
        autoTuneRestoreFullMeasurementCalibration();
        return false;
      }
    }
  }

  autoTuneFullCalActive = true;

  Serial.println();
  Serial.println("==========================================================================");
  Serial.println("[PREX2-FULL] PELNY AutoEQ - skalibrowany tor pomiarowy AKTYWNY");
  Serial.println("[PREX2-FULL] PRE:  Gen Filter2 numerator x4 przed X1_x (x*x)");
  Serial.println("[PREX2-FULL] POST: Gain1_3...Gain1_20 = baza x0.375");
  Serial.println("[PREX2-FULL] Efektywnie: 4^2 * 0.375 = x6 mocy ReadBack vs stara baza");
  Serial.println("[PREX2-FULL] WNORM/ENBW: ON tylko dla Reference/error/AVG/MAX/null-guard");
  Serial.println("[PREX2-FULL] RAW: pozostaje dla SNR/LOW_LEVEL/noise-floor");
  Serial.println("[PREX2-FULL] Wariant C / BEST / rollback / FINAL VERIFY 60: BEZ ZMIAN");
  Serial.println("==========================================================================");

  return true;
#endif
}

static void autoTuneStartBackgroundMeasure();

static void autoTuneUpdateWaitOperatorConfirm()
{
  uint32_t now = millis();

  if (now - micConfirmStartMs >= MIC_OPERATOR_CONFIRM_MS)
  {
    Serial.print("[AUTOTUNE] Potwierdzony mikrofon: ");
    Serial.println(selectedMicName);

    Serial.println("[AUTOTUNE] Po 3 s rozpoczynam pomiar tla");

    autoTuneStartBackgroundMeasure();
  }
}

static void autoTuneStartBackgroundMeasure()
{
#if AUTOEQ_PREX2_FULL_CAL_TEST
  if (!autoTuneApplyFullMeasurementCalibration())
  {
    autoTuneFinishWithError("PREX2-FULL: nie udalo sie ustawic toru pomiarowego");
    return;
  }
#endif

  noiseFloorValid = false;

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    noiseSum[i] = 0.0f;
    noiseFloor[i] = 0.0f;
    autoTuneBandNoiseFloorDb[i] = -120.0f;
    autoTuneBandSnrDb[i] = -120.0f;
    autoTuneBandSnrReliable[i] = false;
    autoTuneBandSnrState[i] = AUTOEQ_SNR_UNKNOWN;
    autoTuneBandNoiseFloorUpperBound[i] = false;
    autoTuneNoiseFloorAutorangeOriginalGain[i] = 0.0f;
    autoTuneNoiseFloorAutorangeSum[i] = 0.0f;
  }

  autoTuneNoiseFloorAutorangeActive = false;
  autoTuneNoiseFloorAutorangeAttempted = false;
  autoTuneNoiseFloorAutorangeSamples = 0;
  autoTuneNoiseFloorAutorangeScaleApplied = 1.0f;
  autoTuneNoiseFloorAutorangeStartMs = 0;
  autoTuneNoiseFloorAutorangeLastSampleMs = 0;

  noiseTotalSum = 0.0f;
  noiseTotal = 0.0f;
  noiseSamples = 0;
  for (uint8_t i = 0; i < BAND_MEASURE_MAX_SAMPLES; i++)
  {
    noiseTotalSamplesRaw[i] = 0.0f;
  }

  backgroundStartMs = millis();
  lastSampleMs = 0;

  autoTuneState = AUTOTUNE_BACKGROUND_MEASURE;

  Serial.println("[AUTOTUNE] STEP 1: START pomiaru tla");
  autoTuneStatus("STATE,NOISE,START");
  Serial.println("[AUTOTUNE] Czas pomiaru: 3000 ms");
}

static bool autoTuneRestoreNoiseFloorAutorangeGains()
{
  if (!autoTuneNoiseFloorAutorangeActive && autoTuneNoiseFloorAutorangeScaleApplied <= 1.0f)
  {
    return true;
  }

  bool ok = true;

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (autoTuneNoiseFloorAutorangeOriginalGain[i] <= 0.0f)
    {
      continue;
    }

    if (!autoTuneWriteLinear824Quiet(
          noiseFloorAutorangeGainAddr[i],
          autoTuneNoiseFloorAutorangeOriginalGain[i],
          "M_NOISE_FLOOR_GAIN_RESTORE"))
    {
      ok = false;
    }
  }

  autoTuneNoiseFloorAutorangeActive = false;
  autoTuneNoiseFloorAutorangeScaleApplied = 1.0f;

  Serial.println(ok
    ? "[AUTOTUNE] M AUTORANGE: Gain1_3...Gain1_20 przywrocone"
    : "[AUTOTUNE] M AUTORANGE: WARN - blad przywracania jednego z gainow");

  return ok;
}

static bool autoTuneStartNoiseFloorAutorange()
{
  uint8_t b[4];
  float maxGain = 0.0f;

  // Najpierw czytamy WSZYSTKIE wartosci. Niczego nie zmieniamy,
  // dopoki nie mamy kompletnego snapshotu do bezpiecznego przywrocenia.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (!autoTuneReadParam4(noiseFloorAutorangeGainAddr[i], b))
    {
      Serial.print("[AUTOTUNE] M AUTORANGE ERROR: nie moge odczytac gain index=");
      Serial.println(i);
      return false;
    }

    const float g = autoTuneFix824ToFloat(b);
    if (!isfinite(g) || g <= 0.0f)
    {
      Serial.print("[AUTOTUNE] M AUTORANGE ERROR: nieprawidlowy gain index=");
      Serial.print(i);
      Serial.print(" value=");
      Serial.println(g, 6);
      return false;
    }

    autoTuneNoiseFloorAutorangeOriginalGain[i] = g;
    if (g > maxGain) maxGain = g;
  }

  if (maxGain <= 0.0f)
  {
    return false;
  }

  float commonScale = AUTOEQ_NOISE_FLOOR_AUTORANGE_MAX_SCALE;
  const float safeScale = AUTOEQ_NOISE_FLOOR_AUTORANGE_SAFE_GAIN / maxGain;
  if (safeScale < commonScale) commonScale = safeScale;

  if (!isfinite(commonScale) || commonScale < 1.25f)
  {
    Serial.print("[AUTOTUNE] M AUTORANGE ERROR: brak bezpiecznego zakresu, scale=");
    Serial.println(commonScale, 3);
    return false;
  }

  // Wszystkie 18 gainow MUSI dostac identyczny mnoznik.
  // Dzięki temu nie potrzebujemy znac mapowania GainX -> konkretna czestotliwosc;
  // kazdy ReadBack po x*x mozemy po prostu podzielic przez commonScale^2.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    const float boosted = autoTuneNoiseFloorAutorangeOriginalGain[i] * commonScale;
    if (!autoTuneWriteLinear824Quiet(
          noiseFloorAutorangeGainAddr[i],
          boosted,
          "M_NOISE_FLOOR_GAIN_BOOST"))
    {
      Serial.print("[AUTOTUNE] M AUTORANGE ERROR: zapis gain index=");
      Serial.println(i);

      // Snapshot jest kompletny, wiec probujemy od razu przywrocic caly bank.
      autoTuneNoiseFloorAutorangeScaleApplied = commonScale;
      autoTuneNoiseFloorAutorangeActive = true;
      autoTuneRestoreNoiseFloorAutorangeGains();
      return false;
    }
  }

  autoTuneNoiseFloorAutorangeScaleApplied = commonScale;
  autoTuneNoiseFloorAutorangeActive = true;
  autoTuneNoiseFloorAutorangeAttempted = true;
  autoTuneNoiseFloorAutorangeSamples = 0;
  autoTuneNoiseFloorAutorangeStartMs = millis();
  autoTuneNoiseFloorAutorangeLastSampleMs = 0;

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    autoTuneNoiseFloorAutorangeSum[i] = 0.0f;
  }

  Serial.println();
  Serial.println("[AUTOTUNE] M AUTORANGE: START dodatkowego pomiaru bardzo niskiego tla");
  Serial.print("[AUTOTUNE] M AUTORANGE: wspolny mnoznik Gain1_3...Gain1_20 = x");
  Serial.println(commonScale, 3);
  Serial.print("[AUTOTUNE] M AUTORANGE: wzrost czulosci ReadBack (moc) = +");
  Serial.print(20.0f * log10f(commonScale), 2);
  Serial.println(" dB");
  Serial.print("[AUTOTUNE] M AUTORANGE: settle=");
  Serial.print(AUTOEQ_NOISE_FLOOR_AUTORANGE_SETTLE_MS);
  Serial.print(" ms, measure=");
  Serial.print(AUTOEQ_NOISE_FLOOR_AUTORANGE_MEASURE_MS);
  Serial.println(" ms");
  autoTuneFileLogf("M_AUTORANGE_START: scale=%.3f sensitivityGain=%.2f dB",
                   commonScale,
                   20.0f * log10f(commonScale));

  return true;
}

static void autoTuneFinalizeBackgroundAndStartRamp()
{
  noiseFloorValid = true;

  Serial.print("[AUTOTUNE] POINT M: minimalny SNR wiarygodnego pasma = ");
  Serial.print(AUTOEQ_MIN_VALID_SNR_DB, 1);
  Serial.println(" dB (target szumu bez zmian)");

  float computedTargetNoiseDb = noiseTotalDb + TARGET_ABOVE_NOISE_DB;

  if (computedTargetNoiseDb > MAX_TEST_NOISE_DB)
  {
    Serial.print("[AUTOTUNE] STEP 2: Limit MAX_TEST_NOISE_DB obcina target ");
    Serial.print(computedTargetNoiseDb, 2);
    Serial.print(" -> ");
    Serial.print(MAX_TEST_NOISE_DB, 2);
    Serial.println(" dB");

    computedTargetNoiseDb = MAX_TEST_NOISE_DB;
  }

  if (computedTargetNoiseDb < MIN_TEST_NOISE_DB)
  {
    Serial.print("[AUTOTUNE] STEP 2: Limit MIN_TEST_NOISE_DB podnosi target ");
    Serial.print(computedTargetNoiseDb, 2);
    Serial.print(" -> ");
    Serial.print(MIN_TEST_NOISE_DB, 2);
    Serial.println(" dB");

    computedTargetNoiseDb = MIN_TEST_NOISE_DB;
  }

  // computedTargetNoiseDb to DOTYCHCZASOWY, nominalny target.
  // Najpierw zapamietujemy go bez zmian; dopiero pozniej odejmujemy 6 dB
  // dla pierwszej, cichszej proby.
  float nominalTargetNoiseDb = computedTargetNoiseDb;

  if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_LEFT)
  {
    autoTuneLeftTargetNoiseDb = nominalTargetNoiseDb;
    autoTuneLeftNoiseTotalDb = noiseTotalDb;
    autoTuneLeftTargetNoiseValid = true;

    Serial.print("[AUTOTUNE] STEP 2: Zapamietuje NOMINALNY target L dla kolejnego kanalu R = ");
    Serial.print(autoTuneLeftTargetNoiseDb, 2);
    Serial.println(" dB");
  }
  else if ((currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT || currentAutoTuneChannel == AUTOTUNE_CHANNEL_BOTH) && autoTuneLeftTargetNoiseValid)
  {
    nominalTargetNoiseDb = autoTuneLeftTargetNoiseDb;

    const char* chName = autoTuneChannelName();

    Serial.print("[AUTOTUNE] STEP 2: Kanal ");
    Serial.print(chName);
    Serial.println(" uzywa tego samego NOMINALNEGO targetu co kanal L");
    Serial.print("[AUTOTUNE] STEP 2: Tlo L = ");
    Serial.print(autoTuneLeftNoiseTotalDb, 2);
    Serial.print(" dB, nominalny target L = ");
    Serial.print(autoTuneLeftTargetNoiseDb, 2);
    Serial.println(" dB");
    Serial.print("[AUTOTUNE] STEP 2: Tlo ");
    Serial.print(chName);
    Serial.print(" = ");
    Serial.print(noiseTotalDb, 2);
    Serial.print(" dB, jego wlasny nominalny target bylby = ");
    Serial.print(computedTargetNoiseDb, 2);
    Serial.print(" dB, ale uzywam nominalnego L = ");
    Serial.print(nominalTargetNoiseDb, 2);
    Serial.println(" dB");

    if (currentAutoTuneChannel == AUTOTUNE_CHANNEL_RIGHT)
    {
      autoTuneStatusf("STEP2,R_USE_L_TARGET=%.2f,R_OWN_TARGET=%.2f", nominalTargetNoiseDb, computedTargetNoiseDb);
    }
    else
    {
      autoTuneStatusf("STEP2,LR_USE_L_TARGET=%.2f,LR_OWN_TARGET=%.2f", nominalTargetNoiseDb, computedTargetNoiseDb);
    }
  }

  autoTuneNominalTargetNoiseDb = nominalTargetNoiseDb;
  targetNoiseDb = autoTuneNominalTargetNoiseDb - AUTOEQ_LOW_NOISE_TRIAL_OFFSET_DB;

  autoTuneLevelSelectionActive = true;
  autoTuneLowNoiseTrialActive = true;

  Serial.print("[AUTOTUNE] LEVEL SELECT: nominalny target = ");
  Serial.print(autoTuneNominalTargetNoiseDb, 2);
  Serial.print(" dB, pierwsza proba LOW = ");
  Serial.print(targetNoiseDb, 2);
  Serial.print(" dB (");
  Serial.print(AUTOEQ_LOW_NOISE_TRIAL_OFFSET_DB, 1);
  Serial.println(" dB ciszej)");

  autoTuneFileLogf("LEVEL_SELECT_START: nominal=%.2f low=%.2f offset=%.1f",
                   autoTuneNominalTargetNoiseDb,
                   targetNoiseDb,
                   AUTOEQ_LOW_NOISE_TRIAL_OFFSET_DB);

  Serial.println("[AUTOTUNE] STEP 1: Pomiar tla OK");
  autoTuneStatus("STEP1,Pomiar tla OK");
  autoTuneStatus("STATE,NOISE,MEASURED");

  Serial.print("[AUTOTUNE] noiseFloorValid = ");
  Serial.println(noiseFloorValid ? "TRUE" : "FALSE");

  Serial.print("[AUTOTUNE] STEP 2: Pierwszy target LOW = ");
  Serial.print(targetNoiseDb, 2);
  Serial.print(" dB, fallback NOMINAL = ");
  Serial.print(autoTuneNominalTargetNoiseDb, 2);
  Serial.println(" dB");
  autoTuneStatusf("STEP2,TARGET=%.2f", targetNoiseDb);

  Serial.print("[AUTOTUNE] STEP 2: Zasada nominalna: tlo TOTAL ");
  Serial.print(noiseTotalDb, 2);
  Serial.print(" dB + ");
  Serial.print(TARGET_ABOVE_NOISE_DB, 1);
  Serial.print(" dB, zakres celu ");
  Serial.print(MIN_TEST_NOISE_DB, 1);
  Serial.print(" ... ");
  Serial.print(MAX_TEST_NOISE_DB, 1);
  Serial.println(" dB");

  Serial.print("[AUTOTUNE] STEP 2: Limit generatora Gain1_21 = ");
  Serial.print(AUTOEQ_MAX_NOISE_GAIN, 6);
  Serial.print(" (");
  Serial.print(AUTOEQ_MAX_NOISE_GAIN_DB, 1);
  Serial.println(" dB)");

  autoTuneStartNoiseRamp();
}

static void autoTuneUpdateNoiseFloorAutorange()
{
  const uint32_t now = millis();
  const uint32_t elapsed = now - autoTuneNoiseFloorAutorangeStartMs;

  if (elapsed < AUTOEQ_NOISE_FLOOR_AUTORANGE_SETTLE_MS)
  {
    return;
  }

  if (now - autoTuneNoiseFloorAutorangeLastSampleMs >= BACKGROUND_SAMPLE_MS)
  {
    autoTuneNoiseFloorAutorangeLastSampleMs = now;

    uint8_t b[4];
    bool okAll = true;
    float sampleBand[NOISE_BANDS];

    for (uint8_t i = 0; i < NOISE_BANDS; i++)
    {
      if (autoTuneReadParam4(noiseRbAddr[i], b))
      {
        sampleBand[i] = autoTuneFix824ToFloat(b);
      }
      else
      {
        okAll = false;
        break;
      }
    }

    if (okAll)
    {
      for (uint8_t i = 0; i < NOISE_BANDS; i++)
      {
        autoTuneNoiseFloorAutorangeSum[i] += sampleBand[i];
      }
      autoTuneNoiseFloorAutorangeSamples++;
    }
    else
    {
      Serial.println("[AUTOTUNE] M AUTORANGE WARN: odrzucona niepelna probka tla");
    }
  }

  if (elapsed < (AUTOEQ_NOISE_FLOOR_AUTORANGE_SETTLE_MS + AUTOEQ_NOISE_FLOOR_AUTORANGE_MEASURE_MS))
  {
    return;
  }

  if (autoTuneNoiseFloorAutorangeSamples == 0)
  {
    autoTuneRestoreNoiseFloorAutorangeGains();
    autoTuneFinishWithError("M_AUTORANGE_NO_SAMPLES");
    return;
  }

  const float scale = autoTuneNoiseFloorAutorangeScaleApplied;
  const float powerScale = scale * scale;
  const float unresolvedFloorUpperBound = AUTOEQ_READBACK_824_LSB_POWER / powerScale;

  if (!autoTuneRestoreNoiseFloorAutorangeGains())
  {
    autoTuneFinishWithError("M_AUTORANGE_RESTORE_GAIN");
    return;
  }

  Serial.println("[AUTOTUNE] M AUTORANGE: KONIEC - wynik przeliczony do normalnego zakresu");
  Serial.print("[AUTOTUNE] M AUTORANGE: poprawnych probek = ");
  Serial.println(autoTuneNoiseFloorAutorangeSamples);

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    const float boostedAverage = autoTuneNoiseFloorAutorangeSum[i] /
                                 (float)autoTuneNoiseFloorAutorangeSamples;

    if (isfinite(boostedAverage) && boostedAverage > 0.0f)
    {
      noiseFloor[i] = boostedAverage / powerScale;
      autoTuneBandNoiseFloorUpperBound[i] = false;
    }
    else
    {
      // Nawet po x6 ReadBack jest 0. Nie udajemy wtedy 60 dB SNR.
      // Uzywamy najgorszego mozliwego tla: 1 LSB po przeliczeniu do normalnego gainu.
      // Rzeczywiste tlo jest MNIEJSZE, wiec policzony z tej wartosci SNR jest konserwatywny.
      noiseFloor[i] = unresolvedFloorUpperBound;
      autoTuneBandNoiseFloorUpperBound[i] = true;
    }

    autoTuneBandNoiseFloorDb[i] = autoTuneLinToDb(noiseFloor[i]);

    Serial.print("[M_AUTORANGE] ");
    Serial.print(noiseBandName[i]);
    Serial.print(" floor=");
    Serial.print(autoTuneBandNoiseFloorDb[i], 2);
    Serial.print(" dB type=");
    Serial.println(autoTuneBandNoiseFloorUpperBound[i] ? "UPPER_BOUND" : "MEASURED");

    autoTuneFileLogf("M_AUTORANGE: %s floor=%.2f type=%s",
                     noiseBandName[i],
                     autoTuneBandNoiseFloorDb[i],
                     autoTuneBandNoiseFloorUpperBound[i] ? "UPPER_BOUND" : "MEASURED");
  }

  autoTuneFileLogf("M_AUTORANGE_DONE: samples=%u", autoTuneNoiseFloorAutorangeSamples);
  autoTuneFinalizeBackgroundAndStartRamp();
}

static void autoTuneUpdateBackgroundMeasure()
{
  if (autoTuneNoiseFloorAutorangeActive)
  {
    autoTuneUpdateNoiseFloorAutorange();
    return;
  }

  uint32_t now = millis();

  if (now - lastSampleMs >= BACKGROUND_SAMPLE_MS)
  {
    lastSampleMs = now;

    uint8_t b[4];
    bool okAll = true;
    float sampleBand[NOISE_BANDS];
    float sampleTotal = 0.0f;

    // WAŻNE: próbka tła jest atomowa.
    // Nie dopisujemy częściowo odczytanych pasm do sum, jeśli choć jeden ReadBack zawiedzie.
    for (uint8_t i = 0; i < NOISE_BANDS; i++)
    {
      if (autoTuneReadParam4(noiseRbAddr[i], b))
      {
        sampleBand[i] = autoTuneFix824ToFloat(b);
      }
      else
      {
        okAll = false;
        break;
      }
    }

    if (okAll)
    {
      if (autoTuneReadParam4(noiseTotalAddr, b))
      {
        sampleTotal = autoTuneFix824ToFloat(b);
      }
      else
      {
        okAll = false;
      }
    }

    if (okAll)
    {
      for (uint8_t i = 0; i < NOISE_BANDS; i++)
      {
        noiseSum[i] += sampleBand[i];
      }

      noiseTotalSum += sampleTotal;

      if (noiseSamples < BAND_MEASURE_MAX_SAMPLES)
      {
        noiseTotalSamplesRaw[noiseSamples] = sampleTotal;
      }

      noiseSamples++;
    }
    else
    {
      Serial.println("[AUTOTUNE] WARN: odrzucona CALA niepelna probka tla (blad jednego z ReadBack)");
    }
  }

  if (now - backgroundStartMs < BACKGROUND_TIME_MS)
  {
    return;
  }

  if (noiseSamples == 0)
  {
    Serial.println("[AUTOTUNE] ERROR: brak probek pomiaru tla");
    autoTuneStatus("STATE,NOISE,ERROR");
    autoTuneRunning = false;
    autoTuneState = AUTOTUNE_IDLE;
    return;
  }

  Serial.println("[AUTOTUNE] STEP 1: KONIEC podstawowego pomiaru tla");
  Serial.print("[AUTOTUNE] Liczba probek: ");
  Serial.println(noiseSamples);

  uint8_t unresolvedBands = 0;

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    noiseFloor[i] = noiseSum[i] / (float)noiseSamples;
    autoTuneBandNoiseFloorUpperBound[i] = false;

    float db = autoTuneLinToDb(noiseFloor[i]);
    autoTuneBandNoiseFloorDb[i] = db;

    if (!isfinite(noiseFloor[i]) || noiseFloor[i] <= 0.0f)
    {
      unresolvedBands++;
    }

    Serial.print("[NOISE] ");
    Serial.print(noiseBandName[i]);
    Serial.print(" = ");
    Serial.print(noiseFloor[i], 12);
    Serial.print("   dB=");
    Serial.println(db, 2);
  }

  uint8_t noiseCountForAverage = (noiseSamples > BAND_MEASURE_MAX_SAMPLES)
                                   ? BAND_MEASURE_MAX_SAMPLES
                                   : (uint8_t)noiseSamples;

  noiseTotal = autoTuneAverageTrimmedSamples(
                 noiseTotalSamplesRaw,
                 noiseCountForAverage,
                 2,
                 2
               );
  noiseTotalDb = autoTuneLinToDb(noiseTotal);

  Serial.print("[NOISE] TOTAL = ");
  Serial.print(noiseTotal, 12);
  Serial.print("   dB=");
  Serial.println(noiseTotalDb, 2);
  autoTuneStatusf("NOISE,TOTAL=%.2f", noiseTotalDb);

  if (AUTOEQ_NOISE_FLOOR_AUTORANGE_ENABLE &&
      unresolvedBands > 0 &&
      !autoTuneNoiseFloorAutorangeAttempted)
  {
    Serial.print("[AUTOTUNE] M AUTORANGE: ");
    Serial.print(unresolvedBands);
    Serial.println(" / 18 pasm ma tlo ponizej rozdzielczosci 8.24 - uruchamiam wyzszy zakres");

    if (!autoTuneStartNoiseFloorAutorange())
    {
      autoTuneFinishWithError("M_AUTORANGE_START_FAIL");
    }
    return;
  }

  // Gdy autorange jest wylaczony, nie wolno juz udawac 60 dB SNR.
  // Zero zastępujemy konserwatywnym gornym ograniczeniem 1 LSB normalnego zakresu.
  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    if (!isfinite(noiseFloor[i]) || noiseFloor[i] <= 0.0f)
    {
      noiseFloor[i] = AUTOEQ_READBACK_824_LSB_POWER;
      autoTuneBandNoiseFloorUpperBound[i] = true;
      autoTuneBandNoiseFloorDb[i] = autoTuneLinToDb(noiseFloor[i]);
    }
  }

  autoTuneFinalizeBackgroundAndStartRamp();
}

static void autoTuneResetRuntimeStateForNewStart()
{
  // Tylko reset stanu roboczego ESP32.
  // Nie zmieniamy tutaj algorytmu, ramp, progow ani filtrow ADAU.
  // Fizyczny reset filtrow wykonawczych do 0 dB nadal odbywa sie pozniej,
  // w autoTuneStartNoiseRamp(), tak jak w dzialajacej wersji referencyjnej.
  autoTuneResetStatusLog();
  autoTuneStopRequested = false;
  autoTuneStoppingNow = false;

  noiseFloorValid = false;
  noiseSamples = 0;
  noiseTotalSum = 0.0f;
  noiseTotal = 0.0f;
  noiseTotalDb = -120.0f;
  targetNoiseDb = -120.0f;
  autoTuneNominalTargetNoiseDb = -120.0f;
  autoTuneLevelSelectionActive = false;
  autoTuneLowNoiseTrialActive = false;

  rampGain = 0.0f;
  // Synchronizacja stanu ESP32 z ADAU.
  // Reset stanu roboczego ustawia rampGain=0,
  // ale chcemy również wymusić fizyczne wyzerowanie Gain1_21 w ADAU.
  autoTuneWriteLinear824Quiet(
    MOD_GAIN1_21_ALG0_TARGET_ADDR,
    0.0f,
    "AUTOEQ_RESET_GAIN1_21_ZERO"
  );

  rampStep = 0;
  rampTotalSum = 0.0f;
  rampTotal = 0.0f;
  rampTotalDb = -120.0f;
  rampSamples = 0;
  rampBestMicResponseDb = -120.0f;

  measuredTotalSum = 0.0f;
  measuredTotalValue = 0.0f;
  measuredTotalDb = -120.0f;
  measuredBandSamples = 0;
  bandMeasureRetryCount = 0;
  autoTuneCompletedBandMeasureCount = 0;
  autoTuneTotalValidBandSamples = 0;

  autoTuneReferenceLevelDb = -120.0f;
  autoTuneAnalysisValidWorkBandCount = 0;
  autoTuneMaxAbsErrorDb = 0.0f;
  autoTuneAvgAbsErrorDb = 0.0f;
  autoTuneBeforeMaxAbsErrorDb = 0.0f;
  autoTuneBeforeAvgAbsErrorDb = 0.0f;
  autoTuneBeforeErrorSaved = false;
  autoTuneInitialMaxAbsErrorDb = 0.0f;
  autoTuneInitialAvgAbsErrorDb = 0.0f;
  autoTuneInitialErrorSaved = false;

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRollbackResumeMeasureMode = false;
  autoTuneFinalVerifyMeasureMode = false;
  autoTuneFinalVerifyDeadlineOverride = false;
  autoTuneFinalVerifyCompletedForChannel = false;
  autoTunePendingFinishReason[0] = '\0';
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneSkippedBandRetryCount = 0;
  autoTuneStep7SkippedBands = 0;
  autoTuneStep7CorrectedBands = 0;

  autoTuneCorrectionStepCounter = 1;
  autoTuneBestAvgAbsErrorDb = 999.0f;
  autoTuneBestMaxAbsErrorDb = 999.0f;
  autoTuneBestIteration = 0;
  autoTuneConsecutiveWorseCount = 0;
  autoTuneIterationsWithoutBestImprovement = 0;
  autoTuneBestSnapshotValid = false;
  autoTuneStartFallbackValid = false;
  autoTuneRollbackCount = 0;
  autoTuneCorrectionStepScale = 1.0f;
  autoTuneExtendedFineTuneActive = false;
  autoTuneMaxPriorityFineActive = false;
  autoTuneClearMaxPriorityBandMask();
  autoTuneChannelStartMs = 0;
  autoTuneTimeLimitPending = false;
  autoTuneTimeLimitHandling = false;
  bandSampleCountRetryCount = 0;

  autoTune185OkMeasureCount = 0;
  autoTune185InvalidMeasureCount = 0;
  autoTune185TotalMeasureCount = 0;
  autoTune185LastDb = -120.0f;

  for (uint8_t i = 0; i < NOISE_BANDS; i++)
  {
    noiseSum[i] = 0.0f;
    noiseFloor[i] = 0.0f;
    measuredBandSum[i] = 0.0f;
    measuredBandValue[i] = 0.0f;
    measuredBandDb[i] = -120.0f;
    measuredBandAnalysisDb[i] = -120.0f;
    autoTuneBandNoiseFloorDb[i] = -120.0f;
    autoTuneBandSnrDb[i] = -120.0f;
    autoTuneBandSnrReliable[i] = false;
    autoTuneBandSnrState[i] = AUTOEQ_SNR_UNKNOWN;
    autoTuneBandErrorDb[i] = 0.0f;
    autoTuneCurrentEqGainDb[i] = 0.0f;
    autoTuneProposedEqGainDb[i] = 0.0f;
    autoTuneBestEqGainDb[i] = 0.0f;
    autoTuneBestBandErrorDb[i] = 0.0f;
    autoTuneBestMeasuredBandDb[i] = -120.0f;
    autoTuneBestBandGainDb[i] = 0.0f;
    autoTuneStartFallbackEqGainDb[i] = 0.0f;
    autoTuneStartFallbackBandErrorDb[i] = 0.0f;
    autoTuneStartFallbackMeasuredBandDb[i] = -120.0f;
    autoTuneStartFallbackBandGainDb[i] = 0.0f;
    autoTuneBandCanBeCorrected[i] = false;
    autoTuneLocalNullHitCount[i] = 0;
  }

  autoTuneBestReferenceLevelDb = -120.0f;
  autoTuneBestMeasuredTotalDb = -120.0f;
  autoTuneBestTargetNoiseDb = -120.0f;
  autoTuneBestNoiseTotalDb = -120.0f;
  autoTuneBestRampGain = 0.0f;
  autoTuneBestRampTotalDb = -120.0f;
  autoTuneStartFallbackReferenceLevelDb = -120.0f;
  autoTuneStartFallbackMeasuredTotalDb = -120.0f;
  autoTuneStartFallbackTargetNoiseDb = -120.0f;
  autoTuneStartFallbackNoiseTotalDb = -120.0f;
  autoTuneStartFallbackRampGain = 0.0f;
  autoTuneStartFallbackRampTotalDb = -120.0f;
  autoTuneStartFallbackAvgAbsErrorDb = 999.0f;
  autoTuneStartFallbackMaxAbsErrorDb = 999.0f;

  selectedMicName[0] = '\0';
  micConfirmStartMs = 0;

  Serial.println("[AUTOTUNE] RESET: stan roboczy AutoEQ wyczyszczony po nacisnieciu Tune");
}


bool autoTuneRunReferenceSelfTest()
{
  Serial.println();
  Serial.println("========== POINT B REFERENCE SELF TEST ==========");
  Serial.println("[BTEST] Test deterministyczny: measured = -30 dB + curve");
  Serial.println("[BTEST] Oczekiwane dla kazdej krzywej: REF=-30.00, AVG=0.00, MAX=0.00");

  static const AutoTuneTargetCurve curves[] = {
    AUTOTUNE_TARGET_FLAT,
    AUTOTUNE_TARGET_HOUSE,
    AUTOTUNE_TARGET_HARMAN,
    AUTOTUNE_TARGET_SPEECH,
    AUTOTUNE_TARGET_LIVE_PA,
    AUTOTUNE_TARGET_LIVE_PA_DEEP
  };

  bool allPass = true;

  for (uint8_t c = 0; c < (uint8_t)(sizeof(curves) / sizeof(curves[0])); c++)
  {
    const AutoTuneTargetCurve curve = curves[c];

    float syntheticMeasured[NOISE_BANDS];
    bool validMask[NOISE_BANDS];

    for (uint8_t i = 0; i < NOISE_BANDS; i++)
    {
      if (noiseBandIsWork[i])
      {
        syntheticMeasured[i] = -30.0f + autoTuneTargetCurveOffsetForBandForCurve(curve, i);
      }
      else
      {
        syntheticMeasured[i] = -30.0f;
      }
    }

    float refDb = -999.0f;
    float absMaxDb = -999.0f;
    float minCorrectedDb = 0.0f;
    float maxCorrectedDb = 0.0f;
    uint8_t validBands = 0;

    const bool refOk = autoTuneComputeReferenceFromMeasurements(
      syntheticMeasured,
      curve,
      validMask,
      &refDb,
      &absMaxDb,
      &minCorrectedDb,
      &maxCorrectedDb,
      &validBands,
      false);

    float sumAbsError = 0.0f;
    float maxAbsError = 0.0f;
    uint8_t errorBands = 0;

    if (refOk)
    {
      for (uint8_t i = 0; i < NOISE_BANDS; i++)
      {
        if (!validMask[i]) continue;

        const float targetDb =
          refDb + autoTuneTargetCurveOffsetForBandForCurve(curve, i);
        const float errorDb = targetDb - syntheticMeasured[i];
        const float absError = fabsf(errorDb);

        sumAbsError += absError;
        if (absError > maxAbsError) maxAbsError = absError;
        errorBands++;
      }
    }

    const float avgAbsError =
      (errorBands > 0) ? (sumAbsError / (float)errorBands) : 999.0f;

    const bool pass =
      refOk &&
      validBands == AUTOEQ_WORK_BAND_COUNT &&
      errorBands == AUTOEQ_WORK_BAND_COUNT &&
      fabsf(refDb - (-30.0f)) <= 0.01f &&
      avgAbsError <= 0.01f &&
      maxAbsError <= 0.01f;

    Serial.printf(
      "[BTEST] %-12s REF=%+.2f AVG=%.2f MAX=%.2f bands=%u/%u -> %s\n",
      autoTuneTargetCurveNameForEnum(curve),
      refDb,
      avgAbsError,
      maxAbsError,
      (unsigned)validBands,
      (unsigned)AUTOEQ_WORK_BAND_COUNT,
      pass ? "PASS" : "FAIL");

    if (!pass) allPass = false;
  }

  Serial.println(allPass
    ? "[BTEST] PASS: idealny cel daje blad zero dla wszystkich krzywych."
    : "[BTEST] FAIL: co najmniej jedna krzywa nie daje bledu zero.");
  Serial.println("==================================================");
  Serial.println();

  return allPass;
}

bool autoTuneRunPointCSelfTest()
{
  Serial.println();
  Serial.println("========== POINT C RUN MODE SELF TEST ==========");

  bool ok = true;
  const AutoTuneRunMode savedMode = currentAutoTuneRunMode;
  const AutoTuneChannel savedChannel = currentAutoTuneChannel;

  autoTuneSetRunModeFromDue("SEPARATE");
  AutoTuneChannel separateStart = autoTuneInitialChannelForRunMode();
  bool p1 = (separateStart == AUTOTUNE_CHANNEL_LEFT);
  Serial.printf("[CTEST] SEPARATE start=L -> %s\n", p1 ? "PASS" : "FAIL");
  ok = p1 && ok;

  currentAutoTuneChannel = AUTOTUNE_CHANNEL_LEFT;
  bool p2a = autoTuneShouldAdvanceLeftToRight();
  currentAutoTuneChannel = AUTOTUNE_CHANNEL_RIGHT;
  bool p2b = !autoTuneShouldAdvanceLeftToRight();
  bool p2 = p2a && p2b;
  Serial.printf("[CTEST] SEPARATE flow L->R->STOP -> %s\n", p2 ? "PASS" : "FAIL");
  ok = p2 && ok;

  autoTuneSetRunModeFromDue("LR");
  AutoTuneChannel lrStart = autoTuneInitialChannelForRunMode();
  bool p3 = (lrStart == AUTOTUNE_CHANNEL_BOTH);
  Serial.printf("[CTEST] LR_ONLY start=LR -> %s\n", p3 ? "PASS" : "FAIL");
  ok = p3 && ok;

  currentAutoTuneChannel = AUTOTUNE_CHANNEL_BOTH;
  bool p4 = !autoTuneShouldAdvanceLeftToRight();
  Serial.printf("[CTEST] LR_ONLY flow LR->STOP -> %s\n", p4 ? "PASS" : "FAIL");
  ok = p4 && ok;

  autoTuneSetRunModeFromDue("UNKNOWN");
  bool p5 = (currentAutoTuneRunMode == AUTOTUNE_RUN_SEPARATE);
  Serial.printf("[CTEST] UNKNOWN -> SEPARATE fail-safe -> %s\n", p5 ? "PASS" : "FAIL");
  ok = p5 && ok;

  currentAutoTuneRunMode = savedMode;
  currentAutoTuneChannel = savedChannel;

  Serial.println(ok
    ? "[CTEST] PASS: tryby SEPARATE i LR_ONLY sa rozdzielone."
    : "[CTEST] FAIL: logika trybu C jest niespojna.");
  Serial.println("================================================");
  Serial.println();

  return ok;
}


void autoTuneInit()
{
  autoTuneState = AUTOTUNE_IDLE;
  autoTuneRunning = false;
  autoTuneStopRequested = false;
  autoTuneStoppingNow = false;

  Serial.println("[AUTOTUNE] Init OK");
}

void autoTuneStart()
{
  if (autoTuneStopRecoveryRequired)
  {
    autoTuneStatus("ERROR,STOP DSP failure - wymagany Load Tune");
    autoTuneStatus("STATE,STOP,ERROR");
    return;
  }

  if (autoTuneRunning)
  {
    Serial.println("[AUTOTUNE] Juz trwa - ignoruje start");
    return;
  }

  // Reset musi nastapic od razu po nacisnieciu Tune w GUI,
  // zanim wybierzemy mikrofon i zanim zacznie sie pomiar tla.
  // To zabezpiecza przed dziedziczeniem licznikow, rollbackow,
  // best snapshotow i starych pomiarow z poprzedniego tuningu.
  // Punkt C: wybieramy kanal startowy z trybu przekazanego przez DUE.
  // SEPARATE: L -> R -> koniec.
  // LR_ONLY: oba kanaly razem -> koniec.
  currentAutoTuneChannel = autoTuneInitialChannelForRunMode();

  // Nowa sesja zawsze kasuje target L z poprzedniego uruchomienia.
  autoTuneLeftTargetNoiseValid = false;
  autoTuneLeftTargetNoiseDb = -120.0f;
  autoTuneLeftNoiseTotalDb = -120.0f;

  autoTuneDebugDumpRuntimeState("START_BEFORE_RESET");
  autoTuneResetRuntimeStateForNewStart();

  autoTuneRunning = true;
  autoTuneState = AUTOTUNE_WAIT_MIC;

  autoTuneDebugDumpRuntimeState("START_AFTER_RESET");
  Serial.println("[AUTOTUNE] START");
  Serial.print("[AUTOTUNE] TARGET CURVE active = ");
  Serial.println(autoTuneGetTargetCurveName());
  autoTuneStatusf("TARGET_CURVE,%s", autoTuneGetTargetCurveName());
  Serial.print("[AUTOTUNE] RUN MODE active = ");
  Serial.println(autoTuneGetRunModeName());
  autoTuneStatusf("RUNMODE,%s", autoTuneGetRunModeName());
  Serial.print("[AUTOTUNE] ACCURACY MODE active = ");
  Serial.println(autoTuneGetAccuracyModeName());
  autoTuneStatusf("TUNE_MODE,%s", autoTuneGetAccuracyModeName());
  Serial.println("[AUTOTUNE] Czekam na wybor mikrofonu");
}

bool autoTuneRunPointOSelfTest()
{
  Serial.println();
  Serial.println("========== POINT O STOP CONDITIONS SELF TEST ==========");

  bool ok = true;

  struct TargetCase
  {
    float avgDb;
    float maxDb;
    bool expectedDone;
    const char* label;
  };

  const TargetCase cases[] =
  {
    { 1.30f, 2.50f, true,  "granica celu" },
    { 1.31f, 1.00f, false, "MAX bardzo dobry, AVG za duzy" },
    { 1.00f, 2.51f, false, "AVG dobry, MAX za duzy" },
    { 1.20f, 1.60f, true,  "MAX=1.6, ale oba warunki sa spelnione" },
    { 1.40f, 1.60f, false, "sam dawny prog MAX=1.6 nie wystarcza" }
  };

  for (uint8_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
  {
    bool gotDone = autoTuneMusicTargetReachedForValues(cases[i].avgDb, cases[i].maxDb);
    bool pass = (gotDone == cases[i].expectedDone);
    ok = ok && pass;
    Serial.printf("[OTEST] target AVG=%.2f MAX=%.2f -> %s | expected=%s | %s -> %s\n",
                  cases[i].avgDb,
                  cases[i].maxDb,
                  gotDone ? "DONE" : "CONTINUE",
                  cases[i].expectedDone ? "DONE" : "CONTINUE",
                  cases[i].label,
                  pass ? "PASS" : "FAIL");
  }

  struct FineTargetCase
  {
    float avgDb;
    float maxDb;
    bool expectedDone;
  };

  const FineTargetCase fineCases[] =
  {
    { 0.80f, 1.50f, true  },
    { 0.81f, 1.00f, false },
    { 0.70f, 1.51f, false }
  };

  for (uint8_t i = 0; i < sizeof(fineCases) / sizeof(fineCases[0]); i++)
  {
    bool gotDone = autoTuneFineTargetReachedForValues(fineCases[i].avgDb, fineCases[i].maxDb);
    bool pass = (gotDone == fineCases[i].expectedDone);
    ok = ok && pass;
    Serial.printf("[OTEST] FINE AVG=%.2f MAX=%.2f -> %s | expected=%s -> %s\n",
                  fineCases[i].avgDb,
                  fineCases[i].maxDb,
                  gotDone ? "DONE" : "CONTINUE",
                  fineCases[i].expectedDone ? "DONE" : "CONTINUE",
                  pass ? "PASS" : "FAIL");
  }

  // Test logiki trendu wzgledem BEZPOSREDNIO poprzedniego pomiaru.
  AutoTuneResultTrend t1 = autoTuneCompareCurrentToPrevious(3.69f, 21.45f, 2.14f, 8.50f);
  bool p1 = (t1 == AUTOEQ_TREND_BETTER);
  ok = ok && p1;
  Serial.printf("[OTEST] trend LR real: 3.69/21.45 -> 2.14/8.50 = %s | expected=BETTER -> %s\n",
                (t1 == AUTOEQ_TREND_BETTER) ? "BETTER" : ((t1 == AUTOEQ_TREND_WORSE) ? "WORSE" : "SIMILAR"),
                p1 ? "PASS" : "FAIL");

  AutoTuneResultTrend t2 = autoTuneCompareCurrentToPrevious(1.80f, 6.68f, 1.38f, 6.73f);
  bool p2 = (t2 == AUTOEQ_TREND_BETTER);
  ok = ok && p2;
  Serial.printf("[OTEST] trend R epsilon: 1.80/6.68 -> 1.38/6.73 = %s | expected=BETTER -> %s\n",
                (t2 == AUTOEQ_TREND_BETTER) ? "BETTER" : ((t2 == AUTOEQ_TREND_WORSE) ? "WORSE" : "SIMILAR"),
                p2 ? "PASS" : "FAIL");

  AutoTuneResultTrend t3 = autoTuneCompareCurrentToPrevious(1.38f, 6.73f, 1.68f, 7.08f);
  bool p3 = (t3 == AUTOEQ_TREND_WORSE);
  ok = ok && p3;
  Serial.printf("[OTEST] trend R real: 1.38/6.73 -> 1.68/7.08 = %s | expected=WORSE -> %s\n",
                (t3 == AUTOEQ_TREND_BETTER) ? "BETTER" : ((t3 == AUTOEQ_TREND_WORSE) ? "WORSE" : "SIMILAR"),
                p3 ? "PASS" : "FAIL");

  AutoTuneResultTrend t4 = autoTuneCompareCurrentToPrevious(1.50f, 5.00f, 1.55f, 5.05f);
  bool p4 = (t4 == AUTOEQ_TREND_SIMILAR);
  ok = ok && p4;
  Serial.printf("[OTEST] trend jitter +0.05/+0.05 = %s | expected=SIMILAR -> %s\n",
                (t4 == AUTOEQ_TREND_BETTER) ? "BETTER" : ((t4 == AUTOEQ_TREND_WORSE) ? "WORSE" : "SIMILAR"),
                p4 ? "PASS" : "FAIL");

  AutoTuneResultTrend t5 = autoTuneCompareCurrentToPrevious(2.00f, 6.00f, 1.50f, 6.11f);
  bool p5trend = (t5 == AUTOEQ_TREND_WORSE);
  ok = ok && p5trend;
  Serial.printf("[OTEST] trend MAX priority: 2.00/6.00 -> 1.50/6.11 = %s | expected=WORSE -> %s\n",
                (t5 == AUTOEQ_TREND_BETTER) ? "BETTER" : ((t5 == AUTOEQ_TREND_WORSE) ? "WORSE" : "SIMILAR"),
                p5trend ? "PASS" : "FAIL");

  uint8_t count = 0;
  count = autoTuneNextConsecutiveWorseCount(count, true);
  bool p5a = (count == 1);
  ok = ok && p5a;
  Serial.printf("[OTEST] consecutive: WORSE -> %u | expected=1 -> %s\n", count, p5a ? "PASS" : "FAIL");

  // Dokladnie przypadek z logu: po zlym pomiarze nastepuje wyrazna poprawa.
  count = autoTuneNextConsecutiveWorseCount(count, t1 == AUTOEQ_TREND_WORSE);
  bool p5b = (count == 0);
  ok = ok && p5b;
  Serial.printf("[OTEST] consecutive: WORSE -> BETTER reset -> %u | expected=0 -> %s\n", count, p5b ? "PASS" : "FAIL");

  count = autoTuneNextConsecutiveWorseCount(count, true);
  count = autoTuneNextConsecutiveWorseCount(count, true);
  bool p5c = (count == AUTOEQ_MAX_CONSECUTIVE_WORSE);
  ok = ok && p5c;
  Serial.printf("[OTEST] consecutive: WORSE -> WORSE -> %u | rollback threshold=%u -> %s\n",
                count, AUTOEQ_MAX_CONSECUTIVE_WORSE, p5c ? "PASS" : "FAIL");

  bool noBest11 = autoTuneNoBestLimitReached(AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT - 1);
  bool p6 = !noBest11;
  ok = ok && p6;
  Serial.printf("[OTEST] no-best=%u -> %s | expected=CONTINUE -> %s\n",
                AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT - 1,
                noBest11 ? "STOP_BEST" : "CONTINUE",
                p6 ? "PASS" : "FAIL");

  bool noBest12 = autoTuneNoBestLimitReached(AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT);
  bool p7 = noBest12;
  ok = ok && p7;
  Serial.printf("[OTEST] no-best=%u -> %s | expected=STOP_BEST -> %s\n",
                AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT,
                noBest12 ? "STOP_BEST" : "CONTINUE",
                p7 ? "PASS" : "FAIL");

  Serial.printf("[OTEST] SUCCESS TARGET: AVG<=%.2f AND MAX<=%.2f | NO_BEST=%u | CONSEC_WORSE=%u\n",
                AUTOEQ_TARGET_MUSIC_AVG_DB,
                AUTOEQ_TARGET_MUSIC_MAX_DB,
                AUTOEQ_MAX_ITERATIONS_WITHOUT_BEST_IMPROVEMENT,
                AUTOEQ_MAX_CONSECUTIVE_WORSE);
  Serial.println(ok
    ? "[OTEST] PASS: warunki zakonczenia i licznik kolejnych pogorszen sa spojne."
    : "[OTEST] FAIL: blad polityki punktu O.");
  Serial.println("=========================================================");
  Serial.println();

  return ok;
}

bool autoTuneRunPointNSelfTest()
{
  Serial.println();
  Serial.println("========== POINT N SAMPLE/TIME SELF TEST ==========");

  bool ok = true;

  const uint16_t sampleCounts[] = { 0, 1, 19, 20, 30 };
  const bool sampleExpected[] = { false, false, false, true, true };

  for (uint8_t i = 0; i < sizeof(sampleCounts) / sizeof(sampleCounts[0]); i++)
  {
    bool got = autoTuneBandSampleCountIsValid(sampleCounts[i]);
    bool pass = (got == sampleExpected[i]);
    ok = ok && pass;
    Serial.printf("[NTEST] samples=%u -> %s | expected=%s -> %s\n",
                  sampleCounts[i],
                  got ? "ACCEPT" : "REJECT",
                  sampleExpected[i] ? "ACCEPT" : "REJECT",
                  pass ? "PASS" : "FAIL");
  }

  for (uint8_t used = 0; used <= BAND_SAMPLE_COUNT_RETRY_MAX; used++)
  {
    bool got = autoTuneLowSampleRetryAvailable(used);
    bool expected = (used < BAND_SAMPLE_COUNT_RETRY_MAX);
    bool pass = (got == expected);
    ok = ok && pass;
    Serial.printf("[NTEST] low-sample retries used=%u/%u -> %s -> %s\n",
                  used, BAND_SAMPLE_COUNT_RETRY_MAX,
                  got ? "RETRY" : "STOP",
                  pass ? "PASS" : "FAIL");
  }

  const uint32_t elapsed[] = { 0UL, 119999UL, 120000UL, 120001UL };
  const bool elapsedExpected[] = { false, false, true, true };

  for (uint8_t i = 0; i < sizeof(elapsed) / sizeof(elapsed[0]); i++)
  {
    bool got = autoTuneElapsedLimitReached(elapsed[i]);
    bool pass = (got == elapsedExpected[i]);
    ok = ok && pass;
    Serial.printf("[NTEST] elapsed=%lu ms -> deadline=%u | expected=%u -> %s\n",
                  (unsigned long)elapsed[i],
                  got ? 1 : 0,
                  elapsedExpected[i] ? 1 : 0,
                  pass ? "PASS" : "FAIL");
  }

  Serial.printf("[NTEST] MIN_SAMPLES=%u | LOW_SAMPLE_RETRIES=%u | HARD_LIMIT=%lu ms\n",
                BAND_MEASURE_MIN_VALID_SAMPLES,
                BAND_SAMPLE_COUNT_RETRY_MAX,
                (unsigned long)AUTOEQ_MAX_TUNING_TIME_MS);
  Serial.println(ok
    ? "[NTEST] PASS: polityka minimalnej liczby probek i deadline jest spojna."
    : "[NTEST] FAIL: blad polityki punktu N.");
  Serial.println("====================================================");
  Serial.println();
  return ok;
}

void autoTuneUpdate()
{
  if (!autoTuneRunning)
    return;

  // Punkt N: deadline sprawdzany przy kazdym obrocie maszyny stanow.
  // STOP operatora pozostaje nadrzedny, bo jest obslugiwany natychmiast przez jego handler.
  if (!autoTuneStoppingNow &&
      !autoTuneTimeLimitHandling &&
      !autoTuneFinalVerifyDeadlineOverride &&
      (autoTuneTimeLimitPending || autoTuneDeadlineReachedNoLog()))
  {
    autoTuneHandlePendingTimeLimit("STATE_UPDATE");
    return;
  }

  switch (autoTuneState)
  {
    case AUTOTUNE_WAIT_MIC:
      // Czekamy na MIC_OUTSIDE albo MIC_INSIDE z obecnej logiki DUE.
      break;

    case AUTOTUNE_WAIT_OPERATOR_CONFIRM:
      autoTuneUpdateWaitOperatorConfirm();
      break;

    case AUTOTUNE_BACKGROUND_MEASURE:
      autoTuneUpdateBackgroundMeasure();
      break;

    case AUTOTUNE_NOISE_RAMP_SETTLE:
      autoTuneUpdateNoiseRampSettle();
      break;

    case AUTOTUNE_NOISE_RAMP_MEASURE:
      autoTuneUpdateNoiseRampMeasure();
      break;

    case AUTOTUNE_BAND_MEASURE:
      autoTuneUpdateBandMeasure();
      break;

    case AUTOTUNE_BACKGROUND_DONE:
      break;

    case AUTOTUNE_IDLE:
    default:
      break;
  }
}

bool autoTuneIsRunning()
{
  return autoTuneRunning;
}

void autoTuneAbortNoMic()
{
  if (!autoTuneRunning)
    return;

  Serial.println("[AUTOTUNE] STOP");
  Serial.println("[AUTOTUNE] Brak aktywnego mikrofonu");
  Serial.println("[AUTOTUNE] Powrot do IDLE");

  autoTuneStopTestNoise();
#if AUTOEQ_PREX2_FULL_CAL_TEST
  autoTuneRestoreFullMeasurementCalibration();
#endif

  autoTuneRunning = false;
  autoTuneState = AUTOTUNE_IDLE;
  autoTuneDebugDumpRuntimeState("ABORT_NO_MIC_DONE");
}

bool autoTuneStopForProgramSwitch()
{
  if (!autoTuneRunning)
  {
    Serial.println("[AUTOTUNE] PROGRAM SWITCH: AutoEQ nieaktywny - nic do zatrzymania");
    return true;
  }

  Serial.println("[AUTOTUNE] PROGRAM SWITCH: bezpiecznie zatrzymuje aktywny AutoEQ");
  autoTuneStatus("STATE,PROGRAM_SWITCH,STOPPING");

  // Podczas autoTuneStoppingNow autoTuneDelayWithStop() pozwala wykonac
  // cala lagodna rampe do zera, zamiast przerwac ja od razu flaga STOP.
  autoTuneStopRequested = true;
  autoTuneStoppingNow = true;
  bool noiseStoppedOk = autoTuneStopTestNoise();
#if AUTOEQ_PREX2_FULL_CAL_TEST
  bool calRestoreOk = autoTuneRestoreFullMeasurementCalibration();
  noiseStoppedOk = noiseStoppedOk && calRestoreOk;
#endif
  autoTuneStoppingNow = false;

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneRollbackResumeMeasureMode = false;
  autoTuneFinalVerifyMeasureMode = false;
  autoTuneFinalVerifyDeadlineOverride = false;
  autoTuneFinalVerifyCompletedForChannel = false;
  autoTunePendingFinishReason[0] = '\0';
  autoTuneChannelStartMs = 0;
  autoTuneTimeLimitPending = false;
  autoTuneTimeLimitHandling = false;
  bandSampleCountRetryCount = 0;

  autoTuneRunning = false;
  autoTuneState = AUTOTUNE_IDLE;
  autoTuneStopRequested = false;
  autoTuneStoppingNow = false;

  autoTuneStatus("STATE,PROGRAM_SWITCH,STOPPED");
  autoTuneDebugDumpRuntimeState("PROGRAM_SWITCH_STOP_DONE");

  if (!noiseStoppedOk)
  {
    Serial.println("[AUTOTUNE] PROGRAM SWITCH: UWAGA - wylaczenie szumu zglosilo blad I2C; kolejny LOAD ma sprzetowy MUTE i pelny retry.");
  }

  return noiseStoppedOk;
}

void autoTuneRequestStopFromDue()
{
  Serial.println("[AUTOTUNE] STOP z DUE");
  autoTuneDebugDumpRuntimeState("STOP_REQUEST_ENTRY");

  autoTuneStopRequested = true;

  if (!autoTuneRunning)
  {
    if (autoTuneStopRecoveryRequired)
    {
      setAmplifierMuted(true, "AutoEQ STOP: oczekuje na Load Tune");
      autoTuneStatus("ERROR,STOP DSP failure - wymagany Load Tune");
      autoTuneStatus("STATE,STOP,ERROR");
      return;
    }
    autoTuneNotifyStopDoneAndTuneLoaded();
    return;
  }

  autoTuneStatus("STOP,USER");

  // Bezpiecznie wylaczamy szum testowy i wracamy do IDLE.
  // Nie kasujemy wynikow SD po stronie DUE i nie zmieniamy logiki startu kolejnego Tune.
  autoTuneStoppingNow = true;
  bool stopOk = autoTuneStopTestNoise();
#if AUTOEQ_PREX2_FULL_CAL_TEST
  bool calRestoreOk = autoTuneRestoreFullMeasurementCalibration();
  stopOk = stopOk && calRestoreOk;
#endif
  autoTuneStoppingNow = false;

  if (!stopOk)
  {
    // GPIO MUTE dziala niezaleznie od I2C. Nie zwalniamy go przez ponowny STOP.
    setAmplifierMuted(true, "AutoEQ STOP: blad DSP, wymagany Load Tune");
    autoTuneStopRecoveryRequired = true;
  }

  autoTuneStep9Mode = false;
  autoTuneStep9Requested = false;
  autoTuneRepeatBandMeasureRequested = false;
  autoTuneRollbackResumeMeasureMode = false;
  autoTuneFinalVerifyMeasureMode = false;
  autoTuneFinalVerifyDeadlineOverride = false;
  autoTuneFinalVerifyCompletedForChannel = false;
  autoTunePendingFinishReason[0] = '\0';
  autoTuneChannelStartMs = 0;
  autoTuneTimeLimitPending = false;
  autoTuneTimeLimitHandling = false;
  bandSampleCountRetryCount = 0;

  autoTuneRunning = false;
  autoTuneState = AUTOTUNE_IDLE;

  autoTuneDebugDumpRuntimeState("STOP_REQUEST_CLEANUP_DONE");
  if (stopOk)
  {
    autoTuneNotifyStopDoneAndTuneLoaded();
  }
  else
  {
    autoTuneStatus("ERROR,STOP DSP failure - sprzetowy MUTE, wymagany Load Tune");
    autoTuneStatus("STATE,STOP,ERROR");
  }
}

void autoTuneMicReady(const char* micName)
{
  if (!autoTuneRunning)
  {
    Serial.println("[AUTOTUNE] Mic ready, ale AutoTune nie jest uruchomiony - ignoruje");
    return;
  }

  if (autoTuneState != AUTOTUNE_WAIT_MIC &&
      autoTuneState != AUTOTUNE_WAIT_OPERATOR_CONFIRM)
  {
    Serial.println("[AUTOTUNE] Mic ready, ale AutoTune nie czeka na wybor mikrofonu - ignoruje");
    return;
  }

  strncpy(selectedMicName, micName, sizeof(selectedMicName) - 1);
  selectedMicName[sizeof(selectedMicName) - 1] = '\0';

  micConfirmStartMs = millis();
  autoTuneState = AUTOTUNE_WAIT_OPERATOR_CONFIRM;

  Serial.print("[AUTOTUNE] Wybrano mikrofon: ");
  Serial.println(selectedMicName);

  if (strcmp(selectedMicName, "MIC_OUTSIDE") == 0 &&
      selectedTargetCurve == AUTOTUNE_TARGET_FLAT &&
      AUTOEQ_EDGE18_ENABLE)
  {
    Serial.println("[AUTOTUNE] EDGE18: 75 Hz + 13500 Hz beda aktywnie korygowane");
    Serial.println("[AUTOTUNE] EDGE18: Reference/AVG/MAX/FINAL VERIFY pozostaja 100...10000 Hz");
  }
  else
  {
    Serial.println("[AUTOTUNE] EDGE18: skrajne pasma pozostaja tylko obserwacyjne");
  }

  Serial.println("[AUTOTUNE] Czekam 3 s na ewentualna zmiane decyzji operatora");
}
