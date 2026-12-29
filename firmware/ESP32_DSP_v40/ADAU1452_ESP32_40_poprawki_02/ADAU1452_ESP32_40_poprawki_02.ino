// MixerState musi byc zdefiniowany PRZED sekcja #include.
// Arduino automatycznie generuje prototypy funkcji z pliku .ino po #include;
// bez tej kolejnosci prototypy makeFixedStartState/loadSavedMixerState/applyMixerState
// moga zostac wygenerowane zanim kompilator pozna typ MixerState.
struct MixerState {
  float masterDb;
  float btGainDb;
  float btFaderDb;
  float lineFaderDb;
  float micGainDb;
  float micFaderDb;
  float auxFaderDb;
  float gen440Db;
};

#include <Arduino.h>
#include <string.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>
#include "esp32_due_link.h"
#include "auto_tune.h"
#include "ADAU1452_Tuning_Loader.h"
extern void autoTuneOnTuningProgramLoaded();

/*
  ESP32 -> ADAU1452 (I2C) loader + sterowanie głośnością z Monitora Szeregowego (PC)
  + diagnostyka zapisu i ReadBack

  Komendy (Serial Monitor 115200, newline):
    H                -> pomoc
    R                -> odczyt MASTER/G1/G2/G3 (hex + float)
    M  <dB>          -> MASTER w dB, np. M -10
    G1 <dB>          -> Gain1 w dB
    G2 <dB>          -> Gain2 w dB
    G3 <dB>          -> Gain3 w dB
    ALL <dB>         -> ustawia G1,G2,G3 na ten sam dB
    RB               -> jednorazowy odczyt CH1/CH2/CH3
    RBALL            -> jednorazowy odczyt wszystkich znanych ReadBack z projektu
    DUMP <addr>      -> odczyt 4 bajtów z dowolnego adresu parametru, np. DUMP 596
    MONITOR 0        -> muzyka (start). Bez rutynowych logów i dodatkowych pomiarów.
    MONITOR 1        -> diagnostyka miksera, VERBOSE 1 i pomiary po zmianie limitera
    MONITOR          -> pokazuje tryb, VERBOSE i stan pomiarów
    VERBOSE 0/1      -> szczegóły zapisu DSP w trybie MONITOR 1
*/

static const uint8_t SDA_PIN   = 21;
static const uint8_t SCL_PIN   = 22;
static const uint8_t ADAU_7BIT = 0x3B;

// Sprzetowe wyciszanie wzmacniacza BDM8 / TPA3255 przez wejscie RESET.
// Polaczenie: GPIO26 -> 1 kOhm -> Gate BS170.
// Gate BS170 dodatkowo podciagnieta przez 56 kOhm do 3.3 V ESP32.
// Source -> wspolna GND, Drain -> RESET wzmacniacza (ok. 4 V w stanie pracy).
// Logika jest odwrocona przez tranzystor:
//   GPIO26 HIGH -> BS170 przewodzi -> RESET LOW  -> MUTE
//   GPIO26 LOW  -> BS170 nie przewodzi -> RESET ok. 4 V -> wzmacniacz pracuje
static const uint8_t  AMP_MUTE_PIN = 26;
static const uint32_t AMP_UNMUTE_DELAY_MS = 500;
static bool gAmpMuted = true;

static const uint32_t I2C_HZ = 100000;

// ===== TEST 3 PROB LADOWANIA DSP =====
// 0 = normalna praca
// 1 = sztuczny blad tylko proby 1
// 2 = sztuczny blad prob 1 i 2
// 3 = sztuczny blad wszystkich 3 prob
// Po testach ZAWSZE zostawic 0.
#define DSP_LOAD_TEST 0

static const uint8_t DSP_LOAD_MAX_ATTEMPTS = 3;
static const uint32_t DSP_LOAD_RETRY_DELAY_MS = 150;

static const uint32_t POWERUP_SETTLE_MS     = 350;
static const uint32_t ADAU_READY_TIMEOUT_MS = 5000;
static const uint32_t ADAU_READY_POLL_MS    = 25;

#include "SigmaStudioFW.h"
#include "ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h"
#include "ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h"

// Funkcja jest zdefiniowana w osobnym pliku ADAU1452_Tuning_Loader.cpp.
// Dzięki temu eksport Tuning z SigmaStudio nie konfliktuje nazwami z eksportem Mixer.
extern void default_download_TUNING_IC_1();

enum DspProgramMode
{
  DSP_PROGRAM_UNKNOWN,
  DSP_PROGRAM_MIXER,
  DSP_PROGRAM_TUNING,
  DSP_PROGRAM_LOADING,
  DSP_PROGRAM_ERROR
};

static DspProgramMode currentDspProgram = DSP_PROGRAM_UNKNOWN;

// Punkt F audytu: jedna, wspolna informacja o tym, jaka mapa adresow
// jest aktualnie bezpieczna do uzywania przez odbiornik komend DUE.
bool dspProgramIsMixerActive()
{
  return currentDspProgram == DSP_PROGRAM_MIXER;
}

bool dspProgramIsTuningActive()
{
  return currentDspProgram == DSP_PROGRAM_TUNING;
}

bool dspProgramIsLoading()
{
  return currentDspProgram == DSP_PROGRAM_LOADING;
}

bool dspProgramIsError()
{
  return currentDspProgram == DSP_PROGRAM_ERROR;
}

const char* dspProgramModeName()
{
  switch (currentDspProgram)
  {
    case DSP_PROGRAM_MIXER:   return "MIXER";
    case DSP_PROGRAM_TUNING:  return "TUNING";
    case DSP_PROGRAM_LOADING: return "LOADING";
    case DSP_PROGRAM_ERROR:   return "ERROR";
    default:                  return "UNKNOWN";
  }
}

static const uint16_t PARAM_GAIN_1 = MOD_GAIN_1_ALG0_TARGET_ADDR;   // Mic

// UWAGA: poprawione zgodnie z SigmaStudio
// Gain_2 = Line stereo; Gain_3 = Bluetooth. Adresy z aktualnego PARAM.h.

static const uint16_t PARAM_GAIN_2 = MOD_GAIN_3_ALG0_TARGET_ADDR;   // Bluetooth
static const uint16_t PARAM_GAIN_3 = MOD_GAIN_2_ALG0_TARGET_ADDR;   // Line stereo

// SUMA / MASTER:
// Adres pobieramy symbolicznie z aktualnego eksportu SigmaStudio.
// Dzięki temu zmiana adresacji projektu DSP nie wymaga wpisywania liczby na sztywno.
static const uint16_t PARAM_MASTER = MOD_SUMA_ALG0_TARGET_ADDR;
// MIXER: druga galaz XLR kanalu L, przed Inv1_3. Program TUNING ma wlasna mape.
static const uint16_t PARAM_MIXER_GAIN1_14 = MOD_GAIN1_14_ALG0_TARGET_ADDR;
static const uint16_t PARAM_MIC_SWITCH  = MOD_DC1_2_DCINPALG145X2VALUE_ADDR;
static const uint16_t PARAM_BT_SWITCH   = MOD_DC1_9_DCINPALG145X9VALUE_ADDR;
static const uint16_t PARAM_LINE_SWITCH = MOD_DC1_10_DCINPALG145X10VALUE_ADDR;
static const uint16_t PARAM_SUM_SWITCH  = MOD_DC1_11_DCINPALG145X11VALUE_ADDR;
static const uint16_t PARAM_AUX_SWITCH  = MOD_DC1_13_DCINPALG145X13VALUE_ADDR;

// ===== PRZEŁADOWYWANIE PROGRAMÓW ADAU1452 =====
// Przed przejściem z Mixer -> Tuning wyciszamy aktualny program Mixer:
// DC1_11 = Slew vol 1_5, DC1_13 = Slew vol 1_7.
// UWAGA: adresy MUSZĄ pochodzić z PARAM.h. W nowym projekcie XLR_h
// stare 0x0391 / 0x0393 wskazują już inne parametry.
static const uint16_t PARAM_MIXER_MUTE_OUT_1 = MOD_DC1_11_DCINPALG145X11VALUE_ADDR;
static const uint16_t PARAM_MIXER_MUTE_OUT_2 = MOD_DC1_13_DCINPALG145X13VALUE_ADDR;

// Przed przejściem z Tuning -> Mixer wyciszamy aktualny program Tuning:
// DC1_2 i DC1_3 sterują dwoma kanałami Slew vol 1_2.


// ===== TUNING: wybor wejscia mikrofonowego Nx1-1_2 + bramka Nx1-1_4 =====
// ReadBack4   -> Mic Outside
// ReadBack4_2 -> Mic Inside
//
// Nx1-1_2 wybiera, ktory mikrofon trafia na dalszy tor.
// Nx1-1_4 jest dodatkowa bramka za Nx1-1_2:
//   Value 0 = brak sygnalu do filtrow pomiarowych,
//   Value 1 = wybrany mikrofon przechodzi dalej do filtrow.

static const uint8_t TUNING_MIC_MUX_DEFAULT_BYTES[12] = {
  0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x00, 0x00
};

static const uint8_t TUNING_MIC_MUX_INSIDE_BYTES[12] = {
  0x00, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00
};

static const uint8_t TUNING_MIC_MUX_OUTSIDE_BYTES[12] = {
  0x01, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00
};

static const uint8_t TUNING_MUX_SLEW_BYTES[4] = {
  0x00, 0x00, 0x20, 0x8A
};

// Nx1-1_4: Value 0 = blokada toru, Value 1 = przepuszczenie toru.
static const uint8_t TUNING_GATE_MUX_BLOCK_BYTES[8] = {
  0x00, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x00, 0x00
};

static const uint8_t TUNING_GATE_MUX_PASS_BYTES[8] = {
  0x01, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00
};


static const uint32_t PROGRAM_SWITCH_MUTE_WAIT_MS = 350;


static const uint16_t PARAM_MIC_LIMITER_BLOCK  = MOD_NX2_1_4_ALG0_SLEW_MODE_ADDR;

// ===== TUNING: Nx1-1_3 - uruchomienie toru po nacisnieciu Tune =====

// Nx1-1_3: Pink Flt1 / W Noise1 / Tone1. Pink pozostaje wylaczony.
static const uint8_t TUNING_START_MUX_ON_BYTES[12] = {
  0x00, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00
};

// MIC LIMITER = Nx2-1_4
// UWAGA: Nx2 ma dwa parametry VOL00 i VOL01.
// Trzeba zapisywac oba, bo zapis tylko VOL00 moze dac stan 0/0 = cisza.
static const uint16_t PARAM_MIC_LIMITER_VOL00 = MOD_NX2_1_4_ALG0_STEREOMUXSIGMA3003VOL00_ADDR;
static const uint16_t PARAM_MIC_LIMITER_VOL01 = MOD_NX2_1_4_ALG0_STEREOMUXSIGMA3003VOL01_ADDR;

static const uint16_t PARAM_BT_LIMITER_BLOCK   = MOD_NX2_1_ALG0_SLEW_MODE_ADDR;

// BT LIMITER = Nx2-1
// UWAGA: Nx2 ma dwa parametry VOL00 i VOL01.
static const uint16_t PARAM_BT_LIMITER_VOL00 = MOD_NX2_1_ALG0_STEREOMUXSIGMA3001VOL00_ADDR;
static const uint16_t PARAM_BT_LIMITER_VOL01 = MOD_NX2_1_ALG0_STEREOMUXSIGMA3001VOL01_ADDR;

static const uint16_t PARAM_LINE_LIMITER_BLOCK = MOD_NX2_1_2_ALG0_SLEW_MODE_ADDR;

// LINE LIMITER = Nx2-1_2
// UWAGA: Nx2 ma dwa parametry VOL00 i VOL01.
static const uint16_t PARAM_LINE_LIMITER_VOL00 = MOD_NX2_1_2_ALG0_STEREOMUXSIGMA3002VOL00_ADDR;
static const uint16_t PARAM_LINE_LIMITER_VOL01 = MOD_NX2_1_2_ALG0_STEREOMUXSIGMA3002VOL01_ADDR;

static const uint16_t PARAM_SUM_LIMITER_BLOCK  = MOD_NX2_1_5_ALG0_SLEW_MODE_ADDR;

// SUM LIMITER = Nx2-1_5
// UWAGA: Nx2 ma dwa parametry VOL00 i VOL01.
static const uint16_t PARAM_SUM_LIMITER_VOL00 = MOD_NX2_1_5_ALG0_STEREOMUXSIGMA3005VOL00_ADDR;
static const uint16_t PARAM_SUM_LIMITER_VOL01 = MOD_NX2_1_5_ALG0_STEREOMUXSIGMA3005VOL01_ADDR;

static const uint16_t PARAM_AUX_EQ20_BLOCK = MOD_NX2_1_7_ALG0_SLEW_MODE_ADDR;

// AUX EQ20 = Nx2-1_7
// UWAGA: Nx2 ma dwa parametry VOL00 i VOL01.
// Trzeba zapisywac oba, bo zapis tylko VOL00 moze dac stan 0/0 = cisza.
static const uint16_t PARAM_AUX_EQ20_VOL00 = MOD_NX2_1_7_ALG0_STEREOMUXSIGMA3006VOL00_ADDR;
static const uint16_t PARAM_AUX_EQ20_VOL01 = MOD_NX2_1_7_ALG0_STEREOMUXSIGMA3006VOL01_ADDR;

// SUMA EQ20 = Nx2-1_6
// UWAGA: Nx2 ma dwa parametry VOL00 i VOL01.
// Trzeba zapisywac oba, bo zapis tylko VOL00 moze dac stan 0/0 = cisza.
static const uint16_t PARAM_SUM_EQ20_VOL00 = MOD_NX2_1_6_ALG0_STEREOMUXSIGMA3004VOL00_ADDR;
static const uint16_t PARAM_SUM_EQ20_VOL01 = MOD_NX2_1_6_ALG0_STEREOMUXSIGMA3004VOL01_ADDR;

// V40 M2. Staly poziom SUMY L/R, taki jak dotychczas po starcie (EQ20 ON).
// Dawniej EQ20 OFF usuwal mnoznik 0.53 i podnosil poziom o 5.51 dB.
// Zapas na podbicia EQ zostaje w obu torach. EQ20 i limiter zmieniaja tylko Nx2.
static const uint16_t PARAM_SUM_PREGAIN_L = MOD_GAIN1_9_ALG0_TARGET_ADDR;
static const uint16_t PARAM_SUM_PREGAIN_R = MOD_GAIN1_11_ALG0_TARGET_ADDR;
static constexpr float SUM_FIXED_PREGAIN = 1.84f * 0.53f;  // 0.9752

// V39 L2. Przy 440 Hz na AUX zmiana 0.321 -> 0.688 dawala skok 6.62 dB.
// Zachowujemy poziom ON dla obu pozycji. Gain1_x jest wspolny dla
// limitera i jego obejscia. W czasie pracy przelaczamy tylko pare Nx2.
static constexpr float BT_LINE_LIMITER_PREGAIN = 0.688f;
static const uint16_t PARAM_BT_LIMITER_GAIN_L = MOD_GAIN1_3_ALG0_TARGET_ADDR;
static const uint16_t PARAM_BT_LIMITER_GAIN_R = MOD_GAIN1_4_ALG0_TARGET_ADDR;
static const uint16_t PARAM_LINE_LIMITER_GAIN_L = MOD_GAIN1_7_ALG0_TARGET_ADDR;
static const uint16_t PARAM_LINE_LIMITER_GAIN_R = MOD_GAIN1_8_ALG0_TARGET_ADDR;

static const uint16_t PARAM_MIC_DOUBLER_BLOCK = MOD_2XN_1_ALG0_SLEW_MODE_ADDR;
static const uint16_t PARAM_MIC_DOUBLER_A     = MOD_2XN_1_ALG0_STEREODEMUXSLEWSIGMA3001VOL00_ADDR;
static const uint16_t PARAM_MIC_DOUBLER_B     = MOD_2XN_1_ALG0_STEREODEMUXSLEWSIGMA3001VOL01_ADDR;
static const uint16_t PARAM_MIC_DOUBLER_GAIN  = MOD_GAIN_6_ALG0_TARGET_ADDR;


// ===== EQ6 MIC =====
// Kolejność suwaków DUE:
// 0=120Hz  -> Mid Filter1_40
// 1=340Hz  -> Mid Filter1_41
// 2=1000Hz -> Mid Filter1_42
// 3=3200Hz -> Mid Filter1_43
// 4=4500Hz -> Mid Filter1_45
// 5=6500Hz -> Mid Filter1_44
static const float MIC_EQ6_FREQ_HZ[6] = { 120.0f, 340.0f, 1000.0f, 3200.0f, 4500.0f, 6500.0f };
static const float MIC_EQ6_Q = 2.0f;
static const float MIC_EQ6_FS = 48000.0f;
static const float MIC_EQ6_GAIN_MIN_DB = -12.0f;
static const float MIC_EQ6_GAIN_MAX_DB =  12.0f;

static const uint16_t PARAM_MIC_EQ6_COEFF_ADDR[6] = {
  MOD_MIDFILTER1_40_ALG0_EQS300MULTISPHWSLEWP1ALG17TARGB210_ADDR,
  MOD_MIDFILTER1_41_ALG0_EQS300MULTISPHWSLEWP1ALG18TARGB210_ADDR,
  MOD_MIDFILTER1_42_ALG0_EQS300MULTISPHWSLEWP1ALG19TARGB210_ADDR,
  MOD_MIDFILTER1_43_ALG0_EQS300MULTISPHWSLEWP1ALG20TARGB210_ADDR,
  MOD_MIDFILTER1_45_ALG0_EQS300MULTISPHWSLEWP1ALG2TARGB210_ADDR,
  MOD_MIDFILTER1_44_ALG0_EQS300MULTISPHWSLEWP1ALG21TARGB210_ADDR
};

static const uint16_t PARAM_MIC_EQ6_SLEW_ADDR[6] = {
  MOD_MIDFILTER1_40_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_41_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_42_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_43_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_45_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_44_ALG0_SLEWMODE_ADDR
};

// Domyslne wzmocnienia EQ6 MIC zgodne z aktualnym projektem SigmaStudio.
// 120/340/1000/3200 Hz = 0 dB, 4500 Hz = +3 dB, 6500 Hz = +5 dB.
static const float MIC_EQ6_DEFAULT_DB[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 3.0f, 5.0f };
static float gCurrentMicEq6Db[6] = { 0.0f, 0.0f, 0.0f, 0.0f, 3.0f, 5.0f };

// ===== PEQ4 BLUETOOTH =====
// Nowy projekt SigmaStudio XLR_h: 4 filtry zamiast 5.
// Na etapie 1 zachowujemy zgodnosc z obecnym protokolem DUE "BTEQ5,band,dB",
// ale ESP32 obsluguje fizycznie tylko pasma 0..3.
// Docelowo DUE bedzie wysylal dla kazdego pasma: Frequency + Q + Gain.
//
// Domyslne parametry z nowego SigmaStudio:
// 0=80Hz   -> Mid Filter1_30
// 1=340Hz  -> Mid Filter1_31
// 2=3300Hz -> Mid Filter1_32
// 3=8000Hz -> Mid Filter1_33
static const uint8_t BT_PEQ4_BANDS = 4;
static const float BT_PEQ4_DEFAULT_FREQ_HZ[BT_PEQ4_BANDS] = { 80.0f, 340.0f, 3300.0f, 8000.0f };
static const float BT_PEQ4_DEFAULT_Q = 1.41f;
static const float BT_PEQ4_FREQ_MIN_HZ = 20.0f;
static const float BT_PEQ4_FREQ_MAX_HZ = 20000.0f;
static const float BT_PEQ4_Q_MIN = 0.30f;
static const float BT_PEQ4_Q_MAX = 10.0f;
static const float BT_PEQ4_GAIN_MIN_DB = -12.0f;
static const float BT_PEQ4_GAIN_MAX_DB =  12.0f;

static const uint16_t PARAM_BT_PEQ4_COEFF_ADDR[BT_PEQ4_BANDS] = {
  MOD_MIDFILTER1_30_ALG0_EQS300MULTISPHWSLEWP1ALG7TARGB210_ADDR,
  MOD_MIDFILTER1_31_ALG0_EQS300MULTISPHWSLEWP1ALG8TARGB210_ADDR,
  MOD_MIDFILTER1_32_ALG0_EQS300MULTISPHWSLEWP1ALG9TARGB210_ADDR,
  MOD_MIDFILTER1_33_ALG0_EQS300MULTISPHWSLEWP1ALG10TARGB210_ADDR
};

static const uint16_t PARAM_BT_PEQ4_SLEW_ADDR[BT_PEQ4_BANDS] = {
  MOD_MIDFILTER1_30_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_31_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_32_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_33_ALG0_SLEWMODE_ADDR
};

static float gCurrentBtPeq4FreqHz[BT_PEQ4_BANDS] = { 80.0f, 340.0f, 3300.0f, 8000.0f };
static float gCurrentBtPeq4Q[BT_PEQ4_BANDS] = { 1.41f, 1.41f, 1.41f, 1.41f };
static float gCurrentBtPeq4Db[BT_PEQ4_BANDS] = { 0, 0, 0, 0 };

// ===== PEQ4 LINE =====
// Nowy projekt SigmaStudio XLR_h: 4 filtry zamiast 5.
// Na etapie 1 zachowujemy zgodnosc z obecnym protokolem DUE "LINEEQ5,band,dB",
// ale ESP32 obsluguje fizycznie tylko pasma 0..3.
//
// Domyslne parametry z nowego SigmaStudio:
// 0=80Hz   -> Mid Filter1_36
// 1=340Hz  -> Mid Filter1_37
// 2=3300Hz -> Mid Filter1_38
// 3=8000Hz -> Mid Filter1_39
static const uint8_t LINE_PEQ4_BANDS = 4;
static const float LINE_PEQ4_DEFAULT_FREQ_HZ[LINE_PEQ4_BANDS] = { 80.0f, 340.0f, 3300.0f, 8000.0f };
static const float LINE_PEQ4_DEFAULT_Q = 1.41f;
static const float LINE_PEQ4_FREQ_MIN_HZ = 20.0f;
static const float LINE_PEQ4_FREQ_MAX_HZ = 20000.0f;
static const float LINE_PEQ4_Q_MIN = 0.30f;
static const float LINE_PEQ4_Q_MAX = 10.0f;
static const float LINE_PEQ4_GAIN_MIN_DB = -12.0f;
static const float LINE_PEQ4_GAIN_MAX_DB =  12.0f;

static const uint16_t PARAM_LINE_PEQ4_COEFF_ADDR[LINE_PEQ4_BANDS] = {
  MOD_MIDFILTER1_36_ALG0_EQS300MULTISPHWSLEWP1ALG13TARGB210_ADDR,
  MOD_MIDFILTER1_37_ALG0_EQS300MULTISPHWSLEWP1ALG14TARGB210_ADDR,
  MOD_MIDFILTER1_38_ALG0_EQS300MULTISPHWSLEWP1ALG15TARGB210_ADDR,
  MOD_MIDFILTER1_39_ALG0_EQS300MULTISPHWSLEWP1ALG16TARGB210_ADDR
};

static const uint16_t PARAM_LINE_PEQ4_SLEW_ADDR[LINE_PEQ4_BANDS] = {
  MOD_MIDFILTER1_36_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_37_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_38_ALG0_SLEWMODE_ADDR,
  MOD_MIDFILTER1_39_ALG0_SLEWMODE_ADDR
};

static float gCurrentLinePeq4FreqHz[LINE_PEQ4_BANDS] = { 80.0f, 340.0f, 3300.0f, 8000.0f };
static float gCurrentLinePeq4Q[LINE_PEQ4_BANDS] = { 1.41f, 1.41f, 1.41f, 1.41f };
static float gCurrentLinePeq4Db[LINE_PEQ4_BANDS] = { 0, 0, 0, 0 };

// ===== EQ20 SUMA – KANAL R (PELNE 20 PASM) =====
// Kolejnosc suwakow DUE:
// 0=50Hz, 1=75Hz, 2=100Hz, 3=135Hz, 4=185Hz,
// 5=250Hz, 6=340Hz, 7=450Hz, 8=630Hz, 9=860Hz,
// 10=1200Hz, 11=1600Hz, 12=2200Hz, 13=3000Hz, 14=4000Hz,
// 15=5500Hz, 16=7400Hz, 17=10000Hz, 18=13500Hz, 19=18500Hz

static const float EQ20_FREQ_HZ[20] = {
  50.0f, 75.0f, 100.0f, 135.0f, 185.0f,
  250.0f, 340.0f, 450.0f, 630.0f, 860.0f,
  1200.0f, 1600.0f, 2200.0f, 3000.0f, 4000.0f,
  5500.0f, 7400.0f, 10000.0f, 13500.0f, 18500.0f
};

static const float EQ20_Q  = 2.0f;
static const float EQ20_FS = 48000.0f;
static const float EQ20_GAIN_MIN_DB = -12.0f;
static const float EQ20_GAIN_MAX_DB =  12.0f;

// Kanał R:
// Mid Filter1_46 = 50Hz
// Mid Filter1_47 = 75Hz
// Mid Filter1_50 = 100Hz
// Mid Filter1_51 = 135Hz
// Mid Filter1_52 = 185Hz
// Mid Filter1_53 = 250Hz
// Mid Filter1_54 = 340Hz
// Mid Filter1_55 = 450Hz
// Mid Filter1_56 = 630Hz
// Mid Filter1_57 = 860Hz
// Mid Filter1_58 = 1200Hz
// Mid Filter1_59 = 1600Hz
// Mid Filter1_60 = 2200Hz
// Mid Filter1_61 = 3000Hz
// Mid Filter1_62 = 4000Hz
// Mid Filter1_63 = 5500Hz
// Mid Filter1_64 = 7400Hz
// Mid Filter1_65 = 10000Hz
// Mid Filter1_66 = 13500Hz
// Mid Filter1_67 = 18500Hz

static const uint16_t PARAM_EQ20_R_COEFF_ADDR[20] = {
  MOD_MIDFILTER1_46_ALG0_EQS300MULTISPHWSLEWP1ALG3TARGB210_ADDR, //  0 50Hz Mid Filter1_46
  MOD_MIDFILTER1_47_ALG0_EQS300MULTISPHWSLEWP1ALG4TARGB210_ADDR, //  1 75Hz Mid Filter1_47
  MOD_MIDFILTER1_50_ALG0_EQS300MULTISPHWSLEWP1ALG5TARGB210_ADDR, //  2 100Hz Mid Filter1_50
  MOD_MIDFILTER1_51_ALG0_EQS300MULTISPHWSLEWP1ALG6TARGB210_ADDR, //  3 135Hz Mid Filter1_51
  MOD_MIDFILTER1_52_ALG0_EQS300MULTISPHWSLEWP1ALG22TARGB210_ADDR, //  4 185Hz Mid Filter1_52
  MOD_MIDFILTER1_53_ALG0_EQS300MULTISPHWSLEWP1ALG23TARGB210_ADDR, //  5 250Hz Mid Filter1_53
  MOD_MIDFILTER1_54_ALG0_EQS300MULTISPHWSLEWP1ALG26TARGB210_ADDR, //  6 340Hz Mid Filter1_54
  MOD_MIDFILTER1_55_ALG0_EQS300MULTISPHWSLEWP1ALG27TARGB210_ADDR, //  7 450Hz Mid Filter1_55
  MOD_MIDFILTER1_56_ALG0_EQS300MULTISPHWSLEWP1ALG28TARGB210_ADDR, //  8 630Hz Mid Filter1_56
  MOD_MIDFILTER1_57_ALG0_EQS300MULTISPHWSLEWP1ALG29TARGB210_ADDR, //  9 860Hz Mid Filter1_57
  MOD_MIDFILTER1_58_ALG0_EQS300MULTISPHWSLEWP1ALG30TARGB210_ADDR, // 10 1200Hz Mid Filter1_58
  MOD_MIDFILTER1_59_ALG0_EQS300MULTISPHWSLEWP1ALG31TARGB210_ADDR, // 11 1600Hz Mid Filter1_59
  MOD_MIDFILTER1_60_ALG0_EQS300MULTISPHWSLEWP1ALG32TARGB210_ADDR, // 12 2200Hz Mid Filter1_60
  MOD_MIDFILTER1_61_ALG0_EQS300MULTISPHWSLEWP1ALG33TARGB210_ADDR, // 13 3000Hz Mid Filter1_61
  MOD_MIDFILTER1_62_ALG0_EQS300MULTISPHWSLEWP1ALG34TARGB210_ADDR, // 14 4000Hz Mid Filter1_62
  MOD_MIDFILTER1_63_ALG0_EQS300MULTISPHWSLEWP1ALG35TARGB210_ADDR, // 15 5500Hz Mid Filter1_63
  MOD_MIDFILTER1_64_ALG0_EQS300MULTISPHWSLEWP1ALG36TARGB210_ADDR, // 16 7400Hz Mid Filter1_64
  MOD_MIDFILTER1_65_ALG0_EQS300MULTISPHWSLEWP1ALG37TARGB210_ADDR, // 17 10000Hz Mid Filter1_65
  MOD_MIDFILTER1_66_ALG0_EQS300MULTISPHWSLEWP1ALG38TARGB210_ADDR, // 18 13500Hz Mid Filter1_66
  MOD_MIDFILTER1_67_ALG0_EQS300MULTISPHWSLEWP1ALG39TARGB210_ADDR // 19 18500Hz Mid Filter1_67
};

static const uint16_t PARAM_EQ20_R_SLEW_ADDR[20] = {
  MOD_MIDFILTER1_46_ALG0_SLEWMODE_ADDR, //  0 50Hz Mid Filter1_46
  MOD_MIDFILTER1_47_ALG0_SLEWMODE_ADDR, //  1 75Hz Mid Filter1_47
  MOD_MIDFILTER1_50_ALG0_SLEWMODE_ADDR, //  2 100Hz Mid Filter1_50
  MOD_MIDFILTER1_51_ALG0_SLEWMODE_ADDR, //  3 135Hz Mid Filter1_51
  MOD_MIDFILTER1_52_ALG0_SLEWMODE_ADDR, //  4 185Hz Mid Filter1_52
  MOD_MIDFILTER1_53_ALG0_SLEWMODE_ADDR, //  5 250Hz Mid Filter1_53
  MOD_MIDFILTER1_54_ALG0_SLEWMODE_ADDR, //  6 340Hz Mid Filter1_54
  MOD_MIDFILTER1_55_ALG0_SLEWMODE_ADDR, //  7 450Hz Mid Filter1_55
  MOD_MIDFILTER1_56_ALG0_SLEWMODE_ADDR, //  8 630Hz Mid Filter1_56
  MOD_MIDFILTER1_57_ALG0_SLEWMODE_ADDR, //  9 860Hz Mid Filter1_57
  MOD_MIDFILTER1_58_ALG0_SLEWMODE_ADDR, // 10 1200Hz Mid Filter1_58
  MOD_MIDFILTER1_59_ALG0_SLEWMODE_ADDR, // 11 1600Hz Mid Filter1_59
  MOD_MIDFILTER1_60_ALG0_SLEWMODE_ADDR, // 12 2200Hz Mid Filter1_60
  MOD_MIDFILTER1_61_ALG0_SLEWMODE_ADDR, // 13 3000Hz Mid Filter1_61
  MOD_MIDFILTER1_62_ALG0_SLEWMODE_ADDR, // 14 4000Hz Mid Filter1_62
  MOD_MIDFILTER1_63_ALG0_SLEWMODE_ADDR, // 15 5500Hz Mid Filter1_63
  MOD_MIDFILTER1_64_ALG0_SLEWMODE_ADDR, // 16 7400Hz Mid Filter1_64
  MOD_MIDFILTER1_65_ALG0_SLEWMODE_ADDR, // 17 10000Hz Mid Filter1_65
  MOD_MIDFILTER1_66_ALG0_SLEWMODE_ADDR, // 18 13500Hz Mid Filter1_66
  MOD_MIDFILTER1_67_ALG0_SLEWMODE_ADDR // 19 18500Hz Mid Filter1_67
};

static float gCurrentEq20RDb[20] = { 0 };


// ===== EQ20 SUMA – KANAL L (PELNE 20 PASM) =====
// Kolejnosc pasm taka sama jak kanal R:
// 0=50Hz, 1=75Hz, 2=100Hz, 3=135Hz, 4=185Hz,
// 5=250Hz, 6=340Hz, 7=450Hz, 8=630Hz, 9=860Hz,
// 10=1200Hz, 11=1600Hz, 12=2200Hz, 13=3000Hz, 14=4000Hz,
// 15=5500Hz, 16=7400Hz, 17=10000Hz, 18=13500Hz, 19=18500Hz

static const uint16_t PARAM_EQ20_L_COEFF_ADDR[20] = {
  MOD_MIDFILTER1_48_ALG0_EQS300MULTISPHWSLEWP1ALG24TARGB210_ADDR, //  0 50Hz Mid Filter1_48
  MOD_MIDFILTER1_49_ALG0_EQS300MULTISPHWSLEWP1ALG25TARGB210_ADDR, //  1 75Hz Mid Filter1_49
  MOD_MIDFILTER1_68_ALG0_EQS300MULTISPHWSLEWP1ALG40TARGB210_ADDR, //  2 100Hz Mid Filter1_68
  MOD_MIDFILTER1_69_ALG0_EQS300MULTISPHWSLEWP1ALG41TARGB210_ADDR, //  3 135Hz Mid Filter1_69
  MOD_MIDFILTER1_70_ALG0_EQS300MULTISPHWSLEWP1ALG42TARGB210_ADDR, //  4 185Hz Mid Filter1_70
  MOD_MIDFILTER1_71_ALG0_EQS300MULTISPHWSLEWP1ALG43TARGB210_ADDR, //  5 250Hz Mid Filter1_71
  MOD_MIDFILTER1_72_ALG0_EQS300MULTISPHWSLEWP1ALG44TARGB210_ADDR, //  6 340Hz Mid Filter1_72
  MOD_MIDFILTER1_73_ALG0_EQS300MULTISPHWSLEWP1ALG45TARGB210_ADDR, //  7 450Hz Mid Filter1_73
  MOD_MIDFILTER1_74_ALG0_EQS300MULTISPHWSLEWP1ALG46TARGB210_ADDR, //  8 630Hz Mid Filter1_74
  MOD_MIDFILTER1_75_ALG0_EQS300MULTISPHWSLEWP1ALG47TARGB210_ADDR, //  9 860Hz Mid Filter1_75
  MOD_MIDFILTER1_76_ALG0_EQS300MULTISPHWSLEWP1ALG48TARGB210_ADDR, // 10 1200Hz Mid Filter1_76
  MOD_MIDFILTER1_77_ALG0_EQS300MULTISPHWSLEWP1ALG49TARGB210_ADDR, // 11 1600Hz Mid Filter1_77
  MOD_MIDFILTER1_78_ALG0_EQS300MULTISPHWSLEWP1ALG50TARGB210_ADDR, // 12 2200Hz Mid Filter1_78
  MOD_MIDFILTER1_79_ALG0_EQS300MULTISPHWSLEWP1ALG51TARGB210_ADDR, // 13 3000Hz Mid Filter1_79
  MOD_MIDFILTER1_80_ALG0_EQS300MULTISPHWSLEWP1ALG52TARGB210_ADDR, // 14 4000Hz Mid Filter1_80
  MOD_MIDFILTER1_81_ALG0_EQS300MULTISPHWSLEWP1ALG53TARGB210_ADDR, // 15 5500Hz Mid Filter1_81
  MOD_MIDFILTER1_82_ALG0_EQS300MULTISPHWSLEWP1ALG54TARGB210_ADDR, // 16 7400Hz Mid Filter1_82
  MOD_MIDFILTER1_83_ALG0_EQS300MULTISPHWSLEWP1ALG55TARGB210_ADDR, // 17 10000Hz Mid Filter1_83
  MOD_MIDFILTER1_84_ALG0_EQS300MULTISPHWSLEWP1ALG56TARGB210_ADDR, // 18 13500Hz Mid Filter1_84
  MOD_MIDFILTER1_85_ALG0_EQS300MULTISPHWSLEWP1ALG57TARGB210_ADDR // 19 18500Hz Mid Filter1_85
};

static const uint16_t PARAM_EQ20_L_SLEW_ADDR[20] = {
  MOD_MIDFILTER1_48_ALG0_SLEWMODE_ADDR, //  0 50Hz Mid Filter1_48
  MOD_MIDFILTER1_49_ALG0_SLEWMODE_ADDR, //  1 75Hz Mid Filter1_49
  MOD_MIDFILTER1_68_ALG0_SLEWMODE_ADDR, //  2 100Hz Mid Filter1_68
  MOD_MIDFILTER1_69_ALG0_SLEWMODE_ADDR, //  3 135Hz Mid Filter1_69
  MOD_MIDFILTER1_70_ALG0_SLEWMODE_ADDR, //  4 185Hz Mid Filter1_70
  MOD_MIDFILTER1_71_ALG0_SLEWMODE_ADDR, //  5 250Hz Mid Filter1_71
  MOD_MIDFILTER1_72_ALG0_SLEWMODE_ADDR, //  6 340Hz Mid Filter1_72
  MOD_MIDFILTER1_73_ALG0_SLEWMODE_ADDR, //  7 450Hz Mid Filter1_73
  MOD_MIDFILTER1_74_ALG0_SLEWMODE_ADDR, //  8 630Hz Mid Filter1_74
  MOD_MIDFILTER1_75_ALG0_SLEWMODE_ADDR, //  9 860Hz Mid Filter1_75
  MOD_MIDFILTER1_76_ALG0_SLEWMODE_ADDR, // 10 1200Hz Mid Filter1_76
  MOD_MIDFILTER1_77_ALG0_SLEWMODE_ADDR, // 11 1600Hz Mid Filter1_77
  MOD_MIDFILTER1_78_ALG0_SLEWMODE_ADDR, // 12 2200Hz Mid Filter1_78
  MOD_MIDFILTER1_79_ALG0_SLEWMODE_ADDR, // 13 3000Hz Mid Filter1_79
  MOD_MIDFILTER1_80_ALG0_SLEWMODE_ADDR, // 14 4000Hz Mid Filter1_80
  MOD_MIDFILTER1_81_ALG0_SLEWMODE_ADDR, // 15 5500Hz Mid Filter1_81
  MOD_MIDFILTER1_82_ALG0_SLEWMODE_ADDR, // 16 7400Hz Mid Filter1_82
  MOD_MIDFILTER1_83_ALG0_SLEWMODE_ADDR, // 17 10000Hz Mid Filter1_83
  MOD_MIDFILTER1_84_ALG0_SLEWMODE_ADDR, // 18 13500Hz Mid Filter1_84
  MOD_MIDFILTER1_85_ALG0_SLEWMODE_ADDR // 19 18500Hz Mid Filter1_85
};

static float gCurrentEq20LDb[20] = { 0 };

// ===== SUB BASS - Mid Filter1_23 =====
// Sterowanie z DUE: SUBBASS,Hz,dB
// SigmaStudio: Mid Filter1_23 / Medium-Size Eq.
static const uint16_t PARAM_SUB_BASS_COEFF_ADDR = MOD_MIDFILTER1_23_ALG0_EQS300MULTISPHWSLEWP1ALG1TARGB210_ADDR;
static const uint16_t PARAM_SUB_BASS_SLEW_ADDR  = MOD_MIDFILTER1_23_ALG0_SLEWMODE_ADDR;

// Inv1_2 - w nowym SigmaStudio XLR_h ma domyslnie wartosc 1 (ON).
static const uint16_t PARAM_INV1_2_ADDR = MOD_INV1_2_EQS300INVERT3INVERT_ADDR;
static const float SUB_BASS_Q  = 1.10f;
static const float SUB_BASS_FS = 48000.0f;
static const float SUB_BASS_DB_MIN = -12.0f;
static const float SUB_BASS_DB_MAX =  12.0f;
static float gCurrentSubBassFreqHz = 80.0f;
static float gCurrentSubBassDb     = 0.0f;

static const uint16_t RB_CH1_ADDR = MOD_READBACK4_2_READBACKALGNEWSIGMA3009VALUE_ADDR;   // ReadBack4_2
static const uint16_t RB_CH2_ADDR = MOD_READBACK4_READBACKALGNEWSIGMA3005VALUE_ADDR;     // ReadBack4
static const uint16_t RB_CH3_ADDR = MOD_READBACK6_READBACKALGNEWSIGMA3007VALUE_ADDR;   // ReadBack6

static const float RB_SIGNAL_THRESHOLD = 0.10f;

static const uint16_t PARAM_MIC_FADER  = MOD_MULTIPLE1_4_ALG0_TARGET_ADDR;
static const uint16_t PARAM_BT_FADER   = MOD_MULTIPLE1_7_ALG0_TARGET_ADDR;
static const uint16_t PARAM_LINE_FADER = MOD_MULTIPLE1_6_ALG0_TARGET_ADDR;
static const uint16_t PARAM_AUX_FADER  = MOD_SUMA_2_ALG0_TARGET_ADDR;
static const uint16_t PARAM_GEN440_FADER = MOD_MULTIPLE1_5_ALG0_TARGET_ADDR;

// ===== ZAKRESY I WARTOSCI STARTOWE - SigmaStudio XLR_h =====
// Gain wejściowy:
static const float MIC_GAIN_DB_MIN  = -20.0f;
static const float MIC_GAIN_DB_MAX  =  40.0f;
static const float BT_GAIN_DB_MIN   = -20.0f;
static const float BT_GAIN_DB_MAX   =  30.0f;
static const float LINE_GAIN_DB_MIN = -20.0f;
static const float LINE_GAIN_DB_MAX =  30.0f;

// Fadery + Master:
static const float MIXER_FADER_DB_MIN = -40.0f;
static const float MIXER_FADER_DB_MAX =  12.0f;
static const float MASTER_DB_MIN      = -40.0f;
static const float MASTER_DB_MAX      =  12.0f;

static const float START_MASTER_DB      = -40.0f;
static const float START_BT_GAIN_DB     =  12.0f;
static const float START_BT_FADER_DB    = -40.0f;
static const float START_LINE_GAIN_DB   =  12.0f;
static const float START_LINE_FADER_DB  = -40.0f;
static const float START_MIC_GAIN_DB    =  12.0f;
static const float START_MIC_FADER_DB   = -40.0f;
static const float START_AUX_FADER_DB   = -40.0f;
static const float START_GEN440_DB      = -100.0f;

// Stary zapis NVS nie moze byc automatycznie uznany za stan nowej mapy SigmaStudio.
// Nawet jesli LOAD_LAST_STATE_ON_BOOT zostanie pozniej wlaczone, odczyt jest
// akceptowany tylko dla zgodnej wersji schematu.
static const uint32_t MIXER_STATE_SCHEMA_VERSION = 2602;
static const bool LOAD_LAST_STATE_ON_BOOT = false;

// V40 M1. Po resecie zawsze tryb muzyczny. Ustawien diagnostyki nie zapisujemy w NVS.
// MONITOR steruje logami miksera i pomiarami. VERBOSE moze ograniczyc szczegoly zapisu.
static bool gMonitorEnabled = false;
static bool gVerbose = false;

bool mixerMonitorEnabled() {
  return gMonitorEnabled;
}

static Preferences gPrefs;
static float gCurrentMasterDb        = START_MASTER_DB;
static float gCurrentBluetoothDb     = START_BT_GAIN_DB;
static float gCurrentBluetoothFaderDb= START_BT_FADER_DB;
static float gCurrentLineGainDb      = START_LINE_GAIN_DB;
// Session RAM only: index 0=AN, 1=DI. Never reset on LOAD_MIKSER.
static float gLineGainMemoryDb[2] = {START_LINE_GAIN_DB, START_LINE_GAIN_DB};
static bool gLineGainFault = true; // cleared only after verified mixer init
static const uint32_t LINE_SOURCE_SETTLE_MS = 350;
static float gCurrentLineFaderDb     = START_LINE_FADER_DB;
static float gCurrentMicGainDb       = START_MIC_GAIN_DB;
static float gCurrentMicFaderDb      = START_MIC_FADER_DB;
static float gCurrentAuxFaderDb      = START_AUX_FADER_DB;
static float gCurrentGen440Db         = START_GEN440_DB;
static bool gCurrentMicSwitch = false;
static bool gCurrentBluetoothSwitch = false;
static bool gCurrentLineSwitch = false;
static bool gCurrentAuxSwitch = false;
static bool gCurrentSumSwitch = false;

static bool gCurrentMicLimiter = true;
static bool gCurrentBluetoothLimiter = true;
static bool gCurrentLineLimiter = true;
static bool gCurrentSumLimiter = true;
static bool gCurrentAuxEq20 = false;
static bool gCurrentSumEq20 = false;  // flaga OFF z DUE: false = EQ20 ON
static bool gCurrentMicDoubler = false;
static float gCurrentMicDoublerStrengthDb = -36.0f; // wartosc startowa Gain_6 w XLR_h

static const uint16_t ALL_RB_ADDRS[] = {
  MOD_READBACK4_READBACKALGNEWSIGMA3005VALUE_ADDR,
  MOD_READBACK6_READBACKALGNEWSIGMA3007VALUE_ADDR,
  MOD_READBACK11_6_READBACKALGNEWSIGMA3006VALUE_ADDR,
  MOD_READBACK11_7_READBACKALGNEWSIGMA3008VALUE_ADDR,
  MOD_READBACK4_2_READBACKALGNEWSIGMA3009VALUE_ADDR,
  MOD_READBACK9_READBACKALGNEWSIGMA30010VALUE_ADDR,
  MOD_READBACK4_6_READBACKALGNEWSIGMA30016VALUE_ADDR,
  MOD_READBACK4_4_READBACKALGNEWSIGMA30015VALUE_ADDR,
  MOD_READBACK9_3_READBACKALGNEWSIGMA30013VALUE_ADDR,
  MOD_READBACK4_5_READBACKALGNEWSIGMA30014VALUE_ADDR,
  MOD_READBACK9_4_READBACKALGNEWSIGMA3002VALUE_ADDR,
  MOD_READBACK11_5_READBACKALGNEWSIGMA3001VALUE_ADDR,
  MOD_READBACK11_2_READBACKALGNEWSIGMA3003VALUE_ADDR,
  MOD_READBACK11_3_READBACKALGNEWSIGMA3004VALUE_ADDR,
  MOD_READBACK9_2_READBACKALGNEWSIGMA30011VALUE_ADDR,
  MOD_READBACK11_4_READBACKALGNEWSIGMA30012VALUE_ADDR,
  MOD_READBACK9_5_READBACKALGNEWSIGMA30017VALUE_ADDR   // nowy tor XLR/Sub Bass
};


static inline float clampFloat(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static void resetMicEq6ShadowToSigmaDefaults() {
  for (uint8_t i = 0; i < 6; ++i) {
    gCurrentMicEq6Db[i] = MIC_EQ6_DEFAULT_DB[i];
  }
}

// Punkt I audytu: po kazdym pelnym LOAD_MIKSER program DSP wraca do danych
// startowych z SigmaStudio. Cienie programowe ESP32 musza zostac ustawione
// na DOKLADNIE ten sam stan, zanim wyslemy pelna synchronizacje do DUE.
static void resetMixerFilterShadowsToSigmaDefaults() {
  resetMicEq6ShadowToSigmaDefaults();

  for (uint8_t i = 0; i < BT_PEQ4_BANDS; ++i) {
    gCurrentBtPeq4FreqHz[i] = BT_PEQ4_DEFAULT_FREQ_HZ[i];
    gCurrentBtPeq4Q[i] = BT_PEQ4_DEFAULT_Q;
    gCurrentBtPeq4Db[i] = 0.0f;
  }

  for (uint8_t i = 0; i < LINE_PEQ4_BANDS; ++i) {
    gCurrentLinePeq4FreqHz[i] = LINE_PEQ4_DEFAULT_FREQ_HZ[i];
    gCurrentLinePeq4Q[i] = LINE_PEQ4_DEFAULT_Q;
    gCurrentLinePeq4Db[i] = 0.0f;
  }

  for (uint8_t i = 0; i < 20; ++i) {
    gCurrentEq20LDb[i] = 0.0f;
    gCurrentEq20RDb[i] = 0.0f;
  }

  gCurrentSubBassFreqHz = 80.0f;
  gCurrentSubBassDb = 0.0f;
}

// Gettery stanu filtrow dla esp32_due_link.cpp.
// ESP32 jest wlascicielem prawdy: DUE dostaje wartosci faktycznie przyjete
// po clampowaniu, a nie tylko to, co samo wyslalo.
bool getMicEq6StateForDue(uint8_t band, float* db) {
  if (band >= 6 || db == nullptr) return false;
  *db = gCurrentMicEq6Db[band];
  return true;
}

bool getBtPeq4StateForDue(uint8_t band, float* freqHz, float* q, float* db) {
  if (band >= BT_PEQ4_BANDS || freqHz == nullptr || q == nullptr || db == nullptr) return false;
  *freqHz = gCurrentBtPeq4FreqHz[band];
  *q = gCurrentBtPeq4Q[band];
  *db = gCurrentBtPeq4Db[band];
  return true;
}

bool getLinePeq4StateForDue(uint8_t band, float* freqHz, float* q, float* db) {
  if (band >= LINE_PEQ4_BANDS || freqHz == nullptr || q == nullptr || db == nullptr) return false;
  *freqHz = gCurrentLinePeq4FreqHz[band];
  *q = gCurrentLinePeq4Q[band];
  *db = gCurrentLinePeq4Db[band];
  return true;
}

bool getEq20StateForDue(char channel, uint8_t band, float* db) {
  if (band >= 20 || db == nullptr) return false;
  if (channel == 'L' || channel == 'l') {
    *db = gCurrentEq20LDb[band];
    return true;
  }
  if (channel == 'R' || channel == 'r') {
    *db = gCurrentEq20RDb[band];
    return true;
  }
  return false;
}

bool getSubBassStateForDue(float* freqHz, float* db) {
  if (freqHz == nullptr || db == nullptr) return false;
  *freqHz = gCurrentSubBassFreqHz;
  *db = gCurrentSubBassDb;
  return true;
}

static MixerState makeFixedStartState() {
  MixerState s;
  s.masterDb = START_MASTER_DB;
  s.btGainDb = START_BT_GAIN_DB;
  s.btFaderDb = START_BT_FADER_DB;
  s.lineFaderDb = START_LINE_FADER_DB;
  s.micGainDb = START_MIC_GAIN_DB;
  s.micFaderDb = START_MIC_FADER_DB;
  s.auxFaderDb = START_AUX_FADER_DB;
  s.gen440Db = START_GEN440_DB;
  return s;
}

static void prefsBegin() {
  gPrefs.begin("mixer", false);
}

static MixerState loadSavedMixerState(bool &ok) {
  MixerState s = makeFixedStartState();
  ok = gPrefs.getBool("saved", false);
  if (!ok) return s;

  const uint32_t storedSchema = gPrefs.getUInt("schema", 0);
  if (storedSchema != MIXER_STATE_SCHEMA_VERSION) {
    Serial.printf("[STATE] Pomijam stary zapis NVS: schema=%lu, oczekiwano=%lu\n",
                  (unsigned long)storedSchema,
                  (unsigned long)MIXER_STATE_SCHEMA_VERSION);
    ok = false;
    return s;
  }

  s.masterDb    = gPrefs.getFloat("master", START_MASTER_DB);
  s.btGainDb    = gPrefs.getFloat("btg", START_BT_GAIN_DB);
  s.btFaderDb   = gPrefs.getFloat("btf", START_BT_FADER_DB);
  // LINE gain memories are session-only; ignore legacy NVS key lng.
  s.lineFaderDb = gPrefs.getFloat("lnf", START_LINE_FADER_DB);
  s.micGainDb   = gPrefs.getFloat("micg", START_MIC_GAIN_DB);
  s.micFaderDb  = gPrefs.getFloat("micf", START_MIC_FADER_DB);
  s.auxFaderDb  = gPrefs.getFloat("auxf", START_AUX_FADER_DB);
  s.gen440Db    = gPrefs.getFloat("gen440", START_GEN440_DB);
  return s;
}

void saveCurrentMixerState() {
  gPrefs.putFloat("master", gCurrentMasterDb);
  gPrefs.putFloat("btg",    gCurrentBluetoothDb);
  gPrefs.putFloat("btf",    gCurrentBluetoothFaderDb);
  // Do not persist LINE gain memories to NVS.
  gPrefs.putFloat("lnf",    gCurrentLineFaderDb);
  gPrefs.putFloat("micg",   gCurrentMicGainDb);
  gPrefs.putFloat("micf",   gCurrentMicFaderDb);
  gPrefs.putFloat("auxf",   gCurrentAuxFaderDb);
  gPrefs.putFloat("gen440", gCurrentGen440Db);
  gPrefs.putUInt("schema",  MIXER_STATE_SCHEMA_VERSION);
  gPrefs.putBool("saved",   true);

  if (mixerMonitorEnabled()) {
    Serial.printf("[STATE] Zapisano ostatni stan do NVS (schema=%lu)\n",
                  (unsigned long)MIXER_STATE_SCHEMA_VERSION);
  }
}

static bool writeLinear824(uint16_t addr, float linear, const char* label) {
  if (linear < 0.0f) linear = 0.0f;
  uint32_t fx = floatToFix824(linear);
  uint8_t b[4];
  fix824ToBytesBE(fx, b);

  if (gVerbose) {
    Serial.printf("[WR ] %s @0x%04X | lin=%.6f | fix8.24=0x%08lX | bytes=%02X %02X %02X %02X\n",
                  label, (unsigned)addr, linear, (unsigned long)fx, b[0], b[1], b[2], b[3]);
  }

  if (!sigma_write_block(addr, b, 4)) return false;
  delay(10);
  return true;
}

static bool writeSwitchState(uint16_t addr, bool on, const char* label) {
  return writeLinear824(addr, on ? 1.0f : 0.0f, label);
}

static bool writeInv1_2DefaultOn() {
  // Inv1_2 jest parametrem typu INTEGER.
  // Dla wartosci 1 SigmaStudio wysyla bajty: 00 00 00 01
  uint8_t v[4] = { 0x00, 0x00, 0x00, 0x01 };

  if (gVerbose) {
    Serial.printf("[WR ] Inv1_2 default ON @0x%04X = 1\n", (unsigned)PARAM_INV1_2_ADDR);
  }

  return sigma_write_block(PARAM_INV1_2_ADDR, v, 4);
}

static bool writeLimiterState(uint16_t blockAddr, uint16_t safeAddr, bool on, const char* label) {
  const int hwState = on ? 0 : 1;  // UWAGA: dla Nx2 logika jest odwrócona

  if (gVerbose) {
    Serial.printf("[WR ] %s BLOCK=0x%04X SAFE=0x%04X guiOn=%d hwState=%d\n",
                  label,
                  (unsigned)blockAddr,
                  (unsigned)safeAddr,
                  on ? 1 : 0,
                  hwState);
  }

  return writeLinear824(safeAddr, (float)hwState, label);
}

static bool writeNx2PairState(uint16_t blockAddr,
                              uint16_t vol00Addr,
                              uint16_t vol01Addr,
                              bool on,
                              const char* label) {
  // Nx2 musi miec zawsze zapisana pare parametrow:
  // on=true  -> VOL00 0, VOL01 1
  // on=false -> VOL00 1, VOL01 0
  // Dla limiterow wywolujacy kod przekazuje !guiOn, bo ich tor jest odwrocony.
  //
  // Nie wolno zapisywac tylko VOL00, bo gdy VOL01 zostanie po starcie rowne 0,
  // moze powstac stan VOL00 0 / VOL01 0, czyli calkowite wyciszenie sygnalu.

  const float vol00 = on ? 0.0f : 1.0f;
  const float vol01 = on ? 1.0f : 0.0f;

  if (gVerbose) {
    Serial.printf("[WR ] %s NX2 BLOCK=0x%04X VOL00=0x%04X -> %.0f, VOL01=0x%04X -> %.0f\n",
                  label,
                  (unsigned)blockAddr,
                  (unsigned)vol00Addr,
                  vol00,
                  (unsigned)vol01Addr,
                  vol01);
  }

  bool ok = true;
  ok = writeLinear824(vol00Addr, vol00, label) && ok;
  ok = writeLinear824(vol01Addr, vol01, label) && ok;
  return ok;
}

static bool writeMicDoublerState(bool on) {
  float a = on ? 0.0f : 1.0f;
  float b = on ? 1.0f : 0.0f;

  if (gVerbose) {
    Serial.printf("[WR ] MIC_DOUBLER BLOCK=0x%04X A=0x%04X B=0x%04X on=%d\n",
                  (unsigned)PARAM_MIC_DOUBLER_BLOCK,
                  (unsigned)PARAM_MIC_DOUBLER_A,
                  (unsigned)PARAM_MIC_DOUBLER_B,
                  on ? 1 : 0);
  }

  bool okA = writeLinear824(PARAM_MIC_DOUBLER_A, a, "MIC_DOUBLER_A");
  bool okB = writeLinear824(PARAM_MIC_DOUBLER_B, b, "MIC_DOUBLER_B");
  return okA && okB;
}


static void coeffToBytes(float v, uint8_t *out4) {
  uint32_t fx = floatToFix824Signed(v);
  fix824ToBytesBE(fx, out4);
}

static void addrToBytesBE(uint16_t addr, uint8_t out4[4]) {
  out4[0] = 0x00;
  out4[1] = 0x00;
  out4[2] = (uint8_t)((addr >> 8) & 0xFF);
  out4[3] = (uint8_t)(addr & 0xFF);
}

// Mapa legacy SafeLoad z eksportu tego projektu (DM0), nie mapa 0x6000.
// SigmaStudio pomija makro NUM_SAFELOAD; trigger jest kolejnym slowem po ADDRESS.
// ADAU1452 datasheet Rev.A, tabela 54: DATA=20..24, ADDRESS=25, NUM=26.
static_assert(MOD_SAFELOADMODULE_DATA_SAFELOAD0_ADDR == 20 &&
              MOD_SAFELOADMODULE_DATA_SAFELOAD1_ADDR == 21 &&
              MOD_SAFELOADMODULE_DATA_SAFELOAD2_ADDR == 22 &&
              MOD_SAFELOADMODULE_DATA_SAFELOAD3_ADDR == 23 &&
              MOD_SAFELOADMODULE_DATA_SAFELOAD4_ADDR == 24 &&
              MOD_SAFELOADMODULE_ADDRESS_SAFELOAD_ADDR == 25,
              "Ponownie zweryfikuj mape SafeLoad po zmianie eksportu SigmaStudio");
static constexpr uint16_t SAFELOAD_NUM_ADDR = MOD_SAFELOADMODULE_ADDRESS_SAFELOAD_ADDR + 1;
static bool i2cReadN(uint16_t subaddr, uint8_t* out, size_t len);

bool sigma_safe_load_5words(uint16_t targetAddr, const uint8_t data20[20], const char* label) {
  // Zawsze cale B2, B1, B0, -A2, -A1. Nigdy pojedynczy wspolczynnik.
  if (!sigma_write_block(MOD_SAFELOADMODULE_DATA_SAFELOAD0_ADDR, data20, 20)) {
    Serial.printf("[SAFELOAD] BLAD DATA dla %s\n", label);
    return false;
  }
  uint8_t addrBytes[4];
  addrToBytesBE(targetAddr, addrBytes);
  if (!sigma_write_block(MOD_SAFELOADMODULE_ADDRESS_SAFELOAD_ADDR, addrBytes, 4)) {
    Serial.printf("[SAFELOAD] BLAD ADDRESS dla %s\n", label);
    return false;
  }
  // Liczba slow to zwykla liczba calkowita, NIE format 8.24.
  const uint8_t count[4] = { 0, 0, 0, 5 };
  const bool triggered = sigma_write_block(SAFELOAD_NUM_ADDR, count, 4);
  // Takze po bledzie I2C: DSP mogl odebrac trigger. Nie nadpisuj slotow
  // nastepnym filtrem przed uplywem ramki (48 kHz: >=20.83 us).
  delayMicroseconds(800);
  if (!triggered) {
    Serial.printf("[SAFELOAD] BLAD TRIGGER dla %s\n", label);
    return false;
  }

  // Odczyt celu weryfikuje faktyczne wykonanie przez DSP, a nie tylko ACK I2C.
  uint8_t actual[20];
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    if (i2cReadN(targetAddr, actual, sizeof(actual))) {
      bool same = true;
      for (uint8_t i = 0; i < sizeof(actual); ++i) {
        if (actual[i] != data20[i]) { same = false; break; }
      }
      if (same) {
        if (gVerbose) Serial.printf("[SAFELOAD] OK %s target=0x%04X, 5 slow, odczyt zgodny\n",
                                   label, (unsigned)targetAddr);
        return true;
      }
    }
    delayMicroseconds(200);
  }
  Serial.printf("[SAFELOAD] BLAD weryfikacji %s target=0x%04X\n", label, (unsigned)targetAddr);
  return false; // Bez awaryjnego direct write podczas pracy DSP.
}

static bool writeMicEq6Band(uint8_t band, float db) {
  if (band >= 6) {
    Serial.printf("[EQ6 MIC] Bledny numer pasma: %u\n", (unsigned)band);
    return false;
  }

  if (db > MIC_EQ6_GAIN_MAX_DB) db = MIC_EQ6_GAIN_MAX_DB;
  if (db < MIC_EQ6_GAIN_MIN_DB) db = MIC_EQ6_GAIN_MIN_DB;

  const float f0 = MIC_EQ6_FREQ_HZ[band];
  const float q  = MIC_EQ6_Q;
  const float fs = MIC_EQ6_FS;

  // Peaking EQ, RBJ Audio EQ Cookbook.
  // Kolejność dla SigmaStudio Second Order / EQS300:
  // B2, B1, B0, -A2, -A1.
  const float A = powf(10.0f, db / 40.0f);
  const float w0 = 2.0f * 3.1415926535f * f0 / fs;
  const float cs = cosf(w0);
  const float sn = sinf(w0);
  const float alpha = sn / (2.0f * q);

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

  uint8_t coeff[20];
  coeffToBytes(b2,  coeff + 0);
  coeffToBytes(b1,  coeff + 4);
  coeffToBytes(b0,  coeff + 8);
  coeffToBytes(-a2, coeff + 12);
  coeffToBytes(-a1, coeff + 16);

  const uint16_t coeffAddr = PARAM_MIC_EQ6_COEFF_ADDR[band];
  const uint16_t slewAddr  = PARAM_MIC_EQ6_SLEW_ADDR[band];

  if (gVerbose) {
    Serial.printf("[EQ6 MIC] band=%u f=%.0fHz db=%.1f coeff=0x%04X slew=0x%04X\n",
                  (unsigned)band, f0, db, (unsigned)coeffAddr, (unsigned)slewAddr);
    Serial.printf("[EQ6 MIC] B2=%.6f B1=%.6f B0=%.6f -A2=%.6f -A1=%.6f\n",
                  b2, b1, b0, -a2, -a1);
  }

  if (!sigma_safe_load_5words(coeffAddr, coeff, "EQ6 MIC")) {
    Serial.println("[EQ6 MIC] BLAD zapisu wspolczynnikow");
    return false;
  }

  // SLEWMODE = 8330 = 0x0000208A, tak jak w Capture Window SigmaStudio.
  uint8_t slew[4] = { 0x00, 0x00, 0x20, 0x8A };
  if (!sigma_write_block(slewAddr, slew, 4)) {
    Serial.println("[EQ6 MIC] BLAD zapisu SLEWMODE");
    return false;
  }

  gCurrentMicEq6Db[band] = db;
  return true;
}

bool setMicEq6BandDbFromDue(uint8_t band, float db) {
  return writeMicEq6Band(band, db);
}

static bool writePeakingEqBand(uint16_t coeffAddr,
                               uint16_t slewAddr,
                               float f0,
                               float q,
                               float db,
                               float minDb,
                               float maxDb,
                               const char* label) {
  if (db < minDb) db = minDb;
  if (db > maxDb) db = maxDb;

  const float fs = 48000.0f;

  // Peaking EQ (RBJ). Dla Medium-Size Eq w tym projekcie SigmaStudio
  // zapisuje 5 slow w kolejnosci:
  // B2, B1, B0, -A2, -A1.
  const float A = powf(10.0f, db / 40.0f);
  const float w0 = 2.0f * 3.1415926535f * f0 / fs;
  const float cs = cosf(w0);
  const float sn = sinf(w0);
  const float alpha = sn / (2.0f * q);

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

  uint8_t coeff[20];
  coeffToBytes(b2,  coeff + 0);
  coeffToBytes(b1,  coeff + 4);
  coeffToBytes(b0,  coeff + 8);
  coeffToBytes(-a2, coeff + 12);
  coeffToBytes(-a1, coeff + 16);

  if (gVerbose) {
    Serial.printf("[%s] f=%.1fHz Q=%.3f gain=%.1fdB coeff=0x%04X slew=0x%04X\n",
                  label, f0, q, db, (unsigned)coeffAddr, (unsigned)slewAddr);
    Serial.printf("[%s] B2=%.6f B1=%.6f B0=%.6f -A2=%.6f -A1=%.6f\n",
                  label, b2, b1, b0, -a2, -a1);
  }

  if (!sigma_safe_load_5words(coeffAddr, coeff, label)) {
    Serial.printf("[%s] BLAD zapisu wspolczynnikow\n", label);
    return false;
  }

  // SLEWMODE = 8330 = 0x0000208A.
  const uint8_t slew[4] = { 0x00, 0x00, 0x20, 0x8A };
  if (!sigma_write_block(slewAddr, slew, 4)) {
    Serial.printf("[%s] BLAD zapisu SLEWMODE\n", label);
    return false;
  }

  return true;
}

static bool writeBtPeq4BandParams(uint8_t band, float freqHz, float q, float db) {
  if (band >= BT_PEQ4_BANDS) {
    Serial.printf("[PEQ4 BT] Bledny numer pasma: %u (dozwolone 0..3)\n", (unsigned)band);
    return false;
  }

  if (freqHz < BT_PEQ4_FREQ_MIN_HZ) freqHz = BT_PEQ4_FREQ_MIN_HZ;
  if (freqHz > BT_PEQ4_FREQ_MAX_HZ) freqHz = BT_PEQ4_FREQ_MAX_HZ;
  if (q < BT_PEQ4_Q_MIN) q = BT_PEQ4_Q_MIN;
  if (q > BT_PEQ4_Q_MAX) q = BT_PEQ4_Q_MAX;
  if (db < BT_PEQ4_GAIN_MIN_DB) db = BT_PEQ4_GAIN_MIN_DB;
  if (db > BT_PEQ4_GAIN_MAX_DB) db = BT_PEQ4_GAIN_MAX_DB;

  if (!writePeakingEqBand(PARAM_BT_PEQ4_COEFF_ADDR[band],
                          PARAM_BT_PEQ4_SLEW_ADDR[band],
                          freqHz,
                          q,
                          db,
                          BT_PEQ4_GAIN_MIN_DB,
                          BT_PEQ4_GAIN_MAX_DB,
                          "PEQ4 BT")) {
    return false;
  }

  gCurrentBtPeq4FreqHz[band] = freqHz;
  gCurrentBtPeq4Q[band] = q;
  gCurrentBtPeq4Db[band] = db;
  return true;
}

bool setBtPeq4FromDue(uint8_t band, float freqHz, float q, float db) {
  return writeBtPeq4BandParams(band, freqHz, q, db);
}

// Zgodnosc wsteczna ze starym komunikatem BTEQ5: zmieniamy tylko Gain,
// pozostawiajac aktualne F i Q danego pasma.
bool setBtEq5BandDbFromDue(uint8_t band, float db) {
  if (band >= BT_PEQ4_BANDS) return false;
  return writeBtPeq4BandParams(band, gCurrentBtPeq4FreqHz[band], gCurrentBtPeq4Q[band], db);
}

static bool writeLinePeq4BandParams(uint8_t band, float freqHz, float q, float db) {
  if (band >= LINE_PEQ4_BANDS) {
    Serial.printf("[PEQ4 LINE] Bledny numer pasma: %u (dozwolone 0..3)\n", (unsigned)band);
    return false;
  }

  if (freqHz < LINE_PEQ4_FREQ_MIN_HZ) freqHz = LINE_PEQ4_FREQ_MIN_HZ;
  if (freqHz > LINE_PEQ4_FREQ_MAX_HZ) freqHz = LINE_PEQ4_FREQ_MAX_HZ;
  if (q < LINE_PEQ4_Q_MIN) q = LINE_PEQ4_Q_MIN;
  if (q > LINE_PEQ4_Q_MAX) q = LINE_PEQ4_Q_MAX;
  if (db < LINE_PEQ4_GAIN_MIN_DB) db = LINE_PEQ4_GAIN_MIN_DB;
  if (db > LINE_PEQ4_GAIN_MAX_DB) db = LINE_PEQ4_GAIN_MAX_DB;

  if (!writePeakingEqBand(PARAM_LINE_PEQ4_COEFF_ADDR[band],
                          PARAM_LINE_PEQ4_SLEW_ADDR[band],
                          freqHz,
                          q,
                          db,
                          LINE_PEQ4_GAIN_MIN_DB,
                          LINE_PEQ4_GAIN_MAX_DB,
                          "PEQ4 LINE")) {
    return false;
  }

  gCurrentLinePeq4FreqHz[band] = freqHz;
  gCurrentLinePeq4Q[band] = q;
  gCurrentLinePeq4Db[band] = db;
  return true;
}

bool setLinePeq4FromDue(uint8_t band, float freqHz, float q, float db) {
  return writeLinePeq4BandParams(band, freqHz, q, db);
}

// Zgodnosc wsteczna ze starym komunikatem LINEEQ5: zmieniamy tylko Gain.
bool setLineEq5BandDbFromDue(uint8_t band, float db) {
  if (band >= LINE_PEQ4_BANDS) return false;
  return writeLinePeq4BandParams(band, gCurrentLinePeq4FreqHz[band], gCurrentLinePeq4Q[band], db);
}

static bool writeEq20RBand(uint8_t band, float db) {
  if (band >= 20) {
    Serial.printf("[EQ20 R] Bledny numer pasma: %u\n", (unsigned)band);
    return false;
  }

  const uint16_t coeffAddr = PARAM_EQ20_R_COEFF_ADDR[band];
  const uint16_t slewAddr  = PARAM_EQ20_R_SLEW_ADDR[band];

  if (coeffAddr == 0 || slewAddr == 0) {
    Serial.printf("[EQ20 R] Pasmo %u nie ma jeszcze adresu - pomijam\n", (unsigned)band);
    return false;
  }

  if (db > EQ20_GAIN_MAX_DB) db = EQ20_GAIN_MAX_DB;
  if (db < EQ20_GAIN_MIN_DB) db = EQ20_GAIN_MIN_DB;

  const float f0 = EQ20_FREQ_HZ[band];
  const float q  = EQ20_Q;
  const float fs = EQ20_FS;

  // Peaking EQ, RBJ Audio EQ Cookbook.
  // Kolejnosc dla SigmaStudio Second Order / EQS300:
  // b0, b1, b2, -a2, -a1
  const float A = powf(10.0f, db / 40.0f);
  const float w0 = 2.0f * 3.1415926535f * f0 / fs;
  const float cs = cosf(w0);
  const float sn = sinf(w0);
  const float alpha = sn / (2.0f * q);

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

  uint8_t coeff[20];
  // Kolejnosc zgodna z eksportem SigmaStudio dla Mid Filter1_46/47:
  // B2_x = b2, b1, b0, -a2, -a1
  coeffToBytes(b2,  coeff + 0);
  coeffToBytes(b1,  coeff + 4);
  coeffToBytes(b0,  coeff + 8);
  coeffToBytes(-a2, coeff + 12);
  coeffToBytes(-a1, coeff + 16);

  if (gVerbose) {
    Serial.printf("[EQ20 R] band=%u f=%.0fHz db=%.2f coeff=0x%04X slew=0x%04X\n",
                  (unsigned)band, f0, db, (unsigned)coeffAddr, (unsigned)slewAddr);
    Serial.printf("[EQ20 R] b0=%.6f b1=%.6f b2=%.6f -a2=%.6f -a1=%.6f\n",
                  b0, b1, b2, -a2, -a1);
    Serial.println("[EQ20 R] SafeLoad order to Sigma: b2, b1, b0, -a2, -a1");
  }

  // Piec wspolczynnikow jednej sekcji przenoszone razem przez DSP SafeLoad.
  if (!sigma_safe_load_5words(coeffAddr, coeff, "EQ20 R")) {
    Serial.println("[EQ20 R] BLAD SafeLoad wspolczynnikow");
    return false;
  }

  uint8_t slew[4] = { 0x00, 0x00, 0x20, 0x8A };
  if (!sigma_write_block(slewAddr, slew, 4)) {
    Serial.println("[EQ20 R] BLAD zapisu SLEWMODE");
    return false;
  }

  gCurrentEq20RDb[band] = db;
  return true;
}

static bool writeEq20LBand(uint8_t band, float db) {
  if (band >= 20) {
    Serial.printf("[EQ20 L] Bledny numer pasma: %u\n", (unsigned)band);
    return false;
  }

  const uint16_t coeffAddr = PARAM_EQ20_L_COEFF_ADDR[band];
  const uint16_t slewAddr  = PARAM_EQ20_L_SLEW_ADDR[band];

  if (coeffAddr == 0 || slewAddr == 0) {
    Serial.printf("[EQ20 L] Pasmo %u nie ma jeszcze adresu - pomijam\n", (unsigned)band);
    return false;
  }

  if (db > EQ20_GAIN_MAX_DB) db = EQ20_GAIN_MAX_DB;
  if (db < EQ20_GAIN_MIN_DB) db = EQ20_GAIN_MIN_DB;

  const float f0 = EQ20_FREQ_HZ[band];
  const float q  = EQ20_Q;
  const float fs = EQ20_FS;

  const float A = powf(10.0f, db / 40.0f);
  const float w0 = 2.0f * 3.1415926535f * f0 / fs;
  const float cs = cosf(w0);
  const float sn = sinf(w0);
  const float alpha = sn / (2.0f * q);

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

  uint8_t coeff[20];
  // Kolejnosc zgodna z eksportem SigmaStudio:
  // B2_x = b2, b1, b0, -a2, -a1
  coeffToBytes(b2,  coeff + 0);
  coeffToBytes(b1,  coeff + 4);
  coeffToBytes(b0,  coeff + 8);
  coeffToBytes(-a2, coeff + 12);
  coeffToBytes(-a1, coeff + 16);

  if (gVerbose) {
    Serial.printf("[EQ20 L] band=%u f=%.0fHz db=%.2f coeff=0x%04X slew=0x%04X\n",
                  (unsigned)band, f0, db, (unsigned)coeffAddr, (unsigned)slewAddr);
    Serial.printf("[EQ20 L] b0=%.6f b1=%.6f b2=%.6f -a2=%.6f -a1=%.6f\n",
                  b0, b1, b2, -a2, -a1);
  }

  if (!sigma_safe_load_5words(coeffAddr, coeff, "EQ20 L")) {
    Serial.println("[EQ20 L] BLAD SafeLoad wspolczynnikow");
    return false;
  }

  uint8_t slew[4] = { 0x00, 0x00, 0x20, 0x8A };
  if (!sigma_write_block(slewAddr, slew, 4)) {
    Serial.println("[EQ20 L] BLAD zapisu SLEWMODE");
    return false;
  }

  gCurrentEq20LDb[band] = db;
  return true;
}

static bool writeSubBassFilter(float freqHz, float db) {
  if (freqHz < 40.0f) freqHz = 40.0f;
  if (freqHz > 160.0f) freqHz = 160.0f;
  if (db > SUB_BASS_DB_MAX) db = SUB_BASS_DB_MAX;
  if (db < SUB_BASS_DB_MIN) db = SUB_BASS_DB_MIN;

  const float f0 = freqHz;
  const float q  = SUB_BASS_Q;
  const float fs = SUB_BASS_FS;

  // Peaking EQ, RBJ Audio EQ Cookbook.
  // Kolejnosc dla SigmaStudio Mid Filter1_23:
  // B2_1 = b2, b1, b0, -a2, -a1
  const float A = powf(10.0f, db / 40.0f);
  const float w0 = 2.0f * 3.1415926535f * f0 / fs;
  const float cs = cosf(w0);
  const float sn = sinf(w0);
  const float alpha = sn / (2.0f * q);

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

  uint8_t coeff[20];
  coeffToBytes(b2,  coeff + 0);
  coeffToBytes(b1,  coeff + 4);
  coeffToBytes(b0,  coeff + 8);
  coeffToBytes(-a2, coeff + 12);
  coeffToBytes(-a1, coeff + 16);

  if (gVerbose) {
    Serial.printf("[SUB BASS] f=%.0fHz db=%.1f coeff=0x%04X slew=0x%04X\n",
                  f0, db, (unsigned)PARAM_SUB_BASS_COEFF_ADDR, (unsigned)PARAM_SUB_BASS_SLEW_ADDR);
    Serial.printf("[SUB BASS] b0=%.6f b1=%.6f b2=%.6f -a2=%.6f -a1=%.6f\n",
                  b0, b1, b2, -a2, -a1);
  }

  if (!sigma_safe_load_5words(PARAM_SUB_BASS_COEFF_ADDR, coeff, "SUB BASS")) {
    Serial.println("[SUB BASS] BLAD SafeLoad wspolczynnikow");
    return false;
  }

  uint8_t slew[4] = { 0x00, 0x00, 0x20, 0x8A };
  if (!sigma_write_block(PARAM_SUB_BASS_SLEW_ADDR, slew, 4)) {
    Serial.println("[SUB BASS] BLAD zapisu SLEWMODE");
    return false;
  }

  gCurrentSubBassFreqHz = freqHz;
  gCurrentSubBassDb = db;
  return true;
}

bool setSubBassFromDue(float freqHz, float db) {
  return writeSubBassFilter(freqHz, db);
}

bool setEq20BandDbFromDue(char channel, uint8_t band, float db) {
  if (channel == 'R' || channel == 'r') {
    return writeEq20RBand(band, db);
  }

  if (channel == 'L' || channel == 'l') {
    return writeEq20LBand(band, db);
  }

  Serial.printf("[EQ20] Nieznany kanal %c\n", channel);
  return false;
}

bool setMicFaderDbFromDue(float db) {
  db = clampFloat(db, MIXER_FADER_DB_MIN, MIXER_FADER_DB_MAX);
  float lin = dbToLinear(db);
  if (!writeLinear824(PARAM_MIC_FADER, lin, "MIC_FADER")) {
    Serial.println("[ESP32] BLAD zapisu MIC FADER z DUE");
    return false;
  }
  gCurrentMicFaderDb = db;
  return true;
}

bool setBluetoothFaderDbFromDue(float db) {
  db = clampFloat(db, MIXER_FADER_DB_MIN, MIXER_FADER_DB_MAX);
  float lin = dbToLinear(db);
  if (!writeLinear824(PARAM_BT_FADER, lin, "BT_FADER")) {
    Serial.println("[ESP32] BLAD zapisu BT FADER z DUE");
    return false;
  }
  gCurrentBluetoothFaderDb = db;
  return true;
}


bool setLineFaderDbFromDue(float db) {
  db = clampFloat(db, MIXER_FADER_DB_MIN, MIXER_FADER_DB_MAX);
  float lin = dbToLinear(db);
  if (!writeLinear824(PARAM_LINE_FADER, lin, "LINE_FADER")) {
    Serial.println("[ESP32] BLAD zapisu LINE FADER z DUE");
    return false;
  }
  gCurrentLineFaderDb = db;
  return true;
}

bool setAuxFaderDbFromDue(float db) {
  db = clampFloat(db, MIXER_FADER_DB_MIN, MIXER_FADER_DB_MAX);
  float lin = dbToLinear(db);
  if (!writeLinear824(PARAM_AUX_FADER, lin, "AUX_FADER")) {
    Serial.println("[ESP32] BLAD zapisu AUX FADER z DUE");
    return false;
  }
  gCurrentAuxFaderDb = db;
  return true;
}

float getLineGainDbForDue() { return gCurrentLineGainDb; }
float getLineFaderDbForDue() { return gCurrentLineFaderDb; }
float getBluetoothFaderDbForDue() { return gCurrentBluetoothFaderDb; }
float getAuxFaderDbForDue() {  return gCurrentAuxFaderDb;}
float getGenerator440DbForDue() { return gCurrentGen440Db; }

bool setGenerator440DbFromDue(float db) {
  if (db < -100.0f) db = -100.0f;
  if (db > 0.0f) db = 0.0f;
  float lin = dbToLinear(db);
  if (!writeLinear824(PARAM_GEN440_FADER, lin, "GEN440")) {
    Serial.println("[ESP32] BLAD zapisu GEN440 z DUE");
    return false;
  }
  gCurrentGen440Db = db;
  return true;
}

static void printCurrentStateSummary(const char* title) {
  Serial.printf("[STATE] %s | MASTER=%.1f dB | BT_GAIN=%.1f dB | BT_FADER=%.1f dB | LINE_GAIN=%.1f dB | LINE_FADER=%.1f dB | MIC_GAIN=%.1f dB | MIC_FADER=%.1f dB | AUX_FADER=%.1f dB\n",
                title,
                gCurrentMasterDb,
                gCurrentBluetoothDb,
                gCurrentBluetoothFaderDb,
                gCurrentLineGainDb,
                gCurrentLineFaderDb,
                gCurrentMicGainDb,
                gCurrentMicFaderDb,
                gCurrentAuxFaderDb);
}

static bool pingOnce() {
  Wire.beginTransmission(ADAU_7BIT);
  return Wire.endTransmission(true) == 0;
}

static bool i2cWriteRaw(uint16_t subaddr, const uint8_t* data, size_t len) {
  Wire.beginTransmission(ADAU_7BIT);
  Wire.write((uint8_t)(subaddr >> 8));
  Wire.write((uint8_t)(subaddr & 0xFF));
  Wire.write(data, len);
  return Wire.endTransmission(true) == 0;
}

static bool i2cReadN(uint16_t subaddr, uint8_t* out, size_t len) {
  Wire.beginTransmission(ADAU_7BIT);
  Wire.write((uint8_t)(subaddr >> 8));
  Wire.write((uint8_t)(subaddr & 0xFF));
  if (Wire.endTransmission(false) != 0) return false;

  int got = Wire.requestFrom((int)ADAU_7BIT, (int)len, (int)true);
  if (got != (int)len) return false;

  for (size_t i = 0; i < len; i++) out[i] = (uint8_t)Wire.read();
  return true;
}

static bool waitForADAUReady(uint32_t timeoutMs) {
  const uint32_t t0 = millis();
  delay(20);
  while ((millis() - t0) < timeoutMs) {
    if (pingOnce()) return true;
    delay(ADAU_READY_POLL_MS);
  }
  return false;
}

// Podczas generowanego przez SigmaStudio downloadu makra nie sprawdzaja
// wartosci zwracanej przez sigma_write_block(). Dlatego zapamietujemy pierwszy
// blad globalnie dla calej proby ladowania i sprawdzamy go dopiero po zakonczeniu
// calego default_download_*().
static bool gSigmaLoadTracking = false;
static bool gSigmaLoadFailed = false;
static uint16_t gSigmaLoadFailAddr = 0;
static size_t gSigmaLoadFailLen = 0;
static const char* gSigmaLoadFailReason = nullptr;

static void sigmaLoadRememberFailure(uint16_t addr, size_t len, const char* reason)
{
  if (!gSigmaLoadTracking || gSigmaLoadFailed) return;

  gSigmaLoadFailed = true;
  gSigmaLoadFailAddr = addr;
  gSigmaLoadFailLen = len;
  gSigmaLoadFailReason = reason;
}

static void sigmaLoadTrackingBegin()
{
  gSigmaLoadTracking = true;
  gSigmaLoadFailed = false;
  gSigmaLoadFailAddr = 0;
  gSigmaLoadFailLen = 0;
  gSigmaLoadFailReason = nullptr;
}

static bool sigmaLoadTrackingEnd(const char* label)
{
  const bool ok = !gSigmaLoadFailed;

  if (!ok) {
    Serial.printf("[DSP LOAD] %s ERROR | addr=0x%04X len=%u reason=%s\n",
                  label ? label : "UNKNOWN",
                  (unsigned)gSigmaLoadFailAddr,
                  (unsigned)gSigmaLoadFailLen,
                  gSigmaLoadFailReason ? gSigmaLoadFailReason : "UNKNOWN");
  }

  gSigmaLoadTracking = false;
  return ok;
}

static void injectDspLoadTestFailureIfRequested(uint8_t attempt)
{
#if DSP_LOAD_TEST > 0
  if (attempt <= DSP_LOAD_TEST) {
    Serial.printf("[DSP LOAD TEST] Wymuszam blad proby %u/%u\n",
                  (unsigned)attempt,
                  (unsigned)DSP_LOAD_MAX_ATTEMPTS);
    sigmaLoadRememberFailure(0xFFFF, 0, "TEST_INJECTED");
  }
#else
  (void)attempt;
#endif
}

bool sigma_write_block(uint16_t addr, const uint8_t* data, size_t len) {
  // Po pierwszym bledzie w danej pelnej probie nie wysylamy kolejnych blokow.
  // Generated default_download_*() i tak bedzie wywolywal nas dalej, ale cala
  // proba zostanie uznana za nieudana i rozpoczeta ponownie od poczatku.
  if (gSigmaLoadTracking && gSigmaLoadFailed) {
    return false;
  }

  const bool isReg  = (addr >= 0xF000);
  const bool isProg = (!isReg && addr >= 0xC000);

  if (!isReg && (len % 4) != 0) {
    Serial.printf("[ERR] DSP MEM len not multiple of 4 (addr=0x%04X len=%u)\n", (unsigned)addr, (unsigned)len);
    sigmaLoadRememberFailure(addr, len, "BAD_LENGTH");
    return false;
  }

  size_t off = 0;
  while (off < len) {
    if (isReg) {
      size_t chunk = len - off;
      if (chunk > 24) chunk = 24;
      bool ok = false;
      for (int a = 0; a < 3; a++) {
        if (i2cWriteRaw((uint16_t)(addr + off), data + off, chunk)) { ok = true; break; }
        delay(2);
      }
      if (!ok) {
        sigmaLoadRememberFailure((uint16_t)(addr + off), chunk, "I2C_REGISTER_WRITE");
        return false;
      }
      off += chunk;
    } else if (isProg) {
      const size_t chunk = 4;
      uint16_t subaddr = (uint16_t)(addr + (off / 4));
      bool ok = false;
      for (int a = 0; a < 3; a++) {
        if (i2cWriteRaw(subaddr, data + off, chunk)) { ok = true; break; }
        delay(2);
      }
      if (!ok) {
        sigmaLoadRememberFailure(subaddr, chunk, "I2C_PROGRAM_WRITE");
        return false;
      }
      delayMicroseconds(300);
      off += 4;
    } else {
      size_t chunk = len - off;
      if (chunk > 28) chunk = 28;
      chunk = (chunk / 4) * 4;
      if (chunk == 0) chunk = 4;
      uint16_t subaddr = (uint16_t)(addr + (off / 4));
      bool ok = false;
      for (int a = 0; a < 3; a++) {
        if (i2cWriteRaw(subaddr, data + off, chunk)) { ok = true; break; }
        delay(2);
      }
      if (!ok) {
        sigmaLoadRememberFailure(subaddr, chunk, "I2C_MEMORY_WRITE");
        return false;
      }
      off += chunk;
    }
  }
  return true;
}

void sigma_delay_ms(const uint8_t* pData, unsigned int len) {
  unsigned int ms = 1;
  if (len == 2) ms = (unsigned int)((pData[0] << 8) | pData[1]);
  else if (len == 1) ms = (unsigned int)pData[0];
  delay(ms);
}

static uint32_t floatToFix824(float x) {
  if (x < 0.0f) x = 0.0f;
  double v = (double)x * 16777216.0;
  if (v < 0) v = 0;
  if (v > 4294967295.0) v = 4294967295.0;
  return (uint32_t)(v + 0.5);
}

static void fix824ToBytesBE(uint32_t val, uint8_t out4[4]) {
  out4[0] = (uint8_t)((val >> 24) & 0xFF);
  out4[1] = (uint8_t)((val >> 16) & 0xFF);
  out4[2] = (uint8_t)((val >>  8) & 0xFF);
  out4[3] = (uint8_t)((val >>  0) & 0xFF);
}


static uint32_t floatToFix824Signed(float x) {
  double v = (double)x * 16777216.0;
  if (v > 2147483647.0) v = 2147483647.0;
  if (v < -2147483648.0) v = -2147483648.0;
  int32_t s = (int32_t)(v >= 0.0 ? (v + 0.5) : (v - 0.5));
  return (uint32_t)s;
}

// ===== POPRAWKA RBALL / ReadBack: signed 8.24 =====
static int32_t bytesBEToS32(const uint8_t b[4]) {
  return ((int32_t)(int8_t)b[0] << 24) |
         ((int32_t)b[1] << 16) |
         ((int32_t)b[2] << 8)  |
         (int32_t)b[3];
}

static float fix824ToFloat(const uint8_t b[4]) {
  int32_t v = bytesBEToS32(b);
  return (float)((double)v / 16777216.0);
}
// ================================================

static float dbToLinear(float db) {
  return powf(10.0f, db / 20.0f);
}

static bool readParam4(uint16_t addr, uint8_t out4[4]) {
  return i2cReadN(addr, out4, 4);
}

bool autoTuneReadParam4(uint16_t addr, uint8_t out4[4])
{
  return readParam4(addr, out4);
}

float autoTuneFix824ToFloat(const uint8_t b[4])
{
  return fix824ToFloat(b);
}

bool autoTuneWriteLinear824(uint16_t addr, float linear, const char* label)
{
  return writeLinear824(addr, linear, label);
}

static void dumpParamFull(uint16_t addr, const char* label) {
  uint8_t b[4];
  if (!readParam4(addr, b)) {
    Serial.printf("[DBG] %s @%u: READ FAIL\n", label, (unsigned)addr);
    return;
  }

  int32_t s32 = bytesBEToS32(b);
  float fv = fix824ToFloat(b);

  Serial.printf("[DBG] %s @%u: %02X %02X %02X %02X | s32=%ld | float=%.6f\n",
                label, (unsigned)addr, b[0], b[1], b[2], b[3],
                (long)s32, fv);
}

static bool writeGainDb(uint16_t addr, float db, const char* label) {
  float lin = dbToLinear(db);
  uint32_t fx = floatToFix824(lin);
  uint8_t b[4];
  fix824ToBytesBE(fx, b);

  if (gVerbose) {
    Serial.printf("[WR ] %s @%u | dB=%.2f | lin=%.6f | fix8.24=0x%08lX | bytes=%02X %02X %02X %02X\n",
                  label, (unsigned)addr, db, lin, (unsigned long)fx, b[0], b[1], b[2], b[3]);
  }

  if (!sigma_write_block(addr, b, 4)) return false;
  delay(10);

  if (gVerbose) dumpParamFull(addr, label);
  return true;
}

bool setMasterDbFromDue(float db) {
  db = clampFloat(db, MASTER_DB_MIN, MASTER_DB_MAX);
  if (!writeGainDb(PARAM_MASTER, db, "MASTER")) {
    Serial.println("[ESP32] BLAD zapisu MASTER z DUE");
    return false;
  }
  gCurrentMasterDb = db;
  if (gMonitorEnabled) Serial.printf("[ESP32] MASTER z DUE ustawiony na %.1f dB\n", db);
  return true;
}

float getMasterDbForDue() {
  return gCurrentMasterDb;
}

bool setMicGainDbFromDue(float db) {
  db = clampFloat(db, MIC_GAIN_DB_MIN, MIC_GAIN_DB_MAX);
  if (!writeGainDb(PARAM_GAIN_1, db, "MIC_GAIN")) {
    Serial.println("[ESP32] BLAD zapisu MIC GAIN z DUE");
    return false;
  }
  gCurrentMicGainDb = db;
  if (gMonitorEnabled) Serial.printf("[ESP32] MIC GAIN z DUE ustawiony na %.1f dB\n", db);
  return true;
}

float getMicGainDbForDue() {
  return gCurrentMicGainDb;
}

float getMicFaderDbForDue() {
  return gCurrentMicFaderDb;
}

bool setBluetoothDbFromDue(float db) {
  db = clampFloat(db, BT_GAIN_DB_MIN, BT_GAIN_DB_MAX);
  if (!writeGainDb(PARAM_GAIN_2, db, "BLUETOOTH")) {
    Serial.println("[ESP32] BLAD zapisu BLUETOOTH z DUE");
    return false;
  }
  gCurrentBluetoothDb = db;
  if (gMonitorEnabled) Serial.printf("[ESP32] BLUETOOTH z DUE ustawiony na %.1f dB\n", db);
  return true;
}

float getBluetoothDbForDue() {
  return gCurrentBluetoothDb;
}


// SETTING generators: ids 0=Sweep, 1=Sinus, 2=White noise, 3=DC1, 4=W Noise1, 5=SUMA, 6=AUX.
// -41 = dokladne zero; pozostale poziomy -40..+12 dB.
static const uint16_t settingGenAddr[7]={
 MOD_MULTIPLE1_8_ALG0_TARGET_ADDR, MOD_MULTIPLE1_5_ALG0_TARGET_ADDR,
 MOD_MULTIPLE1_9_ALG0_TARGET_ADDR, MOD_DC1_DCINPALG145X1VALUE_ADDR,
 MOD_WNOISE1_ENABLENOISE_ADDR,MOD_SUMA_ALG0_TARGET_ADDR,MOD_SUMA_2_ALG0_TARGET_ADDR};
static const uint16_t settingGenSlew[7]={MOD_MULTIPLE1_8_ALG0_SLEW_MODE_ADDR,
 MOD_MULTIPLE1_5_ALG0_SLEW_MODE_ADDR,MOD_MULTIPLE1_9_ALG0_SLEW_MODE_ADDR,0,0,
 MOD_SUMA_ALG0_SLEW_MODE_ADDR,MOD_SUMA_2_ALG0_SLEW_MODE_ADDR};
static bool settingGenReadWord(uint16_t addr,uint32_t &word) {
 uint8_t b[4];if(!readParam4(addr,b))return false;
 word=((uint32_t)b[0]<<24)|((uint32_t)b[1]<<16)|((uint32_t)b[2]<<8)|b[3];return true;
}
static bool settingGenWriteWord(uint16_t addr,uint32_t word,bool safe) {
 uint8_t b[4]={(uint8_t)(word>>24),(uint8_t)(word>>16),(uint8_t)(word>>8),(uint8_t)word};
 if(safe) {
   uint8_t a[4];addrToBytesBE(addr,a);const uint8_t count[4]={0,0,0,1};
   if(!sigma_write_block(MOD_SAFELOADMODULE_DATA_SAFELOAD0_ADDR,b,4) ||
      !sigma_write_block(MOD_SAFELOADMODULE_ADDRESS_SAFELOAD_ADDR,a,4))return false;
   bool ok=sigma_write_block(SAFELOAD_NUM_ADDR,count,4);
   delayMicroseconds(800);if(!ok)return false;
 } else if(!sigma_write_block(addr,b,4))return false;
 for(int attempt=0;attempt<3;++attempt) {
   uint32_t actual=0;if(settingGenReadWord(addr,actual) && actual==word)return true;
   delayMicroseconds(200);
 }
 return false;
}
bool getSettingGeneratorsForDue(int values[7]) {
 if(!dspProgramIsMixerActive())return false;
 for(int i=0;i<7;++i) {
   uint32_t word=0;if(!settingGenReadWord(settingGenAddr[i],word))return false;
   if(i==3 || i==4) {if(word!=0 && word!=0x01000000UL)return false;values[i]=word?1:0;}
   else if(word==0)values[i]=-41;
   else {
     // Reject corrupt/out-of-range DSP state instead of presenting a false level.
     float db=20.0f*log10f((float)word/16777216.0f);
     if(!isfinite(db) || db < -40.1f || db > 12.1f)return false;
     values[i]=(int)lroundf(db);
   }
 }
 return true;
}
bool setSettingGeneratorFromDue(int id,int value) {
 if(!dspProgramIsMixerActive() || id<0 || id>6)return false;
 if(id<3 || id>=5) {
   if(value < -41 || value > 12)return false;
   if(!settingGenWriteWord(settingGenSlew[id],8330,false))return false;
   uint32_t word=value==-41?0:floatToFix824(powf(10.0f,value/20.0f));
   if(!settingGenWriteWord(settingGenAddr[id],word,true))return false;
   if(id==1)gCurrentGen440Db=value==-41?-100.0f:(float)value;
   if(id==5)gCurrentMasterDb=(float)value;
   if(id==6)gCurrentAuxFaderDb=(float)value;
   return true;
 }
 if(value!=0 && value!=1)return false;
 return settingGenWriteWord(settingGenAddr[id],value?0x01000000UL:0,false);
}
static unsigned long settingSinePhaseDegrees=0;
static bool resetSettingGeneratorsAfterLoad() {
 settingSinePhaseDegrees=0; // Phase request resets with the Mixer program (export default=0).
 gCurrentGen440Db=-100.0f;
 // Wykonywane w LOADING pod sprzetowym MUTE, przed udostepnieniem MIXER.
 // Najpierw wylacz generatory, potem wyzeruj wszystkie trzy poziomy.
 bool ok=true;
 for(int i=3;i<5;++i)if(!settingGenWriteWord(settingGenAddr[i],0,false))ok=false;
 for(int i=0;i<3;++i) {
   if(!settingGenWriteWord(settingGenSlew[i],8330,false))ok=false;
   if(!settingGenWriteWord(settingGenAddr[i],0,true))ok=false;
 }
 return ok;
}


// Tone1: frequency and gain are static; INDEXFPHI00/01 are the running phase accumulator.
// UART Phase is the last requested starting phase, never a live accumulator read.
static const char* settingSineReadError="READ";
const char* getSettingSineReadErrorForDue(){return settingSineReadError;}
static bool settingSineValid(const unsigned long v[4]) {
 return v[0]>=1 && v[0]<=20000 && v[1]<=359 && v[2]<=66 && v[3]==1;
}
static bool settingSineWritePhase(unsigned long degrees) {
 const uint16_t addr=MOD_TONE1_ALG0_SINEPHASEGAINALGS3001INDEXFPHI00_ADDR;
 static_assert(MOD_TONE1_ALG0_SINEPHASEGAINALGS3001INDEXFPHI01_ADDR==
 MOD_TONE1_ALG0_SINEPHASEGAINALGS3001INDEXFPHI00_ADDR+1,"Tone1 phase pair");
 uint8_t data[8]={0},address[4];
 fix824ToBytesBE((uint32_t)lround((double)degrees*2048.0/360.0),data);
 addrToBytesBE(addr,address);
 // One SafeLoad transaction for BOTH phase words.
 if(!sigma_write_block(MOD_SAFELOADMODULE_DATA_SAFELOAD0_ADDR,data,8) ||
    !sigma_write_block(MOD_SAFELOADMODULE_ADDRESS_SAFELOAD_ADDR,address,4))return false;
 const uint8_t count[4]={0,0,0,2};
 const bool accepted=sigma_write_block(SAFELOAD_NUM_ADDR,count,4);
 delayMicroseconds(800);
 // The accumulator advances even with Gain=0. Equality readback is invalid.
 if (!accepted || gMonitorEnabled) Serial.printf("[SINE] phase=%lu SafeLoad pair=%s (running accumulator)\n",degrees,accepted?"ACCEPTED":"FAIL");
 return accepted;
}
bool getSettingSineForDue(unsigned long v[4]) {
 settingSineReadError="READ";
 if(!dspProgramIsMixerActive())return false;
 uint32_t gainWord=0,freqWord=0;
 if(!settingGenReadWord(MOD_TONE1_ALG0_SINEPHASEGAINALGS3001GAIN00_ADDR,gainWord) ||
    !settingGenReadWord(MOD_TONE1_ALG0_INCREMENT_ADDR,freqWord))return false;
 if(gainWord==0 || gainWord>0x7FFFFFFFUL){settingSineReadError="GAIN";return false;}
 long gain=lround(20.0*log10((double)gainWord/16777216.0));
 if(gain < -60 || gain > 6){settingSineReadError="GAIN";return false;}
 v[0]=(unsigned long)lround((double)freqWord*24000.0/16777216.0);
 v[1]=settingSinePhaseDegrees;v[2]=(unsigned long)(gain+60);v[3]=1;
 if(!settingSineValid(v)){settingSineReadError="FREQ";return false;}
 return true;
}
bool setSettingSineFromDue(const unsigned long v[4]) {
 if(!dspProgramIsMixerActive() || !settingSineValid(v))return false;
 const uint16_t gainAddr=MOD_TONE1_ALG0_SINEPHASEGAINALGS3001GAIN00_ADDR;
 const uint16_t freqAddr=MOD_TONE1_ALG0_INCREMENT_ADDR;
 uint32_t oldGain=0,oldFreq=0;
 if(!settingGenReadWord(gainAddr,oldGain) || !settingGenReadWord(freqAddr,oldFreq))return false;
 uint32_t gain=(uint32_t)lround(pow(10.0,((double)v[2]-60.0)/20.0)*16777216.0);
 uint32_t freq=(uint32_t)lround((double)v[0]/24000.0*16777216.0);
 bool ok=settingGenWriteWord(gainAddr,0,true);
 if(ok)ok=settingGenWriteWord(freqAddr,freq,true);
 if(ok)ok=settingSineWritePhase(v[1]);
 if(ok)ok=settingGenWriteWord(gainAddr,gain,true);
 if(ok)settingSinePhaseDegrees=v[1];
 else {
   bool restored=settingGenWriteWord(gainAddr,0,true);
   if(!settingGenWriteWord(freqAddr,oldFreq,true))restored=false;
   if(!settingSineWritePhase(settingSinePhaseDegrees))restored=false;
   if(restored)settingGenWriteWord(gainAddr,oldGain,true);
 }
 if (!ok || gMonitorEnabled) Serial.printf("[SINE] SET Hz=%lu phase=%lu gainBias=%lu result=%s\n",v[0],v[1],v[2],ok?"OK":"FAIL");
 return ok;
}

// Sweep1: Hz / (Fs/2), Fs=48000; increment=(stop-start)/(steps-1).
static_assert(MOD_SWEEP1_ALG0_STOP_FREQ_ADDR==MOD_SWEEP1_ALG0_START_FREQ_ADDR+1 &&
 MOD_SWEEP1_ALG0_NUMCYCLES_PER_STEP_ADDR==MOD_SWEEP1_ALG0_START_FREQ_ADDR+2 &&
 MOD_SWEEP1_ALG0_FREQ_INCREMENT_ADDR==MOD_SWEEP1_ALG0_START_FREQ_ADDR+3 &&
 MOD_SWEEP1_ALG0_NUMSTEPS_ADDR==MOD_SWEEP1_ALG0_START_FREQ_ADDR+4,"Sweep1 layout");
bool getSettingSweepForDue(unsigned long v[4]) {
 if(!dspProgramIsMixerActive())return false;
 uint32_t raw[5];
 for(int i=0;i<5;++i)if(!settingGenReadWord(MOD_SWEEP1_ALG0_START_FREQ_ADDR+i,raw[i]))return false;
 v[0]=(unsigned long)lround((double)raw[0]*24000.0/16777216.0);
 v[1]=(unsigned long)lround((double)raw[1]*24000.0/16777216.0);
 v[2]=raw[4];v[3]=raw[2];
 return v[0]>=1 && v[0]<=20000 && v[1]>=1 && v[1]<=20000 &&
        v[2]>=2 && v[2]<=1000000 && v[3]>=1 && v[3]<=1000000;
}
bool setSettingSweepFromDue(const unsigned long v[4]) {
 if(!dspProgramIsMixerActive() || v[0]<1 || v[0]>20000 || v[1]<1 || v[1]>20000 ||
    v[2]<2 || v[2]>1000000 || v[3]<1 || v[3]>1000000)return false;
 const double start=(double)v[0]/24000.0,stop=(double)v[1]/24000.0;
 // Round to nearest signed 8.24 word, matching SigmaStudio capture bytes.
 uint32_t raw[5]={(uint32_t)lround(start*16777216.0),(uint32_t)lround(stop*16777216.0),
   (uint32_t)v[3],(uint32_t)(int32_t)lround((stop-start)/(v[2]-1)*16777216.0),(uint32_t)v[2]};
 uint8_t bytes[20];for(int i=0;i<5;++i)fix824ToBytesBE(raw[i],bytes+4*i);
 // Same five-word SafeLoad and readback verification used by mixer filters.
 return sigma_safe_load_5words(MOD_SWEEP1_ALG0_START_FREQ_ADDR,bytes,"Sweep1");
}

// SETTING: Nx1-1 w programie MIXER. Wejscie 0 = Unbalanced (ADC0, domyslne), 1 = Balanced (ADC0 - ADC1).
// Nazwa Inside zachowana dla zgodnosci z protokolem MIXMIC i osobnym TUNING.
static_assert(MOD_NX1_1_ALG0_MONOMUXS300SLEW1VOL01_ADDR ==
              MOD_NX1_1_ALG0_MONOMUXS300SLEW1VOL00_ADDR + 1, "Mic mux layout");
bool getMixerMicInsideForDue(bool &inside) {
  if (!dspProgramIsMixerActive()) return false;
  uint8_t a[4],b[4];
  if (!readParam4(MOD_NX1_1_ALG0_MONOMUXS300SLEW1VOL00_ADDR,a) ||
      !readParam4(MOD_NX1_1_ALG0_MONOMUXS300SLEW1VOL01_ADDR,b)) return false;
  const uint8_t one[4]={1,0,0,0},zero[4]={0,0,0,0};
  if(memcmp(a,one,4)==0 && memcmp(b,zero,4)==0){inside=false;return true;}
  if(memcmp(a,zero,4)==0 && memcmp(b,one,4)==0){inside=true;return true;}
  return false;
}
bool setMixerMicInsideFromDue(bool inside) {
  if (!dspProgramIsMixerActive()) return false;
  const uint8_t slew[4]={0x00,0x00,0x20,0x8A};
  const uint8_t unbalanced[8]={1,0,0,0,0,0,0,0};
  const uint8_t balanced[8]={0,0,0,0,1,0,0,0};
  if(!sigma_write_block(MOD_NX1_1_ALG0_SLEW_MODE_ADDR,slew,sizeof(slew)))return false;
  if(!sigma_write_block(MOD_NX1_1_ALG0_MONOMUXS300SLEW1VOL00_ADDR,
                        inside?balanced:unbalanced,sizeof(unbalanced)))return false;
  bool actual=false;
  return getMixerMicInsideForDue(actual) && actual==inside;
}
// LINE source: Nx2-1_8, pair 0=CS42448, pair 1=S/PDIF ASRC.
static_assert(MOD_NX2_1_8_ALG0_STEREOMUXSIGMA3007VOL01_ADDR ==
              MOD_NX2_1_8_ALG0_STEREOMUXSIGMA3007VOL00_ADDR+1,"LINE source mux layout");
// Read raw mux even during post-load initialization (MIXER map just loaded).
static bool readLineSource(bool &digital) {
  uint32_t a=0,b=0;
  if(!settingGenReadWord(MOD_NX2_1_8_ALG0_STEREOMUXSIGMA3007VOL00_ADDR,a) ||
     !settingGenReadWord(MOD_NX2_1_8_ALG0_STEREOMUXSIGMA3007VOL01_ADDR,b))return false;
  if(a==0x01000000UL && b==0){digital=false;return true;}
  if(a==0 && b==0x01000000UL){digital=true;return true;}
  return false;
}
static bool writeLineGainWord(uint32_t word) {
  // Gain_2 (stereo): existing slew mode remains unchanged.
  return settingGenWriteWord(PARAM_GAIN_3,word,false);
}
static uint32_t lineGainWord(float db) {
  return floatToFix824(dbToLinear(db));
}
static void failLineGainSafe() {
  gLineGainFault=true;
  // Best effort: mute this group only. Do not alter remembered values or LINE ON/OFF.
  const bool muted=writeLineGainWord(0);
  Serial.printf("[LINE GAIN] FAULT, mute=%s; reload MIXER required\n",muted?"OK":"FAIL");
}
// Confirm mux and actual Gain_2 target before reporting a coherent pair to DUE.
bool getLineDigitalForDue(bool &digital) {
  if(!dspProgramIsMixerActive() || gLineGainFault || !readLineSource(digital))return false;
  uint32_t actual=0;
  return settingGenReadWord(PARAM_GAIN_3,actual) &&
         actual==lineGainWord(gLineGainMemoryDb[digital?1:0]);
}
static bool writeLineSourcePair(bool digital) {
  uint8_t data[8]={0},address[4];data[digital?4:0]=1;
  addrToBytesBE(MOD_NX2_1_8_ALG0_STEREOMUXSIGMA3007VOL00_ADDR,address);
  const uint8_t count[4]={0,0,0,2};
  if(!sigma_write_block(MOD_SAFELOADMODULE_DATA_SAFELOAD0_ADDR,data,8) ||
     !sigma_write_block(MOD_SAFELOADMODULE_ADDRESS_SAFELOAD_ADDR,address,4))return false;
  const bool sent=sigma_write_block(SAFELOAD_NUM_ADDR,count,4);
  delayMicroseconds(2000);
  bool actual=false;
  return sent && readLineSource(actual) && actual==digital;
}
bool setLineGainForSourceFromDue(bool digital,float db) {
  bool actual=false;
  if(!isfinite(db) || !getLineDigitalForDue(actual) || actual!=digital)return false;
  db=clampFloat(db,LINE_GAIN_DB_MIN,LINE_GAIN_DB_MAX);
  const unsigned idx=digital?1:0;
  const float oldDb=gLineGainMemoryDb[idx];
  if(!writeLineGainWord(lineGainWord(db))) {
    if(!writeLineGainWord(lineGainWord(oldDb)))failLineGainSafe();
    return false;
  }
  gLineGainMemoryDb[idx]=db;
  gCurrentLineGainDb=db;
  if (gMonitorEnabled) Serial.printf("[LINE GAIN] %s=%.2f dB | AN=%.2f DI=%.2f\n",digital?"DI":"AN",db,gLineGainMemoryDb[0],gLineGainMemoryDb[1]);
  return true;
}
bool setLineGainDbFromDue(float db) {
  bool digital=false;
  return getLineDigitalForDue(digital) && setLineGainForSourceFromDue(digital,db);
}
bool setLineDigitalFromDue(bool digital) {
  bool previous=false;
  if(!getLineDigitalForDue(previous))return false;
  if(previous==digital)return true;
  const uint8_t slew[4]={0,0,0x20,0x8A};
  if(!sigma_write_block(MOD_NX2_1_8_ALG0_SLEW_MODE_ADDR,slew,4))return false;
  // Use Gain_2 itself as a temporary smooth mute, ahead of the LINE EQ/limiter.
  // No change to LINE switch, fader, or any of the other groups.
  bool ok=writeLineGainWord(0);
  if(ok) {
    delay(LINE_SOURCE_SETTLE_MS);
    ok=writeLineSourcePair(digital);
  }
  if(ok) {
    delay(LINE_SOURCE_SETTLE_MS);
    ok=writeLineGainWord(lineGainWord(gLineGainMemoryDb[digital?1:0]));
  }
  if(ok) {
    gCurrentLineGainDb=gLineGainMemoryDb[digital?1:0];
    if (gMonitorEnabled) Serial.printf("[LINE SOURCE] %s | Gain=%.2f dB\n",digital?"DI":"AN",gCurrentLineGainDb);
    return true;
  }
  // Transaction failed: return to old source with old gain, while muted.
  bool restored=writeLineGainWord(0);
  if(restored) {
    delay(LINE_SOURCE_SETTLE_MS);
    restored=writeLineSourcePair(previous);
  }
  if(restored) {
    delay(LINE_SOURCE_SETTLE_MS);
    restored=writeLineGainWord(lineGainWord(gLineGainMemoryDb[previous?1:0]));
  }
  if(!restored)failLineGainSafe();
  else Serial.println("[LINE SOURCE] rollback OK");
  return false;
}
static bool restoreLineGainAfterMixerLoad() {
  gLineGainFault=true;
  bool digital=false;
  // SigmaStudio export defaults to AN. Preserve both RAM values across reloads.
  if(!readLineSource(digital) || !writeLineGainWord(lineGainWord(gLineGainMemoryDb[digital?1:0])))return false;
  gCurrentLineGainDb=gLineGainMemoryDb[digital?1:0];
  gLineGainFault=false;
  Serial.printf("[LINE GAIN] LOAD %s | AN=%.2f DI=%.2f\n",digital?"DI":"AN",gLineGainMemoryDb[0],gLineGainMemoryDb[1]);
  return true;
}

bool getSumEq20OffForDue() {return gCurrentSumEq20;}

bool setMicSwitchFromDue(bool on) {
  if (!writeSwitchState(PARAM_MIC_SWITCH, on, "MIC_SWITCH")) return false;
  gCurrentMicSwitch = on;
  return true;
}

bool setBluetoothSwitchFromDue(bool on) {
  if (!writeSwitchState(PARAM_BT_SWITCH, on, "BT_SWITCH")) return false;
  gCurrentBluetoothSwitch = on;
  return true;
}

bool setLineSwitchFromDue(bool on) {
  if (!writeSwitchState(PARAM_LINE_SWITCH, on, "LINE_SWITCH")) return false;
  gCurrentLineSwitch = on;
  return true;
}

bool setAuxSwitchFromDue(bool on) {
  if (!writeSwitchState(PARAM_AUX_SWITCH, on, "AUX_SWITCH")) return false;
  gCurrentAuxSwitch = on;
  return true;
}

bool setSumSwitchFromDue(bool on) {
  if (!writeSwitchState(PARAM_SUM_SWITCH, on, "SUM_SWITCH")) return false;
  gCurrentSumSwitch = on;
  return true;
}

bool getMicSwitchForDue() { return gCurrentMicSwitch; }
bool getBluetoothSwitchForDue() { return gCurrentBluetoothSwitch; }
bool getLineSwitchForDue() { return gCurrentLineSwitch; }
bool getAuxSwitchForDue() { return gCurrentAuxSwitch; }
bool getSumSwitchForDue() { return gCurrentSumSwitch; }

// AG 4Mix V39, test L1. Diagnostyka tylko do odczytu, bez zmian nastaw.
// Dotyczy eksportu Mixer Analog/Digital Mic 02 XLR, nie mapy programu Tuning.
// ADI Standard Compressor Meter, Sigma300, s. 10-11: po 53 punktach
// X, X_lo, Y, Compression. Nie ma dla nich symboli w pliku PARAM.
// Interpretacja ostatniego slowa wymaga sprawdzenia na dzialajacym DSP.
// Gain bloku jest aktualizowany takze przy bypassie, wiec sprawdzamy mux.
static const uint16_t l1LastBt = MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003POINTS52_ADDR;
static const uint16_t l1LastLn = MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004POINTS52_ADDR;
static const uint16_t l1LastSm = MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005POINTS52_ADDR;
static_assert(l1LastBt == 188 && l1LastLn == 250 && l1LastSm == 820,
              "L1: zweryfikuj adresy miernikow po zmianie projektu SigmaStudio");
// L2A. Pierwsze trzy wskazania jak w L2. Dodano odczyt AUX z pary
// ReadBack11_6 i ReadBack11_7, uzywanej tez przez esp32_due_link.cpp.
// W kazdej parze kolejnosc w pamieci to R, L (wg oznaczen GUI DUE).
static constexpr uint32_t L2A_TRACE_MS = 30000U;
static constexpr uint16_t l1Vu[4] = {
  MOD_READBACK9_2_READBACKALGNEWSIGMA30011VALUE_ADDR,
  MOD_READBACK9_3_READBACKALGNEWSIGMA30013VALUE_ADDR,
  MOD_READBACK9_4_READBACKALGNEWSIGMA3002VALUE_ADDR,
  MOD_READBACK11_6_READBACKALGNEWSIGMA3006VALUE_ADDR
};
static_assert(l1Vu[3] == 836 &&
              MOD_READBACK11_7_READBACKALGNEWSIGMA3008VALUE_ADDR == l1Vu[3]+1,
              "L2A: zweryfikuj adresy miernikow AUX w eksporcie");
static_assert(MOD_READBACK11_3_READBACKALGNEWSIGMA3004VALUE_ADDR == l1Vu[0]+1 &&
              MOD_READBACK11_4_READBACKALGNEWSIGMA30012VALUE_ADDR == l1Vu[1]+1 &&
              MOD_READBACK11_5_READBACKALGNEWSIGMA3001VALUE_ADDR == l1Vu[2]+1,
              "L1: wymagane kolejne adresy miernikow stereo");
static const uint16_t l1GainMeter[3] = {l1LastBt+4, l1LastLn+4, l1LastSm+4};
static const uint16_t l1Times[3] = {
  MOD_COMPRESSOR2_3_ALG0_STDRMSCOMPRESSOREXPGAINALGS3003TC_ADDR,
  MOD_COMPRESSOR2_4_ALG0_STDRMSCOMPRESSOREXPGAINALGS3004TC_ADDR,
  MOD_COMPRESSOR2_5_ALG0_STDRMSCOMPRESSOREXPGAINALGS3005TC_ADDR
};
static const uint16_t l1Mux[3]={PARAM_BT_LIMITER_VOL00,PARAM_LINE_LIMITER_VOL00,PARAM_SUM_LIMITER_VOL00};
static const uint16_t l1GainL[3]={PARAM_BT_LIMITER_GAIN_L,PARAM_LINE_LIMITER_GAIN_L,PARAM_SUM_PREGAIN_L};
static const uint16_t l1GainR[3]={PARAM_BT_LIMITER_GAIN_R,PARAM_LINE_LIMITER_GAIN_R,PARAM_SUM_PREGAIN_R};
static const char* const l1Names[3]={"BT","LINE","SUM"};
// Wylaczenie przerywa trwajaca serie i blokuje kolejne pomiary PRE/POST/CFG.
static bool l1Active=false;
static uint32_t l1Start=0, l1Last=0, l1Id=0;
static uint8_t l1StateRow=0;

static uint32_t l1Word(const uint8_t* b){
  return (uint32_t(b[0])<<24)|(uint32_t(b[1])<<16)|(uint32_t(b[2])<<8)|b[3];
}
static float l1Value(const uint8_t* b){
  return (int32_t)l1Word(b)/16777216.0f;
}
static float l1Db(float x){
  return x>0.000001f ? 20.0f*log10f(x) : -120.0f;
}

// VU to poziomy wzgledne (glosniejszy z kanalow stereo) przed
// dodatkowym wygladzaniem w GUI. Wartosci nie sa pomiarem SPL ani RMS.
// C = liniowe wspolczynniki bloku. Na bledzie magistrali wypisz nan.
static bool l1Sample(const char* phase) {
  if(!dspProgramIsMixerActive())return false;
  float left[4]={NAN,NAN,NAN,NAN}, right[4]={NAN,NAN,NAN,NAN};
  float vu[4]={NAN,NAN,NAN,NAN}, c[3]={NAN,NAN,NAN};
  const unsigned long t=(uint32_t)(millis()-l1Start);
  uint8_t b[8];
  bool ok=true;
  for(unsigned i=0;i<3 && ok;++i) {
    ok=i2cReadN(l1GainMeter[i],b,4);
    if(ok)c[i]=l1Value(b);
  }
  for(unsigned i=0;i<4 && ok;++i) {
    ok=i2cReadN(l1Vu[i],b,8);
    if(ok){
      right[i]=l1Db(fabsf(l1Value(b)));
      left[i]=l1Db(fabsf(l1Value(b+4)));
      vu[i]=fmaxf(left[i],right[i]);
    }
  }
  // Zachowaj pola ON/C/VU z L2. AUX osobno, pary L/R w dB wg GUI.
  // Odczyty sa sekwencyjne. Dane miernikow nie zawieraja fazy ani napiecia RMS.
  Serial.printf("[LIM] #%lu %s %lums ON=%d%d%d C=%.5f/%.5f/%.5f VU=%.1f/%.1f/%.1f"
                " AUX=%.1f SUM_LR=%.1f/%.1f AUX_LR=%.1f/%.1f BT_LR=%.1f/%.1f LINE_LR=%.1f/%.1f%s\n",
    (unsigned long)l1Id,phase,t,(int)gCurrentBluetoothLimiter,(int)gCurrentLineLimiter,
    (int)gCurrentSumLimiter,c[0],c[1],c[2],vu[0],vu[1],vu[2],
    vu[3],left[2],right[2],left[3],right[3],left[0],right[0],left[1],right[1],ok?"":" I2C_ERR");
  return ok;
}

// Jeden zestaw danych konfiguracyjnych w kolejnych trzech cyklach.
static bool l1State(unsigned i){
  uint8_t mux[8],left[4],right[4],times[16];
  if(i>=3 || !dspProgramIsMixerActive())return false;
  if(!i2cReadN(l1Mux[i],mux,8) || !i2cReadN(l1GainL[i],left,4) ||
     !i2cReadN(l1GainR[i],right,4) || !i2cReadN(l1Times[i],times,16)){
    Serial.printf("[LIM] CFG %s I2C_ERR\n",l1Names[i]);
    return false;
  }
  const double tc=l1Value(times), decay=l1Value(times+8);
  const double attack=tc>0 ? 2000.0/(48000.0*log1p(tc)) : NAN;
  const double hold=l1Word(times+4)/48.0;
  const double release=decay>0 ? 20000.0/(decay*log(10.0)*96.0*48000.0) : NAN;
  Serial.printf("[LIM] CFG %s MUX=%.3f/%.3f PRE=%.3f/%.3f AHRms=%.1f/%.1f/%.1f ATT=%.4f\n",
    l1Names[i],l1Value(mux),l1Value(mux+4),l1Value(left),l1Value(right),
    attack,hold,release,l1Value(times+12));
  return true;
}

static void printMonitorStatus() {
  if (!gMonitorEnabled) {
    Serial.println("[CFG] MONITOR 0 - MUZYKA | VERBOSE=0");
  } else {
    Serial.printf("[CFG] MONITOR 1 - DIAGNOSTYKA | VERBOSE=%d | %s, %lu s po przelaczeniu limitera BT/LINE/SUMA\n",
                  (int)gVerbose, l1Active ? "pomiar" : "oczekiwanie", (unsigned long)(L2A_TRACE_MS / 1000U));
  }
}

static void setMonitorEnabled(bool enabled) {
  gMonitorEnabled = enabled;
  gVerbose = enabled;
  if (!enabled) l1Active = false;
  printMonitorStatus();
}

static void l1Begin(const char* name,bool on) {
  l1Active=false;
  if(!gMonitorEnabled || !dspProgramIsMixerActive())return; // bez odczytu PRE przy MONITOR 0
  ++l1Id;
  Serial.printf("[LIM] #%lu %s -> %d t=%lu order=BT/LINE/SUM SW=%d%d%d GAIN=%.1f/%.1f FADER=%.1f/%.1f/%.1f\n",
    (unsigned long)l1Id,name,(int)on,(unsigned long)millis(),
    (int)gCurrentBluetoothSwitch,(int)gCurrentLineSwitch,(int)gCurrentSumSwitch,
    gCurrentBluetoothDb,gCurrentLineGainDb,gCurrentBluetoothFaderDb,gCurrentLineFaderDb,gCurrentMasterDb);
  Serial.printf("[L2A] AUX_SW=%d AUX_FADER=%.1f dB SUM_EQ20_OFF=%d AUX_EQ20_OFF=%d duration=%lu ms\n",
    (int)gCurrentAuxSwitch,gCurrentAuxFaderDb,(int)gCurrentSumEq20,(int)gCurrentAuxEq20,
    (unsigned long)L2A_TRACE_MS);
  l1Start=millis();
  l1StateRow=0;
  l1Active=l1Sample("PRE");
  l1Start=millis();
  l1Last=l1Start-100U;
}
static void l1Poll(){
  if(!gMonitorEnabled || !l1Active)return;
  if(!dspProgramIsMixerActive()){l1Active=false; return;}
  const uint32_t now=millis();
  if((uint32_t)(now-l1Last)<100U)return;
  l1Last=now;
  if(!l1Sample("POST") || (l1StateRow<3 && !l1State(l1StateRow++))){
    l1Active=false;
    Serial.println("[LIM] STOP I2C_ERR");
    return;
  }
  if((uint32_t)(now-l1Start)>=L2A_TRACE_MS){
    Serial.printf("[LIM] #%lu END\n",(unsigned long)l1Id);
    l1Active=false;
  }
}

bool setMicLimiterFromDue(bool on) {
  if (!writeNx2PairState(PARAM_MIC_LIMITER_BLOCK,
                         PARAM_MIC_LIMITER_VOL00,
                         PARAM_MIC_LIMITER_VOL01,
                         !on,   // limiter w SigmaStudio ma odwrotny tor: ON w GUI = drugi stan Nx2
                         "MIC_LIMITER")) return false;
  gCurrentMicLimiter = on;
  return true;
}

// L2. Inicjalizacja po kazdym zaladowaniu programu miksera (takze po TUNING).
// Wzmacniacz jest wtedy wyciszony. Potwierdzamy wszystkie cztery cele w DSP.
static bool initBtLinePreGain() {
  const uint16_t targets[] = {PARAM_BT_LIMITER_GAIN_L, PARAM_BT_LIMITER_GAIN_R,
                              PARAM_LINE_LIMITER_GAIN_L, PARAM_LINE_LIMITER_GAIN_R};
  const uint32_t word = floatToFix824(BT_LINE_LIMITER_PREGAIN);
  for (uint16_t addr : targets) {
    if (!settingGenWriteWord(addr, word, false)) {
      sigmaLoadRememberFailure(addr, 4, "BT_LINE_PREGAIN");
      Serial.printf("[L2] PRE error @0x%04X\n", (unsigned)addr);
      return false;
    }
  }
  Serial.printf("[L2] BT/LINE PRE=%.3f ON=OFF OK\n", BT_LINE_LIMITER_PREGAIN);
  return true;
}

// Przy sprzetowym MUTE, tylko po zaladowaniu programu MIXER (start lub powrot z TUNING).
// Oba cele musza przejsc weryfikacje, zanim wzmacniacz zostanie odblokowany.
static bool initSumPreGain() {
  const uint16_t targets[] = {PARAM_SUM_PREGAIN_L, PARAM_SUM_PREGAIN_R};
  const uint32_t word = floatToFix824(SUM_FIXED_PREGAIN);
  for (uint16_t addr : targets) {
    if (!settingGenWriteWord(addr, word, false)) {
      sigmaLoadRememberFailure(addr, 4, "SUM_PREGAIN");
      Serial.printf("[V40 M2] SUM PRE error @%u\n", (unsigned)addr);
      return false;
    }
  }
  Serial.printf("[V40 M2] SUM L/R PRE=%.4f EQ20 ON=OFF OK\n", SUM_FIXED_PREGAIN);
  return true;
}

static_assert(PARAM_BT_LIMITER_VOL01 == PARAM_BT_LIMITER_VOL00 + 1 &&
              PARAM_LINE_LIMITER_VOL01 == PARAM_LINE_LIMITER_VOL00 + 1 &&
              PARAM_SUM_LIMITER_VOL01 == PARAM_SUM_LIMITER_VOL00 + 1 &&
              PARAM_SUM_EQ20_VOL01 == PARAM_SUM_EQ20_VOL00 + 1,
              "V40: sprawdz kolejnosc VOL00/VOL01 w SigmaStudio");

// VOL00 = (1,0), VOL01 = (0,1). Jeden SafeLoad dla obu wag, bez przerwy
// 10 ms w stanie (0,0) lub (1,1) pomiedzy osobnymi zapisami VOL00 i VOL01.
static bool writeMixerPairSafeLoad(uint16_t base, bool selectVol00) {
  uint8_t data[8] = {}, address[4], actual[8];
  data[selectVol00 ? 0 : 4] = 1;  // 1.0 w formacie 8.24, big endian
  addrToBytesBE(base, address);
  const uint8_t count[4] = {0, 0, 0, 2};
  if (!sigma_write_block(MOD_SAFELOADMODULE_DATA_SAFELOAD0_ADDR, data, sizeof(data)) ||
      !sigma_write_block(MOD_SAFELOADMODULE_ADDRESS_SAFELOAD_ADDR, address, 4)) return false;
  const bool sent = sigma_write_block(SAFELOAD_NUM_ADDR, count, 4);
  delayMicroseconds(2000);  // DSP mogl odebrac trigger nawet przy bledzie I2C
  if (!sent) return false;
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    if (i2cReadN(base, actual, sizeof(actual)) && !memcmp(data, actual, sizeof(data))) return true;
    delayMicroseconds(200);
  }
  return false;
}

static bool applyMixerPair(const char* name, uint16_t base, bool selectVol00,
                           bool previousVol00, const char* failureReason) {
  if (writeMixerPairSafeLoad(base, selectVol00)) return true;

  sigmaLoadRememberFailure(base, 8, failureReason);
  Serial.printf("[V40] %s MUX error @0x%04X\n", name, (unsigned)base);
  // Przy bledzie odczytu DSP mogl juz zmienic tor. W trakcie pracy
  // sprobuj przywrocic ostatnia potwierdzona pare, nadal przez SafeLoad.
  if (dspProgramIsMixerActive() && !writeMixerPairSafeLoad(base, previousVol00)) {
    Serial.printf("[V40] %s MUX restore failed\n", name);
  }
  return false;
}

static bool switchMixerLimiter(const char* name, uint16_t base, bool on, bool& current) {
  l1Begin(name, on);
  if (!applyMixerPair(name, base, on, current, "MIXER_LIMITER_PAIR")) return false;
  current = on;
  return true;
}

bool setBluetoothLimiterFromDue(bool on) {
  return switchMixerLimiter("BT", PARAM_BT_LIMITER_VOL00, on, gCurrentBluetoothLimiter);
}

bool setLineLimiterFromDue(bool on) {
  return switchMixerLimiter("LINE", PARAM_LINE_LIMITER_VOL00, on, gCurrentLineLimiter);
}

bool setSumLimiterFromDue(bool on) {
  // Zmiana limitera nie zapisuje Gain1_9 / Gain1_11 ani parametrow AUX.
  return switchMixerLimiter("SUM", PARAM_SUM_LIMITER_VOL00, on, gCurrentSumLimiter);
}

bool setAuxEq20FromDue(bool on) {
  if (!writeNx2PairState(PARAM_AUX_EQ20_BLOCK,
                         PARAM_AUX_EQ20_VOL00,
                         PARAM_AUX_EQ20_VOL01,
                         on,
                         "AUX_EQ20")) return false;

  gCurrentAuxEq20 = on;

  return true;
}

bool setSumEq20FromDue(bool eqOff) {
  // DUE przesyla flage OFF. 0 = EQ20 (1,0), 1 = obejscie (0,1).
  // Zmiana toru bez zapisow do Gain1_9 / Gain1_11, pasm EQ, limitera i AUX.
  if (!applyMixerPair("SUM EQ20", PARAM_SUM_EQ20_VOL00, !eqOff,
                      !gCurrentSumEq20, "SUM_EQ20_PAIR")) return false;
  gCurrentSumEq20 = eqOff;
  return true;
}

bool getMicLimiterForDue() { return gCurrentMicLimiter; }
bool getBluetoothLimiterForDue() { return gCurrentBluetoothLimiter; }
bool getLineLimiterForDue() { return gCurrentLineLimiter; }
bool getSumLimiterForDue() { return gCurrentSumLimiter; }

bool setMicDoublerFromDue(bool on) {
  if (!writeMicDoublerState(on)) return false;
  gCurrentMicDoubler = on;
  return true;
}

bool getMicDoublerForDue() { return gCurrentMicDoubler; }

bool setMicDoublerStrengthDbFromDue(float db) {
  // Gain_6 w XLR_h: min -40 dB, max +12 dB, start -36 dB.
  if (db < -40.0f) db = -40.0f;
  if (db >  12.0f) db =  12.0f;

  if (!writeGainDb(PARAM_MIC_DOUBLER_GAIN, db, "MIC_DOUBLER_GAIN")) {
    return false;
  }

  gCurrentMicDoublerStrengthDb = db;
  return true;
}

float getMicDoublerStrengthDbForDue() { return gCurrentMicDoublerStrengthDb; }

static void applyMixerState(const MixerState& s, const char* sourceLabel) {
  Serial.printf("[POST] Zrodlo stanu startowego: %s\n", sourceLabel);

  if (!setMasterDbFromDue(s.masterDb))          Serial.println("[ERR] write MASTER failed");
  if (!setMicGainDbFromDue(s.micGainDb))        Serial.println("[ERR] write MIC_GAIN failed");
  if (!setBluetoothDbFromDue(s.btGainDb))        Serial.println("[ERR] write BLUETOOTH failed");
  if (!restoreLineGainAfterMixerLoad()) {
    sigmaLoadRememberFailure(PARAM_GAIN_3,4,"LINE_GAIN_POST_LOAD");
    Serial.println("[ERR] restore session LINE_GAIN failed");
  }
  if (!setMicFaderDbFromDue(s.micFaderDb))       Serial.println("[ERR] write MIC_FADER failed");
  if (!setBluetoothFaderDbFromDue(s.btFaderDb))  Serial.println("[ERR] write BT_FADER failed");
  if (!setLineFaderDbFromDue(s.lineFaderDb))     Serial.println("[ERR] write LINE_FADER failed");
  if (!setAuxFaderDbFromDue(s.auxFaderDb))       Serial.println("[ERR] write AUX_FADER failed");
  if (!setMicSwitchFromDue(false))               Serial.println("[ERR] write MIC_SWITCH failed");
  if (!setBluetoothSwitchFromDue(false))         Serial.println("[ERR] write BT_SWITCH failed");
  if (!setLineSwitchFromDue(false))              Serial.println("[ERR] write LINE_SWITCH failed");
  if (!setAuxSwitchFromDue(false))               Serial.println("[ERR] write AUX_SWITCH failed");
  if (!setSumSwitchFromDue(false))               Serial.println("[ERR] write SUM_SWITCH failed");
  if (!setMicLimiterFromDue(true))               Serial.println("[ERR] write MIC_LIMITER failed");
  if (!setBluetoothLimiterFromDue(true))         Serial.println("[ERR] write BT_LIMITER failed");
  if (!setLineLimiterFromDue(true))              Serial.println("[ERR] write LINE_LIMITER failed");
  if (!setSumLimiterFromDue(true))               Serial.println("[ERR] write SUM_LIMITER failed");

  // AUX/SUMA EQ20:
  // Po stronie DUE zmienna ma znaczenie "OFF":
  //   false = Equalizer 20 ON
  //   true  = Equalizer 20 OFF
  // Dlatego po starcie wymuszamy false, żeby GUI i ADAU startowały spójnie jako EQ20 ON.
  if (!setAuxEq20FromDue(false))                 Serial.println("[ERR] write AUX_EQ20 failed");
  if (!setSumEq20FromDue(false))                 Serial.println("[ERR] write SUM_EQ20 failed");

  if (!setMicDoublerFromDue(false))              Serial.println("[ERR] write MIC_DOUBLER failed");
  // Gain_6 ma w SigmaStudio start -36 dB. Przy kazdym ponownym LOAD_MIKSER
  // ustawiamy rowniez cien programowy ESP32 na te sama wartosc, aby po
  // przejsciu TUNING -> MIXER GUI nie dostalo starego MICDBLG.
  if (!setMicDoublerStrengthDbFromDue(-36.0f))    Serial.println("[ERR] write MIC_DOUBLER_GAIN failed");
  printCurrentStateSummary("Stan po starcie");
}

static void setStartLevels() {
  MixerState startState = makeFixedStartState();
  if (LOAD_LAST_STATE_ON_BOOT) {
    bool hasSaved = false;
    MixerState saved = loadSavedMixerState(hasSaved);
    if (hasSaved) {
      applyMixerState(saved, "ostatni zapisany stan");
      return;
    }
    Serial.println("[POST] Brak zapisanego stanu - wracam do stalych ustawien startowych");
  }

  applyMixerState(startState, "stale ustawienia startowe");
}

// Wykonujemy po kazdym zaladowaniu programu MIXER, przy sprzetowym MUTE.
// Eksport MIXER ustawia cel Gain1_14 na 0. Unity to 1.0 w formacie 8.24.
// settingGenWriteWord sprawdza cel w DSP. Przy bledzie dziala mechanizm
// powtorzenia calego ladowania, a po wyczerpaniu prob pozostaje MUTE.
static bool initMixerGain14() {
  if (!settingGenWriteWord(PARAM_MIXER_GAIN1_14, floatToFix824(1.0f), false)) {
    sigmaLoadRememberFailure(PARAM_MIXER_GAIN1_14, 4, "MIXER_GAIN1_14");
    Serial.printf("[V40] Gain1_14 @%u ERROR\n", (unsigned)PARAM_MIXER_GAIN1_14);
    return false;
  }
  Serial.printf("[V40] Gain1_14 @%u = 1.000 OK\n", (unsigned)PARAM_MIXER_GAIN1_14);
  return true;
}

static void applyMixerPostLoadDefaults() {
  if(!resetSettingGeneratorsAfterLoad()) {
    sigmaLoadRememberFailure(settingGenAddr[0],4,"SETTING generator mute verification");
    Serial.println("[SETTING] Generator mute verification failed");
    return;
  }
  if (!initBtLinePreGain()) return;
  if (!initSumPreGain()) return;
  if (!initMixerGain14()) return;
  setStartLevels();

  // default_download_IC_1() laduje wszystkie filtry Miksera bezposrednio
  // z SigmaStudio. Nie nadpisujemy ich ponownie przez I2C - tylko ustawiamy
  // cienie ESP32 na ten sam stan, aby pozniejsza synchronizacja GUI byla prawdziwa.
  resetMixerFilterShadowsToSigmaDefaults();

  // XLR_h ma juz Inv1_2 = 1 w danych startowych.
  // Pozostawiamy dodatkowe wymuszenie 1 jako zabezpieczenie po przeladowaniu programu.
  if (!writeInv1_2DefaultOn()) {
    Serial.println("[ERR] write Inv1_2 default ON failed");
  }
}

void setAmplifierMuted(bool muted, const char* reason)
{
  digitalWrite(AMP_MUTE_PIN, muted ? HIGH : LOW);
  gAmpMuted = muted;

  Serial.printf("[AMP RESET] GPIO%d=%s -> %s | %s\n",
                (int)AMP_MUTE_PIN,
                muted ? "HIGH" : "LOW",
                muted ? "MUTE (RESET zwarty do GND)" : "UNMUTE (RESET zwolniony)",
                reason ? reason : "-");
}

static void muteAmplifierForProgramLoad(const char* reason)
{
  setAmplifierMuted(true, reason);
  // Krotki czas na pewne sprowadzenie wejscia RESET wzmacniacza do LOW.
  delay(20);
}

static void unmuteAmplifierAfterProgramLoad(const char* reason)
{
  Serial.printf("[AMP RESET] Stabilizacja po ladowaniu programu: %lu ms\n",
                (unsigned long)AMP_UNMUTE_DELAY_MS);
  delay(AMP_UNMUTE_DELAY_MS);
  setAmplifierMuted(false, reason);
}

static bool loadFirmwareWithRetry()
{
  muteAmplifierForProgramLoad("BOOT MIXER start");
  currentDspProgram = DSP_PROGRAM_LOADING;

  for (uint8_t attempt = 1; attempt <= DSP_LOAD_MAX_ATTEMPTS; ++attempt) {
    Serial.printf("[DSP LOAD] BOOT MIXER attempt %u/%u\n",
                  (unsigned)attempt,
                  (unsigned)DSP_LOAD_MAX_ATTEMPTS);

    sigmaLoadTrackingBegin();

    Serial.println("[LOAD] Mixer: default_download_IC_1() ...");
    default_download_IC_1();

    // Ustawienia po starcie sa czescia poprawnego uruchomienia Miksera.
    if (!gSigmaLoadFailed) {
      applyMixerPostLoadDefaults();
    }

    injectDspLoadTestFailureIfRequested(attempt);

    if (sigmaLoadTrackingEnd("BOOT MIXER")) {
      currentDspProgram = DSP_PROGRAM_MIXER;
      esp32DueLinkCaptureBtLimiterDefaults();
      esp32DueLinkCaptureLineLimiterDefaults();
      esp32DueLinkCaptureSumLimiterDefaults();
      esp32DueLinkCaptureMicLimiterDefaults();
      Serial.printf("[DSP LOAD] BOOT MIXER SUCCESS on attempt %u/%u\n",
                    (unsigned)attempt,
                    (unsigned)DSP_LOAD_MAX_ATTEMPTS);
      return true;
    }

    currentDspProgram = DSP_PROGRAM_LOADING;

    if (attempt < DSP_LOAD_MAX_ATTEMPTS) {
      Serial.printf("[DSP LOAD] BOOT MIXER retry -> attempt %u/%u\n",
                    (unsigned)(attempt + 1),
                    (unsigned)DSP_LOAD_MAX_ATTEMPTS);
      delay(DSP_LOAD_RETRY_DELAY_MS);
    }
  }

  currentDspProgram = DSP_PROGRAM_ERROR;
  Serial.println("[DSP LOAD] BOOT MIXER FATAL - 3 proby nieudane. Wzmacniacz pozostaje wyciszony.");
  return false;
}

static bool muteMixerBeforeTuningLoad() {
  Serial.println("[LOAD_TUNE] Wyciszam aktualny program MIXER...");
  bool ok = true;
  ok = writeLinear824(PARAM_MIXER_MUTE_OUT_1, 0.0f, "MIXER_MUTE_DC1_11") && ok;
  ok = writeLinear824(PARAM_MIXER_MUTE_OUT_2, 0.0f, "MIXER_MUTE_DC1_13") && ok;
  delay(PROGRAM_SWITCH_MUTE_WAIT_MS);
  return ok;
}

static bool setTuningOutputLR(float dc12Value, float dc13Value, const char* label)
{
  Serial.printf("[TUNING LR] %s | DC1_2/fizycznie_R=%.3f  DC1_3/fizycznie_L=%.3f\n",
                label,
                dc12Value,
                dc13Value);

  bool ok = true;

  ok = writeLinear824(
         PARAM_TUNING_MUTE_L,
         dc12Value,
         "TUNING_DC1_2_PHYS_R"
       ) && ok;

  ok = writeLinear824(
         PARAM_TUNING_MUTE_R,
         dc13Value,
         "TUNING_DC1_3_PHYS_L"
       ) && ok;

  if (!ok) {
    Serial.println("[TUNING LR] BLAD zapisu DC1_2/DC1_3");
  }

  return ok;
}

bool tuningOutputLeftOnly()
{
  if (currentDspProgram != DSP_PROGRAM_TUNING) {
    Serial.printf("[MODE GUARD] tuningOutputLeftOnly BLOKADA: aktywny tryb=%s\n", dspProgramModeName());
    return false;
  }
  return setTuningOutputLR(0.0f, 1.0f, "LEFT ONLY");
}

bool tuningOutputRightOnly()
{
  if (currentDspProgram != DSP_PROGRAM_TUNING) {
    Serial.printf("[MODE GUARD] tuningOutputRightOnly BLOKADA: aktywny tryb=%s\n", dspProgramModeName());
    return false;
  }
  return setTuningOutputLR(1.0f, 0.0f, "RIGHT ONLY");
}

bool tuningOutputBoth()
{
  if (currentDspProgram != DSP_PROGRAM_TUNING) {
    Serial.printf("[MODE GUARD] tuningOutputBoth BLOKADA: aktywny tryb=%s\n", dspProgramModeName());
    return false;
  }
  return setTuningOutputLR(1.0f, 1.0f, "LEFT + RIGHT");
}

bool tuningOutputOff()
{
  if (currentDspProgram != DSP_PROGRAM_TUNING) {
    Serial.printf("[MODE GUARD] tuningOutputOff BLOKADA: aktywny tryb=%s\n", dspProgramModeName());
    return false;
  }
  return setTuningOutputLR(0.0f, 0.0f, "OFF");
}

static bool muteTuningBeforeMixerLoad() {
  Serial.println("[LOAD_MIKSER] Wyciszam aktualny program TUNING...");
  bool ok = tuningOutputOff();
  delay(PROGRAM_SWITCH_MUTE_WAIT_MS);
  return ok;
}


static bool writeTuningMicMuxSlew(const char* label)
{
  if (gVerbose) {
    Serial.printf("[WR ] %s SLEW @0x%04X | bytes=%02X %02X %02X %02X\n",
                  label,
                  (unsigned)PARAM_TUNING_MIC_MUX_SLEW,
                  TUNING_MUX_SLEW_BYTES[0],
                  TUNING_MUX_SLEW_BYTES[1],
                  TUNING_MUX_SLEW_BYTES[2],
                  TUNING_MUX_SLEW_BYTES[3]);
  }

  return sigma_write_block(PARAM_TUNING_MIC_MUX_SLEW, TUNING_MUX_SLEW_BYTES, 4);
}

static bool writeTuningMicMuxVol0(const uint8_t data12[12], const char* label)
{
  if (gVerbose) {
    Serial.printf("[WR ] %s NX1_1_2 VOL0 @0x%04X | bytes=%02X %02X %02X %02X | %02X %02X %02X %02X | %02X %02X %02X %02X\n",
                  label,
                  (unsigned)PARAM_TUNING_MIC_MUX_VOL0,
                  data12[0], data12[1], data12[2], data12[3],
                  data12[4], data12[5], data12[6], data12[7],
                  data12[8], data12[9], data12[10], data12[11]);
  }

  return sigma_write_block(PARAM_TUNING_MIC_MUX_VOL0, data12, 12);
}

static bool writeTuningGateMuxSlew(const char* label)
{
  if (gVerbose) {
    Serial.printf("[WR ] %s NX1_1_4 SLEW @0x%04X | bytes=%02X %02X %02X %02X\n",
                  label,
                  (unsigned)PARAM_TUNING_GATE_MUX_SLEW,
                  TUNING_MUX_SLEW_BYTES[0],
                  TUNING_MUX_SLEW_BYTES[1],
                  TUNING_MUX_SLEW_BYTES[2],
                  TUNING_MUX_SLEW_BYTES[3]);
  }

  return sigma_write_block(PARAM_TUNING_GATE_MUX_SLEW, TUNING_MUX_SLEW_BYTES, 4);
}

static bool writeTuningGateMuxVol0(const uint8_t data8[8], const char* label)
{
  if (gVerbose) {
    Serial.printf("[WR ] %s NX1_1_4 VOL0 @0x%04X | bytes=%02X %02X %02X %02X | %02X %02X %02X %02X\n",
                  label,
                  (unsigned)PARAM_TUNING_GATE_MUX_VOL0,
                  data8[0], data8[1], data8[2], data8[3],
                  data8[4], data8[5], data8[6], data8[7]);
  }

  return sigma_write_block(PARAM_TUNING_GATE_MUX_VOL0, data8, 8);
}

bool startTuningAfterTuneButtonFromDue()
{
  if (currentDspProgram != DSP_PROGRAM_TUNING) {
    Serial.printf("[MODE GUARD] TUNE_START BLOKADA: aktywny tryb=%s\n", dspProgramModeName());
    return false;
  }

  Serial.println("[TUNE_START] Tune button pressed -> Nx1-1_3 = W Noise1");

  bool ok = true;

  ok = sigma_write_block(PARAM_TUNING_START_MUX_VOL0,
                         TUNING_START_MUX_ON_BYTES,
                         sizeof(TUNING_START_MUX_ON_BYTES)) && ok;

  ok = sigma_write_block(PARAM_TUNING_START_MUX_SLEW,
                         TUNING_MUX_SLEW_BYTES,
                         4) && ok;

  if (ok) {
    Serial.println("[TUNE_START] Nx1-1_3: W Noise1 ON, Pink OFF, Tone1 OFF.");
  } else {
    Serial.println("[TUNE_START] BLAD ustawiania Nx1-1_3.");
  }

  delay(10);
  return ok;
}

static bool setTuningMicMuxDefault()
{
  Serial.println("[TUNING MIC] Stan poczatkowy: Nx1-1_2=0, Nx1-1_4=0 / brak sygnalu do filtrow");
  bool ok = true;
  ok = writeTuningMicMuxVol0(TUNING_MIC_MUX_DEFAULT_BYTES, "TUNING_MIC_DEFAULT") && ok;
  ok = writeTuningMicMuxSlew("TUNING_MIC_DEFAULT") && ok;
  ok = writeTuningGateMuxVol0(TUNING_GATE_MUX_BLOCK_BYTES, "TUNING_GATE_BLOCK") && ok;
  ok = writeTuningGateMuxSlew("TUNING_GATE_BLOCK") && ok;
  delay(10);
  return ok;
}

bool selectTuningMicNoneFromDue()
{
  if (currentDspProgram != DSP_PROGRAM_TUNING) {
    Serial.printf("[MODE GUARD] MIC_NONE BLOKADA: aktywny tryb=%s\n", dspProgramModeName());
    return false;
  }

  Serial.println("[TUNING MIC] Brak aktywnego mikrofonu -> Nx1-1_2=0, Nx1-1_4=0");
  bool ok = setTuningMicMuxDefault();
  if (ok) Serial.println("[TUNING MIC] Tor pomiarowy zablokowany.");
  else    Serial.println("[TUNING MIC] BLAD blokowania toru pomiarowego.");
  return ok;
}

bool selectTuningMicInsideFromDue()
{
  if (currentDspProgram != DSP_PROGRAM_TUNING) {
    Serial.printf("[MODE GUARD] MIC_INSIDE BLOKADA: aktywny tryb=%s\n", dspProgramModeName());
    return false;
  }

  Serial.println("[TUNING MIC] Wybor: MIC INSIDE -> Nx1-1_2=0, Nx1-1_4=1");
  bool ok = true;

  // Nx1-1_2 wybiera Mic Inside, Nx1-1_4 przepuszcza sygnal dalej do filtrow.
  ok = writeTuningMicMuxSlew("TUNING_MIC_INSIDE") && ok;
  ok = writeTuningMicMuxVol0(TUNING_MIC_MUX_INSIDE_BYTES, "TUNING_MIC_INSIDE") && ok;
  ok = writeTuningGateMuxVol0(TUNING_GATE_MUX_PASS_BYTES, "TUNING_GATE_PASS_INSIDE") && ok;
  ok = writeTuningGateMuxSlew("TUNING_GATE_PASS_INSIDE") && ok;
  delay(10);

  if (ok) Serial.println("[TUNING MIC] MIC INSIDE ustawiony i podany na filtry.");
  else    Serial.println("[TUNING MIC] BLAD ustawiania MIC INSIDE.");
  return ok;
}

bool selectTuningMicOutsideFromDue()
{
  if (currentDspProgram != DSP_PROGRAM_TUNING) {
    Serial.printf("[MODE GUARD] MIC_OUTSIDE BLOKADA: aktywny tryb=%s\n", dspProgramModeName());
    return false;
  }

  Serial.println("[TUNING MIC] Wybor: MIC OUTSIDE -> Nx1-1_2=1, Nx1-1_4=1");
  bool ok = true;

  // Nx1-1_2 wybiera Mic Outside, Nx1-1_4 przepuszcza sygnal dalej do filtrow.
  ok = writeTuningMicMuxVol0(TUNING_MIC_MUX_OUTSIDE_BYTES, "TUNING_MIC_OUTSIDE") && ok;
  ok = writeTuningMicMuxSlew("TUNING_MIC_OUTSIDE") && ok;
  ok = writeTuningGateMuxVol0(TUNING_GATE_MUX_PASS_BYTES, "TUNING_GATE_PASS_OUTSIDE") && ok;
  ok = writeTuningGateMuxSlew("TUNING_GATE_PASS_OUTSIDE") && ok;
  delay(10);

  if (ok) Serial.println("[TUNING MIC] MIC OUTSIDE ustawiony i podany na filtry.");
  else    Serial.println("[TUNING MIC] BLAD ustawiania MIC OUTSIDE.");
  return ok;
}


// Wywoływane z esp32_due_link.cpp po odebraniu z DUE komendy LOAD_TUNE.
bool loadTuningProgramFromDue() {
  Serial.println("====================================");
  Serial.println("[LOAD_TUNE] START");

  DspProgramMode previousProgram = currentDspProgram;
  muteAmplifierForProgramLoad("LOAD_TUNE start");

  bool muteOk = true;
  if (previousProgram == DSP_PROGRAM_MIXER) {
    muteOk = muteMixerBeforeTuningLoad();
    if (!muteOk) {
      Serial.println("[LOAD_TUNE] UWAGA: wyciszenie MIXER zglosilo blad I2C, ale uruchamiam pelna procedure LOAD z retry.");
    }
  }
  else if (previousProgram == DSP_PROGRAM_TUNING) {
    muteOk = tuningOutputOff();
    delay(PROGRAM_SWITCH_MUTE_WAIT_MS);
    if (!muteOk) {
      Serial.println("[LOAD_TUNE] UWAGA: wyciszenie TUNING zglosilo blad I2C, ale uruchamiam pelna procedure LOAD z retry.");
    }
  }
  else {
    Serial.printf("[LOAD_TUNE] Poprzedni tryb=%s - nie zapisuje zadnej starej mapy, polegam na sprzetowym MUTE.\n",
                  dspProgramModeName());
  }

  currentDspProgram = DSP_PROGRAM_LOADING;

  for (uint8_t attempt = 1; attempt <= DSP_LOAD_MAX_ATTEMPTS; ++attempt) {
    esp32DueLinkSendLoadAttempt("TUNE", attempt, DSP_LOAD_MAX_ATTEMPTS);

    Serial.printf("[DSP LOAD] TUNE attempt %u/%u\n",
                  (unsigned)attempt,
                  (unsigned)DSP_LOAD_MAX_ATTEMPTS);

    sigmaLoadTrackingBegin();

    Serial.println("[LOAD_TUNE] Laduje program ADAU1452_Tuning_IC_1 od poczatku...");
    default_download_TUNING_IC_1();

    if (!gSigmaLoadFailed) {
      if (!setTuningMicMuxDefault()) {
        sigmaLoadRememberFailure(PARAM_TUNING_MIC_MUX_VOL0, 0, "TUNING_POST_LOAD_DEFAULT");
      }
    }

    injectDspLoadTestFailureIfRequested(attempt);

    if (sigmaLoadTrackingEnd("TUNE")) {
      currentDspProgram = DSP_PROGRAM_TUNING;
      autoTuneOnTuningProgramLoaded();
      unmuteAmplifierAfterProgramLoad("LOAD_TUNE complete");

      Serial.printf("[DSP LOAD] TUNE SUCCESS on attempt %u/%u\n",
                    (unsigned)attempt,
                    (unsigned)DSP_LOAD_MAX_ATTEMPTS);
      Serial.println("[LOAD_TUNE] END");
      Serial.println("====================================");
      return true;
    }

    currentDspProgram = DSP_PROGRAM_LOADING;

    if (attempt < DSP_LOAD_MAX_ATTEMPTS) {
      esp32DueLinkSendLoadRetry("TUNE", (uint8_t)(attempt + 1), DSP_LOAD_MAX_ATTEMPTS);
      Serial.printf("[DSP LOAD] TUNE retry -> attempt %u/%u\n",
                    (unsigned)(attempt + 1),
                    (unsigned)DSP_LOAD_MAX_ATTEMPTS);
      delay(DSP_LOAD_RETRY_DELAY_MS);
    }
  }

  currentDspProgram = DSP_PROGRAM_ERROR;
  Serial.println("[DSP LOAD] TUNE FATAL - 3 proby nieudane. RESET CALOSCI wymagany.");
  Serial.println("[LOAD_TUNE] END ERROR");
  Serial.println("====================================");
  return false;
}

// Wywoływane z esp32_due_link.cpp po odebraniu z DUE komendy LOAD_MIKSER / LOAD_MIXER.
bool loadMixerProgramFromDue() {
  Serial.println("====================================");
  Serial.println("[LOAD_MIKSER] START");

  DspProgramMode previousProgram = currentDspProgram;
  muteAmplifierForProgramLoad("LOAD_MIKSER start");

  bool muteOk = true;
  if (previousProgram == DSP_PROGRAM_TUNING) {
    muteOk = muteTuningBeforeMixerLoad();
    if (!muteOk) {
      Serial.println("[LOAD_MIKSER] UWAGA: wyciszenie TUNING zglosilo blad I2C, ale uruchamiam pelna procedure LOAD z retry.");
    }
  }
  else if (previousProgram == DSP_PROGRAM_MIXER) {
    muteOk = muteMixerBeforeTuningLoad();
    if (!muteOk) {
      Serial.println("[LOAD_MIKSER] UWAGA: wyciszenie MIXER zglosilo blad I2C, ale uruchamiam pelna procedure LOAD z retry.");
    }
  }
  else {
    Serial.printf("[LOAD_MIKSER] Poprzedni tryb=%s - nie zapisuje zadnej starej mapy, polegam na sprzetowym MUTE.\n",
                  dspProgramModeName());
  }

  currentDspProgram = DSP_PROGRAM_LOADING;

  for (uint8_t attempt = 1; attempt <= DSP_LOAD_MAX_ATTEMPTS; ++attempt) {
    esp32DueLinkSendLoadAttempt("MIKSER", attempt, DSP_LOAD_MAX_ATTEMPTS);

    Serial.printf("[DSP LOAD] MIKSER attempt %u/%u\n",
                  (unsigned)attempt,
                  (unsigned)DSP_LOAD_MAX_ATTEMPTS);

    sigmaLoadTrackingBegin();

    Serial.println("[LOAD_MIKSER] Laduje program ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1 od poczatku...");
    default_download_IC_1();

    if (!gSigmaLoadFailed) {
      applyMixerPostLoadDefaults();
    }

    injectDspLoadTestFailureIfRequested(attempt);

    if (sigmaLoadTrackingEnd("MIKSER")) {
      currentDspProgram = DSP_PROGRAM_MIXER;
      esp32DueLinkCaptureBtLimiterDefaults();
      esp32DueLinkCaptureLineLimiterDefaults();
      esp32DueLinkCaptureSumLimiterDefaults();
      esp32DueLinkCaptureMicLimiterDefaults();
      unmuteAmplifierAfterProgramLoad("LOAD_MIKSER complete");

      Serial.printf("[DSP LOAD] MIKSER SUCCESS on attempt %u/%u\n",
                    (unsigned)attempt,
                    (unsigned)DSP_LOAD_MAX_ATTEMPTS);
      Serial.println("[LOAD_MIKSER] END");
      Serial.println("====================================");
      return true;
    }

    currentDspProgram = DSP_PROGRAM_LOADING;

    if (attempt < DSP_LOAD_MAX_ATTEMPTS) {
      esp32DueLinkSendLoadRetry("MIKSER", (uint8_t)(attempt + 1), DSP_LOAD_MAX_ATTEMPTS);
      Serial.printf("[DSP LOAD] MIKSER retry -> attempt %u/%u\n",
                    (unsigned)(attempt + 1),
                    (unsigned)DSP_LOAD_MAX_ATTEMPTS);
      delay(DSP_LOAD_RETRY_DELAY_MS);
    }
  }

  currentDspProgram = DSP_PROGRAM_ERROR;
  Serial.println("[DSP LOAD] MIKSER FATAL - 3 proby nieudane. RESET CALOSCI wymagany.");
  Serial.println("[LOAD_MIKSER] END ERROR");
  Serial.println("====================================");
  return false;
}

static String lineBuf;

static void printHelp() {
  Serial.println();
  Serial.println("=== AG-4Mix V40 M2 | ADAU1452 ===");
  Serial.println("H              - pomoc");
  Serial.println("R              - odczyt MASTER/G1/G2/G3 (hex + float)");
  Serial.println("RB             - odczyt CH1/CH2/CH3");
  Serial.println("RBALL          - odczyt wszystkich znanych ReadBack z projektu");
  Serial.println("DUMP <addr>    - odczyt 4 bajtow z dowolnego adresu");
  Serial.println("MONITOR 0      - MUZYKA (domyslnie), bez pomiarow diagnostycznych i logow DUE/DSP");
  Serial.println("MONITOR 1      - DIAGNOSTYKA, logi DUE, VERBOSE 1 i pomiary BT/LINE/SUMA/AUX");
  Serial.println("                 przez 30 s po zmianie limitera BT, LINE lub SUMY");
  Serial.println("VERBOSE 0/1    - szczegoly zapisu DSP OFF/ON w trybie MONITOR 1");
  Serial.println("MONITOR        - pokaz stan monitorowania");
  printMonitorStatus();
  Serial.println("AMP_MUTE       - sprzetowe wyciszenie wzmacniacza przez RESET");
  Serial.println("AMP_UNMUTE     - zwolnienie RESET wzmacniacza");
  Serial.println("AMP_STATE      - pokazuje zadany stan GPIO26 / MUTE");
  Serial.println("BTEST          - test Reference Level: idealna krzywa musi dac blad 0");
  Serial.println("NTEST          - test min. 20 probek + 2 retry + hard limit 120 s");
  Serial.println("OTEST          - test warunkow zakonczenia AutoEQ i consecutive worse");
  Serial.println("CTEST          - test trybow AutoEQ: L->R oraz osobny L+R");
  Serial.printf("M  <dB>        - MASTER (%u)\n", (unsigned)PARAM_MASTER);
  Serial.printf("G1 <dB>        - G1 (%u)\n", (unsigned)PARAM_GAIN_1);
  Serial.printf("G2 <dB>        - G2 (%u)\n", (unsigned)PARAM_GAIN_2);
  Serial.printf("G3 <dB>        - G3 (%u)\n", (unsigned)PARAM_GAIN_3);
  Serial.println("ALL <dB>       - ustawia G1,G2,G3");
  Serial.println("MF <dB>        - MIC FADER");
  Serial.println("BF <dB>        - BT FADER");
  Serial.println("LF <dB>        - LINE FADER");
  Serial.println("AF <dB>        - AUX FADER");
  Serial.println("MICSW 0/1      - MIC switch OFF/ON");
  Serial.println("BTSW 0/1       - BT switch OFF/ON");
  Serial.println("LINESW 0/1     - LINE switch OFF/ON");
  Serial.println("SUMSW 0/1      - SUM switch OFF/ON");
  Serial.println("AUXSW 0/1      - AUX switch OFF/ON");
  Serial.println("SAVE           - zapisuje ostatni stan do NVS");
  Serial.println("STATE          - pokazuje aktualny stan miksera");
  Serial.println();
  Serial.printf("ReadBack CH1=%u  CH2=%u  CH3=%u\n", (unsigned)RB_CH1_ADDR, (unsigned)RB_CH2_ADDR, (unsigned)RB_CH3_ADDR);
  Serial.println();
}

static bool parseTwoTokens(const String& s, String& cmd, String& arg) {
  int sp = s.indexOf(' ');
  if (sp < 0) return false;
  cmd = s.substring(0, sp);
  cmd.trim();
  arg = s.substring(sp + 1);
  arg.trim();
  return arg.length() > 0;
}

static void print3Readbacks() {
  dumpParamFull(RB_CH1_ADDR, "RB_CH1");
  dumpParamFull(RB_CH2_ADDR, "RB_CH2");
  dumpParamFull(RB_CH3_ADDR, "RB_CH3");
}

static void printAllReadbacks() {
  Serial.println("[RB ] Wszystkie znane ReadBack z projektu:");
  for (size_t i = 0; i < sizeof(ALL_RB_ADDRS)/sizeof(ALL_RB_ADDRS[0]); ++i) {
    char label[20];
    snprintf(label, sizeof(label), "RB[%u]", (unsigned)i);
    dumpParamFull(ALL_RB_ADDRS[i], label);
  }
}

static void handleCommand(const String& raw) {
  String s = raw;
  s.trim();
  if (s.length() == 0) return;

  String up = s;
  up.toUpperCase();

  if (up == "H" || up == "HELP" || up == "?") { printHelp(); return; }
  if (up == "MONITOR") { printMonitorStatus(); return; }
  if (up == "R") {
    dumpParamFull(PARAM_MASTER, "MASTER");
    dumpParamFull(PARAM_GAIN_1, "G1");
    dumpParamFull(PARAM_GAIN_2, "G2");
    dumpParamFull(PARAM_GAIN_3, "G3");
    return;
  }
  if (up == "RB") { print3Readbacks(); return; }
  if (up == "RBALL") { printAllReadbacks(); return; }
  if (up == "AMP_MUTE") {
    setAmplifierMuted(true, "manual command AMP_MUTE");
    return;
  }
  if (up == "AMP_UNMUTE") {
    setAmplifierMuted(false, "manual command AMP_UNMUTE");
    return;
  }
  if (up == "AMP_STATE") {
    Serial.printf("[AMP RESET] GPIO%d=%s | zadany stan=%s\n",
                  (int)AMP_MUTE_PIN,
                  digitalRead(AMP_MUTE_PIN) ? "HIGH" : "LOW",
                  gAmpMuted ? "MUTE" : "UNMUTE");
    return;
  }
  if (up == "BTEST") {
    autoTuneRunReferenceSelfTest();
    return;
  }
  if (up == "NTEST") {
    autoTuneRunPointNSelfTest();
    return;
  }
  if (up == "OTEST") {
    autoTuneRunPointOSelfTest();
    return;
  }
  if (up == "CTEST") {
    autoTuneRunPointCSelfTest();
    return;
  }
  if (up == "FTEST") {
    esp32DueLinkRunModeGuardSelfTest();
    return;
  }
  if (up == "KTEST") {
    esp32DueLinkRunPeqParserSelfTest();
    return;
  }
  if (up == "STATE") {
    printCurrentStateSummary("Stan biezacy");
    printMonitorStatus();
    Serial.printf("[STATE] SWITCH: MIC=%d BT=%d LINE=%d AUX=%d SUM=%d | LIMITER: MIC=%d BT=%d LINE=%d SUM=%d\n",
                  gCurrentMicSwitch ? 1 : 0,
                  gCurrentBluetoothSwitch ? 1 : 0,
                  gCurrentLineSwitch ? 1 : 0,
                  gCurrentAuxSwitch ? 1 : 0,
                  gCurrentSumSwitch ? 1 : 0,
                  gCurrentMicLimiter ? 1 : 0,
                  gCurrentBluetoothLimiter ? 1 : 0,
                  gCurrentLineLimiter ? 1 : 0,
                  gCurrentSumLimiter ? 1 : 0);
    return;
  }
  if (up == "SAVE") {
    saveCurrentMixerState();
    if (!gMonitorEnabled) Serial.println("[OK] SAVE");
    return;
  }

  // Test reczny wyjsc TUNING L/R.
  // Dziala tylko wtedy, gdy w ADAU jest zaladowany program TUNING.
  if (up == "TL") {
    if (currentDspProgram != DSP_PROGRAM_TUNING) {
      Serial.println("[TUNING LR] Najpierw zaladuj program TUNING.");
      return;
    }
    tuningOutputLeftOnly();
    return;
  }

  if (up == "TR") {
    if (currentDspProgram != DSP_PROGRAM_TUNING) {
      Serial.println("[TUNING LR] Najpierw zaladuj program TUNING.");
      return;
    }
    tuningOutputRightOnly();
    return;
  }

  if (up == "TLR") {
    if (currentDspProgram != DSP_PROGRAM_TUNING) {
      Serial.println("[TUNING LR] Najpierw zaladuj program TUNING.");
      return;
    }
    tuningOutputBoth();
    return;
  }

  if (up == "TOFF") {
    if (currentDspProgram != DSP_PROGRAM_TUNING) {
      Serial.println("[TUNING LR] Najpierw zaladuj program TUNING.");
      return;
    }
    tuningOutputOff();
    return;
  }

  String cmd, arg;
  if (!parseTwoTokens(up, cmd, arg)) {
    Serial.println("[ERR] Zla komenda. Wpisz H.");
    return;
  }

  if (cmd == "DUMP") {
    uint16_t addr = (uint16_t)arg.toInt();
    dumpParamFull(addr, "DUMP");
    return;
  }

  if (cmd == "MONITOR") {
    if (arg == "0" || arg == "1") {
      setMonitorEnabled(arg == "1");
    } else {
      Serial.println("[ERR] MONITOR 0 lub MONITOR 1. Stan bez zmian.");
    }
    return;
  }

  if (cmd == "VERBOSE") {
    if (arg != "0" && arg != "1") {
      Serial.println("[ERR] VERBOSE 0 lub VERBOSE 1. Stan bez zmian.");
      return;
    }
    if (arg == "1" && !gMonitorEnabled) {
      Serial.println("[CFG] MUZYKA - najpierw wlacz MONITOR 1. Stan bez zmian.");
      return;
    }
    gVerbose = (arg == "1");
    Serial.printf("[CFG] VERBOSE=%s\n", gVerbose ? "ON" : "OFF");
    return;
  }

  float db = arg.toFloat();
  bool ok = false;

  if (cmd == "M") ok = setMasterDbFromDue(db);
  else if (cmd == "G1") ok = setMicGainDbFromDue(db);
  else if (cmd == "G2") ok = writeGainDb(PARAM_GAIN_2, db, "G2");
  else if (cmd == "G3") ok = setLineGainDbFromDue(db);
  else if (cmd == "MF") ok = setMicFaderDbFromDue(db);
  else if (cmd == "BF") ok = setBluetoothFaderDbFromDue(db);
  else if (cmd == "LF") ok = setLineFaderDbFromDue(db);
  else if (cmd == "AF") ok = setAuxFaderDbFromDue(db);
  else if (cmd == "MICSW") ok = setMicSwitchFromDue(arg.toInt() != 0);
  else if (cmd == "BTSW") ok = setBluetoothSwitchFromDue(arg.toInt() != 0);
  else if (cmd == "LINESW") ok = setLineSwitchFromDue(arg.toInt() != 0);
  else if (cmd == "SUMSW") ok = setSumSwitchFromDue(arg.toInt() != 0);
  else if (cmd == "AUXSW") ok = setAuxSwitchFromDue(arg.toInt() != 0);
  else if (cmd == "ALL") {
    bool o1 = writeGainDb(PARAM_GAIN_1, db, "G1");
    bool o2 = writeGainDb(PARAM_GAIN_2, db, "G2");
    bool o3 = setLineGainDbFromDue(db);
    ok = o1 && o2 && o3;
  } else {
    Serial.println("[ERR] Nieznana komenda. Wpisz H.");
    return;
  }

  if (!ok) Serial.println("[ERR] Zapis nie powiodl sie (I2C).");
  else if (!gVerbose) Serial.printf("[OK] %s\n", cmd.c_str());
}

static bool lastCH1 = true;
static bool lastCH1Valid = false;
static bool lastCH2 = true;
static bool lastCH2Valid = false;
static bool lastCH3 = true;
static bool lastCH3Valid = false;

static bool lastTuningMicInside = true;
static bool lastTuningMicInsideValid = false;
static bool lastTuningMicOutside = true;
static bool lastTuningMicOutsideValid = false;

// Stabilizacja UART podczas TUNING:
// TUNEMICIN/TUNEMICOUT wysylamy natychmiast po zmianie stanu
// oraz jako heartbeat co 1000 ms, zamiast co 100 ms bez przerwy.
static uint32_t lastTuningMicInsideTxMs = 0;
static uint32_t lastTuningMicOutsideTxMs = 0;
static const uint32_t TUNING_MIC_STATUS_HEARTBEAT_MS = 1000;

static void pollInputSignalStatus()
{
  uint8_t b[4];

  // =========================================================
  // CH1 = ReadBack4_2
  // 1 -> brak aktywacji koloru
  // 0 -> Gain na zielono
  // =========================================================
  if (!readParam4(RB_CH1_ADDR, b)) {
    Serial.println("[IN ] ReadBack4_2 readParam4 ERROR");
  } else {
    float v = fix824ToFloat(b);
    bool readbackIsOne = (v >= 0.5f);

    if (!lastCH1Valid || readbackIsOne != lastCH1) {
      lastCH1 = readbackIsOne;
      lastCH1Valid = true;
    }

    esp32DueLinkSendSignalMic(readbackIsOne);
  }

  // =========================================================
  // CH2 = ReadBack4
  // 1 -> brak aktywacji koloru
  // 0 -> Gain na zielono
  // =========================================================
  if (!readParam4(RB_CH2_ADDR, b)) {
    Serial.println("[IN ] ReadBack4 readParam4 ERROR");
  } else {
    float v2 = fix824ToFloat(b);
    bool readback2IsOne = (v2 >= 0.5f);

    if (!lastCH2Valid || readback2IsOne != lastCH2) {
      lastCH2 = readback2IsOne;
      lastCH2Valid = true;
    }

    esp32DueLinkSendSignalBt(readback2IsOne);
  }

  // =========================================================
  // CH3 = ReadBack6
  // 1 -> brak aktywacji koloru
  // 0 -> Gain na zielono
  // =========================================================
  if (!readParam4(RB_CH3_ADDR, b)) {
    Serial.println("[IN ] ReadBack6 readParam4 ERROR");
  } else {
    float v3 = fix824ToFloat(b);
    bool readback3IsOne = (v3 >= 0.5f);

    if (!lastCH3Valid || readback3IsOne != lastCH3) {
      lastCH3 = readback3IsOne;
      lastCH3Valid = true;
    }

    esp32DueLinkSendSignalLine(readback3IsOne);
  }
}


static void pollTuningMicSignalStatus()
{
  uint8_t b[4];

  // =========================================================
  // Mic Inside = ReadBack4_2
  // 1 -> brak sygnalu >= -40 dB
  // 0 -> sygnal obecny, przycisk w DUE ma byc zolty
  // =========================================================
  if (!readParam4(RB_TUNING_MIC_INSIDE_ADDR, b)) {
    Serial.println("[TUNING IN] ReadBack4_2 readParam4 ERROR");
  } else {
    float v = fix824ToFloat(b);
    bool readbackIsOne = (v >= 0.5f);

    uint32_t nowMs = millis();
    bool stateChanged = (!lastTuningMicInsideValid || readbackIsOne != lastTuningMicInside);

    if (stateChanged) {
      lastTuningMicInside = readbackIsOne;
      lastTuningMicInsideValid = true;

      if (gMonitorEnabled) {
        Serial.printf("[TUNING IN] ReadBack4_2 / Mic Inside: rb=%d addr=%u (0x%04X) value=%.6f\n",
                      readbackIsOne ? 1 : 0,
                      (unsigned)RB_TUNING_MIC_INSIDE_ADDR,
                      (unsigned)RB_TUNING_MIC_INSIDE_ADDR,
                      v);
      }
    }

    if (stateChanged ||
        (uint32_t)(nowMs - lastTuningMicInsideTxMs) >= TUNING_MIC_STATUS_HEARTBEAT_MS) {
      lastTuningMicInsideTxMs = nowMs;
      esp32DueLinkSendTuningMicInsideReadback(readbackIsOne);
    }
  }

  // =========================================================
  // Mic Outside = ReadBack4
  // 1 -> brak sygnalu >= -40 dB
  // 0 -> sygnal obecny, przycisk w DUE ma byc zolty
  // =========================================================
  if (!readParam4(RB_TUNING_MIC_OUTSIDE_ADDR, b)) {
    Serial.println("[TUNING OUT] ReadBack4 readParam4 ERROR");
  } else {
    float v = fix824ToFloat(b);
    bool readbackIsOne = (v >= 0.5f);

    uint32_t nowMs = millis();
    bool stateChanged = (!lastTuningMicOutsideValid || readbackIsOne != lastTuningMicOutside);

    if (stateChanged) {
      lastTuningMicOutside = readbackIsOne;
      lastTuningMicOutsideValid = true;

      if (gMonitorEnabled) {
        Serial.printf("[TUNING OUT] ReadBack4 / Mic Outside: rb=%d addr=%u (0x%04X) value=%.6f\n",
                      readbackIsOne ? 1 : 0,
                      (unsigned)RB_TUNING_MIC_OUTSIDE_ADDR,
                      (unsigned)RB_TUNING_MIC_OUTSIDE_ADDR,
                      v);
      }
    }

    if (stateChanged ||
        (uint32_t)(nowMs - lastTuningMicOutsideTxMs) >= TUNING_MIC_STATUS_HEARTBEAT_MS) {
      lastTuningMicOutsideTxMs = nowMs;
      esp32DueLinkSendTuningMicOutsideReadback(readbackIsOne);
    }
  }
}

static uint32_t lastRBms = 0;
static const uint32_t RB_POLL_MS = 100;

void setup() {
  // Najpierw wymuszamy sprzetowy MUTE wzmacniacza. Zewnetrzny rezystor
  // 56 kOhm do 3.3 V utrzymuje MUTE takze w czasie resetu/startu ESP32.
  digitalWrite(AMP_MUTE_PIN, HIGH);
  pinMode(AMP_MUTE_PIN, OUTPUT);
  gAmpMuted = true;

  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("[ESP32->ADAU1452] AG-4Mix V40 M2 | MONITOR / SUMA EQ20 / Gain1_14");
  Serial.printf("[AMP RESET] GPIO%d=HIGH -> MUTE od poczatku startu ESP32\n", (int)AMP_MUTE_PIN);
  Serial.printf("[BOOT] Power-up settle: %lu ms\n", (unsigned long)POWERUP_SETTLE_MS);
  delay(POWERUP_SETTLE_MS);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(I2C_HZ);

  Serial.print("[BOOT] Waiting for ADAU I2C ready... ");
  if (!waitForADAUReady(ADAU_READY_TIMEOUT_MS)) {
    Serial.println("TIMEOUT");
    Serial.println("[ERR] ADAU nie odpowiada na I2C. Mimo to uruchamiam 3 pelne proby LOAD.");
  } else {
    Serial.println("OK");
  }

  bool bootLoadOk = loadFirmwareWithRetry();
  if (bootLoadOk) {
    unmuteAmplifierAfterProgramLoad("BOOT MIXER complete");
  } else {
    Serial.println("[BOOT] DSP LOAD FATAL - pozostawiam wzmacniacz w MUTE.");
  }

  // NOWE: start lacza do DUE po UART2
  esp32DueLinkBegin();
  delay(50);
  esp32DueLinkSendReady();
  if (!bootLoadOk) {
    esp32DueLinkSendLoadError("BOOT");
  }
  
  // AUTOTUNE: inicjalizacja modulu AutoTune
  autoTuneInit();
  
  printHelp();
  Serial.println(">>> Gotowe. Komendy: H, R, RB, RBALL, DUMP 596, M -10, G1 -6 ...");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineBuf.length() > 0) {
        handleCommand(lineBuf);
        lineBuf = "";
      }
    } else {
      lineBuf += c;
      if (lineBuf.length() > 200) lineBuf = "";
    }
  }

  // NOWE: obsluga komunikacji z DUE
  esp32DueLinkUpdate();
  l1Poll();

  // AUTOTUNE: cykliczna obsluga modulu AutoTune
  autoTuneUpdate();

  uint32_t now = millis();

  if (now - lastRBms >= RB_POLL_MS) {
    lastRBms = now;

    if (currentDspProgram == DSP_PROGRAM_MIXER) {
      pollInputSignalStatus();
    }
    else if (currentDspProgram == DSP_PROGRAM_TUNING) {
      pollTuningMicSignalStatus();
    }
  }
}
