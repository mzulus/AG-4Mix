#include <Arduino.h>
#include <LCD.h>
#include <SD.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "autoeq_sd_guard.h"
#include "screen_tuning.h"
#include "screen_mikser.h"
#include "screens.h"
#include "joystick.h"
#include "due_esp32_link.h"

extern ER5517Basic ER5517;
extern void setScreen(ScreenID next);

#define Black       0x0000
#define White       0xFFFF
#define FocusColor  0x001F   // niebieski focus
#define Yellow      0xFFE0
#define Green       0x07E0
#define Red         0xF800
#define LightRed    0xFC10
#define Blue        0x001F
#define Magenta     0xF81F
#define Orange      0xFD20
#define Brown       0xA145
#define Cyan        0x07FF
#define Gray        0x7BEF
#define DarkGray    0x39E7

namespace {

struct Rect {
  int x;
  int y;
  int w;
  int h;
};

static inline int rectRight(const Rect& r)  { return r.x + r.w; }
static inline int rectBottom(const Rect& r) { return r.y + r.h; }

static const int SCREEN_W = 1024;
static const int SCREEN_H = 600;

static const Rect OUTER = { 12, 12, SCREEN_W - 24, SCREEN_H - 24 };

// Wszystkie przyciski maja taki sam rozmiar.
static const int BTN_W = 170;
static const int BTN_H = 40;

static const Rect BTN_MIXER       = { 34, 26, BTN_W, BTN_H };
static const Rect BTN_LOAD_TUNE   = { 34, 88, BTN_W, BTN_H };
static const Rect BTN_LOAD_MIKSER = { 34, 138, BTN_W, BTN_H };

static const Rect BTN_MIC_OUTSIDE = { 235, 26, BTN_W, BTN_H };
static const Rect BTN_TUNE        = { 235, 88, BTN_W, BTN_H };
static const Rect BTN_MIC_INSIDE  = { 235, 138, BTN_W, BTN_H };

// Elementy AutoEQ po prawej stronie ekranu.
// Wiekszosc pol jest informacyjna. BOX_STOP przerywa AutoTuning,
// a BOX_LR po LOAD_TUNE i przed Tune wybiera osobny tryb L+R.
static const Rect BOX_L             = { 410,  26,  40, BTN_H };
static const Rect BOX_R             = { 410, 138,  40, BTN_H };

static const Rect BOX_L_TEST        = { 475,  26, 120, BTN_H };
static const Rect BOX_L_ANALYSIS    = { 610,  26, 110, BTN_H };
static const Rect BOX_L_EQ_CALC     = { 735,  26, 150, BTN_H };
static const Rect BOX_L_SAVE        = { 895,  26, 110, BTN_H };

static const Rect BOX_BACKGROUND    = { 415,  88, 170, BTN_H };
static const Rect BOX_STOP          = { 625,  88, 140, BTN_H };
static const Rect BOX_LR            = { 810,  88,  70, BTN_H };
static const Rect BOX_FINISHED      = { 905,  88, 100, BTN_H };

static const Rect BOX_R_TEST        = { 475, 138, 120, BTN_H };
static const Rect BOX_R_ANALYSIS    = { 610, 138, 110, BTN_H };
static const Rect BOX_R_EQ_CALC     = { 735, 138, 150, BTN_H };
static const Rect BOX_R_SAVE        = { 895, 138, 110, BTN_H };

static const int TUNING_SEPARATOR_Y = 192;

// Lewy panel pod przyciskami: komunikaty AutoEQ z ESP32.
// To jest tylko wyswietlanie tekstu. Nie zmienia logiki strojenia.
static const Rect AUTOEQ_LOG_AREA = { 34, 210, 360, 360 };
static const Rect AUTOEQ_LOG_SCROLL = { 382, 214, 8, 352 };
// C3 - podglad zapisanych danych. Przyciski sa tylko warstwa GUI/odczytu SD.
// Nie uruchamiaja strojenia i nie wysylaja nic do ESP32.
static const Rect AUTOEQ_DATA_LR_BTN     = { 286, 496, 92, 30 };
static const Rect AUTOEQ_DATA_LRONLY_BTN = { 286, 534, 92, 30 };

// Prawy obszar wykresow.
// Na tym etapie rysujemy tylko kanal L w gornym wykresie.
// Dolny wykres R jest przygotowany graficznie, ale pozostaje pusty.
static const Rect AUTOEQ_GRAPH_AREA = { 420, 210, 575, 360 };
static const Rect AUTOEQ_GRAPH_L    = { 450, 225, 525, 145 };
static const Rect AUTOEQ_GRAPH_R    = { 450, 405, 525, 145 };

// Okno wyboru charakterystyki docelowej AutoEQ.
// Pokazywane po nacisnieciu Tune, przed wyslaniem TUNE_START do ESP32.
static const Rect CURVE_POPUP           = { 35, 20, 954, 560 };
static const Rect CURVE_BTN_FLAT        = { 55, 45, 445, 150 };
static const Rect CURVE_BTN_LIVE        = { 524, 45, 445, 150 };
static const Rect CURVE_BTN_HOUSE       = { 55, 220, 445, 150 };
static const Rect CURVE_BTN_LIVE_DEEP   = { 524, 220, 445, 150 };
static const Rect CURVE_BTN_HARMAN      = { 55, 395, 445, 150 };
static const Rect CURVE_BTN_SPEECH      = { 524, 395, 445, 150 };

// Drugie okno wyboru: dokladnosc strojenia.
// Pokazywane po wyborze krzywej, jeszcze przed TUNE_START.
static const Rect ACCURACY_POPUP         = { 160, 120, 704, 340 };
static const Rect ACCURACY_BTN_PRECISE   = { 190, 220, 300, 140 };
static const Rect ACCURACY_BTN_COARSE    = { 534, 220, 300, 140 };
static const float AUTOEQ_GRAPH_DB_MIN = -12.0f;
static const float AUTOEQ_GRAPH_DB_MAX =  12.0f;
static const int AUTOEQ_LOG_LINE_H = 18;
static const uint8_t AUTOEQ_LOG_VISIBLE_LINES = 15;
static const uint16_t AUTOEQ_LOG_MAX_LINES = 180;
static const uint8_t AUTOEQ_LOG_TEXT_LEN = 64;
static const uint8_t AUTOEQ_BEST_BAND_MAX_LINES = 24;
static const uint8_t AUTOEQ_FIRST_BAND_MAX_LINES = 24;

// Pliki SD z wynikami strojenia.
// Nazwy sa w formacie 8.3, zeby byly bezpieczne dla biblioteki SD Arduino.
static const uint8_t AUTOEQ_SD_CS_PIN = 5;

// UWAGA:
// Uzywamy nazw bez znaku "/" na poczatku.
// Biblioteka SD Arduino zwykle obsluguje obie formy, ale na niektorych
// konfiguracjach zapis bez "/" jest pewniejszy. EQ20 i DUMP moga nadal
// testowac rowniez wariant z "/" przy odczycie.
static const char* AUTOEQ_SD_L_PATH  = "AE_L.TXT";
static const char* AUTOEQ_SD_R_PATH  = "AE_R.TXT";
static const char* AUTOEQ_SD_LR_PATH = "AE_LR.TXT";
// Pliki finalne po etapie L+R.
// Powstaja z AE_L/AE_R + lekkiej korekty wynikajacej z pomiaru L+R.
static const char* AUTOEQ_SD_L_FINAL_PATH = "AE_LF.TXT";
static const char* AUTOEQ_SD_R_FINAL_PATH = "AE_RF.TXT";

static char gAutoEqLogLines[AUTOEQ_LOG_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint16_t gAutoEqLogCount = 0;
static uint16_t gAutoEqScrollOffset = 0;

// Podsumowanie najlepszego snapshotu przechowujemy osobno.
// Dzieki temu na koncu mozemy wyczyscic lewy panel i pokazac pelne
// podsumowanie pasm, zamiast przewijac wszystkie techniczne logi.
static char gAutoEqBestBandLines[AUTOEQ_BEST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint8_t gAutoEqBestBandCount = 0;

// Pierwszy pomiar pasm przechowujemy osobno.
// Te dane beda pozniej uzyte do wykresu: przed korekcja vs najlepszy wynik.
static char gAutoEqFirstBandLines[AUTOEQ_FIRST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint8_t gAutoEqFirstBandCount = 0;

// Osobne bufory wykresow dla zakonczonych kanalow.
// Dzieki temu po rozpoczeciu R nie tracimy wykresu L,
// a wynik R rysujemy w dolnym oknie, nie na wykresie L.
static char gAutoEqFirstBandLinesL[AUTOEQ_FIRST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint8_t gAutoEqFirstBandCountL = 0;
static char gAutoEqBestBandLinesL[AUTOEQ_BEST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint8_t gAutoEqBestBandCountL = 0;

static char gAutoEqFirstBandLinesR[AUTOEQ_FIRST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint8_t gAutoEqFirstBandCountR = 0;
static char gAutoEqBestBandLinesR[AUTOEQ_BEST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint8_t gAutoEqBestBandCountR = 0;

// Osobne bufory dla trybu LR_ONLY. Wczesniej dane LR byly poprawnie
// odbierane z ESP32, ale nie mialy wlasnego archiwum do rysowania.
static char gAutoEqFirstBandLinesLR[AUTOEQ_FIRST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint8_t gAutoEqFirstBandCountLR = 0;
static char gAutoEqBestBandLinesLR[AUTOEQ_BEST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
static uint8_t gAutoEqBestBandCountLR = 0;

// Predykcja finalnej odpowiedzi po lekkiej korekcie z etapu L+R.
// To sa tylko dane do niebieskiego wykresu w GUI Tuning.
// Nie zmieniaja algorytmu strojenia ani nie sa wysylane do ESP32.
static float gAutoEqFinalErrL[16];
static bool  gAutoEqFinalErrValidL[16];
static float gAutoEqFinalErrR[16];
static bool  gAutoEqFinalErrValidR[16];

// Reference Level z pierwszej analizy STEP5.
// Jest potrzebny, żeby wykres FIRST pokazywał błąd względem wybranej krzywej,
// a nie tylko kształt pomiaru względem średniej.
static float gAutoEqCurrentRefDb = 0.0f;
static bool  gAutoEqCurrentRefValid = false;
static float gAutoEqRefDbL = 0.0f;
static bool  gAutoEqRefValidL = false;
static float gAutoEqRefDbR = 0.0f;
static bool  gAutoEqRefValidR = false;
static float gAutoEqRefDbLR = 0.0f;
static bool  gAutoEqRefValidLR = false;

// Krzywa użyta dla bieżącego strojenia i zarchiwizowana dla wykresów L/R.
// Używamy uint8_t, bo enum TargetCurveProfile jest zdefiniowany niżej.
static uint8_t gAutoEqCurrentCurveIndex = 0;
static uint8_t gAutoEqCurveIndexL = 0;
static uint8_t gAutoEqCurveIndexR = 0;
static uint8_t gAutoEqCurveIndexLR = 0;

// Tryb wykresow AutoEQ:
// false = RESPONSE (domyslny widok operatora): BEFORE / AFTER / TARGET.
//         Wszystkie krzywe sa odniesione do tego samego Reference Level,
//         wiec operator widzi intuicyjnie jak bylo, jaki jest cel i jak jest po korekcji.
// true  = ERROR (widok diagnostyczny): 0 dB = cel, +/-1.3 / +/-2.5 dB.
// Dotkniecie obszaru wykresow przelacza RESPONSE <-> ERROR.
// To jest tylko prezentacja w DUE - dane i matematyka AutoEQ w ESP32 pozostaja bez zmian.
static bool gAutoEqGraphErrorMode = false;

static bool gAutoEqShowFirstBandMeasure = false;
static char gAutoEqCurrentChannel[6] = "";

struct AutoEqChannelStats {
  bool valid;
  char avgBefore[12];
  char maxBefore[12];
  char avgAfter[12];
  char maxAfter[12];
  char improvement[12];
  char rollbacks[8];
  char bestIter[8];
  char eqSteps[8];
};

static AutoEqChannelStats gAutoEqStatsL  = { false, "", "", "", "", "", "", "", "" };
static AutoEqChannelStats gAutoEqStatsR  = { false, "", "", "", "", "", "", "", "" };
static AutoEqChannelStats gAutoEqStatsLR = { false, "", "", "", "", "", "", "", "" };

// Opóźniony zapis po SUMMARY.
// ESP32 potrafi wysłać SUMMARY zanim dolecą wszystkie BESTBAND.
// Nie zmienia to logiki strojenia - tylko czekamy chwilę z zapisem na SD.
static bool gAutoEqSavePending = false;
static unsigned long gAutoEqSavePendingStartMs = 0;
static char gAutoEqPendingSummaryLine[160] = "";
// BEST_ITER przychodzi w ramce BEST,L,ITER=... przed SUMMARY.
// SUMMARY nie zawsze zawiera BEST_ITER, dlatego przechowujemy go osobno
// i dopisujemy do pliku AE_L/AE_R/AE_LR.TXT.
static char gAutoEqBestIterValue[8] = "";
// Zapis SD po SUMMARY wykonujemy dopiero, gdy dolecą kompletne dane.
// Nie zapisujemy niepełnego wyniku, bo potem EQ20 wczytuje tylko część suwaków.
static const unsigned long AUTOEQ_SD_SAVE_DELAY_MS = 3500UL;
static const unsigned long AUTOEQ_SD_SAVE_MAX_WAIT_MS = 9000UL;
// FIRST jest potrzebny do wykresu, ale nie moze blokowac zapisu EQ.
// W praktyce DUE czasem zbiera tylko czesc linii FIRST, mimo ze BEST/EQ jest kompletny.
// Dlatego komplet do zapisu SD oceniamy po BEST, bo z BEST powstaje sekcja [EQ] dla EQ20.
static const uint8_t AUTOEQ_SD_MIN_FIRST_LINES = 1;
static uint8_t gAutoEqExpectedBestBands = 0; // Ustalane dopiero po wyborze mikrofonu.
static uint32_t gAutoEqSdSession = 1;
static bool gAutoEqSdSessionReady = false;
static bool gAutoEqSavedLThisSession = false;
static bool gAutoEqSavedRThisSession = false;

// Stany graficzne pol/pól AutoEQ w GUI Tune.
// To jest tylko warstwa prezentacji. Nie wysyla komend do ESP32
// i nie zmienia logiki strojenia, zapisu SD, joysticka ani dotyku.
enum AutoEqGuiState {
  AE_GUI_IDLE,
  AE_GUI_WORKING,
  AE_GUI_DONE,
  AE_GUI_ERROR,
  AE_GUI_FINAL
};

static AutoEqGuiState gNoiseButtonState = AE_GUI_IDLE;
static AutoEqGuiState gLButtonState = AE_GUI_IDLE;
static AutoEqGuiState gLTestButtonState = AE_GUI_IDLE;
static AutoEqGuiState gLAnalysisButtonState = AE_GUI_IDLE;
static AutoEqGuiState gLEqCalcButtonState = AE_GUI_IDLE;
static AutoEqGuiState gLSaveButtonState = AE_GUI_IDLE;
static AutoEqGuiState gRButtonState = AE_GUI_IDLE;
static AutoEqGuiState gRTestButtonState = AE_GUI_IDLE;
static AutoEqGuiState gRAnalysisButtonState = AE_GUI_IDLE;
static AutoEqGuiState gREqCalcButtonState = AE_GUI_IDLE;
static AutoEqGuiState gRSaveButtonState = AE_GUI_IDLE;
static AutoEqGuiState gLrButtonState = AE_GUI_IDLE;
// Punkt C: wybor trybu L+R przed startem Tune.
// false = osobno L -> R; true = od razu L+R.
static bool gLrOnlyModeSelected = false;
// Tryb zatrzasniety w chwili START; nie zmienia sie do konca zapisu tej sesji.
static bool gAutoEqSessionLrOnly = false;
// C3: tryb danych aktualnie wyswietlanych. Jest niezalezny od trybu sesji,
// dzieki czemu podglad SD nie moze zmienic sposobu zapisu ani przebiegu AutoEQ.
static bool gAutoEqDisplayLrOnly = false;
static AutoEqGuiState gFinishedButtonState = AE_GUI_IDLE;
static AutoEqGuiState gStopButtonState = AE_GUI_IDLE;

// Chwilowe potwierdzenie rollbacku na przycisku STOP.
// Nie zmienia stanu STOP i nie wysyla zadnych komend do ESP32.
static bool gRollbackStopFlashActive = false;
static unsigned long gRollbackStopFlashUntilMs = 0;
static const unsigned long ROLLBACK_STOP_FLASH_MS = 2000UL;

static void drawTuningButtons();
static void updateFocus();
static void drawStopButton();
static void drawLrButton();
static void drawLrTestSignalButtons();
static void drawLrAnalysisButtons();
static void drawLrEqCalcButtons();
static void drawLrOnlyProcessRows();
static void drawAutoEqStatusLayout();
static void drawAutoEqDataButtons();

enum TuningFocus {
  FOCUS_MIXER,
  FOCUS_LOAD_TUNE,
  FOCUS_LOAD_MIKSER,
  FOCUS_TUNE,
  FOCUS_MIC_OUTSIDE,
  FOCUS_MIC_INSIDE,
  FOCUS_AUTOEQ_SCROLL,
  FOCUS_STOP,
  FOCUS_LR,
  FOCUS_DATA_LR,
  FOCUS_DATA_LRONLY
};

enum TuneLoadState {
  TUNE_NOT_LOADED,
  TUNE_LOADING,
  TUNE_LOADED
};

enum MixerLoadState {
  MIKSER_NOT_LOADED,
  MIKSER_LOADING,
  MIKSER_LOADED
};

enum SelectedMic {
  MIC_NONE,
  MIC_OUTSIDE,
  MIC_INSIDE
};


enum TargetCurveProfile {
  TARGET_CURVE_FLAT = 0,
  TARGET_CURVE_LIVE_PA,
  TARGET_CURVE_HOUSE,
  TARGET_CURVE_LIVE_PA_DEEP,
  TARGET_CURVE_HARMAN,
  TARGET_CURVE_SPEECH,
  TARGET_CURVE_COUNT
};

static bool gTargetCurveDialogVisible = false;
static TargetCurveProfile gSelectedTargetCurve = TARGET_CURVE_FLAT;
static uint8_t gTargetCurveFocusIndex = 0;

enum TuneAccuracyMode {
  TUNE_ACCURACY_PRECISE = 0,
  TUNE_ACCURACY_COARSE,
  TUNE_ACCURACY_COUNT
};

static bool gTuneAccuracyDialogVisible = false;
static TuneAccuracyMode gSelectedTuneAccuracy = TUNE_ACCURACY_PRECISE;
static uint8_t gTuneAccuracyFocusIndex = 0;

static const float* targetCurvePreviewValues(uint8_t index);

static TuningFocus gFocus = FOCUS_MIXER;
static TuneLoadState gTuneLoadState = TUNE_NOT_LOADED;
static MixerLoadState gMixerLoadState = MIKSER_NOT_LOADED;

// Po 3 nieudanych probach LOAD nie pozwalamy GUI udawac, ze DSP jest gotowy.
// Stan znika dopiero po pelnym resecie DUE albo po prawidlowym LOADED.
static bool gDspLoadFatal = false;

static bool gTuneStarted = false;
static bool gMicButtonsVisible = false;
static bool gMicOutsideReadbackIsOne = true;  // ReadBack4: 1 = brak sygnalu, 0 = sygnal >= -40 dB
static bool gMicInsideReadbackIsOne  = true;  // ReadBack4_2: 1 = brak sygnalu, 0 = sygnal >= -40 dB
static SelectedMic gSelectedMic = MIC_NONE;
static SelectedMic gAutoEqSdMic = MIC_NONE; // Ostatni wybor wyslany do ESP32, niezalezny od readback GUI.

static bool gAutoMicSelectActive = false;
static uint32_t gAutoMicSelectStartMs = 0;
static const uint32_t AUTO_MIC_SELECT_DELAY_MS = 5000UL;

static bool isTuneVisible()
{
  return gTuneLoadState == TUNE_LOADED;
}

// Prawy blok statusu AutoEQ (L/R, Test Signal, Background Noise itd.)
// ma byc widoczny dopiero po POTWIERDZONYM zaladowaniu programu Tuning do ADAU1452.
// Samo nacisniecie Load Tune / stan TUNE_LOADING nie wystarcza.
static bool isAutoEqStatusVisible()
{
  return gTuneLoadState == TUNE_LOADED;
}

static bool isMixerButtonActive()
{
  if (gDspLoadFatal) return false;

  // Przycisk Mikser jest aktywny tylko na starcie albo po potwierdzeniu
  // z ESP32, ze program Mikser zostal ponownie zaladowany do ADAU1452.
  if (gMixerLoadState == MIKSER_LOADED) return true;

  // Stan poczatkowy: przy starcie zakladamy, ze w ADAU jest zaladowany Mikser.
  if (gTuneLoadState == TUNE_NOT_LOADED && gMixerLoadState == MIKSER_NOT_LOADED) return true;

  // Po nacisnieciu Load Tune, podczas pracy programu Tuning i podczas
  // ladowania Miksera przycisk Mikser ma byc nieaktywny.
  return false;
}

static bool isLoadMikserButtonActive()
{
  if (gDspLoadFatal) return false;

  // Load Mikser ma byc zablokowany podczas trwajacego procesu Tune.
  // Odblokowujemy go dopiero po pelnym zakonczeniu AutoEQ albo po STOP.
  // To jest tylko blokada GUI DUE - nie zmienia logiki ESP32/AutoEQ.
  if (gTuneStarted) return false;

  return true;
}

static bool isLrModeToggleAvailable()
{
  // L+R jest wyborem trybu tylko po poprawnym LOAD_TUNE i przed startem AutoEQ.
  if (gDspLoadFatal) return false;
  if (gTuneLoadState != TUNE_LOADED) return false;
  if (gTuneStarted) return false;
  if (gTargetCurveDialogVisible) return false;
  if (gTuneAccuracyDialogVisible) return false;
  return true;
}

static bool pointInRect(int x, int y, const Rect& r)
{
  return (x >= r.x && x <= rectRight(r) && y >= r.y && y <= rectBottom(r));
}

static void sendCommandToESP32(const char* payload)
{
  if (payload == nullptr) return;

  // Krytyczne komendy startu AutoEQ i wyboru mikrofonu maja teraz
  // potwierdzenie ACK + automatyczny retry w due_esp32_link.cpp.
  if (strncmp(payload, "TUNE_START", 10) == 0) {
    if (!dueEsp32LinkSendCriticalTuneCommand(payload, "START")) {
      Serial.println("[TUNING -> ESP32] TUNE_START nie wyslany - kanal krytyczny BUSY");
    }
    Serial.print("[TUNING -> ESP32] ");
    Serial.println(payload);
    return;
  }

  if (strcmp(payload, "MIC_OUTSIDE") == 0) {
    if (!dueEsp32LinkSendCriticalTuneCommand(payload, "MIC_OUTSIDE")) {
      Serial.println("[TUNING -> ESP32] MIC_OUTSIDE nie wyslany - kanal krytyczny BUSY");
    }
    Serial.print("[TUNING -> ESP32] ");
    Serial.println(payload);
    return;
  }

  if (strcmp(payload, "MIC_INSIDE") == 0) {
    if (!dueEsp32LinkSendCriticalTuneCommand(payload, "MIC_INSIDE")) {
      Serial.println("[TUNING -> ESP32] MIC_INSIDE nie wyslany - kanal krytyczny BUSY");
    }
    Serial.print("[TUNING -> ESP32] ");
    Serial.println(payload);
    return;
  }

  // Pozostale komendy zachowuja dotychczasowa lekka ramke bez ACK.
  Serial2.write((uint8_t)0x02);
  Serial2.write('T');
  Serial2.print(payload);
  Serial2.write((uint8_t)0x03);

  Serial.print("[TUNING -> ESP32] ");
  Serial.println(payload);
}

static void drawRectLinesColor(int x1, int y1, int x2, int y2, uint16_t color)
{
  ER5517.Foreground_color_65k(color);

  ER5517.Line_Start_XY(x1, y1);
  ER5517.Line_End_XY(x2, y1);
  ER5517.Start_Line();

  ER5517.Line_Start_XY(x2, y1);
  ER5517.Line_End_XY(x2, y2);
  ER5517.Start_Line();

  ER5517.Line_Start_XY(x2, y2);
  ER5517.Line_End_XY(x1, y2);
  ER5517.Start_Line();

  ER5517.Line_Start_XY(x1, y2);
  ER5517.Line_End_XY(x1, y1);
  ER5517.Start_Line();
}

static void drawLineColor(int x1, int y1, int x2, int y2, uint16_t color)
{
  ER5517.Foreground_color_65k(color);
  ER5517.Line_Start_XY(x1, y1);
  ER5517.Line_End_XY(x2, y2);
  ER5517.Start_Line();
}

static void drawRectLines(const Rect& r)
{
  drawRectLinesColor(r.x, r.y, rectRight(r), rectBottom(r), White);
}

static void fillRectArea(const Rect& r, uint16_t color)
{
  ER5517.DrawSquare_Fill(r.x, r.y, rectRight(r), rectBottom(r), color);
}

static void drawTextColor(int x, int y, const char* text, uint16_t color)
{
  ER5517.Foreground_color_65k(color);
  ER5517.Background_color_65k(Black);
  ER5517.Goto_Text_XY(x, y);
  ER5517.Show_String((char*)text);
}

static void drawTextColorBg(int x, int y, const char* text, uint16_t color, uint16_t bgColor)
{
  ER5517.Foreground_color_65k(color);
  ER5517.Background_color_65k(bgColor);
  ER5517.Goto_Text_XY(x, y);
  ER5517.Show_String((char*)text);
  ER5517.Background_color_65k(Black);
}

static void drawText(int x, int y, const char* text)
{
  drawTextColor(x, y, text, White);
}

static bool autoEqLineShowsInvalidMinus120Db(const char* line)
{
  if (line == nullptr) return false;

  // Kolorujemy na czerwono tylko linie pasm, w ktorych pomiar dB jest praktycznie
  // martwy. Typowe formaty w tym panelu:
  //   R 100Hz WORK -120.00dB
  //   100Hz M=-120.00 E=... G=...
  if (strstr(line, "Hz") == nullptr) return false;

  return (strstr(line, "-120.00") != nullptr ||
          strstr(line, "-120.0")  != nullptr ||
          strstr(line, "-120dB")  != nullptr ||
          strstr(line, "-120 dB") != nullptr);
}

static void clearAutoEqLogBuffer()
{
  gAutoEqLogCount = 0;
  gAutoEqScrollOffset = 0;

  for (uint16_t i = 0; i < AUTOEQ_LOG_MAX_LINES; i++) {
    gAutoEqLogLines[i][0] = '\0';
  }
}

static void clearAutoEqBestBandBuffer()
{
  gAutoEqBestBandCount = 0;
  gAutoEqBestIterValue[0] = '\0';

  for (uint8_t i = 0; i < AUTOEQ_BEST_BAND_MAX_LINES; i++) {
    gAutoEqBestBandLines[i][0] = '\0';
  }
}

static void clearAutoEqFirstBandBuffer()
{
  gAutoEqFirstBandCount = 0;

  for (uint8_t i = 0; i < AUTOEQ_FIRST_BAND_MAX_LINES; i++) {
    gAutoEqFirstBandLines[i][0] = '\0';
  }
}

static void clearAutoEqGraphArchives()
{
  gAutoEqFirstBandCountL = 0;
  gAutoEqBestBandCountL = 0;
  gAutoEqFirstBandCountR = 0;
  gAutoEqBestBandCountR = 0;
  gAutoEqFirstBandCountLR = 0;
  gAutoEqBestBandCountLR = 0;

  for (uint8_t i = 0; i < AUTOEQ_FIRST_BAND_MAX_LINES; i++) {
    gAutoEqFirstBandLinesL[i][0] = '\0';
    gAutoEqFirstBandLinesR[i][0] = '\0';
    gAutoEqFirstBandLinesLR[i][0] = '\0';
  }
  for (uint8_t i = 0; i < AUTOEQ_BEST_BAND_MAX_LINES; i++) {
    gAutoEqBestBandLinesL[i][0] = '\0';
    gAutoEqBestBandLinesR[i][0] = '\0';
    gAutoEqBestBandLinesLR[i][0] = '\0';
  }

  for (uint8_t i = 0; i < 16; i++) {
    gAutoEqFinalErrL[i] = 0.0f;
    gAutoEqFinalErrR[i] = 0.0f;
    gAutoEqFinalErrValidL[i] = false;
    gAutoEqFinalErrValidR[i] = false;
  }

  gAutoEqCurrentRefDb = 0.0f;
  gAutoEqCurrentRefValid = false;
  gAutoEqRefDbL = 0.0f;
  gAutoEqRefDbR = 0.0f;
  gAutoEqRefDbLR = 0.0f;
  gAutoEqRefValidL = false;
  gAutoEqRefValidR = false;
  gAutoEqRefValidLR = false;
  gAutoEqCurrentCurveIndex = (uint8_t)gSelectedTargetCurve;
  gAutoEqCurveIndexL = (uint8_t)gSelectedTargetCurve;
  gAutoEqCurveIndexR = (uint8_t)gSelectedTargetCurve;
  gAutoEqCurveIndexLR = (uint8_t)gSelectedTargetCurve;
}

static bool autoEqEnsureSdReady(const char* context)
{
  Serial.print("[AE SD] SD.begin CS=");
  Serial.print(AUTOEQ_SD_CS_PIN);
  Serial.print(" context=");
  Serial.println(context ? context : "?");

  if (!SD.begin(AUTOEQ_SD_CS_PIN)) {
    Serial.println("[AE SD] ERROR: SD.begin failed");
    return false;
  }

  Serial.println("[AE SD] SD.begin OK");
  return true;
}

static bool autoEqEnsureSaveSession()
{
  if (!autoEqEnsureSdReady("guarded AutoEQ save")) return false;
  if (gAutoEqSdSessionReady) return true;
  uint32_t latest = 0;
  const char* paths[5] = {AUTOEQ_SD_L_PATH,AUTOEQ_SD_R_PATH,AUTOEQ_SD_LR_PATH,
                         AUTOEQ_SD_L_FINAL_PATH,AUTOEQ_SD_R_FINAL_PATH};
  for (uint8_t i=0;i<5;++i) {
    AutoEqSdData data;
    if (aeSdReadResult(paths[i],data) && data.session>latest) latest=data.session;
  }
  gAutoEqSdSession = latest + 1;
  if (!gAutoEqSdSession) gAutoEqSdSession = 1;
  gAutoEqSdSessionReady = true;
  return true;
}

static void autoEqDeleteSdResultsForNewTune()
{
  // Zachowujemy poprzednie poprawne pliki do zweryfikowanej zamiany.
  // Osobne SESSION zapobiega polaczeniu nowego L ze starym R.
  gAutoEqSavedLThisSession = gAutoEqSavedRThisSession = false;
  gAutoEqSdSessionReady = false;
  gAutoEqExpectedBestBands = 0; // START poprzedza wybor mikrofonu.
  gAutoEqSdMic = MIC_NONE;
  autoEqEnsureSaveSession(); // Po bledzie SD ponowimy przy zapisie, bez zmiany zakresu.
  Serial.println("[Q SD] poprzednie wyniki zachowane; nowa sesja zapisu");
}

// Zakres zatrzaskujemy po wyborze mikrofonu, gdy ESP32 rozpoczyna pomiar.
// Ten sam zakres obowiazuje L i R; pozniejsze readbacki GUI go nie zmieniaja.
static void autoEqLatchExpectedBestBands()
{
  if (gAutoEqExpectedBestBands != 0 || gAutoEqSdMic == MIC_NONE) return;
  gAutoEqExpectedBestBands = (gAutoEqSdMic == MIC_OUTSIDE &&
                             gSelectedTargetCurve == TARGET_CURVE_FLAT) ? 18 : 16;
}

static uint16_t autoEqMaxScrollOffset()
{
  if (gAutoEqLogCount <= AUTOEQ_LOG_VISIBLE_LINES) return 0;
  return (uint16_t)(gAutoEqLogCount - AUTOEQ_LOG_VISIBLE_LINES);
}

static void autoEqClampScrollOffset()
{
  uint16_t maxOffset = autoEqMaxScrollOffset();
  if (gAutoEqScrollOffset > maxOffset) {
    gAutoEqScrollOffset = maxOffset;
  }
}

static void drawAutoEqScrollbar()
{
  fillRectArea(AUTOEQ_LOG_SCROLL, DarkGray);

  // Focus suwaka: tylko ramka graficzna, bez wpływu na logikę AutoEQ.
  if (gFocus == FOCUS_AUTOEQ_SCROLL) {
    drawRectLinesColor(AUTOEQ_LOG_SCROLL.x - 2,
                       AUTOEQ_LOG_SCROLL.y - 2,
                       rectRight(AUTOEQ_LOG_SCROLL) + 2,
                       rectBottom(AUTOEQ_LOG_SCROLL) + 2,
                       FocusColor);
  }
  else {
    drawRectLinesColor(AUTOEQ_LOG_SCROLL.x - 2,
                       AUTOEQ_LOG_SCROLL.y - 2,
                       rectRight(AUTOEQ_LOG_SCROLL) + 2,
                       rectBottom(AUTOEQ_LOG_SCROLL) + 2,
                       Black);
  }

  if (gAutoEqLogCount <= AUTOEQ_LOG_VISIBLE_LINES) {
    return;
  }

  uint16_t maxOffset = autoEqMaxScrollOffset();
  int trackH = AUTOEQ_LOG_SCROLL.h;
  int thumbH = (trackH * AUTOEQ_LOG_VISIBLE_LINES) / gAutoEqLogCount;
  if (thumbH < 28) thumbH = 28;
  if (thumbH > trackH) thumbH = trackH;

  int freeH = trackH - thumbH;
  int thumbY = AUTOEQ_LOG_SCROLL.y;

  if (maxOffset > 0) {
    thumbY = AUTOEQ_LOG_SCROLL.y + ((long)freeH * gAutoEqScrollOffset) / maxOffset;
  }

  Rect thumb = { AUTOEQ_LOG_SCROLL.x, thumbY, AUTOEQ_LOG_SCROLL.w, thumbH };
  fillRectArea(thumb, White);
}

static void drawAutoEqLogPanel()
{
  // Czyścimy tylko lewy obszar tekstowy.
  // Nie rysujemy dodatkowej ramki wewnętrznej, bo zabiera miejsce.
  fillRectArea(AUTOEQ_LOG_AREA, Black);

  autoEqClampScrollOffset();

  for (uint8_t row = 0; row < AUTOEQ_LOG_VISIBLE_LINES; row++) {
    uint16_t idx = gAutoEqScrollOffset + row;
    if (idx >= gAutoEqLogCount) break;

    int y = AUTOEQ_LOG_AREA.y + 4 + (int)row * AUTOEQ_LOG_LINE_H;

    if (y + AUTOEQ_LOG_LINE_H > rectBottom(AUTOEQ_LOG_AREA) - 2) {
      break;
    }

    uint16_t lineColor = White;
    if (autoEqLineShowsInvalidMinus120Db(gAutoEqLogLines[idx]) ||
        strstr(gAutoEqLogLines[idx], "BLAD DSP") != nullptr ||
        strstr(gAutoEqLogLines[idx], "RESET CALOSCI") != nullptr) {
      lineColor = Red;
    }
    else if (strstr(gAutoEqLogLines[idx], "Ponawiam") != nullptr) {
      lineColor = Yellow;
    }

    drawTextColor(AUTOEQ_LOG_AREA.x + 4, y, gAutoEqLogLines[idx], lineColor);
  }

  drawAutoEqScrollbar();
  drawAutoEqDataButtons();
}



static bool autoEqGraphSplitFirstBandLine(const char* src,
                                          char* band, size_t bandLen,
                                          char* meas, size_t measLen)
{
  if (src == nullptr) return false;

  const char* mPtr = strstr(src, " M=");
  if (mPtr == nullptr) return false;

  size_t n = (size_t)(mPtr - src);
  if (n >= bandLen) n = bandLen - 1;
  strncpy(band, src, n);
  band[n] = '\0';

  strncpy(meas, mPtr + 3, measLen - 1);
  meas[measLen - 1] = '\0';

  return true;
}

static bool autoEqGraphSplitBestBandLine(const char* src,
                                         char* band, size_t bandLen,
                                         char* meas, size_t measLen,
                                         char* err,  size_t errLen,
                                         char* gain, size_t gainLen)
{
  if (src == nullptr) return false;

  const char* mPtr = strstr(src, " M=");
  const char* ePtr = strstr(src, " E=");
  const char* gPtr = strstr(src, " G=");

  if (mPtr == nullptr || ePtr == nullptr || gPtr == nullptr) return false;

  size_t n = (size_t)(mPtr - src);
  if (n >= bandLen) n = bandLen - 1;
  strncpy(band, src, n);
  band[n] = '\0';

  const char* mVal = mPtr + 3;
  const char* eVal = ePtr + 3;
  const char* gVal = gPtr + 3;

  n = (size_t)(ePtr - mVal);
  if (n >= measLen) n = measLen - 1;
  strncpy(meas, mVal, n);
  meas[n] = '\0';

  n = (size_t)(gPtr - eVal);
  if (n >= errLen) n = errLen - 1;
  strncpy(err, eVal, n);
  err[n] = '\0';

  strncpy(gain, gVal, gainLen - 1);
  gain[gainLen - 1] = '\0';

  return true;
}

static int autoEqParseBandHz(const char* band)
{
  if (band == nullptr) return 0;
  return atoi(band);
}

static int8_t autoEqHzToWorkIndex(int hz)
{
  static const int workHz[16] = {
    100, 135, 185, 250, 340, 450, 630, 860,
    1200, 1600, 2200, 3000, 4000, 5500, 7400, 10000
  };

  for (uint8_t i = 0; i < 16; i++) {
    if (hz == workHz[i]) return (int8_t)i;
  }

  return -1;
}

static int autoEqWorkHzByIndex(uint8_t index)
{
  static const int workHz[16] = {
    100, 135, 185, 250, 340, 450, 630, 860,
    1200, 1600, 2200, 3000, 4000, 5500, 7400, 10000
  };

  if (index >= 16) return 0;
  return workHz[index];
}

static bool autoEqFindFirstMeasurementInBuffer(int hz,
                                                char firstLines[][AUTOEQ_LOG_TEXT_LEN],
                                                uint8_t firstCount,
                                                float& measDb)
{
  for (uint8_t i = 0; i < firstCount; i++) {
    char band[12], meas[12];
    if (!autoEqGraphSplitFirstBandLine(firstLines[i],
                                       band, sizeof(band),
                                       meas, sizeof(meas))) {
      continue;
    }

    if (autoEqParseBandHz(band) != hz) continue;

    measDb = (float)atof(meas);
    return true;
  }

  return false;
}

static float autoEqTargetCurveOffsetByWorkIndex(uint8_t curveIndex, uint8_t workIndex)
{
  if (workIndex >= 16) return 0.0f;
  const float* values = targetCurvePreviewValues(curveIndex);
  if (values == nullptr) return 0.0f;
  return values[workIndex];
}

static void autoEqDrawInvalidBandMarker(const Rect& g, int x)
{
  int y = rectBottom(g) - 7;
  drawLineColor(x - 4, y - 4, x + 4, y + 4, Red);
  drawLineColor(x - 4, y + 4, x + 4, y - 4, Red);
}

static void autoEqDrawSmoothCurveRange(int* x, int* y, uint8_t start, uint8_t end, uint16_t color)
{
  if (end <= start) return;

  for (uint8_t i = start; i < end; i++) {
    int x0 = (i == start) ? x[i] : x[i - 1];
    int y0 = (i == start) ? y[i] : y[i - 1];
    int x1 = x[i];
    int y1 = y[i];
    int x2 = x[i + 1];
    int y2 = y[i + 1];
    int x3 = (i + 2 > end) ? x[i + 1] : x[i + 2];
    int y3 = (i + 2 > end) ? y[i + 1] : y[i + 2];

    int lastX = x1;
    int lastY = y1;

    // Catmull-Rom jako kilka malych odcinkow.
    // Przywrocony lagodny wyglad wykresow BAND i ERR, ale z zachowaniem przerw
    // przy pasmach niewiarygodnych / SKIP.
    for (uint8_t step = 1; step <= 6; step++) {
      float t = step / 6.0f;
      float t2 = t * t;
      float t3 = t2 * t;

      float fx = 0.5f * ((2.0f * x1) + (-x0 + x2) * t +
                         (2.0f * x0 - 5.0f * x1 + 4.0f * x2 - x3) * t2 +
                         (-x0 + 3.0f * x1 - 3.0f * x2 + x3) * t3);
      float fy = 0.5f * ((2.0f * y1) + (-y0 + y2) * t +
                         (2.0f * y0 - 5.0f * y1 + 4.0f * y2 - y3) * t2 +
                         (-y0 + 3.0f * y1 - 3.0f * y2 + y3) * t3);

      int nx = (int)(fx + 0.5f);
      int ny = (int)(fy + 0.5f);
      drawLineColor(lastX, lastY, nx, ny, color);
      lastX = nx;
      lastY = ny;
    }
  }
}

static void autoEqDrawCurveSegments(const Rect& g, int* x, int* y, bool* valid, uint8_t count, uint16_t color)
{
  if (count < 2) return;

  uint8_t i = 0;
  while (i < count) {
    while (i < count && !valid[i]) i++;
    if (i >= count) break;

    uint8_t start = i;
    while (i < count && valid[i]) i++;
    uint8_t end = i - 1;

    if (end > start) {
      autoEqDrawSmoothCurveRange(x, y, start, end, color);
    }
  }

  // Male punkty poprawiaja czytelnosc przy pominietych pasmach.
  for (uint8_t p = 0; p < count; p++) {
    if (!valid[p]) continue;
    drawLineColor(x[p] - 1, y[p], x[p] + 1, y[p], color);
    drawLineColor(x[p], y[p] - 1, x[p], y[p] + 1, color);
  }
}

static bool autoEqFindBestMeasurementAndErrorInBuffer(int hz,
                                                     char lines[][AUTOEQ_LOG_TEXT_LEN],
                                                     uint8_t lineCount,
                                                     float& measDb,
                                                     float& errDb)
{
  for (uint8_t i = 0; i < lineCount; i++) {
    char band[12], meas[12], err[12], gain[12];
    if (autoEqGraphSplitBestBandLine(lines[i],
                                band, sizeof(band),
                                meas, sizeof(meas),
                                err, sizeof(err),
                                gain, sizeof(gain))) {
      if (autoEqParseBandHz(band) == hz) {
        measDb = (float)atof(meas);
        errDb = (float)atof(err);
        return true;
      }
    }
  }
  return false;
}

static int autoEqGraphY(const Rect& g, float db)
{
  if (db < AUTOEQ_GRAPH_DB_MIN) db = AUTOEQ_GRAPH_DB_MIN;
  if (db > AUTOEQ_GRAPH_DB_MAX) db = AUTOEQ_GRAPH_DB_MAX;

  float norm = (db - AUTOEQ_GRAPH_DB_MIN) / (AUTOEQ_GRAPH_DB_MAX - AUTOEQ_GRAPH_DB_MIN);
  return rectBottom(g) - (int)(norm * (float)g.h + 0.5f);
}

static int autoEqGraphX(const Rect& g, uint8_t index, uint8_t count)
{
  if (count <= 1) return g.x;
  return g.x + (int)(((long)index * g.w) / (count - 1));
}

static void drawAutoEqGraphFrameMode(const Rect& g, const char* label, bool errorMode)
{
  fillRectArea(g, Black);
  drawRectLinesColor(g.x, g.y, rectRight(g), rectBottom(g), Gray);

  for (int i = 0; i <= 4; i++) {
    int y = g.y + (g.h * i) / 4;
    uint16_t c = (!errorMode && i == 2) ? White : DarkGray;
    drawLineColor(g.x, y, rectRight(g), y, c);
  }

  // Kilka pionowych linii pomocniczych po osi czestotliwosci.
  for (int i = 1; i < 8; i++) {
    int x = g.x + (g.w * i) / 8;
    drawLineColor(x, g.y, x, rectBottom(g), DarkGray);
  }

  drawTextColor(g.x - 34, g.y + 4, label, White);

  if (errorMode) {
    // Widok diagnostyczny ERROR.
    // 0 dB = idealnie w target, +/-1.3 dB = bardzo dobrze, +/-2.5 dB = granica OK.
    int y0 = autoEqGraphY(g, 0.0f);
    int yp13 = autoEqGraphY(g, +1.3f);
    int ym13 = autoEqGraphY(g, -1.3f);
    int yp25 = autoEqGraphY(g, +2.5f);
    int ym25 = autoEqGraphY(g, -2.5f);

    drawLineColor(g.x, yp25, rectRight(g), yp25, Orange);
    drawLineColor(g.x, ym25, rectRight(g), ym25, Orange);
    drawLineColor(g.x, yp13, rectRight(g), yp13, Yellow);
    drawLineColor(g.x, ym13, rectRight(g), ym13, Yellow);
    drawLineColor(g.x, y0,   rectRight(g), y0,   White);

    drawTextColor(g.x - 38, g.y + 18, "ERR", Gray);
    drawTextColor(g.x - 36, yp25 - 7, "+2.5", Orange);
    drawTextColor(g.x - 24, y0 - 8, "0", White);
    drawTextColor(g.x - 36, ym25 - 7, "-2.5", Orange);
  }
  else {
    // Widok operatora RESPONSE: rzeczywista odpowiedz wzgledem wspolnego REF.
    // Dzieki temu BEFORE / AFTER / TARGET maja ten sam punkt odniesienia.
    drawTextColor(g.x - 46, g.y + 18, "RESP", Gray);
    drawTextColor(g.x - 32, g.y + 0, "+12", Gray);
    drawTextColor(g.x - 18, g.y + g.h / 2 - 8, "0", White);
    drawTextColor(g.x - 32, rectBottom(g) - 16, "-12", Gray);
  }
}

static void drawAutoEqGraphFrame(const Rect& g, const char* label)
{
  drawAutoEqGraphFrameMode(g, label, gAutoEqGraphErrorMode);
}

static void autoEqDrawSmoothCurve(const Rect& g, int* x, int* y, uint8_t count, uint16_t color)
{
  if (count < 2) return;

  for (uint8_t i = 0; i < count - 1; i++) {
    int x0 = (i == 0) ? x[i] : x[i - 1];
    int y0 = (i == 0) ? y[i] : y[i - 1];
    int x1 = x[i];
    int y1 = y[i];
    int x2 = x[i + 1];
    int y2 = y[i + 1];
    int x3 = (i + 2 >= count) ? x[i + 1] : x[i + 2];
    int y3 = (i + 2 >= count) ? y[i + 1] : y[i + 2];

    int lastX = x1;
    int lastY = y1;

    // Catmull-Rom rysowany jako kilka krotkich odcinkow.
    // To wyglada jak gladka krzywa, ale jest lekkie dla Arduino DUE.
    for (int step = 1; step <= 6; step++) {
      float t = step / 6.0f;
      float t2 = t * t;
      float t3 = t2 * t;

      float fx = 0.5f * ((2.0f * x1) + (-x0 + x2) * t +
                         (2.0f * x0 - 5.0f * x1 + 4.0f * x2 - x3) * t2 +
                         (-x0 + 3.0f * x1 - 3.0f * x2 + x3) * t3);
      float fy = 0.5f * ((2.0f * y1) + (-y0 + y2) * t +
                         (2.0f * y0 - 5.0f * y1 + 4.0f * y2 - y3) * t2 +
                         (-y0 + 3.0f * y1 - 3.0f * y2 + y3) * t3);

      int nx = (int)(fx + 0.5f);
      int ny = (int)(fy + 0.5f);
      drawLineColor(lastX, lastY, nx, ny, color);
      lastX = nx;
      lastY = ny;
    }
  }
}

static void drawAutoEqGraphCurvesFromBuffers(const Rect& graphRect,
                                             char firstLines[][AUTOEQ_LOG_TEXT_LEN],
                                             uint8_t firstCount,
                                             char bestLines[][AUTOEQ_LOG_TEXT_LEN],
                                             uint8_t bestCount,
                                             float firstRefDb,
                                             bool firstRefValid,
                                             uint8_t curveIndex)
{
  int x[16];
  int yFirst[16];
  int yBest[16];
  int yTarget[16];
  bool firstValid[16];
  bool bestValid[16];
  bool targetValid[16];
  bool invalidMarker[16];
  float firstRaw[16];
  float bestErrRaw[16];

  // C4 GUI RESPONSE:
  // Nie zmieniamy zadnych danych AutoEQ. Z tych samych danych wyliczamy
  // tylko bardziej intuicyjny obraz dla operatora:
  //   BEFORE = MEAS_FIRST - REF
  //   AFTER  = TARGET_CURVE - BEST_ERR
  //   TARGET = TARGET_CURVE
  // Poniewaz BEST_ERR = (REF + TARGET_CURVE) - MEAS_BEST,
  // AFTER jest rownowazne MEAS_BEST - REF. Wszystkie trzy krzywe maja
  // zatem TEN SAM punkt odniesienia i mozna je porownywac wzrokiem.
  for (uint8_t i = 0; i < 16; i++) {
    int hz = autoEqWorkHzByIndex(i);
    x[i] = autoEqGraphX(graphRect, i, 16);

    float firstMeas = 0.0f;
    bool haveFirst = autoEqFindFirstMeasurementInBuffer(hz,
                                                         firstLines,
                                                         firstCount,
                                                         firstMeas);
    firstRaw[i] = firstMeas;
    firstValid[i] = haveFirst && (firstMeas > -110.0f);

    float bestMeas = 0.0f;
    float bestErr = 0.0f;
    bool haveBest = autoEqFindBestMeasurementAndErrorInBuffer(hz,
                                                               bestLines,
                                                               bestCount,
                                                               bestMeas,
                                                               bestErr);
    bestErrRaw[i] = bestErr;
    bestValid[i] = haveBest && (bestMeas > -110.0f);

    invalidMarker[i] =
      (haveFirst && firstMeas <= -110.0f) ||
      (haveBest && bestMeas <= -110.0f);

    float curveDb = autoEqTargetCurveOffsetByWorkIndex(curveIndex, i);
    yTarget[i] = autoEqGraphY(graphRect, curveDb);
    targetValid[i] = true;

    if (gAutoEqGraphErrorMode) {
      if (firstValid[i] && firstRefValid) {
        float firstErr = (firstRefDb + curveDb) - firstRaw[i];
        yFirst[i] = autoEqGraphY(graphRect, firstErr);
      }
      else {
        firstValid[i] = false;
        yFirst[i] = autoEqGraphY(graphRect, 0.0f);
      }

      if (bestValid[i]) {
        yBest[i] = autoEqGraphY(graphRect, bestErrRaw[i]);
      }
      else {
        yBest[i] = autoEqGraphY(graphRect, 0.0f);
      }
    }
    else {
      // RESPONSE: czerwony BEFORE i zielony AFTER sa pokazane wzgledem
      // tego samego Reference Level, a zolty TARGET jest krzywa docelowa.
      if (firstValid[i] && firstRefValid) {
        yFirst[i] = autoEqGraphY(graphRect, firstRaw[i] - firstRefDb);
      }
      else {
        firstValid[i] = false;
        yFirst[i] = autoEqGraphY(graphRect, 0.0f);
      }

      if (bestValid[i]) {
        float afterResponse = curveDb - bestErrRaw[i];
        yBest[i] = autoEqGraphY(graphRect, afterResponse);
      }
      else {
        yBest[i] = autoEqGraphY(graphRect, 0.0f);
      }
    }
  }

  // TARGET rysujemy tylko w widoku operatora, pod krzywymi pomiarowymi.
  if (!gAutoEqGraphErrorMode) {
    autoEqDrawCurveSegments(graphRect, x, yTarget, targetValid, 16, Yellow);
  }

  autoEqDrawCurveSegments(graphRect, x, yFirst, firstValid, 16, Red);
  autoEqDrawCurveSegments(graphRect, x, yBest,  bestValid,  16, Green);

  for (uint8_t i = 0; i < 16; i++) {
    if (invalidMarker[i]) {
      autoEqDrawInvalidBandMarker(graphRect, x[i]);
    }
  }
}

static void drawAutoEqFinalCurveFromBuffers(const Rect& graphRect,
                                             char firstLines[][AUTOEQ_LOG_TEXT_LEN],
                                             uint8_t firstCount,
                                             const float finalErr[16],
                                             const bool finalValid[16])
{
  (void)firstLines;
  (void)firstCount;

  // FINAL jest predykcja bledu po korekcji, a nie osobnym pomiarem pasm.
  // Pokazujemy go tylko w trybie ERROR. W widoku RESPONSE pokazujemy
  // rzeczywiste BEFORE / AFTER oraz TARGET, bez udawania osobnego pomiaru FINAL.
  if (!gAutoEqGraphErrorMode) return;

  int x[16];
  int y[16];
  bool valid[16];

  for (uint8_t i = 0; i < 16; i++) {
    x[i] = autoEqGraphX(graphRect, i, 16);
    y[i] = autoEqGraphY(graphRect, finalErr[i]);
    valid[i] = finalValid[i];
  }

  autoEqDrawCurveSegments(graphRect, x, y, valid, 16, Blue);
}

static void drawAutoEqFrequencyScaleLabels()
{
  // Opisy czestotliwosci w wolnym pasie miedzy wykresami L i R.
  // Uzywamy kilku punktow z 16 pasm roboczych, zeby napisy nie nachodzily na siebie.
  static const uint8_t labelIndex[] = { 0, 3, 6, 9, 12, 15 };
  static const char* labelText[] = { "100", "250", "630", "1.6k", "4k", "10k" };

  int y = rectBottom(AUTOEQ_GRAPH_L) + 14;

  for (uint8_t i = 0; i < 6; i++) {
    int x = autoEqGraphX(AUTOEQ_GRAPH_L, labelIndex[i], 15);

    if (i == 0) {
      x -= 8;
    }
    else if (i == 5) {
      x -= 54;
    }
    else {
      x -= 16;
    }

    drawTextColor(x, y, labelText[i], Gray);
  }

}


static void drawAutoEqLrErrorOverlay(const Rect& graphRect,
                                      bool drawFirst,
                                      bool drawBest)
{
  int x[16];
  int yFirst[16];
  int yBest[16];
  bool firstValid[16];
  bool bestValid[16];
  bool invalidMarker[16];

  for (uint8_t i = 0; i < 16; i++) {
    int hz = autoEqWorkHzByIndex(i);
    x[i] = autoEqGraphX(graphRect, i, 16);

    float firstMeas = 0.0f;
    bool haveFirst = autoEqFindFirstMeasurementInBuffer(hz,
                                                         gAutoEqFirstBandLinesLR,
                                                         gAutoEqFirstBandCountLR,
                                                         firstMeas);
    firstValid[i] = drawFirst && haveFirst && (firstMeas > -110.0f) && gAutoEqRefValidLR;
    if (firstValid[i]) {
      float curveDb = autoEqTargetCurveOffsetByWorkIndex(gAutoEqCurveIndexLR, i);
      float firstErr = (gAutoEqRefDbLR + curveDb) - firstMeas;
      yFirst[i] = autoEqGraphY(graphRect, firstErr);
    }
    else {
      yFirst[i] = autoEqGraphY(graphRect, 0.0f);
    }

    float bestMeas = 0.0f;
    float bestErr = 0.0f;
    bool haveBest = autoEqFindBestMeasurementAndErrorInBuffer(hz,
                                                               gAutoEqBestBandLinesLR,
                                                               gAutoEqBestBandCountLR,
                                                               bestMeas,
                                                               bestErr);
    bestValid[i] = drawBest && haveBest && (bestMeas > -110.0f);
    yBest[i] = autoEqGraphY(graphRect, bestValid[i] ? bestErr : 0.0f);

    invalidMarker[i] =
      (haveFirst && firstMeas <= -110.0f) ||
      (haveBest && bestMeas <= -110.0f);
  }

  if (drawFirst) autoEqDrawCurveSegments(graphRect, x, yFirst, firstValid, 16, Red);
  if (drawBest)  autoEqDrawCurveSegments(graphRect, x, yBest,  bestValid,  16, Green);

  for (uint8_t i = 0; i < 16; i++) {
    if (invalidMarker[i]) autoEqDrawInvalidBandMarker(graphRect, x[i]);
  }
}

static void drawAutoEqLrResponseOverlay(const Rect& graphRect,
                                           bool drawBefore,
                                           bool drawAfter)
{
  int x[16];
  int yBefore[16];
  int yAfter[16];
  int yTarget[16];
  bool beforeValid[16];
  bool afterValid[16];
  bool targetValid[16];
  bool invalidMarker[16];

  for (uint8_t i = 0; i < 16; i++) {
    int hz = autoEqWorkHzByIndex(i);
    x[i] = autoEqGraphX(graphRect, i, 16);

    float curveDb = autoEqTargetCurveOffsetByWorkIndex(gAutoEqCurveIndexLR, i);
    yTarget[i] = autoEqGraphY(graphRect, curveDb);
    targetValid[i] = true;

    float firstMeas = 0.0f;
    bool haveFirst = autoEqFindFirstMeasurementInBuffer(hz,
                                                         gAutoEqFirstBandLinesLR,
                                                         gAutoEqFirstBandCountLR,
                                                         firstMeas);
    beforeValid[i] = haveFirst && (firstMeas > -110.0f) && gAutoEqRefValidLR;
    yBefore[i] = autoEqGraphY(graphRect,
                               beforeValid[i] ? (firstMeas - gAutoEqRefDbLR) : 0.0f);

    float bestMeas = 0.0f;
    float bestErr = 0.0f;
    bool haveBest = autoEqFindBestMeasurementAndErrorInBuffer(hz,
                                                               gAutoEqBestBandLinesLR,
                                                               gAutoEqBestBandCountLR,
                                                               bestMeas,
                                                               bestErr);
    afterValid[i] = haveBest && (bestMeas > -110.0f);
    yAfter[i] = autoEqGraphY(graphRect,
                              afterValid[i] ? (curveDb - bestErr) : 0.0f);

    invalidMarker[i] =
      (haveFirst && firstMeas <= -110.0f) ||
      (haveBest && bestMeas <= -110.0f);
  }

  // Najpierw TARGET, potem rzeczywiste BEFORE i AFTER.
  autoEqDrawCurveSegments(graphRect, x, yTarget, targetValid, 16, Yellow);
  if (drawBefore) autoEqDrawCurveSegments(graphRect, x, yBefore, beforeValid, 16, Red);
  if (drawAfter)  autoEqDrawCurveSegments(graphRect, x, yAfter,  afterValid,  16, Green);

  for (uint8_t i = 0; i < 16; i++) {
    if (invalidMarker[i]) autoEqDrawInvalidBandMarker(graphRect, x[i]);
  }
}

static void drawAutoEqLrGraphs()
{
  fillRectArea(AUTOEQ_GRAPH_AREA, Black);
  drawRectLinesColor(AUTOEQ_GRAPH_AREA.x, AUTOEQ_GRAPH_AREA.y,
                     rectRight(AUTOEQ_GRAPH_AREA), rectBottom(AUTOEQ_GRAPH_AREA), White);

  if (!gAutoEqGraphErrorMode) {
    // Domyslny widok operatora:
    // gora = rzeczywista odpowiedz PRZED korekcja,
    // dol  = rzeczywista odpowiedz PO korekcji.
    // Oba wykresy uzywaja tego samego REF i tej samej krzywej TARGET.
    // Nie pokazujemy tutaj bledu o przeciwnym znaku, bo wizualnie
    // przypomina on lustrzane odbicie i jest mylacy dla operatora.
    drawAutoEqGraphFrameMode(AUTOEQ_GRAPH_L, "LR BEFORE", false);
    drawAutoEqGraphFrameMode(AUTOEQ_GRAPH_R, "LR AFTER", false);
    drawAutoEqFrequencyScaleLabels();

    drawAutoEqLrResponseOverlay(AUTOEQ_GRAPH_L, true, false);
    drawAutoEqLrResponseOverlay(AUTOEQ_GRAPH_R, false, true);
  }
  else {
    // Widok diagnostyczny zachowuje czytelny podzial BEFORE / AFTER.
    drawAutoEqGraphFrameMode(AUTOEQ_GRAPH_L, "LR BEFORE ERR", true);
    drawAutoEqGraphFrameMode(AUTOEQ_GRAPH_R, "LR AFTER ERR", true);
    drawAutoEqFrequencyScaleLabels();

    drawAutoEqLrErrorOverlay(AUTOEQ_GRAPH_L, true, false);
    drawAutoEqLrErrorOverlay(AUTOEQ_GRAPH_R, false, true);
  }

  int lx = AUTOEQ_GRAPH_AREA.x + 14;
  int ly = rectBottom(AUTOEQ_GRAPH_AREA) - 20;

  drawLineColor(lx, ly, lx + 24, ly, Red);
  drawTextColor(lx + 32, ly - 8,
                gAutoEqGraphErrorMode ? "BEFORE ERR" : "BEFORE",
                White);

  drawLineColor(lx + 155, ly, lx + 179, ly, Green);
  drawTextColor(lx + 187, ly - 8,
                gAutoEqGraphErrorMode ? "AFTER ERR" : "AFTER",
                White);

  if (!gAutoEqGraphErrorMode) {
    drawLineColor(lx + 295, ly, lx + 319, ly, Yellow);
    drawTextColor(lx + 327, ly - 8, "TARGET", White);
  }

  drawTextColor(AUTOEQ_GRAPH_AREA.x + 392,
                AUTOEQ_GRAPH_AREA.y + 6,
                gAutoEqGraphErrorMode ? "TOUCH -> RESPONSE" : "TOUCH -> ERROR",
                gAutoEqGraphErrorMode ? Cyan : Yellow);
}

static void drawAutoEqGraphs()
{
  if (gAutoEqDisplayLrOnly) {
    drawAutoEqLrGraphs();
    return;
  }

  fillRectArea(AUTOEQ_GRAPH_AREA, Black);
  drawRectLinesColor(AUTOEQ_GRAPH_AREA.x, AUTOEQ_GRAPH_AREA.y,
                     rectRight(AUTOEQ_GRAPH_AREA), rectBottom(AUTOEQ_GRAPH_AREA), White);

  drawAutoEqGraphFrame(AUTOEQ_GRAPH_L, "L");
  drawAutoEqGraphFrame(AUTOEQ_GRAPH_R, "R");
  drawAutoEqFrequencyScaleLabels();

  // Gorny wykres = ostatni zapisany wynik kanalu L.
  // Dolny wykres = ostatni zapisany wynik kanalu R.
  // Nie uzywamy juz jednego wspolnego bufora, bo przy starcie R kasowal on wykres L.
  drawAutoEqGraphCurvesFromBuffers(AUTOEQ_GRAPH_L,
                                   gAutoEqFirstBandLinesL, gAutoEqFirstBandCountL,
                                   gAutoEqBestBandLinesL,  gAutoEqBestBandCountL,
                                   gAutoEqRefDbL, gAutoEqRefValidL, gAutoEqCurveIndexL);
  drawAutoEqFinalCurveFromBuffers(AUTOEQ_GRAPH_L,
                                  gAutoEqFirstBandLinesL, gAutoEqFirstBandCountL,
                                  gAutoEqFinalErrL, gAutoEqFinalErrValidL);

  drawAutoEqGraphCurvesFromBuffers(AUTOEQ_GRAPH_R,
                                   gAutoEqFirstBandLinesR, gAutoEqFirstBandCountR,
                                   gAutoEqBestBandLinesR,  gAutoEqBestBandCountR,
                                   gAutoEqRefDbR, gAutoEqRefValidR, gAutoEqCurveIndexR);
  drawAutoEqFinalCurveFromBuffers(AUTOEQ_GRAPH_R,
                                  gAutoEqFirstBandLinesR, gAutoEqFirstBandCountR,
                                  gAutoEqFinalErrR, gAutoEqFinalErrValidR);

  // Legenda pod prawym panelem.
  int lx = AUTOEQ_GRAPH_AREA.x + 14;
  int ly = rectBottom(AUTOEQ_GRAPH_AREA) - 20;
  drawLineColor(lx, ly, lx + 24, ly, Red);
  drawTextColor(lx + 32, ly - 8,
                gAutoEqGraphErrorMode ? "BEFORE ERR" : "BEFORE", White);
  drawLineColor(lx + 145, ly, lx + 169, ly, Green);
  drawTextColor(lx + 177, ly - 8,
                gAutoEqGraphErrorMode ? "AFTER ERR" : "AFTER", White);

  if (gAutoEqGraphErrorMode) {
    drawLineColor(lx + 300, ly, lx + 324, ly, Blue);
    drawTextColor(lx + 332, ly - 8, "FINAL ERR", White);
  }
  else {
    drawLineColor(lx + 300, ly, lx + 324, ly, Yellow);
    drawTextColor(lx + 332, ly - 8, "TARGET", White);
  }

  // Napis pokazuje akcje po dotknieciu, a nie aktualny tryb.
  drawTextColor(AUTOEQ_GRAPH_AREA.x + 392, AUTOEQ_GRAPH_AREA.y + 6,
                gAutoEqGraphErrorMode ? "TOUCH -> RESPONSE" : "TOUCH -> ERROR",
                gAutoEqGraphErrorMode ? Cyan : Yellow);
}

static void autoEqScrollToBottom()
{
  gAutoEqScrollOffset = autoEqMaxScrollOffset();
}

static bool autoEqTouchIsScrollbar(int x, int y)
{
  return pointInRect(x, y, AUTOEQ_LOG_SCROLL);
}

static void autoEqSetScrollFromTouchY(int y)
{
  if (gAutoEqLogCount <= AUTOEQ_LOG_VISIBLE_LINES) {
    gAutoEqScrollOffset = 0;
    drawAutoEqLogPanel();
    return;
  }

  int trackH = AUTOEQ_LOG_SCROLL.h;
  int thumbH = (trackH * AUTOEQ_LOG_VISIBLE_LINES) / gAutoEqLogCount;
  if (thumbH < 28) thumbH = 28;
  if (thumbH > trackH) thumbH = trackH;

  int freeH = trackH - thumbH;
  uint16_t maxOffset = autoEqMaxScrollOffset();

  if (freeH <= 0 || maxOffset == 0) {
    gAutoEqScrollOffset = 0;
    drawAutoEqLogPanel();
    return;
  }

  int localY = y - AUTOEQ_LOG_SCROLL.y - thumbH / 2;
  if (localY < 0) localY = 0;
  if (localY > freeH) localY = freeH;

  gAutoEqScrollOffset = (uint16_t)(((long)localY * maxOffset) / freeH);
  drawAutoEqLogPanel();
}

static void autoEqScrollByLines(int delta)
{
  if (delta < 0) {
    uint16_t step = (uint16_t)(-delta);
    if (step > gAutoEqScrollOffset) {
      gAutoEqScrollOffset = 0;
    }
    else {
      gAutoEqScrollOffset = (uint16_t)(gAutoEqScrollOffset - step);
    }
  }
  else if (delta > 0) {
    gAutoEqScrollOffset = (uint16_t)(gAutoEqScrollOffset + delta);
    autoEqClampScrollOffset();
  }

  drawAutoEqLogPanel();
}

static void addAutoEqLogLineLocal(const char* line)
{
  if (line == nullptr) return;

  if (gAutoEqLogCount >= AUTOEQ_LOG_MAX_LINES) {
    for (uint16_t i = 1; i < AUTOEQ_LOG_MAX_LINES; i++) {
      strncpy(gAutoEqLogLines[i - 1], gAutoEqLogLines[i], AUTOEQ_LOG_TEXT_LEN);
      gAutoEqLogLines[i - 1][AUTOEQ_LOG_TEXT_LEN - 1] = '\0';
    }
    gAutoEqLogCount = AUTOEQ_LOG_MAX_LINES - 1;
  }

  strncpy(gAutoEqLogLines[gAutoEqLogCount], line, AUTOEQ_LOG_TEXT_LEN - 1);
  gAutoEqLogLines[gAutoEqLogCount][AUTOEQ_LOG_TEXT_LEN - 1] = '\0';
  gAutoEqLogCount++;

  // Podczas strojenia nowe linie widzimy od razu na dole listy.
  autoEqScrollToBottom();
  drawAutoEqLogPanel();
}

static void drawButtonEx(const Rect& r,
                         const char* label,
                         bool focused,
                         uint16_t borderColor,
                         uint16_t fillColor,
                         uint16_t textColor)
{
  fillRectArea(r, fillColor);
  drawRectLinesColor(r.x, r.y, rectRight(r), rectBottom(r), borderColor);

  if (focused) {
    drawRectLinesColor(r.x + 2, r.y + 2, rectRight(r) - 2, rectBottom(r) - 2, FocusColor);
  }

  // Przy kolorowym wnetrzu tekst musi miec takie samo tlo,
  // inaczej funkcja Show_String rysuje czarny prostokat pod literami.
  ER5517.Foreground_color_65k(textColor);
  ER5517.Background_color_65k(fillColor);

  int len = (int)strlen(label);
  int tx = r.x + (r.w - 8 * len) / 2;
  if (tx < r.x + 2) tx = r.x + 2;

  ER5517.Goto_Text_XY(tx, r.y + 12);
  ER5517.Show_String((char*)label);

  // Przywracamy standardowe tlo dla zwyklych napisow na ekranie.
  ER5517.Background_color_65k(Black);
}

static void drawButton(const Rect& r, const char* label, bool focused, uint16_t borderColor)
{
  drawButtonEx(r, label, focused, borderColor, Black, White);
}

static bool autoEqDataReviewAvailable()
{
  // C3 jest celowo tylko do odczytu i jest zablokowane podczas aktywnego Tune.
  return !gTuneStarted && !gTargetCurveDialogVisible;
}

static void drawAutoEqDataButtons()
{
  bool enabled = autoEqDataReviewAvailable();
  uint16_t offBorder = enabled ? White : DarkGray;
  uint16_t offText   = enabled ? White : Gray;

  bool lrActive     = !gAutoEqDisplayLrOnly;
  bool lrOnlyActive =  gAutoEqDisplayLrOnly;

  drawButtonEx(AUTOEQ_DATA_LR_BTN, "Data L-R",
               enabled && gFocus == FOCUS_DATA_LR,
               lrActive ? Blue : offBorder,
               lrActive ? Blue : Black,
               lrActive ? White : offText);

  drawButtonEx(AUTOEQ_DATA_LRONLY_BTN, "Data LR",
               enabled && gFocus == FOCUS_DATA_LRONLY,
               lrOnlyActive ? Blue : offBorder,
               lrOnlyActive ? Blue : Black,
               lrOnlyActive ? White : offText);
}

static void getAutoEqGuiColors(AutoEqGuiState state,
                               uint16_t& borderColor,
                               uint16_t& fillColor,
                               uint16_t& textColor)
{
  borderColor = White;
  fillColor = Black;
  textColor = White;

  if (state == AE_GUI_WORKING) {
    borderColor = Yellow;
    fillColor = Yellow;
    textColor = Black;
  }
  else if (state == AE_GUI_DONE) {
    borderColor = Green;
    fillColor = Green;
    textColor = Black;
  }
  else if (state == AE_GUI_ERROR) {
    borderColor = Red;
    fillColor = Red;
    textColor = White;
  }
  else if (state == AE_GUI_FINAL) {
    borderColor = Blue;
    fillColor = Blue;
    textColor = White;
  }
}

static void drawAutoEqStateButton(const Rect& r,
                                  const char* label,
                                  AutoEqGuiState state)
{
  if (!isAutoEqStatusVisible()) return;
  uint16_t borderColor;
  uint16_t fillColor;
  uint16_t textColor;

  getAutoEqGuiColors(state, borderColor, fillColor, textColor);
  drawButtonEx(r, label, false, borderColor, fillColor, textColor);
}

static void clearAutoEqGuiButtonStates()
{
  // Ogolne czyszczenie kolorow pol AutoEQ po STOP albo przed nowym Tune.
  // To jest tylko warstwa graficzna DUE. Nie kasuje logow, SD, wykresow
  // i nie wysyla zadnych komend do ESP32.
  gNoiseButtonState = AE_GUI_IDLE;

  gLButtonState = AE_GUI_IDLE;
  gLTestButtonState = AE_GUI_IDLE;
  gLAnalysisButtonState = AE_GUI_IDLE;
  gLEqCalcButtonState = AE_GUI_IDLE;
  gLSaveButtonState = AE_GUI_IDLE;

  gRButtonState = AE_GUI_IDLE;
  gRTestButtonState = AE_GUI_IDLE;
  gRAnalysisButtonState = AE_GUI_IDLE;
  gREqCalcButtonState = AE_GUI_IDLE;
  gRSaveButtonState = AE_GUI_IDLE;

  gLrButtonState = AE_GUI_IDLE;
  gFinishedButtonState = AE_GUI_IDLE;

  gRollbackStopFlashActive = false;
}

static void drawBackgroundNoiseButton()
{
  drawAutoEqStateButton(BOX_BACKGROUND, "Background Noise", gNoiseButtonState);
}

static void drawLeftChannelButton()
{
  drawAutoEqStateButton(BOX_L, "L", gLButtonState);
}

static void drawRightChannelButton()
{
  drawAutoEqStateButton(BOX_R, "R", gRButtonState);
}

static void markLrStageChannelTilesDone()
{
  // Podczas etapu L+R kafelki kanalow L i R maja pozostac wypelnione na zielono.
  // To jest tylko warstwa GUI - nie zmienia algorytmu AutoEQ ani komunikacji z ESP32.
  gLButtonState = AE_GUI_DONE;
  gRButtonState = AE_GUI_DONE;
  drawLeftChannelButton();
  drawRightChannelButton();
}

static void clearLeftChannelGuiAfterSaveDone()
{
  // Po zapisaniu wyniku L zostawiamy zielone tylko Save results.
  // Pozostale pola linii L gasimy, zeby bylo widac przejscie do kolejnego kanalu.
  gLButtonState = AE_GUI_IDLE;
  gLTestButtonState = AE_GUI_IDLE;
  gLAnalysisButtonState = AE_GUI_IDLE;
  gLEqCalcButtonState = AE_GUI_IDLE;

  drawLeftChannelButton();
  drawAutoEqStateButton(BOX_L_TEST, "Test Signal", gLTestButtonState);
  drawAutoEqStateButton(BOX_L_ANALYSIS, "Analysis", gLAnalysisButtonState);
  drawAutoEqStateButton(BOX_L_EQ_CALC, "EQ calculation", gLEqCalcButtonState);
}

static void clearRightChannelGuiAfterSaveDone()
{
  // Po zapisaniu wyniku R zostawiamy zielone tylko Save results.
  // Pozostale pola linii R gasimy, zeby bylo widac przejscie do etapu L+R.
  gRButtonState = AE_GUI_IDLE;
  gRTestButtonState = AE_GUI_IDLE;
  gRAnalysisButtonState = AE_GUI_IDLE;
  gREqCalcButtonState = AE_GUI_IDLE;

  drawRightChannelButton();
  drawAutoEqStateButton(BOX_R_TEST, "Test Signal", gRTestButtonState);
  drawAutoEqStateButton(BOX_R_ANALYSIS, "Analysis", gRAnalysisButtonState);
  drawAutoEqStateButton(BOX_R_EQ_CALC, "EQ calculation", gREqCalcButtonState);
}

static void prepareGuiForLrStageStart()
{
  // LR_ONLY jest osobnym procesem: nie udajemy, ze stroimy dwa niezalezne kanaly.
  gLrButtonState = AE_GUI_DONE;
  gFinishedButtonState = AE_GUI_WORKING;

  gLButtonState = AE_GUI_IDLE;
  gRButtonState = AE_GUI_IDLE;
  gLTestButtonState = AE_GUI_IDLE;
  gRTestButtonState = AE_GUI_IDLE;
  gLAnalysisButtonState = AE_GUI_IDLE;
  gRAnalysisButtonState = AE_GUI_IDLE;
  gLEqCalcButtonState = AE_GUI_IDLE;
  gREqCalcButtonState = AE_GUI_IDLE;
  gLSaveButtonState = AE_GUI_IDLE;
  gRSaveButtonState = AE_GUI_IDLE;

  drawLrOnlyProcessRows();
  drawLrButton();
  drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
}

static void finishGuiAfterLrSaveDone()
{
  // W LR_ONLY finalizujemy jeden wspolny wynik.
  gLrButtonState = AE_GUI_FINAL;
  gLSaveButtonState = AE_GUI_FINAL;
  gRSaveButtonState = AE_GUI_IDLE;
  gFinishedButtonState = AE_GUI_DONE;

  gTuneStarted = false;
  gAutoMicSelectActive = false;
  gMicButtonsVisible = false;
  gSelectedMic = MIC_NONE;
  gNoiseButtonState = AE_GUI_IDLE;
  gFocus = FOCUS_LR;

  drawLrOnlyProcessRows();
  drawBackgroundNoiseButton();
  drawLrButton();
  drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  drawAutoEqGraphs();

  updateFocus();
}

static void finishGuiAfterSeparateRSaveDone()
{
  // Punkt C: w trybie L->R prawy kanal jest ostatnim etapem.
  // L/R sa finalnymi wynikami; nie uruchamiamy juz automatycznego L+R.
  gLSaveButtonState = AE_GUI_FINAL;
  gRSaveButtonState = AE_GUI_FINAL;
  gLrButtonState = AE_GUI_IDLE;
  gFinishedButtonState = AE_GUI_DONE;

  gTuneStarted = false;
  gAutoMicSelectActive = false;
  gMicButtonsVisible = false;
  gSelectedMic = MIC_NONE;
  gNoiseButtonState = AE_GUI_IDLE;
  gFocus = FOCUS_TUNE;

  drawAutoEqStateButton(BOX_L_SAVE, "Save results", gLSaveButtonState);
  drawAutoEqStateButton(BOX_R_SAVE, "Save results", gRSaveButtonState);
  drawBackgroundNoiseButton();
  drawLrButton();
  drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);

  Serial.println("[POINT C] SEPARATE L->R zakonczone - bez etapu L+R");
  updateFocus();
}


static void drawLrButton()
{
  if (!isAutoEqStatusVisible()) return;
  AutoEqGuiState displayState = gLrButtonState;

  // Przed startem strojenia niebieski L+R oznacza wybrany tryb LR_ONLY.
  // Podczas strojenia kolorem steruja normalne statusy STATE,LR,...
  if (!gTuneStarted && gLrOnlyModeSelected && displayState == AE_GUI_IDLE) {
    displayState = AE_GUI_FINAL;
  }

  uint16_t borderColor, fillColor, textColor;
  getAutoEqGuiColors(displayState, borderColor, fillColor, textColor);

  bool focused = (gFocus == FOCUS_LR && isLrModeToggleAvailable());
  drawButtonEx(BOX_LR, "L+R", focused, borderColor, fillColor, textColor);
}

static void toggleLrModeSelection()
{
  if (!isLrModeToggleAvailable()) {
    Serial.println("[POINT C] L+R toggle ignored - dostepne tylko po LOAD_TUNE i przed Tune");
    return;
  }

  gLrOnlyModeSelected = !gLrOnlyModeSelected;
  Serial.print("[POINT C] Tryb AutoEQ = ");
  Serial.println(gLrOnlyModeSelected ? "LR_ONLY" : "SEPARATE_L_R");
  drawAutoEqStatusLayout();
}

static void drawLeftTestSignalButton()
{
  drawAutoEqStateButton(BOX_L_TEST, "Test Signal", gLTestButtonState);
}

static void drawRightTestSignalButton()
{
  drawAutoEqStateButton(BOX_R_TEST, "Test Signal", gRTestButtonState);
}

static void drawLrOnlyProcessRows()
{
  if (!isAutoEqStatusVisible()) return;
  // W LR_ONLY pokazujemy jeden proces, a nie dwa pozorne kanaly L i R.
  // Gorny wiersz = rzeczywiste etapy wspolnego strojenia L+R.
  drawAutoEqStateButton(BOX_L, "LR", gLrButtonState);
  drawAutoEqStateButton(BOX_L_TEST, "Test L+R", gLTestButtonState);
  drawAutoEqStateButton(BOX_L_ANALYSIS, "Analysis", gLAnalysisButtonState);
  drawAutoEqStateButton(BOX_L_EQ_CALC, "EQ L+R", gLEqCalcButtonState);
  drawAutoEqStateButton(BOX_L_SAVE, "Save L+R", gLSaveButtonState);

  // Dolny wiersz jest swiadomie nieaktywny w LR_ONLY.
  drawButtonEx(BOX_R, "-", false, DarkGray, Black, DarkGray);
  drawButtonEx(BOX_R_TEST, "-", false, DarkGray, Black, DarkGray);
  drawButtonEx(BOX_R_ANALYSIS, "-", false, DarkGray, Black, DarkGray);
  drawButtonEx(BOX_R_EQ_CALC, "-", false, DarkGray, Black, DarkGray);
  drawButtonEx(BOX_R_SAVE, "-", false, DarkGray, Black, DarkGray);
}

static void drawLrTestSignalButtons()
{
  drawLeftTestSignalButton();
  drawRightTestSignalButton();
}

static void drawLrAnalysisButtons()
{
  drawAutoEqStateButton(BOX_L_ANALYSIS, "Analysis", gLAnalysisButtonState);
  drawAutoEqStateButton(BOX_R_ANALYSIS, "Analysis", gRAnalysisButtonState);
}

static void drawLrEqCalcButtons()
{
  drawAutoEqStateButton(BOX_L_EQ_CALC, "EQ calculation", gLEqCalcButtonState);
  drawAutoEqStateButton(BOX_R_EQ_CALC, "EQ calculation", gREqCalcButtonState);
}

static void startRollbackStopFlash()
{
  gRollbackStopFlashActive = true;
  gRollbackStopFlashUntilMs = millis() + ROLLBACK_STOP_FLASH_MS;
}

static void updateRollbackStopFlash()
{
  if (!gRollbackStopFlashActive) return;

  // Porownanie odporne na overflow millis().
  if ((long)(millis() - gRollbackStopFlashUntilMs) >= 0) {
    gRollbackStopFlashActive = false;
    drawStopButton();
  }
}

static void drawStopButton()
{
  if (!isAutoEqStatusVisible()) return;
  uint16_t borderColor = White;
  uint16_t fillColor = Black;
  uint16_t textColor = White;
  const char* label = "STOP";

  if (gRollbackStopFlashActive) {
    borderColor = Red;
    fillColor = LightRed;
    textColor = Black;
    label = "REDBACK";
  }
  else if (gStopButtonState == AE_GUI_WORKING) {
    borderColor = Yellow;
    fillColor = Yellow;
    textColor = Black;
  }
  else if (gStopButtonState == AE_GUI_DONE) {
    borderColor = Red;
    fillColor = Red;
    textColor = White;
  }

  drawButtonEx(BOX_STOP, label, gFocus == FOCUS_STOP, borderColor, fillColor, textColor);
}

static void stopTune()
{
  // STOP jest komenda awaryjna do ESP32.
  // Po stronie DUE zmieniamy tylko stan GUI i wysylamy krotka komende.
  // Nie kasujemy logow, nie kasujemy SD, nie restartujemy algorytmu.
  if (!isTuneVisible()) return;

  Serial.println("[TUNING] STOP pressed");
  gStopButtonState = AE_GUI_WORKING;
  drawStopButton();
  sendCommandToESP32("TUNE_STOP");
}

static bool handleAutoTuneState(const char* line)
{
  if (line == nullptr) return false;
  if (strncmp(line, "STATE,", 6) != 0) return false;

  // Obslugujemy tylko proste komunikaty maszynowe STATE,...
  // Nie parsujemy dlugich tekstow logu [AUTOTUNE], zeby GUI nie zalezalo
  // od opisow przeznaczonych dla czlowieka.
  if (strcmp(line, "STATE,NOISE,START") == 0) {
    autoEqLatchExpectedBestBands();
    gNoiseButtonState = AE_GUI_WORKING;
    drawBackgroundNoiseButton();
  }
  else if (strcmp(line, "STATE,NOISE,MEASURED") == 0) {
    gNoiseButtonState = AE_GUI_WORKING;
    drawBackgroundNoiseButton();
  }
  else if (strcmp(line, "STATE,NOISE,DONE") == 0) {
    gNoiseButtonState = AE_GUI_DONE;
    drawBackgroundNoiseButton();
  }
  else if (strcmp(line, "STATE,NOISE,ERROR") == 0) {
    gNoiseButtonState = AE_GUI_ERROR;
    drawBackgroundNoiseButton();
  }
  else if (strcmp(line, "STATE,L,START") == 0) {
    // ESP32 wysyla ten stan dopiero po fizycznym przelaczeniu toru na LEFT ONLY.
    // Na tym etapie przycisk L ma byc zielony jako informacja: lewy kanal jest testowany.
    gLButtonState = AE_GUI_DONE;
    drawLeftChannelButton();
  }
  else if (strcmp(line, "STATE,L,DONE") == 0) {
    gLButtonState = AE_GUI_DONE;
    drawLeftChannelButton();
  }
  else if (strcmp(line, "STATE,L,ERROR") == 0) {
    gLButtonState = AE_GUI_ERROR;
    drawLeftChannelButton();
  }
  else if (strcmp(line, "STATE,R,START") == 0) {
    // ESP32 wysyla ten stan dopiero po fizycznym przelaczeniu toru na RIGHT ONLY.
    // Przycisk R ma byc zielony jako informacja: prawy kanal jest testowany.
    gRButtonState = AE_GUI_DONE;
    drawRightChannelButton();
  }
  else if (strcmp(line, "STATE,R,DONE") == 0) {
    gRButtonState = AE_GUI_DONE;
    drawRightChannelButton();
  }
  else if (strcmp(line, "STATE,R,ERROR") == 0) {
    gRButtonState = AE_GUI_ERROR;
    drawRightChannelButton();
  }
  else if (strcmp(line, "STATE,LR,START") == 0) {
    // ESP32 wysyla ten stan dopiero po fizycznym przelaczeniu toru na L+R.
    // Przy starcie L+R zostawiamy L/R i ich Save results jako wykonane,
    // L+R ustawiamy na zielono, a Finished na zolto.
    prepareGuiForLrStageStart();
  }
  else if (strcmp(line, "STATE,LR,DONE") == 0) {
    gLrButtonState = AE_GUI_DONE;
    gFinishedButtonState = AE_GUI_DONE;
    drawLrButton();
    drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  }
  else if (strcmp(line, "STATE,LR,ERROR") == 0) {
    gLrButtonState = AE_GUI_ERROR;
    gFinishedButtonState = AE_GUI_ERROR;
    drawLrButton();
    drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  }
  else if (strcmp(line, "STATE,L_TEST,START") == 0) {
    // STEP 4: START pomiaru 18 pasm + TOTAL dla kanalu L.
    gLTestButtonState = AE_GUI_WORKING;
    drawLeftTestSignalButton();
  }
  else if (strcmp(line, "STATE,L_TEST,DONE") == 0) {
    // STEP 4: Wyniki zapisane: 18 pasm + TOTAL dla kanalu L.
    gLTestButtonState = AE_GUI_DONE;
    drawLeftTestSignalButton();
  }
  else if (strcmp(line, "STATE,L_TEST,ERROR") == 0) {
    gLTestButtonState = AE_GUI_ERROR;
    drawLeftTestSignalButton();
  }
  else if (strcmp(line, "STATE,R_TEST,START") == 0) {
    // Przygotowane od razu pod nastepny etap kolorowania prawej linii.
    gRTestButtonState = AE_GUI_WORKING;
    drawRightTestSignalButton();
  }
  else if (strcmp(line, "STATE,R_TEST,DONE") == 0) {
    gRTestButtonState = AE_GUI_DONE;
    drawRightTestSignalButton();
  }
  else if (strcmp(line, "STATE,R_TEST,ERROR") == 0) {
    gRTestButtonState = AE_GUI_ERROR;
    drawRightTestSignalButton();
  }
  else if (strcmp(line, "STATE,L_ANALYSIS,START") == 0) {
    // STEP 5 + STEP 6: analiza zmierzonego sygnalu dla kanalu L.
    gLAnalysisButtonState = AE_GUI_WORKING;
    drawAutoEqStateButton(BOX_L_ANALYSIS, "Analysis", gLAnalysisButtonState);
  }
  else if (strcmp(line, "STATE,L_ANALYSIS,DONE") == 0) {
    gLAnalysisButtonState = AE_GUI_DONE;
    drawAutoEqStateButton(BOX_L_ANALYSIS, "Analysis", gLAnalysisButtonState);
  }
  else if (strcmp(line, "STATE,L_ANALYSIS,ERROR") == 0) {
    gLAnalysisButtonState = AE_GUI_ERROR;
    drawAutoEqStateButton(BOX_L_ANALYSIS, "Analysis", gLAnalysisButtonState);
  }
  else if (strcmp(line, "STATE,R_ANALYSIS,START") == 0) {
    // Przygotowane od razu pod nastepny etap kolorowania prawej linii.
    gRAnalysisButtonState = AE_GUI_WORKING;
    drawAutoEqStateButton(BOX_R_ANALYSIS, "Analysis", gRAnalysisButtonState);
  }
  else if (strcmp(line, "STATE,R_ANALYSIS,DONE") == 0) {
    gRAnalysisButtonState = AE_GUI_DONE;
    drawAutoEqStateButton(BOX_R_ANALYSIS, "Analysis", gRAnalysisButtonState);
  }
  else if (strcmp(line, "STATE,R_ANALYSIS,ERROR") == 0) {
    gRAnalysisButtonState = AE_GUI_ERROR;
    drawAutoEqStateButton(BOX_R_ANALYSIS, "Analysis", gRAnalysisButtonState);
  }
  else if (strcmp(line, "STATE,L_EQ_CALC,START") == 0) {
    // STEP 7: przeliczenie bledow na propozycje korekcji EQ dla kanalu L.
    gLEqCalcButtonState = AE_GUI_WORKING;
    drawAutoEqStateButton(BOX_L_EQ_CALC, "EQ calculation", gLEqCalcButtonState);
  }
  else if (strcmp(line, "STATE,L_EQ_CALC,DONE") == 0) {
    gLEqCalcButtonState = AE_GUI_DONE;
    drawAutoEqStateButton(BOX_L_EQ_CALC, "EQ calculation", gLEqCalcButtonState);
  }
  else if (strcmp(line, "STATE,L_EQ_CALC,ERROR") == 0) {
    gLEqCalcButtonState = AE_GUI_ERROR;
    drawAutoEqStateButton(BOX_L_EQ_CALC, "EQ calculation", gLEqCalcButtonState);
  }
  else if (strcmp(line, "STATE,R_EQ_CALC,START") == 0) {
    // Przygotowane od razu pod kolorowanie prawej linii.
    gREqCalcButtonState = AE_GUI_WORKING;
    drawAutoEqStateButton(BOX_R_EQ_CALC, "EQ calculation", gREqCalcButtonState);
  }
  else if (strcmp(line, "STATE,R_EQ_CALC,DONE") == 0) {
    gREqCalcButtonState = AE_GUI_DONE;
    drawAutoEqStateButton(BOX_R_EQ_CALC, "EQ calculation", gREqCalcButtonState);
  }
  else if (strcmp(line, "STATE,R_EQ_CALC,ERROR") == 0) {
    gREqCalcButtonState = AE_GUI_ERROR;
    drawAutoEqStateButton(BOX_R_EQ_CALC, "EQ calculation", gREqCalcButtonState);
  }
  else if (strcmp(line, "STATE,L_SAVE,START") == 0) {
    gLSaveButtonState = AE_GUI_WORKING;
    drawAutoEqStateButton(BOX_L_SAVE, "Save results", gLSaveButtonState);
  }
  else if (strcmp(line, "STATE,L_SAVE,DONE") == 0) {
    gLSaveButtonState = AE_GUI_DONE;
    clearLeftChannelGuiAfterSaveDone();
    drawAutoEqStateButton(BOX_L_SAVE, "Save results", gLSaveButtonState);
  }
  else if (strcmp(line, "STATE,L_SAVE,ERROR") == 0) {
    gLSaveButtonState = AE_GUI_ERROR;
    drawAutoEqStateButton(BOX_L_SAVE, "Save results", gLSaveButtonState);
  }
  else if (strcmp(line, "STATE,R_SAVE,START") == 0) {
    gRSaveButtonState = AE_GUI_WORKING;
    drawAutoEqStateButton(BOX_R_SAVE, "Save results", gRSaveButtonState);
  }
  else if (strcmp(line, "STATE,R_SAVE,DONE") == 0) {
    gRSaveButtonState = AE_GUI_DONE;
    clearRightChannelGuiAfterSaveDone();
    drawAutoEqStateButton(BOX_R_SAVE, "Save results", gRSaveButtonState);

    if (!gAutoEqSessionLrOnly) {
      finishGuiAfterSeparateRSaveDone();
    }
  }
  else if (strcmp(line, "STATE,R_SAVE,ERROR") == 0) {
    gRSaveButtonState = AE_GUI_ERROR;
    drawAutoEqStateButton(BOX_R_SAVE, "Save results", gRSaveButtonState);
  }
  else if (strcmp(line, "STATE,LR_TEST,START") == 0) {
    gLrButtonState = AE_GUI_DONE;
    gFinishedButtonState = AE_GUI_WORKING;
    gLTestButtonState = AE_GUI_WORKING;
    drawLrOnlyProcessRows();
    drawLrButton();
    drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  }
  else if (strcmp(line, "STATE,LR_TEST,DONE") == 0) {
    gLTestButtonState = AE_GUI_DONE;
    drawLrOnlyProcessRows();
  }
  else if (strcmp(line, "STATE,LR_TEST,ERROR") == 0) {
    gLrButtonState = AE_GUI_ERROR;
    gLTestButtonState = AE_GUI_ERROR;
    drawLrOnlyProcessRows();
    drawLrButton();
  }
  else if (strcmp(line, "STATE,LR_ANALYSIS,START") == 0) {
    gLTestButtonState = AE_GUI_DONE;
    gLAnalysisButtonState = AE_GUI_WORKING;
    gFinishedButtonState = AE_GUI_WORKING;
    drawLrOnlyProcessRows();
    drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  }
  else if (strcmp(line, "STATE,LR_ANALYSIS,DONE") == 0) {
    gLAnalysisButtonState = AE_GUI_DONE;
    drawLrOnlyProcessRows();
  }
  else if (strcmp(line, "STATE,LR_ANALYSIS,ERROR") == 0) {
    gLrButtonState = AE_GUI_ERROR;
    gLAnalysisButtonState = AE_GUI_ERROR;
    drawLrOnlyProcessRows();
    drawLrButton();
  }
  else if (strcmp(line, "STATE,LR_EQ_CALC,START") == 0) {
    gLAnalysisButtonState = AE_GUI_DONE;
    gLEqCalcButtonState = AE_GUI_WORKING;
    gFinishedButtonState = AE_GUI_WORKING;
    drawLrOnlyProcessRows();
    drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  }
  else if (strcmp(line, "STATE,LR_EQ_CALC,DONE") == 0) {
    gLEqCalcButtonState = AE_GUI_DONE;
    drawLrOnlyProcessRows();
  }
  else if (strcmp(line, "STATE,LR_EQ_CALC,ERROR") == 0) {
    gLrButtonState = AE_GUI_ERROR;
    gLEqCalcButtonState = AE_GUI_ERROR;
    drawLrOnlyProcessRows();
    drawLrButton();
  }
  else if (strcmp(line, "STATE,LR_SAVE,START") == 0) {
    gLEqCalcButtonState = AE_GUI_DONE;
    gLSaveButtonState = AE_GUI_WORKING;
    gFinishedButtonState = AE_GUI_WORKING;
    drawLrOnlyProcessRows();
    drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  }
  else if (strcmp(line, "STATE,LR_SAVE,DONE") == 0) {
    finishGuiAfterLrSaveDone();
  }
  else if (strcmp(line, "STATE,LR_SAVE,ERROR") == 0) {
    gLrButtonState = AE_GUI_ERROR;
    gLSaveButtonState = AE_GUI_ERROR;
    gFinishedButtonState = AE_GUI_ERROR;
    drawLrOnlyProcessRows();
    drawLrButton();
    drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  }
  else if (strcmp(line, "STATE,STOP,DONE") == 0) {
    clearAutoEqGuiButtonStates();
    gStopButtonState = AE_GUI_DONE;
    gTuneStarted = false;
    gAutoMicSelectActive = false;
    drawTuningButtons();
  }
  else if (strcmp(line, "STATE,STOP,ERROR") == 0) {
    clearAutoEqGuiButtonStates();
    gStopButtonState = AE_GUI_ERROR;
    gTuneStarted = false;
    gAutoMicSelectActive = false;
    gMicButtonsVisible = false;
    gTuneLoadState = TUNE_NOT_LOADED;
    drawTuningButtons();
  }

  return true;
}

static void clearTargetArea()
{
  // Czyści obszar przycisków Load Tune / Load Mikser / Tune / Mic oraz kreski,
  // ale NIE czyści przycisku Mikser w lewym górnym rogu.
  ER5517.DrawSquare_Fill(24, 76, 440, 192, Black);
  ER5517.DrawSquare_Fill(225, 18, 440, 76, Black);
}

static void drawTuneConnection()
{
  int y = BTN_LOAD_TUNE.y + BTN_LOAD_TUNE.h / 2;
  drawLineColor(rectRight(BTN_LOAD_TUNE), y, BTN_TUNE.x, y, White);
}

static void drawSelectedMicConnection()
{
  if (gSelectedMic == MIC_NONE) return;

  int x = BTN_TUNE.x + BTN_TUNE.w / 2;

  if (gSelectedMic == MIC_OUTSIDE) {
    drawLineColor(x, BTN_TUNE.y, x, rectBottom(BTN_MIC_OUTSIDE), Green);
  }
  else if (gSelectedMic == MIC_INSIDE) {
    drawLineColor(x, rectBottom(BTN_TUNE), x, BTN_MIC_INSIDE.y, Green);
  }
}

static void drawTopButtons()
{
  if (isMixerButtonActive()) {
    drawButton(BTN_MIXER, "Mikser", gFocus == FOCUS_MIXER, White);
  }
  else {
    // Nieaktywny Mikser: caly szary, bez focusa.
    drawButtonEx(BTN_MIXER, "Mikser", false, Gray, DarkGray, Gray);
  }
}

static void drawAutoEqStatusLayout()
{
  // Prawa czesc ekranu Tuning GUI.
  // Przyciski/statusy AutoEQ maja byc niewidoczne przed poprawnym LOAD_TUNE.
  // Czyszczenie jest potrzebne takze przy przejsciu TUNE_LOADED -> TUNE_LOADING/NOT_LOADED,
  // zeby na ekranie nie zostaly stare przyciski z poprzedniego programu DSP.
  ER5517.DrawSquare_Fill(407, 20, 1008, 184, Black);

  if (isAutoEqStatusVisible()) {
    // BOX_LR jest dodatkowo wybieralnym trybem przed startem AutoEQ.
    if (gAutoEqSessionLrOnly || (!gTuneStarted && gLrOnlyModeSelected)) {
      drawLrOnlyProcessRows();
    }
    else {
      drawLeftChannelButton();
      drawLeftTestSignalButton();
      drawAutoEqStateButton(BOX_L_ANALYSIS, "Analysis",       gLAnalysisButtonState);
      drawAutoEqStateButton(BOX_L_EQ_CALC,  "EQ calculation", gLEqCalcButtonState);
      drawAutoEqStateButton(BOX_L_SAVE,     "Save results",   gLSaveButtonState);

      drawAutoEqStateButton(BOX_R,          "R",              gRButtonState);
      drawRightTestSignalButton();
      drawAutoEqStateButton(BOX_R_ANALYSIS, "Analysis",       gRAnalysisButtonState);
      drawAutoEqStateButton(BOX_R_EQ_CALC,  "EQ calculation", gREqCalcButtonState);
      drawAutoEqStateButton(BOX_R_SAVE,     "Save results",   gRSaveButtonState);
    }

    drawBackgroundNoiseButton();
    drawStopButton();
    drawLrButton();
    drawAutoEqStateButton(BOX_FINISHED, "Finished", gFinishedButtonState);
  }

  // Dolny panel logow/wykresow pozostaje widoczny niezaleznie od stanu LOAD_TUNE.
  // Nie zmieniamy jego logiki ani obslugi danych.
  drawLineColor(30, TUNING_SEPARATOR_Y, SCREEN_W - 34, TUNING_SEPARATOR_Y, White);

  // Obszar dolny przygotowany pod Tuning GUI - 2:
  // lewy panel = komunikaty z ESP32,
  // prawa czesc pozostaje na przyszly wykres.
  drawLineColor(rectRight(AUTOEQ_LOG_AREA) + 18,
                TUNING_SEPARATOR_Y + 4,
                rectRight(AUTOEQ_LOG_AREA) + 18,
                SCREEN_H - 28,
                White);

  drawAutoEqLogPanel();
  drawAutoEqGraphs();
}

static void micButtonColors(SelectedMic which,
                            bool readbackIsOne,
                            uint16_t& border,
                            uint16_t& fill,
                            uint16_t& text)
{
  border = White;
  fill = Black;
  text = White;

  if (gSelectedMic == which) {
    border = Green;
    fill = Green;
    text = Black;
    return;
  }

  // ReadBack = 0 oznacza, ze jest sygnal akustyczny >= -40 dB.
  if (!readbackIsOne) {
    border = Yellow;
    fill = Yellow;
    text = Black;
  }
}

static void drawTuningButtons()
{
  clearTargetArea();

  uint16_t loadTuneBorder = White;
  uint16_t loadTuneFill   = Black;
  uint16_t loadTuneText   = White;

  if (gDspLoadFatal) {
    loadTuneBorder = Red;
    loadTuneFill   = DarkGray;
    loadTuneText   = Red;
  }
  else if (gTuneLoadState == TUNE_LOADING) {
    loadTuneBorder = Yellow;
    loadTuneFill   = Yellow;
    loadTuneText   = Black;
  }
  else if (gTuneLoadState == TUNE_LOADED) {
    loadTuneBorder = Green;
    loadTuneFill   = Green;
    loadTuneText   = Black;
  }

  uint16_t loadMikserBorder = White;
  uint16_t loadMikserFill   = Black;
  uint16_t loadMikserText   = White;

  if (gDspLoadFatal) {
    loadMikserBorder = Red;
    loadMikserFill   = DarkGray;
    loadMikserText   = Red;
  }
  else if (!isLoadMikserButtonActive()) {
    loadMikserBorder = DarkGray;
    loadMikserFill   = DarkGray;
    loadMikserText   = Gray;
  }
  else if (gMixerLoadState == MIKSER_LOADING) {
    loadMikserBorder = Yellow;
    loadMikserFill   = Yellow;
    loadMikserText   = Black;
  }
  else if (gMixerLoadState == MIKSER_LOADED) {
    loadMikserBorder = Green;
    loadMikserFill   = Green;
    loadMikserText   = Black;
  }

  drawButtonEx(BTN_LOAD_TUNE, "Load Tune", gFocus == FOCUS_LOAD_TUNE,
               loadTuneBorder, loadTuneFill, loadTuneText);

  drawButtonEx(BTN_LOAD_MIKSER, "Load Mikser", gFocus == FOCUS_LOAD_MIKSER,
               loadMikserBorder, loadMikserFill, loadMikserText);

  if (isTuneVisible()) {
    drawTuneConnection();

    uint16_t tuneBorder = White;
    uint16_t tuneFill = Black;
    uint16_t tuneText = White;

    if (gSelectedMic != MIC_NONE) {
      tuneBorder = Green;
      tuneFill = Green;
      tuneText = Black;
    }
    else if (gTuneStarted) {
      tuneBorder = Yellow;
      tuneFill = Yellow;
      tuneText = Black;
    }

    drawSelectedMicConnection();

    drawButtonEx(BTN_TUNE, "Tune", gFocus == FOCUS_TUNE,
                 tuneBorder, tuneFill, tuneText);

    if (gMicButtonsVisible) {
      uint16_t b, f, t;

      micButtonColors(MIC_OUTSIDE, gMicOutsideReadbackIsOne, b, f, t);
      drawButtonEx(BTN_MIC_OUTSIDE, "Mic Outside", gFocus == FOCUS_MIC_OUTSIDE, b, f, t);

      micButtonColors(MIC_INSIDE, gMicInsideReadbackIsOne, b, f, t);
      drawButtonEx(BTN_MIC_INSIDE, "Mic Inside", gFocus == FOCUS_MIC_INSIDE, b, f, t);
    }
  }

  drawAutoEqStatusLayout();
}

static void updateFocus()
{
  if (!isMixerButtonActive() && gFocus == FOCUS_MIXER) {
    gFocus = FOCUS_LOAD_TUNE;
  }

  if (!isLoadMikserButtonActive() && gFocus == FOCUS_LOAD_MIKSER) {
    gFocus = isTuneVisible() ? FOCUS_TUNE : FOCUS_LOAD_TUNE;
  }

  if (!isTuneVisible() &&
      (gFocus == FOCUS_TUNE ||
       gFocus == FOCUS_MIC_OUTSIDE ||
       gFocus == FOCUS_MIC_INSIDE ||
       gFocus == FOCUS_STOP ||
       gFocus == FOCUS_LR)) {
    gFocus = FOCUS_LOAD_TUNE;
  }

  if (gFocus == FOCUS_LR && !isLrModeToggleAvailable()) {
    gFocus = isTuneVisible() ? FOCUS_TUNE : FOCUS_LOAD_TUNE;
  }

  if ((gFocus == FOCUS_DATA_LR || gFocus == FOCUS_DATA_LRONLY) &&
      !autoEqDataReviewAvailable()) {
    gFocus = FOCUS_AUTOEQ_SCROLL;
  }

  drawTopButtons();
  drawTuningButtons();
}


static const Rect& targetCurveButtonRect(uint8_t index)
{
  if (index == TARGET_CURVE_LIVE_PA)      return CURVE_BTN_LIVE;
  if (index == TARGET_CURVE_HOUSE)        return CURVE_BTN_HOUSE;
  if (index == TARGET_CURVE_LIVE_PA_DEEP) return CURVE_BTN_LIVE_DEEP;
  if (index == TARGET_CURVE_HARMAN)       return CURVE_BTN_HARMAN;
  if (index == TARGET_CURVE_SPEECH)       return CURVE_BTN_SPEECH;
  return CURVE_BTN_FLAT;
}

static const char* targetCurveLabel(uint8_t index)
{
  if (index == TARGET_CURVE_LIVE_PA)      return "Live PA";
  if (index == TARGET_CURVE_HOUSE)        return "Home";
  if (index == TARGET_CURVE_LIVE_PA_DEEP) return "Live PA\nDeep";
  if (index == TARGET_CURVE_HARMAN)       return "Harman";
  if (index == TARGET_CURVE_SPEECH)       return "Speech";
  return "Flat";
}

static const char* targetCurveCode(uint8_t index)
{
  if (index == TARGET_CURVE_LIVE_PA)      return "LIVE_PA";
  if (index == TARGET_CURVE_HOUSE)        return "HOUSE";
  if (index == TARGET_CURVE_LIVE_PA_DEEP) return "LIVE_PA_DEEP";
  if (index == TARGET_CURVE_HARMAN)       return "HARMAN";
  if (index == TARGET_CURVE_SPEECH)       return "SPEECH";
  return "FLAT";
}

static uint16_t targetCurveColor(uint8_t index)
{
  if (index == TARGET_CURVE_LIVE_PA)      return Red;
  if (index == TARGET_CURVE_HOUSE)        return Magenta;
  if (index == TARGET_CURVE_LIVE_PA_DEEP) return Green;
  if (index == TARGET_CURVE_HARMAN)       return Brown;
  if (index == TARGET_CURVE_SPEECH)       return Blue;
  return Orange;
}

static const float* targetCurvePreviewValues(uint8_t index)
{
  static const float flat[16] = {
     0.0f,  0.0f,  0.0f,  0.0f,
     0.0f,  0.0f,  0.0f,  0.0f,
     0.0f,  0.0f,  0.0f,  0.0f,
     0.0f,  0.0f,  0.0f,  0.0f
  };

  static const float house[16] = {
    +4.0f, +3.5f, +3.0f, +2.5f,
    +2.0f, +1.5f, +1.0f, +0.5f,
     0.0f, -0.5f, -1.0f,  0.0f,
    +0.8f, +1.5f, +2.2f, +3.0f
  };

  static const float harman[16] = {
    +5.5f, +5.0f, +4.5f, +3.8f,
    +3.0f, +2.2f, +1.5f, +0.8f,
     0.0f, -0.3f, -0.6f, -0.9f,
    -1.1f, -1.2f, -1.3f, -1.5f
  };

  static const float speech[16] = {
    -2.0f, -1.5f, -1.0f, -0.5f,
     0.0f, +0.5f, +1.0f, +1.5f,
    +2.0f, +2.0f, +1.5f, +1.0f,
    +0.5f,  0.0f, -0.5f, -1.0f
  };

  static const float livePa[16] = {
    +3.0f, +3.0f, +2.5f, +2.0f,
    +1.2f, +0.5f,  0.0f,  0.0f,
     0.0f,  0.0f, +0.3f, +0.6f,
    +0.8f, +1.0f, +1.0f, +0.8f
  };

  static const float livePaDeep[16] = {
    +6.0f, +4.0f, +3.0f, +2.0f,
    +1.0f,  0.0f,  0.0f,  0.0f,
     0.0f,  0.0f,  0.0f, -3.0f,
    -1.0f, +1.0f, +2.0f, +3.0f
  };

  if (index == TARGET_CURVE_LIVE_PA)      return livePa;
  if (index == TARGET_CURVE_HOUSE)        return house;
  if (index == TARGET_CURVE_LIVE_PA_DEEP) return livePaDeep;
  if (index == TARGET_CURVE_HARMAN)       return harman;
  if (index == TARGET_CURVE_SPEECH)       return speech;
  return flat;
}

static int targetCurvePreviewY(const Rect& plot, float valueDb)
{
  if (valueDb > 12.0f) valueDb = 12.0f;
  if (valueDb < -12.0f) valueDb = -12.0f;

  float norm = (12.0f - valueDb) / 24.0f;
  return plot.y + (int)(norm * (float)plot.h + 0.5f);
}

static int targetCurvePreviewX(const Rect& plot, uint8_t pointIndex)
{
  if (pointIndex >= 15) return rectRight(plot);
  return plot.x + (int)(((long)plot.w * pointIndex) / 15L);
}

static void drawTargetCurvePreviewLine(int x0, int y0, int x1, int y1, uint16_t color)
{
  // Lekko grubsza linia tylko w malych wykresach wyboru krzywej.
  drawLineColor(x0, y0, x1, y1, color);
  drawLineColor(x0, y0 - 1, x1, y1 - 1, color);
}

static void drawTargetCurveChart(const Rect& card, uint8_t index, uint16_t bgColor)
{
  Rect plot = { card.x + 178, card.y + 22, card.w - 198, card.h - 48 };

  fillRectArea(plot, bgColor);
  drawRectLinesColor(plot.x, plot.y, rectRight(plot), rectBottom(plot), DarkGray);

  // Linie pomocnicze: +12, +6, 0, -6, -12 dB.
  for (uint8_t i = 0; i < 5; i++)
  {
    float db = 12.0f - 6.0f * (float)i;
    int y = targetCurvePreviewY(plot, db);
    uint16_t gridColor = (i == 2) ? Gray : DarkGray;
    drawLineColor(plot.x, y, rectRight(plot), y, gridColor);
  }

  // Kilka pionowych linii orientacyjnych.
  for (uint8_t i = 1; i < 4; i++)
  {
    int x = plot.x + (plot.w * i) / 4;
    drawLineColor(x, plot.y, x, rectBottom(plot), DarkGray);
  }

  drawTextColorBg(plot.x - 30, plot.y - 2, "+12", Black, bgColor);
  drawTextColorBg(plot.x - 22, plot.y + plot.h / 2 - 8, "0", Black, bgColor);
  drawTextColorBg(plot.x - 30, rectBottom(plot) - 12, "-12", Black, bgColor);

  const float* v = targetCurvePreviewValues(index);
  uint16_t lineColor = targetCurveColor(index);

  int lastX = targetCurvePreviewX(plot, 0);
  int lastY = targetCurvePreviewY(plot, v[0]);
  for (uint8_t i = 1; i < 16; i++)
  {
    int x = targetCurvePreviewX(plot, i);
    int y = targetCurvePreviewY(plot, v[i]);
    drawTargetCurvePreviewLine(lastX, lastY, x, y, lineColor);
    lastX = x;
    lastY = y;
  }

  drawTextColorBg(plot.x, rectBottom(plot) + 6, "100", Black, bgColor);
  drawTextColorBg(plot.x + plot.w / 2 - 8, rectBottom(plot) + 6, "1k", Black, bgColor);
  drawTextColorBg(rectRight(plot) - 24, rectBottom(plot) + 6, "10k", Black, bgColor);
}

static uint16_t blendWithWhite565(uint16_t color, uint8_t colorPercent)
{
  if (colorPercent > 100) colorPercent = 100;

  uint16_t r = (color >> 11) & 0x1F;
  uint16_t g = (color >> 5) & 0x3F;
  uint16_t b = color & 0x1F;

  r = (uint16_t)((31UL * (100 - colorPercent) + r * colorPercent) / 100UL);
  g = (uint16_t)((63UL * (100 - colorPercent) + g * colorPercent) / 100UL);
  b = (uint16_t)((31UL * (100 - colorPercent) + b * colorPercent) / 100UL);

  return (uint16_t)((r << 11) | (g << 5) | b);
}

static uint16_t targetCurveSoftColor(uint8_t index)
{
  // Delikatny kolor tla: ok. 22% koloru krzywej zmieszane z biela.
  return blendWithWhite565(targetCurveColor(index), 22);
}

static void drawTargetCurveTileEx(uint8_t index, bool selectedFlash)
{
  const Rect& r = targetCurveButtonRect(index);
  bool focused = (gTargetCurveFocusIndex == index);

  uint16_t cardFill = selectedFlash ? targetCurveSoftColor(index) : White;
  uint16_t border = selectedFlash ? targetCurveColor(index) : (focused ? Yellow : DarkGray);
  uint16_t inner = focused ? FocusColor : Gray;

  fillRectArea(r, cardFill);
  drawRectLinesColor(r.x, r.y, rectRight(r), rectBottom(r), border);
  drawRectLinesColor(r.x + 2, r.y + 2, rectRight(r) - 2, rectBottom(r) - 2, inner);

  if (selectedFlash) {
    // Dodatkowa, grubsza ramka w kolorze krzywej jako potwierdzenie wyboru.
    drawRectLinesColor(r.x + 5, r.y + 5, rectRight(r) - 5, rectBottom(r) - 5, targetCurveColor(index));
  }

  if (index == TARGET_CURVE_LIVE_PA_DEEP)
  {
    drawTextColorBg(r.x + 18, r.y + 48, "Live PA", Black, cardFill);
    drawTextColorBg(r.x + 18, r.y + 74, "Deep", Black, cardFill);
  }
  else
  {
    drawTextColorBg(r.x + 18, r.y + 62, targetCurveLabel(index), Black, cardFill);
  }

  drawTargetCurveChart(r, index, cardFill);
}

static void drawTargetCurveTile(uint8_t index)
{
  drawTargetCurveTileEx(index, false);
}

static void flashSelectedTargetCurveTile(uint8_t index)
{
  // Wizualne potwierdzenie wyboru kafelka: delikatne kolorowe tlo przez 1 s.
  drawTargetCurveTileEx(index, true);
  delay(1000);
}

static void drawTargetCurveDialog()
{
  // Pelnoekranowe okno wyboru krzywej.
  // Kazde pole jest aktywne dotykowo i ma wlasny focus dla joysticka.
  fillRectArea(CURVE_POPUP, DarkGray);
  drawRectLinesColor(CURVE_POPUP.x, CURVE_POPUP.y,
                     rectRight(CURVE_POPUP), rectBottom(CURVE_POPUP), White);
  drawRectLinesColor(CURVE_POPUP.x + 3, CURVE_POPUP.y + 3,
                     rectRight(CURVE_POPUP) - 3, rectBottom(CURVE_POPUP) - 3, Yellow);

  for (uint8_t i = 0; i < TARGET_CURVE_COUNT; i++)
  {
    drawTargetCurveTile(i);
  }
}

static void showTargetCurveDialog()
{
  if (!isTuneVisible()) return;

  gTuneAccuracyDialogVisible = false;
  gTargetCurveDialogVisible = true;
  gTargetCurveFocusIndex = (uint8_t)gSelectedTargetCurve;

  Serial.println("[TUNING] Tune pressed - wybor charakterystyki docelowej");
  drawTargetCurveDialog();
}
static const char* tuneAccuracyCode(uint8_t index)
{
  return index == TUNE_ACCURACY_COARSE ? "COARSE" : "PRECISE";
}

static void drawTuneAccuracyTile(const Rect& r,
                                 const char* title,
                                 const char* maxText,
                                 bool focused,
                                 bool selectedFlash)
{
  uint16_t fill = selectedFlash ? Gray : White;
  uint16_t border = selectedFlash ? Green : (focused ? Yellow : DarkGray);
  uint16_t inner = focused ? FocusColor : Gray;

  fillRectArea(r, fill);
  drawRectLinesColor(r.x, r.y, rectRight(r), rectBottom(r), border);
  drawRectLinesColor(r.x + 3, r.y + 3, rectRight(r) - 3, rectBottom(r) - 3, inner);

  drawTextColorBg(r.x + 34, r.y + 38, title, Black, fill);
  drawTextColorBg(r.x + 34, r.y + 82, maxText, Black, fill);
}

static void drawTuneAccuracyDialog()
{
  fillRectArea(ACCURACY_POPUP, DarkGray);
  drawRectLinesColor(ACCURACY_POPUP.x, ACCURACY_POPUP.y,
                     rectRight(ACCURACY_POPUP), rectBottom(ACCURACY_POPUP), White);
  drawRectLinesColor(ACCURACY_POPUP.x + 3, ACCURACY_POPUP.y + 3,
                     rectRight(ACCURACY_POPUP) - 3, rectBottom(ACCURACY_POPUP) - 3, Yellow);

  drawTextColorBg(ACCURACY_POPUP.x + 205, ACCURACY_POPUP.y + 42,
                  "DOKLADNOSC STROJENIA", White, DarkGray);

  drawTuneAccuracyTile(ACCURACY_BTN_PRECISE,
                       "Pomiar dokladny",
                       "MAX <= 1.50 dB",
                       gTuneAccuracyFocusIndex == TUNE_ACCURACY_PRECISE,
                       false);

  drawTuneAccuracyTile(ACCURACY_BTN_COARSE,
                       "Pomiar zgrubny",
                       "MAX <= 2.50 dB",
                       gTuneAccuracyFocusIndex == TUNE_ACCURACY_COARSE,
                       false);
}

static void showTuneAccuracyDialog()
{
  if (!isTuneVisible()) return;

  gTuneAccuracyDialogVisible = true;
  gTuneAccuracyFocusIndex = (uint8_t)gSelectedTuneAccuracy;

  // Czyścimy okno krzywych i pokazujemy drugi, prostszy krok wyboru.
  fillRectArea(OUTER, Black);
  drawTuningButtons();
  drawTuneAccuracyDialog();

  Serial.println("[TUNING] Wybor dokladnosci: PRECISE albo COARSE");
}

static void startTuneAfterAccuracySelection()
{
  if (!isTuneVisible()) return;

  gSelectedTuneAccuracy = (TuneAccuracyMode)gTuneAccuracyFocusIndex;

  // Krotkie wizualne potwierdzenie wyboru.
  if (gSelectedTuneAccuracy == TUNE_ACCURACY_PRECISE)
  {
    drawTuneAccuracyTile(ACCURACY_BTN_PRECISE,
                         "Pomiar dokladny",
                         "MAX <= 1.50 dB",
                         true,
                         true);
  }
  else
  {
    drawTuneAccuracyTile(ACCURACY_BTN_COARSE,
                         "Pomiar zgrubny",
                         "MAX <= 2.50 dB",
                         true,
                         true);
  }
  delay(500);

  gTuneAccuracyDialogVisible = false;

  // Punkt C: zatrzaskujemy tryb dla calej sesji, takze dla opoznionego zapisu SD.
  gAutoEqSessionLrOnly = gLrOnlyModeSelected;
  gAutoEqDisplayLrOnly = gAutoEqSessionLrOnly;

  // Kazda nowa sesja startuje od intuicyjnego widoku operatora RESPONSE.
  gAutoEqGraphErrorMode = false;

  fillRectArea(OUTER, Black);
  drawTuningButtons();
  drawAutoEqLogPanel();

  Serial.print("[TUNING] Target curve selected: ");
  Serial.println(targetCurveCode((uint8_t)gSelectedTargetCurve));
  Serial.print("[TUNING] Accuracy selected: ");
  Serial.println(tuneAccuracyCode((uint8_t)gSelectedTuneAccuracy));

  // Nowe strojenie = nowa lista komunikatow na lewym panelu.
  clearAutoEqLogBuffer();
  clearAutoEqBestBandBuffer();
  clearAutoEqFirstBandBuffer();
  clearAutoEqGraphArchives();
  clearAutoEqGuiButtonStates();
  gStopButtonState = AE_GUI_IDLE;
  gAutoEqCurrentChannel[0] = '\0';
  gAutoEqSavePending = false;
  gAutoEqPendingSummaryLine[0] = '\0';
  autoEqDeleteSdResultsForNewTune();
  drawAutoEqLogPanel();
  drawAutoEqGraphs();

  char cmd[64];
  snprintf(cmd, sizeof(cmd), "TUNE_START,%s,%s,%s",
           targetCurveCode((uint8_t)gSelectedTargetCurve),
           gAutoEqSessionLrOnly ? "LR" : "SEPARATE",
           tuneAccuracyCode((uint8_t)gSelectedTuneAccuracy));

  Serial.print("[POINT C] Start AutoEQ mode=");
  Serial.print(gAutoEqSessionLrOnly ? "LR_ONLY" : "SEPARATE_L_R");
  Serial.print(" accuracy=");
  Serial.println(tuneAccuracyCode((uint8_t)gSelectedTuneAccuracy));

  sendCommandToESP32(cmd);

  gTuneStarted = true;
  gMicButtonsVisible = true;
  gSelectedMic = MIC_NONE;
  gAutoMicSelectActive = true;
  gAutoMicSelectStartMs = millis();
  gFocus = FOCUS_MIC_OUTSIDE;
  updateFocus();
}

static void startTuneAfterTargetCurveSelection()
{
  if (!isTuneVisible()) return;

  gSelectedTargetCurve = (TargetCurveProfile)gTargetCurveFocusIndex;
  gAutoEqCurrentCurveIndex = (uint8_t)gSelectedTargetCurve;

  flashSelectedTargetCurveTile((uint8_t)gSelectedTargetCurve);

  gTargetCurveDialogVisible = false;

  Serial.print("[TUNING] Target curve selected: ");
  Serial.println(targetCurveCode((uint8_t)gSelectedTargetCurve));

  // Drugi krok operatora: wybor dokladnosci. Dopiero po nim wysylamy TUNE_START.
  showTuneAccuracyDialog();
}


static void startLoadTune()
{
  if (gDspLoadFatal) {
    Serial.println("[TUNING] Load Tune ignored - DSP LOAD FATAL, wymagany reset calosci");
    return;
  }

  gTuneLoadState = TUNE_LOADING;
  gMixerLoadState = MIKSER_NOT_LOADED;
  gTuneStarted = false;
  gTargetCurveDialogVisible = false;
  gTuneAccuracyDialogVisible = false;
  gSelectedTuneAccuracy = TUNE_ACCURACY_PRECISE;
  gTuneAccuracyFocusIndex = TUNE_ACCURACY_PRECISE;
  gLrOnlyModeSelected = false;
  gAutoEqSessionLrOnly = false;
  clearAutoEqGuiButtonStates();
  gStopButtonState = AE_GUI_IDLE;
  gMicButtonsVisible = false;
  gSelectedMic = MIC_NONE;
  gAutoMicSelectActive = false;
  gAutoMicSelectStartMs = 0;
  gFocus = FOCUS_LOAD_TUNE;
  updateFocus();

  Serial.println("[TUNING] Load Tune pressed");
  sendCommandToESP32("LOAD_TUNE");
}

static void startLoadMikser()
{
  if (gDspLoadFatal) {
    Serial.println("[TUNING] Load Mikser ignored - DSP LOAD FATAL, wymagany reset calosci");
    return;
  }

  if (!isLoadMikserButtonActive()) {
    Serial.println("[TUNING] Load Mikser ignored - AutoEQ trwa");
    return;
  }

  gMixerLoadState = MIKSER_LOADING;
  gTuneStarted = false;
  gTargetCurveDialogVisible = false;
  gTuneAccuracyDialogVisible = false;
  gMicButtonsVisible = false;
  gSelectedMic = MIC_NONE;
  gAutoMicSelectActive = false;
  gAutoMicSelectStartMs = 0;
  gFocus = FOCUS_LOAD_MIKSER;
  updateFocus();

  Serial.println("[TUNING] Load Mikser pressed");
  sendCommandToESP32("LOAD_MIKSER");
}

static void startTune()
{
  showTargetCurveDialog();
}


static bool micButtonCanBeSelected(SelectedMic mic)
{
  if (!gMicButtonsVisible) return false;

  // Pozwalamy operatorowi wybrać mikrofon ręcznie
  // nawet wtedy, gdy automatyka nie wykryła jeszcze sygnału.

  if (mic == MIC_INSIDE) {
    return true;
  }

  if (mic == MIC_OUTSIDE) {
    return true;
  }

  return false;
}

static void selectMic(SelectedMic mic)
{
  if (!micButtonCanBeSelected(mic)) {
    Serial.println("[TUNING] Mic button ignored - brak sygnalu >= -40 dB");
    return;
  }

  if (gAutoEqExpectedBestBands == 0) gAutoEqSdMic = mic;
  gSelectedMic = mic;
  gAutoMicSelectActive = false;

  if (mic == MIC_INSIDE) {
    gFocus = FOCUS_MIC_INSIDE;
    Serial.println("[TUNING] Wybrano Mic Inside");
    if (gAutoEqExpectedBestBands == 0) gAutoEqSdMic = MIC_INSIDE;
    sendCommandToESP32("MIC_INSIDE");
  }
  else if (mic == MIC_OUTSIDE) {
    gFocus = FOCUS_MIC_OUTSIDE;
    Serial.println("[TUNING] Wybrano Mic Outside");
    if (gAutoEqExpectedBestBands == 0) gAutoEqSdMic = MIC_OUTSIDE;
    sendCommandToESP32("MIC_OUTSIDE");
  }

  updateFocus();
}

static void autoSelectMicAfterDelay()
{
  if (!gAutoMicSelectActive) return;
  if (!gTuneStarted) return;
  if (!gMicButtonsVisible) return;
  if (gSelectedMic != MIC_NONE) {
    gAutoMicSelectActive = false;
    return;
  }

  if (millis() - gAutoMicSelectStartMs < AUTO_MIC_SELECT_DELAY_MS) return;

  gAutoMicSelectActive = false;

  bool outsideActive = !gMicOutsideReadbackIsOne;
  bool insideActive  = !gMicInsideReadbackIsOne;

  Serial.print("[TUNING AUTO] 5s minelo. Outside=");
  Serial.print(outsideActive ? "SIGNAL" : "NO_SIGNAL");
  Serial.print(" Inside=");
  Serial.println(insideActive ? "SIGNAL" : "NO_SIGNAL");

  // Zasady automatu:
  // 1) Outside=1, Inside=0 -> Mic Outside: Nx1-1_2=1, Nx1-1_4=1
  // 2) Outside=0, Inside=0 -> brak toru:    Nx1-1_2=0, Nx1-1_4=0
  // 3) Outside=0, Inside=1 -> Mic Inside:  Nx1-1_2=0, Nx1-1_4=1
  // 4) Outside=1, Inside=1 -> Mic Inside:  Nx1-1_2=0, Nx1-1_4=1
  if (insideActive) {
    gSelectedMic = MIC_INSIDE;
    gFocus = FOCUS_MIC_INSIDE;
    Serial.println("[TUNING AUTO] Wybrano automatycznie: Mic Inside");
    if (gAutoEqExpectedBestBands == 0) gAutoEqSdMic = MIC_INSIDE;
    sendCommandToESP32("MIC_INSIDE");
  }
  else if (outsideActive) {
    gSelectedMic = MIC_OUTSIDE;
    gFocus = FOCUS_MIC_OUTSIDE;
    Serial.println("[TUNING AUTO] Wybrano automatycznie: Mic Outside");
    if (gAutoEqExpectedBestBands == 0) gAutoEqSdMic = MIC_OUTSIDE;
    sendCommandToESP32("MIC_OUTSIDE");
  }
  else {
    gSelectedMic = MIC_NONE;
    gFocus = FOCUS_TUNE;
    Serial.println("[TUNING AUTO] Brak sygnalu. Blokuje tor pomiarowy.");
    if (gAutoEqExpectedBestBands == 0) gAutoEqSdMic = MIC_NONE;
    sendCommandToESP32("MIC_NONE");
  }

  updateFocus();
}

} // namespace


static void autoEqDumpOneFileToSerial(const char* path)
{
  if (path == nullptr) return;

  Serial.println();
  Serial.print("===== ");
  Serial.print(path);
  Serial.println(" =====");

  File f = SD.open(path, FILE_READ);
  if (!f) {
    Serial.print("[SD DUMP] Brak pliku albo nie moge otworzyc: ");
    Serial.println(path);
    Serial.println("===== END =====");
    return;
  }

  while (f.available()) {
    Serial.write(f.read());
  }

  f.close();

  Serial.println();
  Serial.println("===== END =====");
}

static void autoEqDumpAllFilesToSerial()
{
  Serial.println();
  Serial.println("=================================");
  Serial.println("[SD DUMP] AutoEQ - start odczytu");
  Serial.println("=================================");

  autoEqEnsureSdReady("DUMP_AE");

  autoEqDumpOneFileToSerial(AUTOEQ_SD_L_PATH);
  autoEqDumpOneFileToSerial(AUTOEQ_SD_R_PATH);
  autoEqDumpOneFileToSerial(AUTOEQ_SD_LR_PATH);
  autoEqDumpOneFileToSerial(AUTOEQ_SD_L_FINAL_PATH);
  autoEqDumpOneFileToSerial(AUTOEQ_SD_R_FINAL_PATH);

  Serial.println();
  Serial.println("=================================");
  Serial.println("[SD DUMP] AutoEQ - koniec odczytu");
  Serial.println("=================================");
}

static void autoEqHandleSerialCommand(const char* cmd)
{
  if (cmd == nullptr) return;

  if (strcmp(cmd, "DUMP_AE") == 0) {
    autoEqDumpAllFilesToSerial();
    return;
  }

  if (strcmp(cmd, "DUMP_AE_L") == 0) {
    autoEqDumpOneFileToSerial(AUTOEQ_SD_L_PATH);
    return;
  }

  if (strcmp(cmd, "DUMP_AE_R") == 0) {
    autoEqDumpOneFileToSerial(AUTOEQ_SD_R_PATH);
    return;
  }

  if (strcmp(cmd, "DUMP_AE_LR") == 0) {
    autoEqDumpOneFileToSerial(AUTOEQ_SD_LR_PATH);
    return;
  }

  if (strcmp(cmd, "DUMP_AE_LF") == 0) {
    autoEqDumpOneFileToSerial(AUTOEQ_SD_L_FINAL_PATH);
    return;
  }

  if (strcmp(cmd, "DUMP_AE_RF") == 0) {
    autoEqDumpOneFileToSerial(AUTOEQ_SD_R_FINAL_PATH);
    return;
  }
}

static void autoEqPollSerialDumpCommand()
{
  static char cmd[24];
  static uint8_t pos = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\r' || c == '\n') {
      if (pos > 0) {
        cmd[pos] = '\0';
        autoEqHandleSerialCommand(cmd);
        pos = 0;
      }
      continue;
    }

    if (pos < sizeof(cmd) - 1) {
      cmd[pos++] = c;
    }
    else {
      // Zbyt dluga komenda - kasujemy bufor, zeby nie wykonac smieci.
      pos = 0;
    }
  }
}

static bool autoEqReloadResultsFromSdToGui();
static bool autoEqLoadSavedSeparateResultsToGui();
static bool autoEqLoadSavedLrResultToGui();

void initTuningScreen()
{
  gFocus = FOCUS_MIXER;
  gTuneLoadState = TUNE_NOT_LOADED;
  gMixerLoadState = MIKSER_NOT_LOADED;
  gTuneStarted = false;
  gTargetCurveDialogVisible = false;
  gTuneAccuracyDialogVisible = false;
  gSelectedTuneAccuracy = TUNE_ACCURACY_PRECISE;
  gTuneAccuracyFocusIndex = TUNE_ACCURACY_PRECISE;
  gLrOnlyModeSelected = false;
  gAutoEqSessionLrOnly = false;
  gAutoEqDisplayLrOnly = false;
  gAutoEqGraphErrorMode = false;
  gMicButtonsVisible = false;
  gMicOutsideReadbackIsOne = true;
  gMicInsideReadbackIsOne = true;
  gSelectedMic = MIC_NONE;
  gAutoMicSelectActive = false;
  gAutoMicSelectStartMs = 0;
  clearAutoEqLogBuffer();
  clearAutoEqBestBandBuffer();
  clearAutoEqFirstBandBuffer();
  gAutoEqCurrentChannel[0] = '\0';
  clearAutoEqGuiButtonStates();
  gStopButtonState = AE_GUI_IDLE;
  gAutoEqSavePending = false;
  gAutoEqPendingSummaryLine[0] = '\0';

  ER5517.DrawSquare_Fill(0, 0, SCREEN_W, SCREEN_H, Black);

  drawRectLines(OUTER);
  drawTopButtons();
  drawTuningButtons();

  // Odtworz ostatnie wyniki tak samo jak po nacisnieciu Data L-R.
  // Ta sciezka wczytuje FIRST/BEST i odtwarza Reference Level L/R przed rysowaniem.
  // Tylko odczyt SD i GUI; nie laduje programu DSP ani nie uruchamia strojenia.
  autoEqLoadSavedSeparateResultsToGui();

  // Nie rysujemy juz napisow testowych pod przyciskami,
  // bo ten obszar ma pozostac wolny na przyszle logi/wyniki AutoEQ.
}

static void autoEqProcessPendingSdSave();

void handleTuningJoystick()
{
  autoEqPollSerialDumpCommand();
  autoEqProcessPendingSdSave();
  updateRollbackStopFlash();

  autoSelectMicAfterDelay();

  Direction dir = readJoystick();

  if (dir == NONE) return;

  if (gTargetCurveDialogVisible) {
    // Focus w oknie krzywych jest ulozony tak jak kafelki:
    // 0 Flat       1 Live PA
    // 2 Home       3 Live PA Deep
    // 4 Harman     5 Speech
    if (dir == UP) {
      if (gTargetCurveFocusIndex >= 2) gTargetCurveFocusIndex -= 2;
      else gTargetCurveFocusIndex += 4;
      drawTargetCurveDialog();
      return;
    }

    if (dir == DOWN) {
      if (gTargetCurveFocusIndex + 2 < TARGET_CURVE_COUNT) gTargetCurveFocusIndex += 2;
      else gTargetCurveFocusIndex = gTargetCurveFocusIndex % 2;
      drawTargetCurveDialog();
      return;
    }

    if (dir == LEFT || dir == RIGHT) {
      if ((gTargetCurveFocusIndex % 2) == 0) gTargetCurveFocusIndex++;
      else gTargetCurveFocusIndex--;
      drawTargetCurveDialog();
      return;
    }

    if (dir == PRESS) {
      startTuneAfterTargetCurveSelection();
      return;
    }
  }

  if (gTuneAccuracyDialogVisible) {
    if (dir == LEFT || dir == UP) {
      gTuneAccuracyFocusIndex = TUNE_ACCURACY_PRECISE;
      drawTuneAccuracyDialog();
      return;
    }

    if (dir == RIGHT || dir == DOWN) {
      gTuneAccuracyFocusIndex = TUNE_ACCURACY_COARSE;
      drawTuneAccuracyDialog();
      return;
    }

    if (dir == PRESS) {
      startTuneAfterAccuracySelection();
      return;
    }

    return;
  }

  // Obsługa suwaka lewego panelu przez joystick.
  // To zmienia tylko przewijanie tekstu na ekranie DUE.
  // Nie wysyła żadnej komendy do ESP32 i nie wpływa na strojenie.
  if (gFocus == FOCUS_AUTOEQ_SCROLL) {
    if (dir == UP) {
      autoEqScrollByLines(-1);
      return;
    }

    if (dir == DOWN) {
      autoEqScrollByLines(1);
      return;
    }

    if (dir == LEFT) {
      gFocus = isLoadMikserButtonActive() ? FOCUS_LOAD_MIKSER : FOCUS_LOAD_TUNE;
      updateFocus();
      return;
    }

    if (dir == RIGHT) {
      if (autoEqDataReviewAvailable()) {
        gFocus = FOCUS_DATA_LR;
      }
      else if (isTuneVisible()) {
        gFocus = FOCUS_TUNE;
      }
      else {
        gFocus = FOCUS_LOAD_TUNE;
      }
      updateFocus();
      return;
    }

    if (dir == PRESS) {
      return;
    }
  }

  if (gFocus == FOCUS_DATA_LR || gFocus == FOCUS_DATA_LRONLY) {
    if (!autoEqDataReviewAvailable()) {
      gFocus = FOCUS_AUTOEQ_SCROLL;
      updateFocus();
      return;
    }

    if (dir == UP || dir == DOWN) {
      gFocus = (gFocus == FOCUS_DATA_LR) ? FOCUS_DATA_LRONLY : FOCUS_DATA_LR;
      updateFocus();
      return;
    }

    if (dir == LEFT) {
      gFocus = FOCUS_AUTOEQ_SCROLL;
      updateFocus();
      return;
    }

    if (dir == RIGHT) {
      gFocus = isTuneVisible() ? FOCUS_TUNE : FOCUS_LOAD_TUNE;
      updateFocus();
      return;
    }

    if (dir == PRESS) {
      if (gFocus == FOCUS_DATA_LR) autoEqLoadSavedSeparateResultsToGui();
      else autoEqLoadSavedLrResultToGui();
      updateFocus();
      return;
    }
  }

  if (dir == UP) {
    if (gFocus == FOCUS_LOAD_MIKSER) {
      gFocus = FOCUS_LOAD_TUNE;
      updateFocus();
    }
    else if (gFocus == FOCUS_LOAD_TUNE && isMixerButtonActive()) {
      gFocus = FOCUS_MIXER;
      updateFocus();
    }
    else if (gFocus == FOCUS_MIC_INSIDE) {
      gFocus = FOCUS_TUNE;
      updateFocus();
    }
    else if (gFocus == FOCUS_TUNE && gMicButtonsVisible) {
      gFocus = FOCUS_MIC_OUTSIDE;
      updateFocus();
    }
    else if (gFocus == FOCUS_STOP) {
      gFocus = FOCUS_TUNE;
      updateFocus();
    }
    return;
  }

  if (dir == DOWN) {
    if (gFocus == FOCUS_MIXER) {
      gFocus = FOCUS_LOAD_TUNE;
      updateFocus();
    }
    else if (gFocus == FOCUS_LOAD_TUNE) {
      gFocus = isLoadMikserButtonActive() ? FOCUS_LOAD_MIKSER : FOCUS_AUTOEQ_SCROLL;
      updateFocus();
    }
    else if (gFocus == FOCUS_LOAD_MIKSER) {
      gFocus = FOCUS_AUTOEQ_SCROLL;
      updateFocus();
    }
    else if (gFocus == FOCUS_MIC_OUTSIDE) {
      gFocus = FOCUS_TUNE;
      updateFocus();
    }
    else if (gFocus == FOCUS_TUNE && gMicButtonsVisible) {
      gFocus = FOCUS_MIC_INSIDE;
      updateFocus();
    }
    else if (gFocus == FOCUS_STOP) {
      gFocus = FOCUS_TUNE;
      updateFocus();
    }
    return;
  }

  if (dir == LEFT) {
    if (gFocus == FOCUS_TUNE || gFocus == FOCUS_MIC_OUTSIDE || gFocus == FOCUS_MIC_INSIDE) {
      gFocus = FOCUS_LOAD_TUNE;
      updateFocus();
    }
    else if (gFocus == FOCUS_STOP) {
      gFocus = FOCUS_TUNE;
      updateFocus();
    }
    else if (gFocus == FOCUS_LR) {
      gFocus = FOCUS_STOP;
      updateFocus();
    }
    return;
  }

  if (dir == RIGHT) {
    if (gFocus == FOCUS_LOAD_TUNE && isTuneVisible()) {
      gFocus = FOCUS_TUNE;
      updateFocus();
    }
    else if (gFocus == FOCUS_TUNE && isTuneVisible()) {
      gFocus = FOCUS_STOP;
      updateFocus();
    }
    else if (gFocus == FOCUS_STOP && isLrModeToggleAvailable()) {
      gFocus = FOCUS_LR;
      updateFocus();
    }
    else if (gFocus == FOCUS_LR) {
      gFocus = FOCUS_STOP;
      updateFocus();
    }
    else if (gFocus == FOCUS_LOAD_MIKSER) {
      gFocus = FOCUS_AUTOEQ_SCROLL;
      updateFocus();
    }
    return;
  }

  if (dir == PRESS) {
    if (gFocus == FOCUS_MIXER) {
      if (isMixerButtonActive()) {
        setScreen(MIXER);
      }
      return;
    }

    if (gFocus == FOCUS_LOAD_TUNE) {
      startLoadTune();
      return;
    }

    if (gFocus == FOCUS_LOAD_MIKSER) {
      startLoadMikser();
      return;
    }

    if (gFocus == FOCUS_TUNE) {
      startTune();
      return;
    }

    if (gFocus == FOCUS_STOP) {
      stopTune();
      return;
    }

    if (gFocus == FOCUS_LR) {
      toggleLrModeSelection();
      return;
    }

    if (gFocus == FOCUS_MIC_OUTSIDE) {
      selectMic(MIC_OUTSIDE);
      return;
    }

    if (gFocus == FOCUS_MIC_INSIDE) {
      selectMic(MIC_INSIDE);
      return;
    }
  }
}

static void autoEqShowFinalProcessSummaryPanel();

void handleTuningTouchDown(int x, int y)
{
  updateRollbackStopFlash();
  autoSelectMicAfterDelay();

  if (gTargetCurveDialogVisible) {
    for (uint8_t i = 0; i < TARGET_CURVE_COUNT; i++) {
      if (pointInRect(x, y, targetCurveButtonRect(i))) {
        gTargetCurveFocusIndex = i;
        startTuneAfterTargetCurveSelection();
        return;
      }
    }

    // Dotkniecie poza oknem nie uruchamia przypadkowo zadnego innego przycisku.
    return;
  }

  if (gTuneAccuracyDialogVisible) {
    if (pointInRect(x, y, ACCURACY_BTN_PRECISE)) {
      gTuneAccuracyFocusIndex = TUNE_ACCURACY_PRECISE;
      startTuneAfterAccuracySelection();
      return;
    }

    if (pointInRect(x, y, ACCURACY_BTN_COARSE)) {
      gTuneAccuracyFocusIndex = TUNE_ACCURACY_COARSE;
      startTuneAfterAccuracySelection();
      return;
    }

    // Modalne okno - dotyk poza kafelkami niczego nie uruchamia.
    return;
  }

  // C3: podglad zapisanych wynikow. Tylko odczyt SD; bez komend do DSP/ESP32.
  if (pointInRect(x, y, AUTOEQ_DATA_LR_BTN)) {
    if (autoEqDataReviewAvailable()) {
      gFocus = FOCUS_DATA_LR;
      autoEqLoadSavedSeparateResultsToGui();
      updateFocus();
    }
    return;
  }

  if (pointInRect(x, y, AUTOEQ_DATA_LRONLY_BTN)) {
    if (autoEqDataReviewAvailable()) {
      gFocus = FOCUS_DATA_LRONLY;
      autoEqLoadSavedLrResultToGui();
      updateFocus();
    }
    return;
  }

  // Suwak przewijania lewego panelu AutoEQ.
  // Dotyczy tylko GUI - nie wysyla zadnych komend do ESP32.
  if (autoEqTouchIsScrollbar(x, y)) {
    gFocus = FOCUS_AUTOEQ_SCROLL;
    autoEqSetScrollFromTouchY(y);
    updateFocus();
    return;
  }

  // Dotkniecie tekstu odswieza tylko podsumowanie wybranego zestawu.
  // Nie odczytuje ponownie SD, nie zmienia referencji ani wykresow.
  // Podczas strojenia pozostawiamy biezacy log bez zmian.
  if (pointInRect(x, y, AUTOEQ_LOG_AREA)) {
    if (!gTuneStarted) {
      autoEqShowFinalProcessSummaryPanel();
    }
    return;
  }

  // Dotkniecie obszaru wykresow przelacza widok:
  // RESPONSE (BEFORE / AFTER / TARGET) <-> ERROR diagnostyczny.
  // To jest tylko GUI, bez komend do ESP32 i bez wplywu na zapis SD.
  if (pointInRect(x, y, AUTOEQ_GRAPH_AREA)) {
    gAutoEqGraphErrorMode = !gAutoEqGraphErrorMode;
    drawAutoEqGraphs();

    // Po zakonczonym tuningu opis po lewej ma odpowiadac aktualnemu
    // rodzajowi wykresu. Podczas aktywnego strojenia nie czyscimy logu.
    if (!gTuneStarted &&
        (gAutoEqStatsL.valid || gAutoEqStatsR.valid || gAutoEqStatsLR.valid)) {
      autoEqShowFinalProcessSummaryPanel();
    }
    return;
  }

  if (pointInRect(x, y, BTN_MIXER)) {
    if (isMixerButtonActive()) {
      gFocus = FOCUS_MIXER;
      updateFocus();
      setScreen(MIXER);
    }
    return;
  }

  if (pointInRect(x, y, BTN_LOAD_TUNE)) {
    startLoadTune();
    return;
  }

  if (pointInRect(x, y, BTN_LOAD_MIKSER)) {
    startLoadMikser();
    return;
  }

  if (isTuneVisible() && pointInRect(x, y, BTN_TUNE)) {
    gFocus = FOCUS_TUNE;
    updateFocus();
    startTune();
    return;
  }

  if (isTuneVisible() && pointInRect(x, y, BOX_LR)) {
    if (isLrModeToggleAvailable()) {
      gFocus = FOCUS_LR;
      toggleLrModeSelection();
      updateFocus();
    }
    return;
  }

  if (isTuneVisible() && pointInRect(x, y, BOX_STOP)) {
    gFocus = FOCUS_STOP;
    updateFocus();
    stopTune();
    return;
  }

  if (gMicButtonsVisible && pointInRect(x, y, BTN_MIC_OUTSIDE)) {
    selectMic(MIC_OUTSIDE);
    return;
  }

  if (gMicButtonsVisible && pointInRect(x, y, BTN_MIC_INSIDE)) {
    selectMic(MIC_INSIDE);
    return;
  }
}

void tuningSetLoadedFromESP32()
{
  gDspLoadFatal = false;
  gTuneLoadState = TUNE_LOADED;
  gMixerLoadState = MIKSER_NOT_LOADED;
  gTuneStarted = false;
  gTargetCurveDialogVisible = false;
  gTuneAccuracyDialogVisible = false;
  gSelectedTuneAccuracy = TUNE_ACCURACY_PRECISE;
  gTuneAccuracyFocusIndex = TUNE_ACCURACY_PRECISE;
  gLrOnlyModeSelected = false;
  gAutoEqSessionLrOnly = false;
  gMicButtonsVisible = false;
  gSelectedMic = MIC_NONE;
  gAutoMicSelectActive = false;
  gAutoMicSelectStartMs = 0;

  // Po poprawnym zaladowaniu programu Tuning przycisk Tune ma sie pojawic
  // i od razu dostac focus.
  gFocus = FOCUS_TUNE;

  updateFocus();
}

void tuningSetMixerLoadedFromESP32()
{
  gDspLoadFatal = false;
  gMixerLoadState = MIKSER_LOADED;
  gTuneLoadState = TUNE_NOT_LOADED;
  gTuneStarted = false;
  gMicButtonsVisible = false;
  gSelectedMic = MIC_NONE;
  gAutoMicSelectActive = false;
  gAutoMicSelectStartMs = 0;

  // ESP32 po ponownym zaladowaniu programu Mixer wymusza w ADAU stan startowy.
  // DUE musi wyzerowac swoje lokalne zmienne GUI do tego samego stanu,
  // zeby po powrocie z Tuning ekran Mixer nie pokazywal starych nastaw.
  mixerResetToStartupDefaults(false);

  gFocus = FOCUS_LOAD_MIKSER;
  updateFocus();
}

void tuningSetLoadAttemptFromESP32(const char* which, uint8_t attempt, uint8_t maxAttempts)
{
  if (which != nullptr && strcmp(which, "TUNE") == 0) {
    gTuneLoadState = TUNE_LOADING;
    gMixerLoadState = MIKSER_NOT_LOADED;
  }
  else if (which != nullptr && (strcmp(which, "MIKSER") == 0 || strcmp(which, "MIXER") == 0)) {
    gMixerLoadState = MIKSER_LOADING;
    gTuneLoadState = TUNE_NOT_LOADED;
  }

  char line[AUTOEQ_LOG_TEXT_LEN];
  snprintf(line, sizeof(line), "DSP %s: proba %u/%u",
           which ? which : "?",
           (unsigned)attempt,
           (unsigned)maxAttempts);
  addAutoEqLogLineLocal(line);
  updateFocus();
}

void tuningSetLoadRetryFromESP32(const char* which, uint8_t nextAttempt, uint8_t maxAttempts)
{
  char line[AUTOEQ_LOG_TEXT_LEN];
  snprintf(line, sizeof(line), "Ponawiam DSP %s: %u/%u",
           which ? which : "?",
           (unsigned)nextAttempt,
           (unsigned)maxAttempts);
  addAutoEqLogLineLocal(line);
}

void tuningSetLoadFatalFromESP32(const char* which)
{
  gDspLoadFatal = true;
  gTuneLoadState = TUNE_NOT_LOADED;
  gMixerLoadState = MIKSER_NOT_LOADED;
  gTuneStarted = false;
  gMicButtonsVisible = false;
  gSelectedMic = MIC_NONE;
  gAutoMicSelectActive = false;
  gAutoMicSelectStartMs = 0;
  gFocus = FOCUS_LOAD_TUNE;

  // Blad krytyczny ma byc widoczny niezaleznie od tego, na jakim ekranie
  // operator byl w chwili awarii (w tym podczas startu urzadzenia).
  setScreen(TUNING);

  clearAutoEqLogBuffer();

  char line[AUTOEQ_LOG_TEXT_LEN];
  snprintf(line, sizeof(line), "BLAD DSP %s - LOAD NIEUDANY", which ? which : "");
  addAutoEqLogLineLocal(line);
  addAutoEqLogLineLocal("3 proby ladowania nieudane");
  addAutoEqLogLineLocal("RESET CALOSCI jest wymagany");

  Serial.print("[TUNING] DSP LOAD FATAL: ");
  Serial.println(which ? which : "UNKNOWN");

  updateFocus();
}

void tuningSetMicInsideReadbackFromESP32(bool readbackIsOne)
{
  if (gMicInsideReadbackIsOne == readbackIsOne) return;

  gMicInsideReadbackIsOne = readbackIsOne;

  // Jeśli sygnał zniknął, a ten mikrofon był wybrany, cofamy zielony stan.
  if (readbackIsOne && gSelectedMic == MIC_INSIDE) {
    gSelectedMic = MIC_NONE;
    gTuneStarted = true;
    gFocus = FOCUS_MIC_INSIDE;
  }

  autoSelectMicAfterDelay();

  if (isTuneVisible()) {
    updateFocus();
  }
}

void tuningSetMicOutsideReadbackFromESP32(bool readbackIsOne)
{
  if (gMicOutsideReadbackIsOne == readbackIsOne) return;

  gMicOutsideReadbackIsOne = readbackIsOne;

  // Jeśli sygnał zniknął, a ten mikrofon był wybrany, cofamy zielony stan.
  if (readbackIsOne && gSelectedMic == MIC_OUTSIDE) {
    gSelectedMic = MIC_NONE;
    gTuneStarted = true;
    gFocus = FOCUS_MIC_OUTSIDE;
  }

  autoSelectMicAfterDelay();

  if (isTuneVisible()) {
    updateFocus();
  }
}

void handleTuningLine(const String &line)
{
  Serial.print("[TUNING] ");
  Serial.println(line);

  if (line.indexOf("TUNE_LOADED") >= 0) {
    tuningSetLoadedFromESP32();
    return;
  }

  if (line.indexOf("MIKSER_LOADED") >= 0 || line.indexOf("MIXER_LOADED") >= 0) {
    tuningSetMixerLoadedFromESP32();
    return;
  }
}


static bool autoEqExtractValueAfterKey(const char* src, const char* key, char* out, uint8_t outLen)
{
  if (src == nullptr || key == nullptr || out == nullptr || outLen == 0) return false;

  const char* p = strstr(src, key);
  if (p == nullptr) return false;

  p += strlen(key);

  uint8_t i = 0;
  while (*p != '\0' && *p != ',' && i < outLen - 1) {
    out[i++] = *p++;
  }
  out[i] = '\0';
  return i > 0;
}


static AutoEqChannelStats* autoEqStatsForChannel(const char* ch)
{
  if (ch == nullptr) return nullptr;
  if (strcmp(ch, "L") == 0) return &gAutoEqStatsL;
  if (strcmp(ch, "R") == 0) return &gAutoEqStatsR;
  if (strcmp(ch, "LR") == 0 || strcmp(ch, "L+R") == 0) return &gAutoEqStatsLR;
  return nullptr;
}

static void autoEqExtractChannelFromCsv(const char* line, const char* prefix, char* out, uint8_t outLen)
{
  if (out == nullptr || outLen == 0) return;
  out[0] = '\0';
  if (line == nullptr || prefix == nullptr) return;

  size_t prefixLen = strlen(prefix);
  if (strncmp(line, prefix, prefixLen) != 0) return;

  const char* p = line + prefixLen;
  const char* comma = strchr(p, ',');
  uint8_t len = comma ? (uint8_t)(comma - p) : (uint8_t)strlen(p);
  if (len >= outLen) len = outLen - 1;
  strncpy(out, p, len);
  out[len] = '\0';
}

static void autoEqUpdateStatsFromSummaryLine(const char* summaryLine)
{
  if (summaryLine == nullptr) return;
  if (strncmp(summaryLine, "SUMMARY,", 8) != 0) return;

  char ch[6] = "";
  autoEqExtractChannelFromCsv(summaryLine, "SUMMARY,", ch, sizeof(ch));
  AutoEqChannelStats* st = autoEqStatsForChannel(ch);
  if (st == nullptr) return;

  st->valid = true;
  autoEqExtractValueAfterKey(summaryLine, "START_AVG=", st->avgBefore, sizeof(st->avgBefore));
  autoEqExtractValueAfterKey(summaryLine, "START_MAX=", st->maxBefore, sizeof(st->maxBefore));
  autoEqExtractValueAfterKey(summaryLine, "FINAL_AVG=", st->avgAfter, sizeof(st->avgAfter));
  autoEqExtractValueAfterKey(summaryLine, "FINAL_MAX=", st->maxAfter, sizeof(st->maxAfter));
  autoEqExtractValueAfterKey(summaryLine, "IMPROVE=", st->improvement, sizeof(st->improvement));
  autoEqExtractValueAfterKey(summaryLine, "ROLLBACKS=", st->rollbacks, sizeof(st->rollbacks));

  char iter[8] = "";
  autoEqExtractValueAfterKey(summaryLine, "BEST_ITER=", iter, sizeof(iter));
  if (iter[0] == '\0' && gAutoEqBestIterValue[0] != '\0') {
    strncpy(iter, gAutoEqBestIterValue, sizeof(iter) - 1);
    iter[sizeof(iter) - 1] = '\0';
  }
  if (iter[0] != '\0') {
    strncpy(st->bestIter, iter, sizeof(st->bestIter) - 1);
    st->bestIter[sizeof(st->bestIter) - 1] = '\0';
  }
}

static void autoEqUpdateStatsFromMeasureLine(const char* measureLine)
{
  if (measureLine == nullptr) return;
  if (strncmp(measureLine, "MEASURE,", 8) != 0) return;

  char ch[6] = "";
  autoEqExtractChannelFromCsv(measureLine, "MEASURE,", ch, sizeof(ch));
  AutoEqChannelStats* st = autoEqStatsForChannel(ch);
  if (st == nullptr) return;

  st->valid = true;
  char steps[8] = "";
  autoEqExtractValueAfterKey(measureLine, "EQ_STEPS=", steps, sizeof(steps));
  if (steps[0] != '\0') {
    strncpy(st->eqSteps, steps, sizeof(st->eqSteps) - 1);
    st->eqSteps[sizeof(st->eqSteps) - 1] = '\0';
  }
}

static void autoEqAddChannelSummaryLines(const char* title, const AutoEqChannelStats& st)
{
  char line[AUTOEQ_LOG_TEXT_LEN];
  snprintf(line, sizeof(line), "Kanal %s", title ? title : "?");
  addAutoEqLogLineLocal(line);

  if (!st.valid) {
    addAutoEqLogLineLocal("  brak danych");
    return;
  }

  snprintf(line, sizeof(line), "Poprawa: %s%%", st.improvement[0] ? st.improvement : "?");
  addAutoEqLogLineLocal(line);

  snprintf(line, sizeof(line), "Przed AVG %s / MAX %s dB",
           st.avgBefore[0] ? st.avgBefore : "?",
           st.maxBefore[0] ? st.maxBefore : "?");
  addAutoEqLogLineLocal(line);

  snprintf(line, sizeof(line), "Po    AVG %s / MAX %s dB",
           st.avgAfter[0] ? st.avgAfter : "?",
           st.maxAfter[0] ? st.maxAfter : "?");
  addAutoEqLogLineLocal(line);

  snprintf(line, sizeof(line), "Kroki %s  Rollback %s",
           st.eqSteps[0] ? st.eqSteps : "?",
           st.rollbacks[0] ? st.rollbacks : "?");
  addAutoEqLogLineLocal(line);
}

static void autoEqShowFinalProcessSummaryPanel()
{
  clearAutoEqLogBuffer();

  if (gAutoEqDisplayLrOnly) {
    addAutoEqLogLineLocal("WYNIK AUTO EQ - L+R");
    addAutoEqLogLineLocal("------------------");
    autoEqAddChannelSummaryLines("L+R", gAutoEqStatsLR);
    addAutoEqLogLineLocal("");
    addAutoEqLogLineLocal("Dane LR: AE_LR.TXT");

    if (gAutoEqGraphErrorMode) {
      addAutoEqLogLineLocal("Gora: BEFORE ERROR - czerwony");
      addAutoEqLogLineLocal("Dol:  AFTER ERROR - zielony");
      addAutoEqLogLineLocal("Dotknij wykres -> RESPONSE");
    }
    else {
      addAutoEqLogLineLocal("Gora RESPONSE: BEFORE + TARGET");
      addAutoEqLogLineLocal("Dol RESPONSE: AFTER + TARGET");
      addAutoEqLogLineLocal("Dotknij wykres -> ERROR diagnostyczny");
    }

    gAutoEqScrollOffset = 0;
    drawAutoEqLogPanel();
    return;
  }

  // C2 rozdzielil dane L/R i L+R. W podsumowaniu biezacej sesji
  // SEPARATE nie pokazujemy starego, zachowanego wyniku LR jako czesci
  // tego samego strojenia.
  addAutoEqLogLineLocal("WYNIK AUTO EQ - L / R");
  addAutoEqLogLineLocal("--------------------");

  autoEqAddChannelSummaryLines("L", gAutoEqStatsL);
  addAutoEqLogLineLocal("");

  autoEqAddChannelSummaryLines("R", gAutoEqStatsR);
  addAutoEqLogLineLocal("");

  addAutoEqLogLineLocal("Dane L/R: AE_L.TXT + AE_R.TXT");

  if (gAutoEqGraphErrorMode) {
    addAutoEqLogLineLocal("Czerwony BEFORE ERR / zielony AFTER ERR");
    addAutoEqLogLineLocal("Niebieski FINAL ERR (jesli dostepny)");
    addAutoEqLogLineLocal("Dotknij wykres -> RESPONSE");
  }
  else {
    addAutoEqLogLineLocal("Czerwony BEFORE / zielony AFTER");
    addAutoEqLogLineLocal("Zolty TARGET");
    addAutoEqLogLineLocal("Dotknij wykres -> ERROR");
  }

  gAutoEqScrollOffset = 0;
  drawAutoEqLogPanel();
}

static const char* autoEqPathForChannel(const char* ch)
{
  if (ch == nullptr) return AUTOEQ_SD_L_PATH;

  if (strcmp(ch, "R") == 0) {
    return AUTOEQ_SD_R_PATH;
  }

  if (strcmp(ch, "LR") == 0 || strcmp(ch, "L+R") == 0) {
    return AUTOEQ_SD_LR_PATH;
  }

  return AUTOEQ_SD_L_PATH;
}

static void autoEqStoreFirstBandLine(const char* line)
{
  if (line == nullptr) return;
  if (gAutoEqFirstBandCount >= AUTOEQ_FIRST_BAND_MAX_LINES) return;

  // Format z ESP32:
  // BAND,L,100Hz,WORK,-34.85
  const char* p = line + 5; // po "BAND,"
  const char* c1 = strchr(p, ',');
  if (c1 == nullptr) return;
  const char* c2 = strchr(c1 + 1, ',');
  if (c2 == nullptr) return;
  const char* c3 = strchr(c2 + 1, ',');
  if (c3 == nullptr) return;

  char band[12];
  uint8_t len = (uint8_t)(c2 - (c1 + 1));
  if (len >= sizeof(band)) len = sizeof(band) - 1;
  strncpy(band, c1 + 1, len);
  band[len] = '\0';

  const char* db = c3 + 1;

  snprintf(gAutoEqFirstBandLines[gAutoEqFirstBandCount],
           AUTOEQ_LOG_TEXT_LEN,
           "%s M=%s",
           band,
           db);
  gAutoEqFirstBandLines[gAutoEqFirstBandCount][AUTOEQ_LOG_TEXT_LEN - 1] = '\0';
  gAutoEqFirstBandCount++;
}

static bool autoEqSplitFirstBandLine(const char* src,
                                     char* band, size_t bandLen,
                                     char* meas, size_t measLen)
{
  if (src == nullptr) return false;

  // Format wewnetrzny:
  // 100Hz M=-34.85
  const char* mPtr = strstr(src, " M=");
  if (mPtr == nullptr) return false;

  size_t n = (size_t)(mPtr - src);
  if (n >= bandLen) n = bandLen - 1;
  strncpy(band, src, n);
  band[n] = '\0';

  strncpy(meas, mPtr + 3, measLen - 1);
  meas[measLen - 1] = '\0';

  return true;
}

static void autoEqStoreBestBandLine(const char* line)
{
  if (line == nullptr) return;
  if (gAutoEqBestBandCount >= AUTOEQ_BEST_BAND_MAX_LINES) return;

  // Format z ESP32:
  // BESTBAND,100Hz,MEAS=-34.85,ERR=+1.24,GAIN=+6.76
  const char* p = line + 9; // po "BESTBAND,"
  const char* comma = strchr(p, ',');
  if (comma == nullptr) return;

  char band[12];
  uint8_t bandLen = (uint8_t)(comma - p);
  if (bandLen >= sizeof(band)) bandLen = sizeof(band) - 1;
  strncpy(band, p, bandLen);
  band[bandLen] = '\0';

  char meas[12] = "";
  char err[12] = "";
  char gain[12] = "";

  autoEqExtractValueAfterKey(line, "MEAS=", meas, sizeof(meas));
  autoEqExtractValueAfterKey(line, "ERR=",  err,  sizeof(err));
  autoEqExtractValueAfterKey(line, "GAIN=", gain, sizeof(gain));

  snprintf(gAutoEqBestBandLines[gAutoEqBestBandCount],
           AUTOEQ_LOG_TEXT_LEN,
           "%s M=%s E=%s G=%s",
           band,
           meas,
           err,
           gain);
  gAutoEqBestBandLines[gAutoEqBestBandCount][AUTOEQ_LOG_TEXT_LEN - 1] = '\0';
  gAutoEqBestBandCount++;
}


static bool autoEqSplitBestBandLine(const char* src,
                                    char* band, size_t bandLen,
                                    char* meas, size_t measLen,
                                    char* err,  size_t errLen,
                                    char* gain, size_t gainLen)
{
  if (src == nullptr) return false;

  // Format wewnetrzny:
  // 100Hz M=-34.85 E=+1.24 G=+6.76
  const char* mPtr = strstr(src, " M=");
  const char* ePtr = strstr(src, " E=");
  const char* gPtr = strstr(src, " G=");

  if (mPtr == nullptr || ePtr == nullptr || gPtr == nullptr) return false;

  size_t n = (size_t)(mPtr - src);
  if (n >= bandLen) n = bandLen - 1;
  strncpy(band, src, n);
  band[n] = '\0';

  const char* mVal = mPtr + 3;
  const char* eVal = ePtr + 3;
  const char* gVal = gPtr + 3;

  n = (size_t)(ePtr - mVal);
  if (n >= measLen) n = measLen - 1;
  strncpy(meas, mVal, n);
  meas[n] = '\0';

  n = (size_t)(gPtr - eVal);
  if (n >= errLen) n = errLen - 1;
  strncpy(err, eVal, n);
  err[n] = '\0';

  strncpy(gain, gVal, gainLen - 1);
  gain[gainLen - 1] = '\0';

  return true;
}

static void autoEqCopyCurrentGraphDataToChannel(const char* ch)
{
  if (ch == nullptr) return;

  char (*firstDst)[AUTOEQ_LOG_TEXT_LEN] = nullptr;
  uint8_t* firstCnt = nullptr;
  char (*bestDst)[AUTOEQ_LOG_TEXT_LEN] = nullptr;
  uint8_t* bestCnt = nullptr;

  if (strcmp(ch, "L") == 0) {
    firstDst = gAutoEqFirstBandLinesL;
    firstCnt = &gAutoEqFirstBandCountL;
    bestDst = gAutoEqBestBandLinesL;
    bestCnt = &gAutoEqBestBandCountL;
  }
  else if (strcmp(ch, "R") == 0) {
    firstDst = gAutoEqFirstBandLinesR;
    firstCnt = &gAutoEqFirstBandCountR;
    bestDst = gAutoEqBestBandLinesR;
    bestCnt = &gAutoEqBestBandCountR;
  }
  else if (strcmp(ch, "LR") == 0 || strcmp(ch, "L+R") == 0) {
    firstDst = gAutoEqFirstBandLinesLR;
    firstCnt = &gAutoEqFirstBandCountLR;
    bestDst = gAutoEqBestBandLinesLR;
    bestCnt = &gAutoEqBestBandCountLR;
  }
  else {
    return;
  }

  *firstCnt = gAutoEqFirstBandCount;
  if (*firstCnt > AUTOEQ_FIRST_BAND_MAX_LINES) *firstCnt = AUTOEQ_FIRST_BAND_MAX_LINES;
  for (uint8_t i = 0; i < *firstCnt; i++) {
    strncpy(firstDst[i], gAutoEqFirstBandLines[i], AUTOEQ_LOG_TEXT_LEN - 1);
    firstDst[i][AUTOEQ_LOG_TEXT_LEN - 1] = '\0';
  }
  for (uint8_t i = *firstCnt; i < AUTOEQ_FIRST_BAND_MAX_LINES; i++) {
    firstDst[i][0] = '\0';
  }

  *bestCnt = gAutoEqBestBandCount;
  if (*bestCnt > AUTOEQ_BEST_BAND_MAX_LINES) *bestCnt = AUTOEQ_BEST_BAND_MAX_LINES;
  for (uint8_t i = 0; i < *bestCnt; i++) {
    strncpy(bestDst[i], gAutoEqBestBandLines[i], AUTOEQ_LOG_TEXT_LEN - 1);
    bestDst[i][AUTOEQ_LOG_TEXT_LEN - 1] = '\0';
  }
  for (uint8_t i = *bestCnt; i < AUTOEQ_BEST_BAND_MAX_LINES; i++) {
    bestDst[i][0] = '\0';
  }

  if (strcmp(ch, "L") == 0) {
    gAutoEqRefDbL = gAutoEqCurrentRefDb;
    gAutoEqRefValidL = gAutoEqCurrentRefValid;
    gAutoEqCurveIndexL = gAutoEqCurrentCurveIndex;
  }
  else if (strcmp(ch, "R") == 0) {
    gAutoEqRefDbR = gAutoEqCurrentRefDb;
    gAutoEqRefValidR = gAutoEqCurrentRefValid;
    gAutoEqCurveIndexR = gAutoEqCurrentCurveIndex;
  }
  else if (strcmp(ch, "LR") == 0 || strcmp(ch, "L+R") == 0) {
    gAutoEqRefDbLR = gAutoEqCurrentRefDb;
    gAutoEqRefValidLR = gAutoEqCurrentRefValid;
    gAutoEqCurveIndexLR = gAutoEqCurrentCurveIndex;
  }

  Serial.print("[AE GRAPH] zapisano dane wykresu kanalu ");
  Serial.print(ch);
  Serial.print(" FIRST=");
  Serial.print(*firstCnt);
  Serial.print(" BEST=");
  Serial.println(*bestCnt);
}



static const char* autoEqWorkBandNameByIndex(uint8_t idx)
{
  static const char* bands[16] = {
    "100Hz", "135Hz", "185Hz", "250Hz", "340Hz", "450Hz", "630Hz", "860Hz",
    "1200Hz", "1600Hz", "2200Hz", "3000Hz", "4000Hz", "5500Hz", "7400Hz", "10000Hz"
  };
  if (idx >= 16) return "?";
  return bands[idx];
}

static int8_t autoEqBandNameToWorkIndex(const char* band)
{
  if (band == nullptr) return -1;

  for (uint8_t i = 0; i < 16; i++) {
    if (strcmp(band, autoEqWorkBandNameByIndex(i)) == 0) return (int8_t)i;
  }

  return -1;
}

static float autoEqClampFloat(float v, float lo, float hi)
{
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static bool autoEqReadEqSectionFromSd(const char* path, float gains[16], bool loaded[16])
{
  for (uint8_t i=0;i<16;++i) {gains[i]=0.0f;loaded[i]=false;}
  AutoEqSdData data;
  if (!aeSdReadResult(path,data)) return false;
  for (uint8_t i=0;i<16;++i) {gains[i]=data.gain[i+2];loaded[i]=true;}
  return true;
}

static bool autoEqCurrentBestComplete()
{
  if (gAutoEqExpectedBestBands != 16 && gAutoEqExpectedBestBands != 18) return false;
  uint32_t mask=0;
  for (uint8_t i=0;i<gAutoEqBestBandCount;++i) {
    char band[12],meas[12],err[12],gain[12],row[40];float numeric;
    if (!autoEqSplitBestBandLine(gAutoEqBestBandLines[i],band,sizeof(band),
        meas,sizeof(meas),err,sizeof(err),gain,sizeof(gain))) return false;
    if (!aeSdNumber(meas,numeric) || !aeSdNumber(err,numeric)) return false;
    snprintf(row,sizeof(row),"%s,%s",band,gain);
    int idx;
    if (!aeSdEqLine(row,idx,numeric) || (mask & (1UL<<idx))) return false;
    mask |= 1UL<<idx;
  }
  return aeSdComplete(mask,gAutoEqExpectedBestBands);
}

static void autoEqCollectLrErrorFromCurrentBest(float lrErr[16], bool loaded[16])
{
  for (uint8_t i = 0; i < 16; i++) {
    lrErr[i] = 0.0f;
    loaded[i] = false;
  }

  for (uint8_t i = 0; i < gAutoEqBestBandCount; i++) {
    char band[12], meas[12], err[12], gain[12];
    if (!autoEqSplitBestBandLine(gAutoEqBestBandLines[i],
                                 band, sizeof(band),
                                 meas, sizeof(meas),
                                 err, sizeof(err),
                                 gain, sizeof(gain))) {
      continue;
    }

    int8_t idx = autoEqBandNameToWorkIndex(band);
    if (idx < 0) continue;

    lrErr[idx] = atof(err);
    loaded[idx] = true;
  }
}

static bool autoEqWriteFinalEqFile(const char* path,
                                   const char* channelLabel,
                                   const float baseGain[16],
                                   const float lrErr[16],
                                   const float finalGain[16])
{
  if (path == nullptr || channelLabel == nullptr) return false;

  File f = aeSdBegin(path,16,gAutoEqSdSession);
  if (!f) {
    Serial.print("[AE FINAL] ERROR: nie moge zapisac ");
    Serial.println(path);
    return false;
  }

  f.println("FINALNA KOREKCJA AUTO EQ PO L+R");
  f.println("================================");
  f.print("CHANNEL=");
  f.println(channelLabel);
  f.println("SOURCE_BASE_L=AE_L.TXT");
  f.println("SOURCE_BASE_R=AE_R.TXT");
  f.println("SOURCE_LR=AE_LR.TXT");
  f.println("LR_CORR_SCALE=0.50");
  f.println("LR_CORR_LIMIT_DB=1.00");
  f.println();

  f.println("[FINAL_CORRECTION]");
  f.println("BAND_HZ,BASE_GAIN_DB,LR_ERR_DB,LR_DELTA_DB,FINAL_GAIN_DB");

  for (uint8_t i = 0; i < 16; i++) {
    float delta = autoEqClampFloat(lrErr[i] * 0.50f, -1.0f, 1.0f);
    f.print(autoEqWorkBandNameByIndex(i));
    f.print(",");
    f.print(baseGain[i], 2);
    f.print(",");
    f.print(lrErr[i], 2);
    f.print(",");
    f.print(delta, 2);
    f.print(",");
    f.println(finalGain[i], 2);
    dueEsp32LinkCaptureRx();
  }

  f.println();
  f.println("[EQ]");
  for (uint8_t i = 0; i < 16; i++) {
    f.print(autoEqWorkBandNameByIndex(i));
    f.print(",");
    f.println(finalGain[i], 2);
    dueEsp32LinkCaptureRx();
  }

  f.println("[END]");
  dueEsp32LinkCaptureRx();
  f.flush();
  dueEsp32LinkCaptureRx();
  bool writeOk = f.getWriteError() == 0;
  f.close();
  bool ok = writeOk && aeSdCommit(path,16,gAutoEqSdSession);
  Serial.print(ok ? "[Q SD] zapis i odczyt OK: " : "[Q SD] ERROR zapisu: ");
  Serial.println(path);
  return ok;
}

// Punkt C: tworzy plik finalny bez dodatkowej korekcji LR.
// W trybie SEPARATE kopiuje gotowy wynik L/R.
// W trybie LR_ONLY ten sam wspolny wynik LR zapisujemy dla L i R,
// bo pomiar wspolny nie rozroznia kanalow i korekcja musi byc identyczna.
static bool autoEqWriteDirectFinalFile(const char* path,
                                       const char* channelLabel,
                                       const char* sourceLabel,
                                       const float gains[16])
{
  if (path == nullptr || channelLabel == nullptr || sourceLabel == nullptr || gains == nullptr) return false;

  File f = aeSdBegin(path,16,gAutoEqSdSession);
  if (!f) {
    Serial.print("[POINT C SD] ERROR: nie moge zapisac ");
    Serial.println(path);
    return false;
  }

  f.println("FINAL AUTO EQ - POINT C");
  f.println("=======================");
  f.print("CHANNEL=");
  f.println(channelLabel);
  f.print("SOURCE=");
  f.println(sourceLabel);
  f.print("MODE=");
  f.println(gAutoEqSessionLrOnly ? "LR_ONLY" : "SEPARATE_L_R");
  f.println();

  f.println("[EQ]");
  for (uint8_t i = 0; i < 16; i++) {
    f.print(autoEqWorkBandNameByIndex(i));
    f.print(",");
    f.println(gains[i], 2);
    dueEsp32LinkCaptureRx();
  }

  f.println("[END]");
  dueEsp32LinkCaptureRx();
  f.flush();
  dueEsp32LinkCaptureRx();
  bool writeOk = f.getWriteError() == 0;
  f.close();
  bool ok = writeOk && aeSdCommit(path,16,gAutoEqSdSession);
  Serial.print(ok ? "[Q SD] zapis i odczyt OK: " : "[Q SD] ERROR zapisu: ");
  Serial.println(path);
  return ok;
}

static bool autoEqBuildFinalFilesForSeparateMode()
{
  if (!gAutoEqSavedLThisSession || !gAutoEqSavedRThisSession) {
    Serial.println("[Q SD] ERROR: FINAL wymaga zapisanych L i R tej samej sesji");
    return false;
  }
  AutoEqSdData checkL,checkR;
  if (!aeSdReadResult(AUTOEQ_SD_L_PATH,checkL) || !aeSdReadResult(AUTOEQ_SD_R_PATH,checkR) ||
      !aeSdSameSession(checkL,checkR) || checkL.session!=gAutoEqSdSession) return false;
  float gainL[16], gainR[16];
  bool loadedL[16], loadedR[16];

  bool okL = autoEqReadEqSectionFromSd(AUTOEQ_SD_L_PATH, gainL, loadedL);
  bool okR = autoEqReadEqSectionFromSd(AUTOEQ_SD_R_PATH, gainR, loadedR);

  if (!okL || !okR) {
    Serial.println("[POINT C SD] ERROR: brak kompletu AE_L/AE_R - nie tworze AE_LF/AE_RF");
    return false;
  }

  bool wL = autoEqWriteDirectFinalFile(AUTOEQ_SD_L_FINAL_PATH, "L_FINAL", "AE_L.TXT", gainL);
  bool wR = autoEqWriteDirectFinalFile(AUTOEQ_SD_R_FINAL_PATH, "R_FINAL", "AE_R.TXT", gainR);

  Serial.println((wL && wR)
    ? "[POINT C SD] SEPARATE: AE_LF/AE_RF gotowe z niezaleznych L/R"
    : "[POINT C SD] SEPARATE: ERROR tworzenia AE_LF/AE_RF");
  return wL && wR;
}

static bool autoEqBuildFinalFilesForLrOnlyMode()
{
  float gainLR[16];
  bool loadedLR[16];

  if (!autoEqReadEqSectionFromSd(AUTOEQ_SD_LR_PATH, gainLR, loadedLR)) {
    Serial.println("[POINT C SD] ERROR: brak kompletnego AE_LR - nie tworze AE_LF/AE_RF");
    return false;
  }

  bool wL = autoEqWriteDirectFinalFile(AUTOEQ_SD_L_FINAL_PATH, "L_FINAL", "AE_LR.TXT", gainLR);
  bool wR = autoEqWriteDirectFinalFile(AUTOEQ_SD_R_FINAL_PATH, "R_FINAL", "AE_LR.TXT", gainLR);

  Serial.println((wL && wR)
    ? "[POINT C SD] LR_ONLY: wspolny AE_LR skopiowany identycznie do L/R"
    : "[POINT C SD] LR_ONLY: ERROR tworzenia AE_LF/AE_RF");
  return wL && wR;
}


static void autoEqUpdateFinalGraphPredictionForChannel(const char* ch, const float lrErr[16])
{
  if (ch == nullptr || lrErr == nullptr) return;

  char (*bestLines)[AUTOEQ_LOG_TEXT_LEN] = nullptr;
  uint8_t bestCount = 0;
  float* finalErr = nullptr;
  bool* finalValid = nullptr;

  if (strcmp(ch, "L") == 0) {
    bestLines = gAutoEqBestBandLinesL;
    bestCount = gAutoEqBestBandCountL;
    finalErr = gAutoEqFinalErrL;
    finalValid = gAutoEqFinalErrValidL;
  }
  else if (strcmp(ch, "R") == 0) {
    bestLines = gAutoEqBestBandLinesR;
    bestCount = gAutoEqBestBandCountR;
    finalErr = gAutoEqFinalErrR;
    finalValid = gAutoEqFinalErrValidR;
  }
  else {
    return;
  }

  for (uint8_t i = 0; i < 16; i++) {
    finalErr[i] = 0.0f;
    finalValid[i] = false;
  }

  for (uint8_t i = 0; i < 16; i++) {
    int hz = atoi(autoEqWorkBandNameByIndex(i));
    float bestMeas = 0.0f;
    float bestErr = 0.0f;
    if (!autoEqFindBestMeasurementAndErrorInBuffer(hz, bestLines, bestCount, bestMeas, bestErr)) {
      continue;
    }

    float delta = autoEqClampFloat(lrErr[i] * 0.50f, -1.0f, 1.0f);

    // Korekta dodatnia podnosi pasmo, wiec przewidywany blad maleje.
    // Korekta ujemna obniza pasmo, wiec przewidywany blad rosnie w strone zera.
    // To jest tylko predykcja do niebieskiego wykresu, nie steruje DSP.
    finalErr[i] = autoEqClampFloat(bestErr - delta, AUTOEQ_GRAPH_DB_MIN, AUTOEQ_GRAPH_DB_MAX);
    finalValid[i] = true;
  }
}


static void autoEqClearChannelStats(AutoEqChannelStats& st)
{
  st.valid = false;
  st.avgBefore[0] = '\0';
  st.maxBefore[0] = '\0';
  st.avgAfter[0] = '\0';
  st.maxAfter[0] = '\0';
  st.improvement[0] = '\0';
  st.rollbacks[0] = '\0';
  st.bestIter[0] = '\0';
  st.eqSteps[0] = '\0';
}

static void autoEqCopyValueAfterEquals(const char* line, char* out, uint8_t outLen)
{
  if (out == nullptr || outLen == 0) return;
  out[0] = '\0';
  if (line == nullptr) return;

  const char* p = strchr(line, '=');
  if (p == nullptr) return;
  p++;

  strncpy(out, p, outLen - 1);
  out[outLen - 1] = '\0';
}

static bool autoEqReadSavedChannelFileFromSd(const char* path,
                                             AutoEqChannelStats& st,
                                             char firstBuf[AUTOEQ_FIRST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN],
                                             uint8_t& firstCount,
                                             char bestBuf[AUTOEQ_BEST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN],
                                             uint8_t& bestCount)
{
  autoEqClearChannelStats(st);
  firstCount = 0;
  bestCount = 0;

  for (uint8_t i = 0; i < AUTOEQ_FIRST_BAND_MAX_LINES; i++) {
    firstBuf[i][0] = '\0';
  }
  for (uint8_t i = 0; i < AUTOEQ_BEST_BAND_MAX_LINES; i++) {
    bestBuf[i][0] = '\0';
  }

  if (path == nullptr) return false;

  File f = SD.open(path, FILE_READ);
  if (!f) {
    Serial.print("[AE RELOAD] Brak pliku: ");
    Serial.println(path);
    return false;
  }

  enum Section {
    SEC_NONE,
    SEC_STATS,
    SEC_FIRST,
    SEC_BEST,
    SEC_EQ
  };

  Section section = SEC_NONE;
  char line[96];
  uint8_t pos = 0;

  auto processLine = [&](char* ln) {
    if (ln == nullptr || ln[0] == '\0') return;

    if (strncmp(ln, "BEST_ITER=", 10) == 0) {
      autoEqCopyValueAfterEquals(ln, st.bestIter, sizeof(st.bestIter));
      return;
    }

    if (strcmp(ln, "[STATS]") == 0) { section = SEC_STATS; return; }
    if (strcmp(ln, "[FIRST]") == 0) { section = SEC_FIRST; return; }
    if (strcmp(ln, "[BEST]")  == 0) { section = SEC_BEST;  return; }
    if (strcmp(ln, "[EQ]")    == 0) { section = SEC_EQ;    return; }
    if (ln[0] == '[') { section = SEC_NONE; return; }

    if (section == SEC_STATS) {
      st.valid = true;
      if (strncmp(ln, "MAX_BEFORE=", 11) == 0) {
        autoEqCopyValueAfterEquals(ln, st.maxBefore, sizeof(st.maxBefore));
      }
      else if (strncmp(ln, "AVG_BEFORE=", 11) == 0) {
        autoEqCopyValueAfterEquals(ln, st.avgBefore, sizeof(st.avgBefore));
      }
      else if (strncmp(ln, "MAX_AFTER=", 10) == 0) {
        autoEqCopyValueAfterEquals(ln, st.maxAfter, sizeof(st.maxAfter));
      }
      else if (strncmp(ln, "AVG_AFTER=", 10) == 0) {
        autoEqCopyValueAfterEquals(ln, st.avgAfter, sizeof(st.avgAfter));
      }
      else if (strncmp(ln, "IMPROVEMENT=", 12) == 0) {
        autoEqCopyValueAfterEquals(ln, st.improvement, sizeof(st.improvement));
      }
      else if (strncmp(ln, "ROLLBACKS=", 10) == 0) {
        autoEqCopyValueAfterEquals(ln, st.rollbacks, sizeof(st.rollbacks));
      }
      else if (strncmp(ln, "EQ_STEPS=", 9) == 0) {
        autoEqCopyValueAfterEquals(ln, st.eqSteps, sizeof(st.eqSteps));
      }
      return;
    }

    if (section == SEC_FIRST) {
      if (strcmp(ln, "BAND_HZ,MEAS_DB") == 0) return;
      if (firstCount >= AUTOEQ_FIRST_BAND_MAX_LINES) return;

      char* comma = strchr(ln, ',');
      if (comma == nullptr) return;
      *comma = '\0';
      const char* band = ln;
      const char* meas = comma + 1;

      snprintf(firstBuf[firstCount], AUTOEQ_LOG_TEXT_LEN, "%s M=%s", band, meas);
      firstBuf[firstCount][AUTOEQ_LOG_TEXT_LEN - 1] = '\0';
      firstCount++;
      return;
    }

    if (section == SEC_BEST) {
      if (strcmp(ln, "BAND_HZ,MEAS_DB,ERR_DB,GAIN_DB") == 0) return;
      if (bestCount >= AUTOEQ_BEST_BAND_MAX_LINES) return;

      char* c1 = strchr(ln, ',');
      if (c1 == nullptr) return;
      *c1 = '\0';
      char* c2 = strchr(c1 + 1, ',');
      if (c2 == nullptr) return;
      *c2 = '\0';
      char* c3 = strchr(c2 + 1, ',');
      if (c3 == nullptr) return;
      *c3 = '\0';

      const char* band = ln;
      const char* meas = c1 + 1;
      const char* err  = c2 + 1;
      const char* gain = c3 + 1;

      snprintf(bestBuf[bestCount], AUTOEQ_LOG_TEXT_LEN,
               "%s M=%s E=%s G=%s", band, meas, err, gain);
      bestBuf[bestCount][AUTOEQ_LOG_TEXT_LEN - 1] = '\0';
      bestCount++;
      return;
    }
  };

  while (f.available()) {
    char c = (char)f.read();
    if (c == '\r') continue;

    if (c == '\n' || pos >= sizeof(line) - 1) {
      line[pos] = '\0';
      pos = 0;
      processLine(line);
    }
    else {
      line[pos++] = c;
    }
  }

  if (pos > 0) {
    line[pos] = '\0';
    processLine(line);
  }

  f.close();

  Serial.print("[AE RELOAD] ");
  Serial.print(path);
  Serial.print(" FIRST=");
  Serial.print(firstCount);
  Serial.print(" BEST=");
  Serial.println(bestCount);

  return st.valid || firstCount > 0 || bestCount > 0;
}

static bool autoEqReadLrErrorFromSavedFile(const char* path, float lrErr[16], bool valid[16])
{
  if (path == nullptr) return false;

  for (uint8_t i = 0; i < 16; i++) {
    lrErr[i] = 0.0f;
    valid[i] = false;
  }

  File f = SD.open(path, FILE_READ);
  if (!f) {
    Serial.print("[AE RELOAD] Brak pliku LR: ");
    Serial.println(path);
    return false;
  }

  bool inBest = false;
  char line[96];
  uint8_t pos = 0;
  uint8_t count = 0;

  auto processLine = [&](char* ln) {
    if (ln == nullptr || ln[0] == '\0') return;

    if (strcmp(ln, "[BEST]") == 0) {
      inBest = true;
      return;
    }

    if (ln[0] == '[') {
      if (strcmp(ln, "[BEST]") != 0) inBest = false;
      return;
    }

    if (!inBest) return;
    if (strcmp(ln, "BAND_HZ,MEAS_DB,ERR_DB,GAIN_DB") == 0) return;

    char* c1 = strchr(ln, ',');
    if (c1 == nullptr) return;
    *c1 = '\0';
    char* c2 = strchr(c1 + 1, ',');
    if (c2 == nullptr) return;
    *c2 = '\0';
    char* c3 = strchr(c2 + 1, ',');
    if (c3 == nullptr) return;
    *c3 = '\0';

    int8_t idx = autoEqBandNameToWorkIndex(ln);
    if (idx < 0) return;

    lrErr[idx] = atof(c2 + 1);
    valid[idx] = true;
    count++;
  };

  while (f.available()) {
    char c = (char)f.read();
    if (c == '\r') continue;

    if (c == '\n' || pos >= sizeof(line) - 1) {
      line[pos] = '\0';
      pos = 0;
      processLine(line);
    }
    else {
      line[pos++] = c;
    }
  }

  if (pos > 0) {
    line[pos] = '\0';
    processLine(line);
  }

  f.close();

  Serial.print("[AE RELOAD] LR ERR count=");
  Serial.println(count);

  return count >= 16;
}

static bool autoEqInferCurveAndReferenceFromBest(
    const char bestLines[][AUTOEQ_LOG_TEXT_LEN],
    uint8_t bestCount,
    uint8_t& curveIndex,
    float& refDb)
{
  // C3: nie zmieniamy formatu plikow SD. Krzywa i REF sa odtwarzane z BEST:
  // ERR = (REF + CURVE) - MEAS  =>  REF = MEAS + ERR - CURVE.
  // Dla prawidlowej krzywej REF z wszystkich pasm powinien byc prawie staly.
  float bestScore = 1.0e9f;
  uint8_t bestCurve = TARGET_CURVE_FLAT;
  float bestRef = 0.0f;
  bool found = false;

  for (uint8_t curve = 0; curve < TARGET_CURVE_COUNT; curve++) {
    float refs[16];
    uint8_t n = 0;

    for (uint8_t i = 0; i < bestCount && n < 16; i++) {
      char band[12], meas[12], err[12], gain[12];
      if (!autoEqGraphSplitBestBandLine(bestLines[i],
                                        band, sizeof(band),
                                        meas, sizeof(meas),
                                        err, sizeof(err),
                                        gain, sizeof(gain))) {
        continue;
      }

      int8_t wi = autoEqHzToWorkIndex(autoEqParseBandHz(band));
      if (wi < 0) continue;

      float m = (float)atof(meas);
      if (m <= -110.0f) continue;
      float e = (float)atof(err);
      float c = autoEqTargetCurveOffsetByWorkIndex(curve, (uint8_t)wi);
      refs[n++] = m + e - c;
    }

    if (n < 4) continue;

    // Mediana REF - odporna na pojedyncze zle pasmo.
    for (uint8_t a = 0; a + 1 < n; a++) {
      for (uint8_t b = a + 1; b < n; b++) {
        if (refs[b] < refs[a]) {
          float t = refs[a]; refs[a] = refs[b]; refs[b] = t;
        }
      }
    }
    float median = (n & 1) ? refs[n / 2]
                           : 0.5f * (refs[n / 2 - 1] + refs[n / 2]);

    float score = 0.0f;
    for (uint8_t i = 0; i < n; i++) score += fabs(refs[i] - median);
    score /= (float)n;

    if (!found || score < bestScore) {
      found = true;
      bestScore = score;
      bestCurve = curve;
      bestRef = median;
    }
  }

  if (!found) return false;

  curveIndex = bestCurve;
  refDb = bestRef;

  Serial.print("[DATA VIEW] inferred curve=");
  Serial.print(targetCurveCode(curveIndex));
  Serial.print(" REF=");
  Serial.print(refDb, 2);
  Serial.print(" mean_abs_spread=");
  Serial.println(bestScore, 3);
  return true;
}

static bool autoEqLoadSavedSeparateResultsToGui()
{
  Serial.println("[DATA VIEW] Data L-R: tylko odczyt AE_L.TXT + AE_R.TXT");
  if (!autoEqEnsureSdReady("Data L-R")) return false;

  clearAutoEqLogBuffer();
  clearAutoEqBestBandBuffer();
  clearAutoEqFirstBandBuffer();
  clearAutoEqGraphArchives();
  autoEqClearChannelStats(gAutoEqStatsL);
  autoEqClearChannelStats(gAutoEqStatsR);
  autoEqClearChannelStats(gAutoEqStatsLR);

  bool okL = autoEqReadSavedChannelFileFromSd(AUTOEQ_SD_L_PATH,
                                               gAutoEqStatsL,
                                               gAutoEqFirstBandLinesL,
                                               gAutoEqFirstBandCountL,
                                               gAutoEqBestBandLinesL,
                                               gAutoEqBestBandCountL);
  bool okR = autoEqReadSavedChannelFileFromSd(AUTOEQ_SD_R_PATH,
                                               gAutoEqStatsR,
                                               gAutoEqFirstBandLinesR,
                                               gAutoEqFirstBandCountR,
                                               gAutoEqBestBandLinesR,
                                               gAutoEqBestBandCountR);

  if (okL) {
    gAutoEqRefValidL = autoEqInferCurveAndReferenceFromBest(
        gAutoEqBestBandLinesL, gAutoEqBestBandCountL,
        gAutoEqCurveIndexL, gAutoEqRefDbL);
  }
  if (okR) {
    gAutoEqRefValidR = autoEqInferCurveAndReferenceFromBest(
        gAutoEqBestBandLinesR, gAutoEqBestBandCountR,
        gAutoEqCurveIndexR, gAutoEqRefDbR);
  }

  gAutoEqDisplayLrOnly = false;
  gAutoEqGraphErrorMode = false;

  if (okL || okR) {
    autoEqShowFinalProcessSummaryPanel();
    drawAutoEqGraphs();
    drawAutoEqDataButtons();
    return true;
  }

  addAutoEqLogLineLocal("Brak zapisanych danych L-R");
  drawAutoEqLogPanel();
  drawAutoEqGraphs();
  return false;
}

static bool autoEqLoadSavedLrResultToGui()
{
  Serial.println("[DATA VIEW] Data LR: tylko odczyt AE_LR.TXT");
  if (!autoEqEnsureSdReady("Data LR")) return false;

  clearAutoEqLogBuffer();
  clearAutoEqBestBandBuffer();
  clearAutoEqFirstBandBuffer();
  clearAutoEqGraphArchives();
  autoEqClearChannelStats(gAutoEqStatsL);
  autoEqClearChannelStats(gAutoEqStatsR);
  autoEqClearChannelStats(gAutoEqStatsLR);

  bool ok = autoEqReadSavedChannelFileFromSd(AUTOEQ_SD_LR_PATH,
                                              gAutoEqStatsLR,
                                              gAutoEqFirstBandLinesLR,
                                              gAutoEqFirstBandCountLR,
                                              gAutoEqBestBandLinesLR,
                                              gAutoEqBestBandCountLR);

  if (ok) {
    gAutoEqRefValidLR = autoEqInferCurveAndReferenceFromBest(
        gAutoEqBestBandLinesLR, gAutoEqBestBandCountLR,
        gAutoEqCurveIndexLR, gAutoEqRefDbLR);
  }

  gAutoEqDisplayLrOnly = true;
  gAutoEqGraphErrorMode = false;

  if (ok) {
    autoEqShowFinalProcessSummaryPanel();
    drawAutoEqGraphs();
    drawAutoEqDataButtons();
    return true;
  }

  addAutoEqLogLineLocal("Brak zapisanego wyniku LR");
  drawAutoEqLogPanel();
  drawAutoEqGraphs();
  return false;
}

static bool autoEqReloadResultsFromSdToGui()
{
  Serial.println("[AE RELOAD] START - wczytuje wyniki AutoEQ z SD do GUI Tuning");

  if (!autoEqEnsureSdReady("reload AutoEQ GUI")) {
    clearAutoEqLogBuffer();
    addAutoEqLogLineLocal("SD ERROR - brak dostepu");
    drawAutoEqLogPanel();
    return false;
  }

  clearAutoEqLogBuffer();
  clearAutoEqBestBandBuffer();
  clearAutoEqFirstBandBuffer();
  clearAutoEqGraphArchives();
  autoEqClearChannelStats(gAutoEqStatsL);
  autoEqClearChannelStats(gAutoEqStatsR);
  autoEqClearChannelStats(gAutoEqStatsLR);

  bool okL = autoEqReadSavedChannelFileFromSd(AUTOEQ_SD_L_PATH,
                                              gAutoEqStatsL,
                                              gAutoEqFirstBandLinesL,
                                              gAutoEqFirstBandCountL,
                                              gAutoEqBestBandLinesL,
                                              gAutoEqBestBandCountL);

  bool okR = autoEqReadSavedChannelFileFromSd(AUTOEQ_SD_R_PATH,
                                              gAutoEqStatsR,
                                              gAutoEqFirstBandLinesR,
                                              gAutoEqFirstBandCountR,
                                              gAutoEqBestBandLinesR,
                                              gAutoEqBestBandCountR);

  char dummyFirst[AUTOEQ_FIRST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
  char dummyBest[AUTOEQ_BEST_BAND_MAX_LINES][AUTOEQ_LOG_TEXT_LEN];
  uint8_t dummyFirstCount = 0;
  uint8_t dummyBestCount = 0;

  bool okLR = autoEqReadSavedChannelFileFromSd(AUTOEQ_SD_LR_PATH,
                                               gAutoEqStatsLR,
                                               dummyFirst,
                                               dummyFirstCount,
                                               dummyBest,
                                               dummyBestCount);

  float lrErr[16];
  bool lrValid[16];
  if (autoEqReadLrErrorFromSavedFile(AUTOEQ_SD_LR_PATH, lrErr, lrValid)) {
    autoEqUpdateFinalGraphPredictionForChannel("L", lrErr);
    autoEqUpdateFinalGraphPredictionForChannel("R", lrErr);
  }

  if (okL || okR || okLR) {
    gAutoEqDisplayLrOnly = false;
    autoEqShowFinalProcessSummaryPanel();
    drawAutoEqGraphs();
    Serial.println("[AE RELOAD] OK - odtworzono podsumowanie i wykresy");
    return true;
  }

  addAutoEqLogLineLocal("Brak zapisanych wynikow AutoEQ");
  addAutoEqLogLineLocal("Dotknij po tuningu lub uzyj DUMP_AE");
  drawAutoEqLogPanel();
  drawAutoEqGraphs();
  Serial.println("[AE RELOAD] Brak danych do odtworzenia");
  return false;
}

static void autoEqBuildFinalLRFilesFromLrResult()
{
  Serial.println("[AE FINAL] START: buduje finalne pliki L/R po etapie L+R");

  if (!autoEqEnsureSdReady("build final AutoEQ L/R")) {
    Serial.println("[AE FINAL] ERROR: SD niedostepna");
    return;
  }

  float gainL[16], gainR[16], lrErr[16];
  bool loadedL[16], loadedR[16], loadedErr[16];

  bool okL = autoEqReadEqSectionFromSd(AUTOEQ_SD_L_PATH, gainL, loadedL);
  bool okR = autoEqReadEqSectionFromSd(AUTOEQ_SD_R_PATH, gainR, loadedR);
  autoEqCollectLrErrorFromCurrentBest(lrErr, loadedErr);

  uint8_t errCount = 0;
  for (uint8_t i = 0; i < 16; i++) {
    if (loadedErr[i]) errCount++;
  }

  Serial.print("[AE FINAL] LR ERR count=");
  Serial.println(errCount);

  if (!okL || !okR || errCount < 16) {
    Serial.println("[AE FINAL] ERROR: brak kompletu danych L/R/LR - nie tworze finalnych plikow");
    return;
  }

  float finalL[16];
  float finalR[16];

  for (uint8_t i = 0; i < 16; i++) {
    float delta = autoEqClampFloat(lrErr[i] * 0.50f, -1.0f, 1.0f);
    finalL[i] = autoEqClampFloat(gainL[i] + delta, -12.0f, 12.0f);
    finalR[i] = autoEqClampFloat(gainR[i] + delta, -12.0f, 12.0f);

    Serial.print("[AE FINAL] ");
    Serial.print(autoEqWorkBandNameByIndex(i));
    Serial.print(" LR_ERR=");
    Serial.print(lrErr[i], 2);
    Serial.print(" DELTA=");
    Serial.print(delta, 2);
    Serial.print(" L ");
    Serial.print(gainL[i], 2);
    Serial.print(" -> ");
    Serial.print(finalL[i], 2);
    Serial.print(" R ");
    Serial.print(gainR[i], 2);
    Serial.print(" -> ");
    Serial.println(finalR[i], 2);
  }

  bool savedL = autoEqWriteFinalEqFile(AUTOEQ_SD_L_FINAL_PATH, "L_FINAL", gainL, lrErr, finalL);
  bool savedR = autoEqWriteFinalEqFile(AUTOEQ_SD_R_FINAL_PATH, "R_FINAL", gainR, lrErr, finalR);
  if (!savedL || !savedR) return;

  // Po utworzeniu plikow finalnych od razu przygotowujemy niebieskie
  // krzywe FINAL na wykresach L i R. Nie czytamy tu z SD ponownie -
  // korzystamy z tych samych danych, ktore przed chwila zapisaly AE_LF/AE_RF.
  autoEqUpdateFinalGraphPredictionForChannel("L", lrErr);
  autoEqUpdateFinalGraphPredictionForChannel("R", lrErr);
  drawAutoEqGraphs();

  // Po finalnej korekcie pokazujemy w lewym panelu czytelne podsumowanie
  // calego procesu L / R / L+R. To nie zmienia algorytmu strojenia.
  autoEqShowFinalProcessSummaryPanel();

  Serial.println("[AE FINAL] END");
}

static bool autoEqSaveBestSnapshotToSd(const char* summaryLine)
{
  Serial.println("[AE SD] saveAutoEqBestSnapshotToSd() START");
  if (summaryLine != nullptr) {
    Serial.print("[AE SD] summaryLine=");
    Serial.println(summaryLine);
  }
  else {
    Serial.println("[AE SD] summaryLine=NULL");
  }

  Serial.print("[AE SD] FIRST count=");
  Serial.println(gAutoEqFirstBandCount);
  Serial.print("[AE SD] BEST count=");
  Serial.println(gAutoEqBestBandCount);

  char ch[6] = "";
  char startAvg[12] = "";
  char startMax[12] = "";
  char finalAvg[12] = "";
  char finalMax[12] = "";
  char improve[12] = "";
  char rb[8] = "";
  char iter[8] = "";

  if (summaryLine != nullptr && strncmp(summaryLine, "SUMMARY,", 8) == 0) {
    const char* p = summaryLine + 8;
    const char* comma = strchr(p, ',');
    if (comma != nullptr) {
      uint8_t len = (uint8_t)(comma - p);
      if (len >= sizeof(ch)) len = sizeof(ch) - 1;
      strncpy(ch, p, len);
      ch[len] = '\0';
    }
  }

  autoEqExtractValueAfterKey(summaryLine, "START_AVG=", startAvg, sizeof(startAvg));
  autoEqExtractValueAfterKey(summaryLine, "START_MAX=", startMax, sizeof(startMax));
  autoEqExtractValueAfterKey(summaryLine, "FINAL_AVG=", finalAvg, sizeof(finalAvg));
  autoEqExtractValueAfterKey(summaryLine, "FINAL_MAX=", finalMax, sizeof(finalMax));
  autoEqExtractValueAfterKey(summaryLine, "IMPROVE=", improve, sizeof(improve));
  autoEqExtractValueAfterKey(summaryLine, "ROLLBACKS=", rb, sizeof(rb));
  autoEqExtractValueAfterKey(summaryLine, "BEST_ITER=", iter, sizeof(iter));
  // W aktualnym protokole SUMMARY czesto nie zawiera BEST_ITER.
  // Wtedy korzystamy z wartosci zapamietanej z ramki BEST,L,ITER=...
  if (iter[0] == '\0' && gAutoEqBestIterValue[0] != '\0') {
    strncpy(iter, gAutoEqBestIterValue, sizeof(iter) - 1);
    iter[sizeof(iter) - 1] = '\0';
  }

  autoEqUpdateStatsFromSummaryLine(summaryLine);

  const char* path = autoEqPathForChannel(ch);

  Serial.print("[AE SD] channel=");
  Serial.println(ch[0] ? ch : "?");
  Serial.print("[AE SD] path=");
  Serial.println(path);

  if (strcmp(ch,"L")!=0 && strcmp(ch,"R")!=0 && strcmp(ch,"LR")!=0 && strcmp(ch,"L+R")!=0) return false;
  if (!autoEqEnsureSaveSession()) {
    Serial.println("[AE SD] ERROR: zapis przerwany, SD niedostepna");
    return false;
  }

  if (!autoEqCurrentBestComplete()) {
    Serial.println("[Q SD] ERROR: BEST nie zawiera wymaganych unikalnych pasm");
    return false;
  }
  File txt = aeSdBegin(path,gAutoEqExpectedBestBands,gAutoEqSdSession);

  if (txt) {
    Serial.println("[AE SD] SD.open OK - writing...");
    txt.println("WYNIK STROJENIA AUTO EQ");
    txt.println("=======================");
    txt.print("CHANNEL=");
    txt.println(ch[0] ? ch : "?");
    txt.print("BEST_ITER=");
    txt.println(iter[0] ? iter : "?");
    txt.println();

    txt.println("[STATS]");
    txt.print("MAX_BEFORE=");
    txt.println(startMax[0] ? startMax : "?");
    txt.print("AVG_BEFORE=");
    txt.println(startAvg[0] ? startAvg : "?");
    txt.print("MAX_AFTER=");
    txt.println(finalMax[0] ? finalMax : "?");
    txt.print("AVG_AFTER=");
    txt.println(finalAvg[0] ? finalAvg : "?");
    txt.print("IMPROVEMENT=");
    txt.println(improve[0] ? improve : "?");
    txt.print("ROLLBACKS=");
    txt.println(rb[0] ? rb : "?");

    AutoEqChannelStats* savedStats = autoEqStatsForChannel(ch);
    txt.print("EQ_STEPS=");
    if (savedStats != nullptr && savedStats->eqSteps[0] != '\0') {
      txt.println(savedStats->eqSteps);
    }
    else {
      txt.println("?");
    }
    txt.println();

    txt.println("[FIRST]");
    txt.println("BAND_HZ,MEAS_DB");

    for (uint8_t i = 0; i < gAutoEqFirstBandCount; i++) {
      dueEsp32LinkCaptureRx();
      char band[12], meas[12];

      if (autoEqSplitFirstBandLine(gAutoEqFirstBandLines[i],
                                   band, sizeof(band),
                                   meas, sizeof(meas))) {
        txt.print(band);
        txt.print(",");
        txt.println(meas);
      }
    }

    txt.println();
    txt.println("[BEST]");
    txt.println("BAND_HZ,MEAS_DB,ERR_DB,GAIN_DB");

    for (uint8_t i = 0; i < gAutoEqBestBandCount; i++) {
      dueEsp32LinkCaptureRx();
      char band[12], meas[12], err[12], gain[12];

      if (autoEqSplitBestBandLine(gAutoEqBestBandLines[i],
                                  band, sizeof(band),
                                  meas, sizeof(meas),
                                  err, sizeof(err),
                                  gain, sizeof(gain))) {
        txt.print(band);
        txt.print(",");
        txt.print(meas);
        txt.print(",");
        txt.print(err);
        txt.print(",");
        txt.println(gain);
      }
    }

    txt.println();
    txt.println("[EQ]");

    for (uint8_t i = 0; i < gAutoEqBestBandCount; i++) {
      dueEsp32LinkCaptureRx();
      char band[12], meas[12], err[12], gain[12];

      if (autoEqSplitBestBandLine(gAutoEqBestBandLines[i],
                                  band, sizeof(band),
                                  meas, sizeof(meas),
                                  err, sizeof(err),
                                  gain, sizeof(gain))) {
        txt.print(band);
        txt.print(",");
        txt.println(gain);
      }
    }

    txt.println("[END]");
    dueEsp32LinkCaptureRx();
    txt.flush();
    dueEsp32LinkCaptureRx();
    bool writeOk = txt.getWriteError() == 0;
    txt.close();
    bool ok = writeOk && aeSdCommit(path,gAutoEqExpectedBestBands,gAutoEqSdSession);
    Serial.print(ok ? "[Q SD] zapis i odczyt OK: " : "[Q SD] ERROR zapisu, poprzedni wynik zachowany: ");
    Serial.println(path);
    if (ok && strcmp(ch,"L")==0) gAutoEqSavedLThisSession=true;
    if (ok && strcmp(ch,"R")==0) gAutoEqSavedRThisSession=true;
    return ok;
  }

  else {
    Serial.print("[AE SD] ERROR: SD.open failed for " );
    Serial.println(path);
    Serial.println("[AE SD] Sprawdz: SD.begin, CS karty, nazwe pliku i czy karta jest dostepna.");
  }
  return false;
}


static void autoEqShowBestSummary(const char* summaryLine)
{
  clearAutoEqLogBuffer();

  addAutoEqLogLineLocal("WYNIK STROJENIA AUTO EQ");

  // Format z ESP32:
  // SUMMARY,L,START_AVG=...,START_MAX=...,FINAL_AVG=...,FINAL_MAX=...,IMPROVE=...,ROLLBACKS=...,BEST_ITER=...
  char ch[6] = "";
  char avg[12] = "";
  char maxv[12] = "";
  char rb[8] = "";
  char iter[8] = "";

  if (summaryLine != nullptr && strncmp(summaryLine, "SUMMARY,", 8) == 0) {
    const char* p = summaryLine + 8;
    const char* comma = strchr(p, ',');
    if (comma != nullptr) {
      uint8_t len = (uint8_t)(comma - p);
      if (len >= sizeof(ch)) len = sizeof(ch) - 1;
      strncpy(ch, p, len);
      ch[len] = '\0';
    }
  }

  autoEqExtractValueAfterKey(summaryLine, "FINAL_AVG=", avg, sizeof(avg));
  autoEqExtractValueAfterKey(summaryLine, "FINAL_MAX=", maxv, sizeof(maxv));
  autoEqExtractValueAfterKey(summaryLine, "ROLLBACKS=", rb, sizeof(rb));
  autoEqExtractValueAfterKey(summaryLine, "BEST_ITER=", iter, sizeof(iter));
  // SUMMARY nie zawsze zawiera BEST_ITER, dlatego korzystamy z ramki BEST,L,ITER=...
  if (iter[0] == '\0' && gAutoEqBestIterValue[0] != '\0') {
    strncpy(iter, gAutoEqBestIterValue, sizeof(iter) - 1);
    iter[sizeof(iter) - 1] = '\0';
  }

  char line[AUTOEQ_LOG_TEXT_LEN];
  snprintf(line, sizeof(line), "%s BEST it=%s AVG=%s MAX=%s",
           ch[0] ? ch : "?",
           iter[0] ? iter : "?",
           avg[0] ? avg : "?",
           maxv[0] ? maxv : "?");
  addAutoEqLogLineLocal(line);

  snprintf(line, sizeof(line), "ROLLBACKS=%s", rb[0] ? rb : "?");
  addAutoEqLogLineLocal(line);

  addAutoEqLogLineLocal("PASMO  POMIAR  BLAD  GAIN");

  for (uint8_t i = 0; i < gAutoEqBestBandCount; i++) {
    addAutoEqLogLineLocal(gAutoEqBestBandLines[i]);
  }

  // UWAGA:
  // Nie zapisujemy tutaj od razu na SD. SUMMARY moze przyjsc zanim DUE
  // odbierze wszystkie linie BESTBAND. Zapis jest wykonywany z opoznieniem
  // w autoEqProcessPendingSdSave(), bez zmiany logiki strojenia ESP32.

  // Po pokazaniu końcowego podsumowania ustawiamy widok na początek.
  // Suwak pozwala zjechać niżej do kolejnych pasm.
  gAutoEqScrollOffset = 0;
  drawAutoEqLogPanel();
  drawAutoEqGraphs();
}

static void autoEqProcessPendingSdSave()
{
  if (!gAutoEqSavePending) return;

  unsigned long nowMs = millis();
  unsigned long elapsedMs = nowMs - gAutoEqSavePendingStartMs;

  bool bestComplete = autoEqCurrentBestComplete();
  bool dataComplete  = bestComplete;  // FIRST nie blokuje zapisu; EQ20 potrzebuje kompletnego BEST/EQ

  // Gdy komplet BEST/EQ jest juz odebrany, zapisujemy NATYCHMIAST.
  // ESP32 wysyla obecnie 16 lub 18 BESTBAND przed SUMMARY, wiec nie ma sensu
  // czekac 3.5 s. To jest wazne, bo operator moze od razu nacisnac
  // Load Mikser / opuscic ekran Tuning. W starej logice pending save
  // mogl wtedy nie zostac wykonany, przez co:
  // - Data L-R nie mial danych do wykresu,
  // - AE_R.TXT / AE_LF.TXT / AE_RF.TXT mogly nie powstac,
  // - M0 w EQ20 po zaladowaniu Miksera byl pusty.
  //
  // Opoznienie zachowujemy tylko jako fallback, gdy SUMMARY przyszlo
  // zanim skompletowal sie BESTBAND.
  if (!dataComplete && elapsedMs < AUTOEQ_SD_SAVE_DELAY_MS) return;

  // Jeżeli po minimalnym czasie dane nadal nie są kompletne,
  // czekamy dalej, ale tylko do limitu bezpieczeństwa.
  if (!dataComplete && elapsedMs < AUTOEQ_SD_SAVE_MAX_WAIT_MS) {
    static unsigned long lastWaitLogMs = 0;
    if (nowMs - lastWaitLogMs >= 1000UL) {
      lastWaitLogMs = nowMs;
      Serial.println("[AE SD] waiting for complete AutoEQ data...");
      Serial.print("[AE SD] elapsed ms=");
      Serial.println(elapsedMs);
      Serial.print("[AE SD] FIRST count now=");
      Serial.print(gAutoEqFirstBandCount);
      Serial.print(" / ");
      Serial.println(AUTOEQ_SD_MIN_FIRST_LINES);
      Serial.print("[AE SD] BEST count now=");
      Serial.print(gAutoEqBestBandCount);
      Serial.print(" / ");
      Serial.println(gAutoEqExpectedBestBands);
    }
    return;
  }

  gAutoEqSavePending = false;

  Serial.println("[AE SD] delayed save after SUMMARY");
  Serial.print("[AE SD] elapsed ms=");
  Serial.println(elapsedMs);
  Serial.print("[AE SD] FIRST count now=");
  Serial.print(gAutoEqFirstBandCount);
  Serial.print(" / ");
  Serial.println(AUTOEQ_SD_MIN_FIRST_LINES);
  Serial.print("[AE SD] BEST count now=");
  Serial.print(gAutoEqBestBandCount);
  Serial.print(" / ");
  Serial.println(gAutoEqExpectedBestBands);

  if (!dataComplete) {
    autoEqCopyCurrentGraphDataToChannel(gAutoEqCurrentChannel);
    Serial.println("[AE SD] ERROR: BEST/EQ niekompletne - NIE zapisuje pliku SD");
    Serial.println("[AE SD] Powod: niepelny BEST powodowal pozniej czesciowe ustawienie suwakow EQ20");
    Serial.println("[AE SD] FIRST moze byc czesciowy, ale BEST/EQ musi byc kompletny");
    autoEqShowBestSummary(gAutoEqPendingSummaryLine);
    return;
  }

  Serial.println("[AE SD] BEST/EQ kompletne - zapisuje plik SD (FIRST moze byc czesciowy)");

  // Kopiujemy aktualnie odebrane dane do bufora wykresu odpowiedniego kanalu.
  // Dzieki temu L zostaje na gornym wykresie, a R trafia na dolny wykres.
  autoEqCopyCurrentGraphDataToChannel(gAutoEqCurrentChannel);

  // Odświeżamy lewy panel już po dojściu późnych BESTBAND,
  // żeby podsumowanie na ekranie i zapis SD miały te same dane.
  autoEqShowBestSummary(gAutoEqPendingSummaryLine);

  // Zapis najlepszego wyniku na karte SD DUE.
  // To tylko zapis danych do pozniejszego uzycia w EQ20/Mikser.
  // Nie wysyla zadnych komend i nie zmienia logiki strojenia ESP32.
  if (!autoEqSaveBestSnapshotToSd(gAutoEqPendingSummaryLine)) {
    addAutoEqLogLineLocal("Blad zapisu SD - poprzedni plik zachowany");
    drawAutoEqLogPanel();
    return;
  }

  // C4: dwa zrodla wynikow dla EQ20 sa od siebie niezalezne.
  // SEPARATE: po zapisie R budujemy AE_LF/AE_RF z niezaleznych AE_L/AE_R.
  // LR_ONLY: AE_LR.TXT pozostaje osobnym zrodlem i NIE nadpisuje AE_LF/AE_RF.
  if (!gAutoEqSessionLrOnly && strcmp(gAutoEqCurrentChannel, "R") == 0) {
    autoEqBuildFinalFilesForSeparateMode();
  }
  else if (gAutoEqSessionLrOnly &&
           (strcmp(gAutoEqCurrentChannel, "LR") == 0 || strcmp(gAutoEqCurrentChannel, "L+R") == 0)) {
    Serial.println("[C4 SD] LR_ONLY: AE_LR zapisany osobno; AE_LF/AE_RF pozostaja bez zmian");
  }
}

void tuningAddAutoEqStatusLine(const char* line)
{
  autoEqProcessPendingSdSave();
  if (line == nullptr) return;

  // Krótkie komunikaty maszynowe STATE sterują tylko kolorami GUI.
  // Nie zapisujemy ich do logu, nie uruchamiamy zapisu SD i nie zmieniamy algorytmu.
  if (handleAutoTuneState(line)) {
    return;
  }

  // Rollback z ESP32: przez 2 sekundy pokazujemy jasnoczerwony REDBACK
  // na przycisku STOP. Nie zapisujemy tego do logu i nie zmieniamy logiki strojenia.
  if (strncmp(line, "ROLLBACK,", 9) == 0 ||
      strncmp(line, "ROLLBACK_CONTINUE,", 18) == 0 ||
      strncmp(line, "ROLLBACK_RESUME,", 16) == 0) {
    startRollbackStopFlash();
    drawStopButton();
    return;
  }

  // START nowego strojenia z ESP32 - czyscimy lewy panel i bufor podsumowania.
  if (strncmp(line, "START,", 6) == 0) {
    autoEqLatchExpectedBestBands(); // Fallback, jesli zgubiono STATE,NOISE,START.
    if (gAutoEqSavePending) autoEqCopyCurrentGraphDataToChannel(gAutoEqCurrentChannel);
    // Ostatnia proba domkniecia wyniku poprzedniego kanalu.
    // Po poprawce komplet BEST zapisuje sie natychmiast; to zabezpiecza
    // przejscie L -> R przed utrata AE_L.TXT i archiwum wykresu L.
    autoEqProcessPendingSdSave();

    if (gAutoEqSavePending) {
      Serial.println("[AE SD] WARN: nowy START przy nadal oczekujacym, niekompletnym wyniku poprzedniego kanalu");
    }

    clearAutoEqGuiButtonStates();
    gStopButtonState = AE_GUI_IDLE;
    gRollbackStopFlashActive = false;
    clearAutoEqLogBuffer();
    clearAutoEqBestBandBuffer();
    clearAutoEqFirstBandBuffer();
    gAutoEqShowFirstBandMeasure = false;
    gAutoEqSavePending = false;
    gAutoEqPendingSummaryLine[0] = '\0';
    gAutoEqCurrentRefDb = 0.0f;
    gAutoEqCurrentRefValid = false;
    gAutoEqCurrentCurveIndex = (uint8_t)gSelectedTargetCurve;

    const char* p = line + 6;
    const char* comma = strchr(p, ',');
    uint8_t len = comma ? (uint8_t)(comma - p) : (uint8_t)strlen(p);
    if (len >= sizeof(gAutoEqCurrentChannel)) len = sizeof(gAutoEqCurrentChannel) - 1;
    strncpy(gAutoEqCurrentChannel, p, len);
    gAutoEqCurrentChannel[len] = '\0';

    // Start nowej sesji: SEPARATE zaczyna sie od L, a LR_ONLY od LR.
    // W obu przypadkach czyścimy statystyki poprzedniej sesji.
    if (strcmp(gAutoEqCurrentChannel, "L") == 0 ||
        strcmp(gAutoEqCurrentChannel, "LR") == 0 ||
        strcmp(gAutoEqCurrentChannel, "L+R") == 0) {
      memset(&gAutoEqStatsL,  0, sizeof(gAutoEqStatsL));
      memset(&gAutoEqStatsR,  0, sizeof(gAutoEqStatsR));
      memset(&gAutoEqStatsLR, 0, sizeof(gAutoEqStatsLR));
    }

    drawAutoEqLogPanel();
    drawAutoEqGraphs();
    return;
  }

  // Tlo pomiarowe.
  if (strncmp(line, "NOISE,TOTAL=", 12) == 0) {
    char out[AUTOEQ_LOG_TEXT_LEN];
    snprintf(out, sizeof(out), "NOISE TOTAL %sdB", line + 12);
    addAutoEqLogLineLocal(out);
    return;
  }

  if (strncmp(line, "STEP1,", 6) == 0) {
    addAutoEqLogLineLocal("STEP 1: Pomiar tla OK");
    return;
  }

  if (strncmp(line, "STEP2,TARGET=", 13) == 0) {
    char out[AUTOEQ_LOG_TEXT_LEN];
    snprintf(out, sizeof(out), "STEP 2: Target %sdB", line + 13);
    addAutoEqLogLineLocal(out);
    return;
  }

  if (strncmp(line, "REF,", 4) == 0) {
    const char* p = line + 4;
    const char* comma = strchr(p, ',');
    if (comma != nullptr) {
      char ch[6];
      uint8_t len = (uint8_t)(comma - p);
      if (len >= sizeof(ch)) len = sizeof(ch) - 1;
      strncpy(ch, p, len);
      ch[len] = '\0';

      float refDb = (float)atof(comma + 1);

      // Do wykresu FIRST potrzebujemy REF z pierwszej analizy STEP5.
      // Pozniejsze REF po iteracjach/rollbackach nie powinny zmieniac czerwonej krzywej startowej.
      if (!gAutoEqCurrentRefValid &&
          (gAutoEqCurrentChannel[0] == '\0' || strcmp(ch, gAutoEqCurrentChannel) == 0)) {
        gAutoEqCurrentRefDb = refDb;
        gAutoEqCurrentRefValid = true;

        char out[AUTOEQ_LOG_TEXT_LEN];
        snprintf(out, sizeof(out), "STEP 5: Ref %.2fdB", refDb);
        addAutoEqLogLineLocal(out);
      }
    }
    return;
  }

  // Jawny błąd poziomu szumu: ESP32 nie osiągnął targetu przed limitem generatora/rampy.
  // Pokazujemy to w panelu zamiast udawać "NOISE DONE".
  if (strncmp(line, "LEVEL_FAIL,", 11) == 0) {
    char total[12] = "";
    char target[12] = "";
    char missing[12] = "";
    autoEqExtractValueAfterKey(line, "TOTAL=", total, sizeof(total));
    autoEqExtractValueAfterKey(line, "TARGET=", target, sizeof(target));
    autoEqExtractValueAfterKey(line, "MISSING=", missing, sizeof(missing));

    char out[AUTOEQ_LOG_TEXT_LEN];
    if (total[0] && target[0] && missing[0]) {
      snprintf(out, sizeof(out), "ERROR SZUM: %s < %s dB (brak %s)", total, target, missing);
    }
    else {
      snprintf(out, sizeof(out), "ERROR: nie osiagnieto poziomu szumu");
    }
    addAutoEqLogLineLocal(out);
    return;
  }

  // Ogólny ERROR z ESP32 też pokazujemy użytkownikowi.
  if (strncmp(line, "ERROR,", 6) == 0) {
    char out[AUTOEQ_LOG_TEXT_LEN];
    snprintf(out, sizeof(out), "ERROR: %.74s", line + 6);
    addAutoEqLogLineLocal(out);
    return;
  }

  if (strncmp(line, "LEVEL,", 6) == 0) {
    char total[12] = "";
    autoEqExtractValueAfterKey(line, "TOTAL=", total, sizeof(total));
    if (total[0]) {
      char out[AUTOEQ_LOG_TEXT_LEN];
      snprintf(out, sizeof(out), "STEP 3C: Final %sdB", total);
      addAutoEqLogLineLocal(out);
    }
    return;
  }

  if (strncmp(line, "LR_GRACE,START,", 15) == 0) {
    char bestAvg[12] = "";
    char bestMax[12] = "";
    autoEqExtractValueAfterKey(line, "BEST_AVG=", bestAvg, sizeof(bestAvg));
    autoEqExtractValueAfterKey(line, "BEST_MAX=", bestMax, sizeof(bestMax));

    char out[AUTOEQ_LOG_TEXT_LEN];
    if (bestAvg[0] && bestMax[0]) {
      snprintf(out, sizeof(out), "L+R: dogrywka 30s BEST %s/%s dB", bestAvg, bestMax);
    }
    else {
      snprintf(out, sizeof(out), "L+R: dogrywka do 150 s");
    }
    addAutoEqLogLineLocal(out);
    return;
  }

  // Pokazujemy tylko pierwszy pomiar pasm. Kolejne pomiary sa techniczne.
  if (strncmp(line, "STEP4,", 6) == 0) {
    char measure[8] = "";
    autoEqExtractValueAfterKey(line, "MEASURE=", measure, sizeof(measure));

    if (strcmp(measure, "1") == 0) {
      clearAutoEqFirstBandBuffer();
      clearAutoEqBestBandBuffer();
      gAutoEqShowFirstBandMeasure = true;
      addAutoEqLogLineLocal("STEP 4: Pomiar pasm nr 1");
    }
    else {
      gAutoEqShowFirstBandMeasure = false;
    }
    return;
  }

  if (strncmp(line, "BAND,", 5) == 0) {
    if (!gAutoEqShowFirstBandMeasure) return;

    // Format z ESP32: BAND,L,100Hz,WORK,-34.85
    const char* p = line + 5;
    const char* c1 = strchr(p, ',');
    if (c1 == nullptr) return;
    const char* c2 = strchr(c1 + 1, ',');
    if (c2 == nullptr) return;
    const char* c3 = strchr(c2 + 1, ',');
    if (c3 == nullptr) return;

    char ch[5];
    char band[12];
    char kind[8];

    uint8_t len = (uint8_t)(c1 - p);
    if (len >= sizeof(ch)) len = sizeof(ch) - 1;
    strncpy(ch, p, len); ch[len] = '\0';

    len = (uint8_t)(c2 - (c1 + 1));
    if (len >= sizeof(band)) len = sizeof(band) - 1;
    strncpy(band, c1 + 1, len); band[len] = '\0';

    len = (uint8_t)(c3 - (c2 + 1));
    if (len >= sizeof(kind)) len = sizeof(kind) - 1;
    strncpy(kind, c2 + 1, len); kind[len] = '\0';

    const char* db = c3 + 1;

    char out[AUTOEQ_LOG_TEXT_LEN];
    snprintf(out, sizeof(out), "%s %s %s %sdB", ch, band, kind, db);
    addAutoEqLogLineLocal(out);

    // Do wykresu zapisujemy na razie tylko pierwszy pomiar kanalu L.
    // UWAGA: nie rysujemy wykresu po kazdej odebranej linii BAND.
    // Rysowanie TFT w trakcie szybkiej transmisji z ESP32 potrafi blokowac odbior UART
    // i powodowac gubienie kolejnych ramek. Wykres odswiezamy dopiero po SUMMARY / zapisie.
    // Zapisujemy pierwszy pomiar dla aktualnie strojonego kanalu.
    // Wcześniej było tylko L, co blokowałoby zapis [FIRST] dla R.
    if (gAutoEqCurrentChannel[0] == '\0' || strcmp(ch, gAutoEqCurrentChannel) == 0) {
      autoEqStoreFirstBandLine(line);
    }
    return;
  }

  // Ramka najlepszego snapshotu, np.: BEST,L,ITER=6,AVG=0.70,MAX=1.60
  // Zapamietujemy ITER, bo SUMMARY nie zawsze zawiera BEST_ITER.
  if (strncmp(line, "BEST,", 5) == 0) {
    char chBest[6] = "";
    const char* p = line + 5;
    const char* comma = strchr(p, ',');
    if (comma != nullptr) {
      uint8_t len = (uint8_t)(comma - p);
      if (len >= sizeof(chBest)) len = sizeof(chBest) - 1;
      strncpy(chBest, p, len);
      chBest[len] = '\0';
    }

    if (gAutoEqCurrentChannel[0] == '\0' || chBest[0] == '\0' || strcmp(chBest, gAutoEqCurrentChannel) == 0) {
      char iterTmp[8] = "";
      autoEqExtractValueAfterKey(line, "ITER=", iterTmp, sizeof(iterTmp));
      if (iterTmp[0] != '\0') {
        strncpy(gAutoEqBestIterValue, iterTmp, sizeof(gAutoEqBestIterValue) - 1);
        gAutoEqBestIterValue[sizeof(gAutoEqBestIterValue) - 1] = '\0';
        Serial.print("[AE SD] BEST_ITER stored from BEST frame: ");
        Serial.println(gAutoEqBestIterValue);
      }
    }
    return;
  }

  // Zbieramy pasma najlepszego snapshotu, ale nie wyswietlamy ich od razu.
  // Pelne podsumowanie pokazujemy dopiero po otrzymaniu SUMMARY.
  if (strncmp(line, "BESTBAND,", 9) == 0) {
    autoEqStoreBestBandLine(line);
    if (gAutoEqSavePending) autoEqCopyCurrentGraphDataToChannel(gAutoEqCurrentChannel);
    // UWAGA: nie rysujemy wykresu po kazdej odebranej linii BESTBAND.
    // BESTBAND przychodzi seria bardzo szybko. Rysowanie TFT w tym miejscu powodowalo
    // RX timeout i niepelny zapis AE_L.TXT. Wykres odswiezamy po skompletowaniu danych.
    return;
  }

  if (strncmp(line, "MEASURE,", 8) == 0) {
    autoEqUpdateStatsFromMeasureLine(line);
    return;
  }

  if (strncmp(line, "SUMMARY,", 8) == 0) {
    Serial.println("[AE SD] SUMMARY received in tuningAddAutoEqStatusLine()");
    Serial.print("[AE SD] raw SUMMARY=");
    Serial.println(line);
    const char* p = line + 8;
    const char* comma = strchr(p, ',');
    if (comma != nullptr) {
      uint8_t len = (uint8_t)(comma - p);
      if (len >= sizeof(gAutoEqCurrentChannel)) len = sizeof(gAutoEqCurrentChannel) - 1;
      strncpy(gAutoEqCurrentChannel, p, len);
      gAutoEqCurrentChannel[len] = '\0';
    }
    strncpy(gAutoEqPendingSummaryLine, line, sizeof(gAutoEqPendingSummaryLine) - 1);
    gAutoEqPendingSummaryLine[sizeof(gAutoEqPendingSummaryLine) - 1] = '\0';
    gAutoEqSavePending = true;
    gAutoEqSavePendingStartMs = millis();
    // Archiwum wykresu w RAM nie zalezy od dostepnosci SD ani walidacji pliku.
    // Samo kopiowanie nie rysuje TFT i nie blokuje odbioru poznych BESTBAND.
    autoEqCopyCurrentGraphDataToChannel(gAutoEqCurrentChannel);

    Serial.println("[AE SD] SUMMARY stored - SD save pending");
    Serial.print("[AE SD] BEST count at SUMMARY=");
    Serial.print(gAutoEqBestBandCount);
    Serial.print(" / ");
    Serial.println(gAutoEqExpectedBestBands);

    // Jesli komplet wymaganych BESTBAND juz jest, zapis SD + archiwizacja wykresu
    // wykonaja sie teraz, bez czekania. Gdy danych brakuje, funkcja zostawi
    // pending aktywny i zastosuje dotychczasowy timeout/fallback.
    autoEqProcessPendingSdSave();

    // NIE pokazujemy tutaj pelnego podsumowania i NIE rysujemy wykresu od razu.
    // SUMMARY potrafi przyjsc zanim dolecą wszystkie BESTBAND, a rysowanie TFT w tym momencie
    // blokowalo odbior UART i powodowalo gubienie ramek. Podsumowanie i wykres zostana
    // odswiezone w autoEqProcessPendingSdSave(), po skompletowaniu danych albo po timeout.
    return;
  }

  // Pozostale komunikaty techniczne celowo ignorujemy, zeby nie zapychac panelu.
}
