/*  screen_eq20.cpp
 *  Ekran EQ20 - pierwszy etap podpiecia do ADAU.
 *
 *  EQ20 - kanal lewy L i prawy R, po 20 pasm.
 *
 *  - focus: przycisk Mikser + 20 suwakow L + 20 suwakow R + Reset 0dB
 *  - SW na suwaku wlacza/wylacza edycje
 *  - UP/DOWN zmienia wartosc od -12 do +12 dB
 *  - po kazdej zmianie DUE wysyla do ESP32: EQ20,L/R,<band>,<dB>
 *  - Reset 0dB zeruje kanal L i R jednoczesnie
 */

#include <Arduino.h>
#include <LCD.h>
#include <SD.h>
#include <string.h>
#include <math.h>

#include "autoeq_sd_guard.h"
#include "screen_eq20.h"
#include "joystick.h"
#include "screens.h"
#include "due_esp32_link.h"

extern ER5517Basic ER5517;
extern void setScreen(ScreenID next);
extern ScreenID currentScreen;

#define EQ20_BLACK       0x0000
#define EQ20_WHITE       0xFFFF
#define EQ20_RED         0xF800
#define EQ20_BLUE        0x001F
#define EQ20_GREEN       0x07E0
#define EQ20_YELLOW      0xFFE0
#define EQ20_GREY        0x8410
#define EQ20_DARK_GREY   0x2104
#define EQ20_PANEL       0x1082
#define EQ20_FOCUS_BLUE  0x001F
#define EQ20_LINK_BLUE   0x05FF
#define EQ20_EDIT_RED    0xF800

namespace {

struct Rect { int x; int y; int w; int h; };
static inline int rectRight(const Rect& r)  { return r.x + r.w; }
static inline int rectBottom(const Rect& r) { return r.y + r.h; }

static const int SCREEN_W = 1024;
static const int SCREEN_H = 600;

static const Rect OUTER      = { 10, 10, 1004, 580 };
static const Rect BTN_MIXER  = { 28, 22, 150, 34 };
static const Rect BTN_RESET  = { 210, 22, 150, 34 };
// C4: dwa niezalezne zrodla AutoEQ.
// M0 L/R = wynik indywidualnego strojenia kanalow L i R (AE_L.TXT + AE_R.TXT).
// M0 LR  = wspolny wynik LR (AE_LR) wysylany identycznie do obu kanalow.
static const Rect BTN_M0_TUNE = { 392, 22, 82, 34 };
static const Rect BTN_M0_LR   = { 482, 22, 82, 34 };
static const Rect BTN_M1      = { 592, 22, 82, 34 };
static const Rect BTN_M2      = { 690, 22, 82, 34 };
static const Rect BTN_M3      = { 788, 22, 82, 34 };
static const Rect BTN_M4      = { 886, 22, 82, 34 };
static const Rect BTN_LINK   = { 44, 284, 42, 76 };

static const Rect PANEL_L    = { 20, 72, 850, 238 };
static const Rect PANEL_R    = { 20, 326, 850, 238 };
static const Rect VU_L       = { 886, 72, 118, 238 };
static const Rect VU_R       = { 886, 326, 118, 238 };

static const int SLIDER_COUNT = 20;
static const int SLIDER_W     = 12;
static const int SLIDER_H     = 166;
static const int KNOB_W       = 30;
static const int KNOB_H       = 12;

static const char* FREQS[SLIDER_COUNT] = {
  "50", "75", "100", "135", "185",
  "250", "340", "450", "630", "860",
  "1k2", "1k6", "2k2", "3k", "4k",
  "5k5", "7k4", "10k", "13k", "18k"
};

// Aktywne wszystkie 20 pasm kanalu L i R:
// 0=50 Hz, 1=75 Hz, 2=100 Hz ... 19=18k5 Hz.
static const int FOCUS_MIXER = 0;

static const int ACTIVE_L_START_BAND = 0;
static const int ACTIVE_L_BANDS = 20;
static const int FOCUS_L_FIRST = 1;
static const int FOCUS_L_LAST = FOCUS_L_FIRST + ACTIVE_L_BANDS - 1;

static const int ACTIVE_R_START_BAND = 0;
static const int ACTIVE_R_BANDS = 20;
static const int FOCUS_R_FIRST = FOCUS_L_LAST + 1;
static const int FOCUS_R_LAST = FOCUS_R_FIRST + ACTIVE_R_BANDS - 1;

static const int FOCUS_RESET   = FOCUS_R_LAST + 1;
static const int FOCUS_LINK    = FOCUS_RESET + 1;
static const int FOCUS_M0_TUNE = FOCUS_LINK + 1;
static const int FOCUS_M0_LR   = FOCUS_M0_TUNE + 1;
static const int FOCUS_M1      = FOCUS_M0_LR + 1;
static const int FOCUS_M2      = FOCUS_M1 + 1;
static const int FOCUS_M3      = FOCUS_M2 + 1;
static const int FOCUS_M4      = FOCUS_M3 + 1;
static const int FOCUS_LAST    = FOCUS_M4;
static int  gFocus = FOCUS_MIXER;
static bool gEditMode = false;
static bool gEq20LinkLR = false;

static bool gJoyReleased = true;
static unsigned long gLastMoveMs = 0;
static float gSumVuL = 0.0f;
static float gSumVuR = 0.0f;
static int gLastVuBarsL = -1;
static int gLastVuBarsR = -1;

static int gEqLDb[SLIDER_COUNT] = { 0 };
static int gEqRDb[SLIDER_COUNT] = { 0 };

// SD na shieldzie BuyDisplay / DUE.
// Ten sam CS byl uzywany w ekranie Tuning.
static const uint8_t EQ20_SD_CS = 5;
static bool gEq20SdReady = false;

// Presety uzytkownika EQ20.
// C4: 0=M0 L/R z AE_L+AE_R, 5=M0 LR z AE_LR; 1..4=M1..M4.
static const int AUTOEQ_SOURCE_SEPARATE = 0;
static const int AUTOEQ_SOURCE_LR_ONLY  = 5;
static bool gPresetExists[5] = { false, false, false, false, false }; // indeksy 1..4
static int  gActivePreset = -1; // -1=brak, 0=M0 L/R, 1..4=M1..M4, 5=M0 LR
static int  gPresetFlashRed = 0;
static unsigned long gPresetFlashUntilMs = 0;

static bool gJoyPresetDown = false;
static bool gJoyPresetSaved = false;
static int  gJoyPresetSlot = 0;
static unsigned long gJoyPresetDownMs = 0;

// Pamieci M1..M4 - tak samo jak w PEQ4:
// - krotkie klikniecie = LOAD,
// - przytrzymanie >= 2 s = SAVE.
// Po krotkim RELEASE LOAD jest opozniony o 220 ms. Chroni to przed
// pojedynczym falszywym RELEASE z GT9271, a nie spowalnia odczuwalnie GUI.
static bool gTouchPresetDown = false;
static bool gTouchPresetSaved = false;
static int  gTouchPresetSlot = 0;
static unsigned long gTouchPresetDownMs = 0;
static int  gTouchPendingLoadSlot = 0;
static unsigned long gTouchPendingLoadMs = 0;

static const unsigned long PRESET_HOLD_MS = 2000UL;
static const unsigned long TOUCH_LOAD_DELAY_MS = 220UL;

static float clamp01(float v)
{
  if (v < 0.0f) return 0.0f;
  if (v > 1.0f) return 1.0f;
  return v;
}

static int clampDb(int db)
{
  if (db > 12) return 12;
  if (db < -12) return -12;
  return db;
}

static bool isLBandFocus(int focus)
{
  return (focus >= FOCUS_L_FIRST && focus <= FOCUS_L_LAST);
}

static bool isRBandFocus(int focus)
{
  return (focus >= FOCUS_R_FIRST && focus <= FOCUS_R_LAST);
}

static int focusToLBand(int focus)
{
  return ACTIVE_L_START_BAND + (focus - FOCUS_L_FIRST);
}

static int focusToRBand(int focus)
{
  return ACTIVE_R_START_BAND + (focus - FOCUS_R_FIRST);
}

static int lBandToFocus(int band)
{
  return FOCUS_L_FIRST + (band - ACTIVE_L_START_BAND);
}

static int rBandToFocus(int band)
{
  return FOCUS_R_FIRST + (band - ACTIVE_R_START_BAND);
}

static bool isActiveLBand(int band)
{
  return (band >= ACTIVE_L_START_BAND &&
          band <  ACTIVE_L_START_BAND + ACTIVE_L_BANDS);
}

static bool isActiveRBand(int band)
{
  return (band >= ACTIVE_R_START_BAND &&
          band <  ACTIVE_R_START_BAND + ACTIVE_R_BANDS);
}

static void fillRectArea(int x1, int y1, int x2, int y2, uint16_t color)
{
  ER5517.DrawSquare_Fill(x1, y1, x2, y2, color);
}

static void drawRectLinesColor(int x1, int y1, int x2, int y2, uint16_t color)
{
  ER5517.Foreground_color_65k(color);
  ER5517.Line_Start_XY(x1, y1); ER5517.Line_End_XY(x2, y1); ER5517.Start_Line();
  ER5517.Line_Start_XY(x2, y1); ER5517.Line_End_XY(x2, y2); ER5517.Start_Line();
  ER5517.Line_Start_XY(x2, y2); ER5517.Line_End_XY(x1, y2); ER5517.Start_Line();
  ER5517.Line_Start_XY(x1, y2); ER5517.Line_End_XY(x1, y1); ER5517.Start_Line();
}

static void drawRectLines(const Rect& r, uint16_t color)
{
  drawRectLinesColor(r.x, r.y, rectRight(r), rectBottom(r), color);
}

static void drawText(int x, int y, const char* text, uint16_t fg, uint16_t bg)
{
  ER5517.Foreground_color_65k(fg);
  ER5517.Background_color_65k(bg);
  ER5517.Goto_Text_XY(x, y);
  ER5517.Show_String((char*)text);
}

static void clearTextArea(int x, int y, int w, int h)
{
  fillRectArea(x, y, x + w, y + h, EQ20_BLACK);
}

static void drawTextCentered(const Rect& r, const char* text, uint16_t fg, uint16_t bg)
{
  int len = (int)strlen(text);
  int tx = r.x + (r.w - (len * 8)) / 2;
  if (tx < r.x + 2) tx = r.x + 2;
  drawText(tx, r.y + (r.h - 16) / 2, text, fg, bg);
}

static void drawMixerButton(bool pressed)
{
  uint16_t fill = pressed ? EQ20_BLUE : EQ20_PANEL;

  fillRectArea(BTN_MIXER.x - 7, BTN_MIXER.y - 7,
               rectRight(BTN_MIXER) + 7, rectBottom(BTN_MIXER) + 7,
               EQ20_BLACK);

  fillRectArea(BTN_MIXER.x, BTN_MIXER.y, rectRight(BTN_MIXER), rectBottom(BTN_MIXER), fill);
  drawRectLines(BTN_MIXER, EQ20_WHITE);

  if (gFocus == FOCUS_MIXER) {
    drawRectLinesColor(BTN_MIXER.x - 3, BTN_MIXER.y - 3,
                       rectRight(BTN_MIXER) + 3, rectBottom(BTN_MIXER) + 3,
                       EQ20_FOCUS_BLUE);
    drawRectLinesColor(BTN_MIXER.x - 5, BTN_MIXER.y - 5,
                       rectRight(BTN_MIXER) + 5, rectBottom(BTN_MIXER) + 5,
                       EQ20_FOCUS_BLUE);
  }

  drawTextCentered(BTN_MIXER, "Mikser", EQ20_WHITE, fill);
}

static void drawResetButton(bool pressed)
{
  uint16_t fill = pressed ? EQ20_BLUE : EQ20_PANEL;

  fillRectArea(BTN_RESET.x - 7, BTN_RESET.y - 7,
               rectRight(BTN_RESET) + 7, rectBottom(BTN_RESET) + 7,
               EQ20_BLACK);

  fillRectArea(BTN_RESET.x, BTN_RESET.y,
               rectRight(BTN_RESET), rectBottom(BTN_RESET),
               fill);

  drawRectLines(BTN_RESET, EQ20_WHITE);

  if (gFocus == FOCUS_RESET) {
    drawRectLinesColor(BTN_RESET.x - 3, BTN_RESET.y - 3,
                       rectRight(BTN_RESET) + 3, rectBottom(BTN_RESET) + 3,
                       EQ20_FOCUS_BLUE);

    drawRectLinesColor(BTN_RESET.x - 5, BTN_RESET.y - 5,
                       rectRight(BTN_RESET) + 5, rectBottom(BTN_RESET) + 5,
                       EQ20_FOCUS_BLUE);
  }

  drawTextCentered(BTN_RESET, "Reset 0dB", EQ20_WHITE, fill);
}


static void drawMemoryButtonBase(const Rect& btn, const char* label, int focusId, uint16_t fill)
{
  fillRectArea(btn.x - 7, btn.y - 7,
               rectRight(btn) + 7, rectBottom(btn) + 7,
               EQ20_BLACK);

  fillRectArea(btn.x, btn.y, rectRight(btn), rectBottom(btn), fill);
  drawRectLines(btn, EQ20_WHITE);

  if (gFocus == focusId) {
    drawRectLinesColor(btn.x - 3, btn.y - 3,
                       rectRight(btn) + 3, rectBottom(btn) + 3,
                       EQ20_FOCUS_BLUE);
    drawRectLinesColor(btn.x - 5, btn.y - 5,
                       rectRight(btn) + 5, rectBottom(btn) + 5,
                       EQ20_FOCUS_BLUE);
  }

  drawTextCentered(btn, label, EQ20_WHITE, fill);
}

static uint16_t presetFillForSlot(int slot, bool pressed)
{
  // Czerwony ma najwyzszy priorytet: potwierdzenie zapisu przez 1 sekunde.
  // Dzieki temu dotyk/joystick nie nadpisuje potwierdzenia kolorem "pressed".
  if (gPresetFlashRed == slot && millis() < gPresetFlashUntilMs) {
    return EQ20_RED;
  }

  if (pressed) return EQ20_BLUE;

  if (gActivePreset == slot) return EQ20_GREEN;
  if (slot >= 1 && slot <= 4 && gPresetExists[slot]) return EQ20_BLUE;
  return EQ20_PANEL;
}

static void drawM0TuneButton(bool pressed)
{
  drawMemoryButtonBase(BTN_M0_TUNE, "M0 L/R", FOCUS_M0_TUNE,
                       presetFillForSlot(AUTOEQ_SOURCE_SEPARATE, pressed));
}

static void drawM0LrButton(bool pressed)
{
  drawMemoryButtonBase(BTN_M0_LR, "M0 LR", FOCUS_M0_LR,
                       presetFillForSlot(AUTOEQ_SOURCE_LR_ONLY, pressed));
}

static void drawPresetButton(int slot, bool pressed)
{
  const Rect* btn = &BTN_M1;
  int focusId = FOCUS_M1;
  const char* label = "M1";

  if (slot == 2) { btn = &BTN_M2; focusId = FOCUS_M2; label = "M2"; }
  else if (slot == 3) { btn = &BTN_M3; focusId = FOCUS_M3; label = "M3"; }
  else if (slot == 4) { btn = &BTN_M4; focusId = FOCUS_M4; label = "M4"; }

  drawMemoryButtonBase(*btn, label, focusId, presetFillForSlot(slot, pressed));
}

static void drawM1Button(bool pressed) { drawPresetButton(1, pressed); }
static void drawM2Button(bool pressed) { drawPresetButton(2, pressed); }
static void drawM3Button(bool pressed) { drawPresetButton(3, pressed); }
static void drawM4Button(bool pressed) { drawPresetButton(4, pressed); }

static bool isPresetFocus(int focus)
{
  return (focus == FOCUS_M1 || focus == FOCUS_M2 || focus == FOCUS_M3 || focus == FOCUS_M4);
}

static int focusToPresetSlot(int focus)
{
  if (focus == FOCUS_M1) return 1;
  if (focus == FOCUS_M2) return 2;
  if (focus == FOCUS_M3) return 3;
  if (focus == FOCUS_M4) return 4;
  return 0;
}

static const Rect& presetButtonRect(int slot)
{
  if (slot == 2) return BTN_M2;
  if (slot == 3) return BTN_M3;
  if (slot == 4) return BTN_M4;
  return BTN_M1;
}

static void drawLinkButton(bool pressed)
{
  uint16_t fill = gEq20LinkLR ? EQ20_LINK_BLUE : EQ20_PANEL;
  if (pressed) fill = EQ20_BLUE;

  // Czyścimy tylko okolice przycisku, nie ruszając suwaków.
  fillRectArea(BTN_LINK.x - 8, BTN_LINK.y - 8,
               rectRight(BTN_LINK) + 8, rectBottom(BTN_LINK) + 8,
               EQ20_BLACK);

  fillRectArea(BTN_LINK.x, BTN_LINK.y,
               rectRight(BTN_LINK), rectBottom(BTN_LINK),
               fill);

  drawRectLines(BTN_LINK, EQ20_WHITE);

  if (gFocus == FOCUS_LINK) {
    drawRectLinesColor(BTN_LINK.x - 3, BTN_LINK.y - 3,
                       rectRight(BTN_LINK) + 3, rectBottom(BTN_LINK) + 3,
                       EQ20_FOCUS_BLUE);
    drawRectLinesColor(BTN_LINK.x - 5, BTN_LINK.y - 5,
                       rectRight(BTN_LINK) + 5, rectBottom(BTN_LINK) + 5,
                       EQ20_FOCUS_BLUE);
  }

  // Prosty symbol sprzężenia L/R.
  drawText(BTN_LINK.x + 17, BTN_LINK.y + 12, "o", EQ20_WHITE, fill);
  drawText(BTN_LINK.x + 17, BTN_LINK.y + 32, "o", EQ20_WHITE, fill);

  ER5517.Foreground_color_65k(EQ20_WHITE);
  ER5517.Line_Start_XY(BTN_LINK.x + 21, BTN_LINK.y + 28);
  ER5517.Line_End_XY(BTN_LINK.x + 21, BTN_LINK.y + 34);
  ER5517.Start_Line();
}

static int dbToY(int trackTop, int db)
{
  if (db > 12) db = 12;
  if (db < -12) db = -12;
  return trackTop + ((12 - db) * SLIDER_H) / 24;
}

static void drawSmallTicks(int cx, int yTop)
{
  ER5517.Foreground_color_65k(EQ20_DARK_GREY);
  for (int i = 0; i <= 12; ++i) {
    int y = yTop + (SLIDER_H * i) / 12;
    ER5517.Line_Start_XY(cx - 19, y);
    ER5517.Line_End_XY(cx - 11, y);
    ER5517.Start_Line();
    ER5517.Line_Start_XY(cx + 11, y);
    ER5517.Line_End_XY(cx + 19, y);
    ER5517.Start_Line();
  }
}

static void drawFreqLabel(int cx, int y, const char* freq)
{
  int len = (int)strlen(freq);
  int x = cx - (len * 8) / 2;
  drawText(x, y, freq, EQ20_BLUE, EQ20_BLACK);
}

static void drawSliderValue(int cx, int yTop, int db)
{
  char buf[8];
  if (db > 0) snprintf(buf, sizeof(buf), "+%d", db);
  else snprintf(buf, sizeof(buf), "%d", db);

  clearTextArea(cx - 18, yTop - 24, 40, 18);
  int len = (int)strlen(buf);
  int x = cx - (len * 8) / 2;
  drawText(x, yTop - 22, buf, EQ20_BLUE, EQ20_BLACK);
}

static void drawSliderFocusFrame(int cx, int yTop, bool focused, bool editMode)
{
  uint16_t color = editMode ? EQ20_EDIT_RED : EQ20_FOCUS_BLUE;
  int x1 = cx - 22;
  int y1 = yTop - 28;
  int x2 = cx + 22;
  int y2 = yTop + SLIDER_H + 28;

  // najpierw czyscimy stara ramke focusa
  drawRectLinesColor(x1, y1, x2, y2, EQ20_BLACK);
  drawRectLinesColor(x1 - 2, y1 - 2, x2 + 2, y2 + 2, EQ20_BLACK);

  if (focused) {
    drawRectLinesColor(x1, y1, x2, y2, color);
    drawRectLinesColor(x1 - 2, y1 - 2, x2 + 2, y2 + 2, color);
  }
}

static void drawOneEqSlider(int cx, int yTop, const char* freq, int db, bool focused, bool editMode)
{
  int yZero = dbToY(yTop, 0);
  int yVal  = dbToY(yTop, db);
  int x1 = cx - SLIDER_W / 2;
  int x2 = x1 + SLIDER_W;

  // czyszczenie lokalnego pola suwaka, bez ruszania calego ekranu
  fillRectArea(cx - 24, yTop - 26, cx + 24, yTop + SLIDER_H + 28, EQ20_BLACK);

  drawSmallTicks(cx, yTop);
  drawSliderValue(cx, yTop, db);

  if (db >= 0) {
    fillRectArea(x1, yTop, x2, yVal - 1, EQ20_BLACK);
    fillRectArea(x1, yVal, x2, yZero, EQ20_GREEN);
    fillRectArea(x1, yZero + 1, x2, yTop + SLIDER_H, EQ20_BLACK);
  } else {
    fillRectArea(x1, yTop, x2, yZero - 1, EQ20_BLACK);
    fillRectArea(x1, yZero, x2, yVal, EQ20_RED);
    fillRectArea(x1, yVal + 1, x2, yTop + SLIDER_H, EQ20_BLACK);
  }

  drawRectLinesColor(x1, yTop, x2, yTop + SLIDER_H, EQ20_WHITE);

  fillRectArea(cx - KNOB_W / 2, yVal - KNOB_H / 2,
               cx + KNOB_W / 2, yVal + KNOB_H / 2,
               EQ20_WHITE);
  drawRectLinesColor(cx - KNOB_W / 2, yVal - KNOB_H / 2,
                     cx + KNOB_W / 2, yVal + KNOB_H / 2,
                     EQ20_GREY);

  ER5517.Foreground_color_65k(EQ20_DARK_GREY);
  ER5517.Line_Start_XY(cx - 8, yZero);
  ER5517.Line_End_XY(cx + 8, yZero);
  ER5517.Start_Line();

  drawFreqLabel(cx, yTop + SLIDER_H + 8, freq);
  drawSliderFocusFrame(cx, yTop, focused, editMode);
}

static void drawDbScale(int x, int yTop)
{
  drawText(x,      dbToY(yTop,  12) - 8, "+12", EQ20_WHITE, EQ20_BLACK);
  drawText(x + 8,  dbToY(yTop,   6) - 8, "+6",  EQ20_WHITE, EQ20_BLACK);
  drawText(x + 18, dbToY(yTop,   0) - 8, "0",   EQ20_BLUE,  EQ20_BLACK);
  drawText(x + 8,  dbToY(yTop,  -6) - 8, "-6",  EQ20_WHITE, EQ20_BLACK);
  drawText(x,      dbToY(yTop, -12) - 8, "-12", EQ20_WHITE, EQ20_BLACK);
}

static int panelSliderTop(const Rect& p)
{
  return p.y + 42;
}

static int panelSliderCx(const Rect& p, int band)
{
  int x0 = p.x + 132;
  int step = 36;
  return x0 + band * step;
}

static void drawEqPanel(const Rect& p, const char* channelName)
{
  fillRectArea(p.x, p.y, rectRight(p), rectBottom(p), EQ20_BLACK);
  drawRectLines(p, EQ20_GREY);
  drawRectLinesColor(p.x + 1, p.y + 1, rectRight(p) - 1, rectBottom(p) - 1, EQ20_DARK_GREY);

  int sliderTop = panelSliderTop(p);

  // Litera kanału L/R jest teraz na wysokości 0 dB.
  int yZeroForLabel = dbToY(sliderTop, 0);
  Rect chBox = { p.x + 14, yZeroForLabel - 14, 48, 28 };
  fillRectArea(chBox.x, chBox.y, rectRight(chBox), rectBottom(chBox), EQ20_PANEL);
  drawTextCentered(chBox, channelName, EQ20_BLUE, EQ20_PANEL);

  // Lewy opis GAIN/FREQ został usunięty, żeby zrobić miejsce na przycisk LINK L/R.

  drawDbScale(p.x + 78, sliderTop);

  for (int i = 0; i < SLIDER_COUNT; ++i) {
    int cx = panelSliderCx(p, i);

    int db = 0;
    bool focused = false;
    bool edit = false;

    if (strcmp(channelName, "L") == 0 && isActiveLBand(i)) {
      db = gEqLDb[i];
      focused = (gFocus == lBandToFocus(i));
      edit = (focused && gEditMode);
    }

    if (strcmp(channelName, "R") == 0 && isActiveRBand(i)) {
      db = gEqRDb[i];
      focused = (gFocus == rBandToFocus(i));
      edit = (focused && gEditMode);
    }

    drawOneEqSlider(cx, sliderTop, FREQS[i], db, focused, edit);
  }

  int yZero = dbToY(sliderTop, 0);
  int x0 = panelSliderCx(p, 0);
  int step = 36;
  ER5517.Foreground_color_65k(EQ20_DARK_GREY);
  ER5517.Line_Start_XY(x0 - 28, yZero);
  ER5517.Line_End_XY(x0 + (SLIDER_COUNT - 1) * step + 28, yZero);
  ER5517.Start_Line();
}

static uint16_t vuSegmentColor(int indexFromBottom, int segments)
{
  const int redCount = 2;
  const int yellowCount = 3;
  const int redStart = segments - redCount;
  const int yellowStart = segments - redCount - yellowCount;

  if (indexFromBottom >= redStart) return EQ20_RED;
  if (indexFromBottom >= yellowStart) return EQ20_YELLOW;
  return EQ20_GREEN;
}

static void vuGeometry(const Rect& r, int& barX, int& barY, int& segW, int& segH, int& gap, int& segments)
{
  segments = 14;
  gap = 2;
  segW = 32;
  segH = 8;
  barX = r.x + 30;
  barY = r.y + 62;
}

static void drawVuSegmentBox(int barX, int barY, int segW, int segH, int gap,
                             int segments, int indexFromBottom, bool lit)
{
  int yBottom = barY + (segments - indexFromBottom) * segH + (segments - 1 - indexFromBottom) * gap;
  int yTop = yBottom - segH;

  if (lit) {
    fillRectArea(barX, yTop, barX + segW, yBottom, vuSegmentColor(indexFromBottom, segments));
  } else {
    fillRectArea(barX, yTop, barX + segW, yBottom, EQ20_BLACK);
    drawRectLinesColor(barX, yTop, barX + segW, yBottom, EQ20_GREY);
  }
}

static void drawVuStatic(const Rect& r, const char* channelName)
{
  fillRectArea(r.x, r.y, rectRight(r), rectBottom(r), EQ20_BLACK);
  drawRectLines(r, EQ20_GREY);
  drawRectLinesColor(r.x + 1, r.y + 1, rectRight(r) - 1, rectBottom(r) - 1, EQ20_DARK_GREY);

  char title[8];
  snprintf(title, sizeof(title), "VU %s", channelName);
  drawText(r.x + 36, r.y + 18, title, EQ20_WHITE, EQ20_BLACK);

  int barX, barY, segW, segH, gap, segments;
  vuGeometry(r, barX, barY, segW, segH, gap, segments);

  for (int i = 0; i < segments; ++i) {
    drawVuSegmentBox(barX, barY, segW, segH, gap, segments, i, false);
  }

  drawText(r.x + 72, barY - 6,   "+10", EQ20_WHITE, EQ20_BLACK);
  drawText(r.x + 80, barY + 16,  "+5",  EQ20_WHITE, EQ20_BLACK);
  drawText(r.x + 90, barY + 40,  "0",   EQ20_BLUE,  EQ20_BLACK);
  drawText(r.x + 72, barY + 62,  "-10", EQ20_WHITE, EQ20_BLACK);
  drawText(r.x + 72, barY + 84,  "-20", EQ20_WHITE, EQ20_BLACK);
  drawText(r.x + 72, barY + 106, "-30", EQ20_WHITE, EQ20_BLACK);

  ER5517.Foreground_color_65k(EQ20_BLUE);
  ER5517.Line_Start_XY(barX - 8, barY + 44);
  ER5517.Line_End_XY(barX + segW + 8, barY + 44);
  ER5517.Start_Line();
}

static void updateVuDynamic(const Rect& r, int oldBars, int newBars)
{
  int barX, barY, segW, segH, gap, segments;
  vuGeometry(r, barX, barY, segW, segH, gap, segments);

  if (oldBars < 0) oldBars = 0;
  if (newBars < 0) newBars = 0;
  if (newBars > segments) newBars = segments;
  if (oldBars > segments) oldBars = segments;

  if (newBars > oldBars) {
    for (int i = oldBars; i < newBars; ++i) {
      drawVuSegmentBox(barX, barY, segW, segH, gap, segments, i, true);
    }
  } else if (newBars < oldBars) {
    for (int i = newBars; i < oldBars; ++i) {
      drawVuSegmentBox(barX, barY, segW, segH, gap, segments, i, false);
    }
  }
}

static void redrawVuOnly()
{
  const int segments = 14;
  int barsL = (int)(clamp01(gSumVuL) * segments + 0.5f);
  int barsR = (int)(clamp01(gSumVuR) * segments + 0.5f);

  if (barsL != gLastVuBarsL) {
    updateVuDynamic(VU_L, gLastVuBarsL, barsL);
    gLastVuBarsL = barsL;
  }

  if (barsR != gLastVuBarsR) {
    updateVuDynamic(VU_R, gLastVuBarsR, barsR);
    gLastVuBarsR = barsR;
  }
}

static void redrawLBandOnly(int band)
{
  if (!isActiveLBand(band)) return;
  int focus = lBandToFocus(band);
  drawOneEqSlider(panelSliderCx(PANEL_L, band), panelSliderTop(PANEL_L), FREQS[band],
                  gEqLDb[band], gFocus == focus, (gFocus == focus && gEditMode));
}

static void redrawRBandOnly(int band)
{
  if (!isActiveRBand(band)) return;
  int focus = rBandToFocus(band);
  drawOneEqSlider(panelSliderCx(PANEL_R, band), panelSliderTop(PANEL_R), FREQS[band],
                  gEqRDb[band], gFocus == focus, (gFocus == focus && gEditMode));
}

static void redrawFocusOnly(int oldFocus, int newFocus)
{
  // Gasimy stary focus
  gFocus = -1;
  gEditMode = false;

  if (oldFocus == FOCUS_MIXER) {
    drawMixerButton(false);
  }

  if (oldFocus == FOCUS_RESET) {
    drawResetButton(false);
  }

  if (oldFocus == FOCUS_LINK) {
    drawLinkButton(false);
  }

  if (oldFocus == FOCUS_M0_TUNE) {
    drawM0TuneButton(false);
  }

  if (oldFocus == FOCUS_M0_LR) {
    drawM0LrButton(false);
  }

  if (oldFocus == FOCUS_M1) { drawM1Button(false); }
  if (oldFocus == FOCUS_M2) { drawM2Button(false); }
  if (oldFocus == FOCUS_M3) { drawM3Button(false); }
  if (oldFocus == FOCUS_M4) { drawM4Button(false); }

  if (isLBandFocus(oldFocus)) {
    redrawLBandOnly(focusToLBand(oldFocus));
  }

  if (isRBandFocus(oldFocus)) {
    redrawRBandOnly(focusToRBand(oldFocus));
  }

  // Rysujemy nowy focus
  gFocus = newFocus;

  if (newFocus == FOCUS_MIXER) {
    drawMixerButton(false);
  }

  if (newFocus == FOCUS_RESET) {
    drawResetButton(false);
  }

  if (newFocus == FOCUS_LINK) {
    drawLinkButton(false);
  }

  if (newFocus == FOCUS_M0_TUNE) {
    drawM0TuneButton(false);
  }

  if (newFocus == FOCUS_M0_LR) {
    drawM0LrButton(false);
  }

  if (newFocus == FOCUS_M1) { drawM1Button(false); }
  if (newFocus == FOCUS_M2) { drawM2Button(false); }
  if (newFocus == FOCUS_M3) { drawM3Button(false); }
  if (newFocus == FOCUS_M4) { drawM4Button(false); }

  if (isLBandFocus(newFocus)) {
    redrawLBandOnly(focusToLBand(newFocus));
  }

  if (isRBandFocus(newFocus)) {
    redrawRBandOnly(focusToRBand(newFocus));
  }
}

static void setFocusAndRedraw(int newFocus)
{
  int oldFocus = gFocus;

  if (newFocus == oldFocus) return;

  redrawFocusOnly(oldFocus, newFocus);
}

static bool focusCenterXY(int focus, int& x, int& y)
{
  if (focus == FOCUS_MIXER) {
    x = BTN_MIXER.x + BTN_MIXER.w / 2;
    y = BTN_MIXER.y + BTN_MIXER.h / 2;
    return true;
  }

  if (focus == FOCUS_RESET) {
    x = BTN_RESET.x + BTN_RESET.w / 2;
    y = BTN_RESET.y + BTN_RESET.h / 2;
    return true;
  }

  if (focus == FOCUS_LINK) {
    x = BTN_LINK.x + BTN_LINK.w / 2;
    y = BTN_LINK.y + BTN_LINK.h / 2;
    return true;
  }

  if (focus == FOCUS_M0_TUNE) {
    x = BTN_M0_TUNE.x + BTN_M0_TUNE.w / 2;
    y = BTN_M0_TUNE.y + BTN_M0_TUNE.h / 2;
    return true;
  }

  if (focus == FOCUS_M0_LR) {
    x = BTN_M0_LR.x + BTN_M0_LR.w / 2;
    y = BTN_M0_LR.y + BTN_M0_LR.h / 2;
    return true;
  }

  if (focus == FOCUS_M1) {
    x = BTN_M1.x + BTN_M1.w / 2;
    y = BTN_M1.y + BTN_M1.h / 2;
    return true;
  }

  if (focus == FOCUS_M2) {
    x = BTN_M2.x + BTN_M2.w / 2;
    y = BTN_M2.y + BTN_M2.h / 2;
    return true;
  }

  if (focus == FOCUS_M3) {
    x = BTN_M3.x + BTN_M3.w / 2;
    y = BTN_M3.y + BTN_M3.h / 2;
    return true;
  }

  if (focus == FOCUS_M4) {
    x = BTN_M4.x + BTN_M4.w / 2;
    y = BTN_M4.y + BTN_M4.h / 2;
    return true;
  }

  if (isLBandFocus(focus)) {
    int band = focusToLBand(focus);
    if (!isActiveLBand(band)) return false;
    x = panelSliderCx(PANEL_L, band);
    y = panelSliderTop(PANEL_L) + SLIDER_H / 2;
    return true;
  }

  if (isRBandFocus(focus)) {
    int band = focusToRBand(focus);
    if (!isActiveRBand(band)) return false;
    x = panelSliderCx(PANEL_R, band);
    y = panelSliderTop(PANEL_R) + SLIDER_H / 2;
    return true;
  }

  return false;
}

static bool focusExists(int focus)
{
  int x, y;
  return focusCenterXY(focus, x, y);
}

static int nextFocusByGeometry(Direction dir)
{
  // Nawigacja po rzedach: ruch poziomy nie przeskakuje do innego panelu.
  const bool leftBand = isLBandFocus(gFocus);
  const bool rightBand = isRBandFocus(gFocus);
  if (leftBand || rightBand) {
    const int band = leftBand ? focusToLBand(gFocus) : focusToRBand(gFocus);
    if (dir == LEFT || dir == RIGHT) {
      const int nextBand = band + (dir == RIGHT ? 1 : -1);
      if (leftBand && isActiveLBand(nextBand)) return lBandToFocus(nextBand);
      if (rightBand && isActiveRBand(nextBand)) return rBandToFocus(nextBand);
      return dir == LEFT ? FOCUS_LINK : gFocus;
    }
    if (leftBand && dir == DOWN)
      return isActiveRBand(band) ? rBandToFocus(band) : gFocus;
    if (rightBand && dir == UP)
      return isActiveLBand(band) ? lBandToFocus(band) : gFocus;
    if (rightBand && dir == DOWN) return gFocus;
  }
  if (gFocus == FOCUS_LINK) {
    if (dir == UP || dir == RIGHT) return FOCUS_L_FIRST;
    if (dir == DOWN) return FOCUS_R_FIRST;
    return gFocus;
  }

  int cx, cy;
  if (!focusCenterXY(gFocus, cx, cy)) return gFocus;

  int bestFocus = gFocus;
  long bestScore = 2147483647L;

  for (int candidate = FOCUS_MIXER; candidate <= FOCUS_LAST; ++candidate) {
    if (candidate == gFocus) continue;
    if (!focusExists(candidate)) continue;
    const bool candidateBand = isLBandFocus(candidate) || isRBandFocus(candidate);
    if (dir == LEFT || dir == RIGHT) {
      if (candidateBand || candidate == FOCUS_LINK) continue;
    }
    else if (dir == DOWN) {
      // Z gornego paska schodzimy do najblizszego suwaka L.
      if (!isLBandFocus(candidate)) continue;
    }
    else if (dir == UP) {
      // Z L wracamy do najblizszego przycisku gornego paska.
      if (candidateBand || candidate == FOCUS_LINK) continue;
    }

    int tx, ty;
    if (!focusCenterXY(candidate, tx, ty)) continue;

    int dx = tx - cx;
    int dy = ty - cy;
    int primary = 0;
    int perpendicular = 0;

    if (dir == RIGHT) {
      if (dx <= 3) continue;
      primary = dx;
      perpendicular = abs(dy);
    }
    else if (dir == LEFT) {
      if (dx >= -3) continue;
      primary = -dx;
      perpendicular = abs(dy);
    }
    else if (dir == DOWN) {
      if (dy <= 3) continue;
      primary = dy;
      perpendicular = abs(dx);
    }
    else if (dir == UP) {
      if (dy >= -3) continue;
      primary = -dy;
      perpendicular = abs(dx);
    }
    else {
      continue;
    }

    // Najpierw bliskosc w kierunku ruchu, potem odchylenie boczne.
    // Dzieki temu DOWN z L trafia w najblizszy suwak R pod spodem,
    // a UP z R wraca do najblizszego suwaka L.
    long score = (long)primary * 1000L + (long)perpendicular * 10L;

    if (score < bestScore) {
      bestScore = score;
      bestFocus = candidate;
    }
  }

  return bestFocus;
}

static void moveFocusByGeometry(Direction dir)
{
  int oldFocus = gFocus;
  int newFocus = nextFocusByGeometry(dir);

  if (newFocus != oldFocus) {
    redrawFocusOnly(oldFocus, newFocus);
  }
}

static void refreshUserPresetExistsFromSd();
static void drawAllMemoryButtons();

static void drawStaticScreen()
{
  ER5517.Select_Main_Window_16bpp();
  ER5517.Main_Image_Start_Address(layer1_start_addr);
  ER5517.Main_Image_Width(LCD_XSIZE_TFT);
  ER5517.Main_Window_Start_XY(0, 0);
  ER5517.Canvas_Image_Start_address(layer1_start_addr);
  ER5517.Canvas_image_width(LCD_XSIZE_TFT);
  ER5517.Active_Window_XY(0, 0);
  ER5517.Active_Window_WH(LCD_XSIZE_TFT, LCD_YSIZE_TFT);

  fillRectArea(0, 0, SCREEN_W - 1, SCREEN_H - 1, EQ20_BLACK);
  drawRectLines(OUTER, EQ20_GREY);

  refreshUserPresetExistsFromSd();

  drawMixerButton(false);
  drawResetButton(false);
  drawM0TuneButton(false);
  drawM0LrButton(false);
  drawM1Button(false);
  drawM2Button(false);
  drawM3Button(false);
  drawM4Button(false);
  drawEqPanel(PANEL_L, "L");
  drawEqPanel(PANEL_R, "R");
  drawLinkButton(false);
  drawVuStatic(VU_L, "L");
  drawVuStatic(VU_R, "R");

  gLastVuBarsL = 0;
  gLastVuBarsR = 0;
  redrawVuOnly();
}

static void sendLBandToEsp32(int band)
{
  if (!isActiveLBand(band)) return;
  dueEsp32LinkSendEq20BandDb('L', (uint8_t)band, (float)gEqLDb[band]);
}

static void sendRBandToEsp32(int band)
{
  if (!isActiveRBand(band)) return;
  dueEsp32LinkSendEq20BandDb('R', (uint8_t)band, (float)gEqRDb[band]);
}

static void setLinkedRFromL(int band)
{
  if (!gEq20LinkLR) return;
  if (!isActiveRBand(band)) return;

  if (gEqRDb[band] != gEqLDb[band]) {
    gEqRDb[band] = gEqLDb[band];
    redrawRBandOnly(band);
  }

  sendRBandToEsp32(band);
}

static void setLinkedLFromR(int band)
{
  if (!gEq20LinkLR) return;
  if (!isActiveLBand(band)) return;

  if (gEqLDb[band] != gEqRDb[band]) {
    gEqLDb[band] = gEqRDb[band];
    redrawLBandOnly(band);
  }

  sendLBandToEsp32(band);
}


static bool ensureEq20SdReady()
{
  if (gEq20SdReady) return true;

  Serial.println("[EQ20 TUNE] SD.begin...");
  if (!SD.begin(EQ20_SD_CS)) {
    Serial.println("[EQ20 TUNE] ERROR: SD.begin failed");
    return false;
  }

  gEq20SdReady = true;
  Serial.println("[EQ20 TUNE] SD.begin OK");
  return true;
}

static const char* autoEqPathForChannel(char channel)
{
  if (channel == 'R') return "AE_R.TXT";
  return "AE_L.TXT";
}

static const char* autoEqFinalPathForChannel(char channel)
{
  if (channel == 'R') return "AE_RF.TXT";
  return "AE_LF.TXT";
}

static File openAutoEqFileByPath(const char* path)
{
  // Proba 1: nazwa bez slash - standard Arduino SD.
  File f = SD.open(path, FILE_READ);
  if (f) {
    Serial.print("[EQ20 TUNE] Otwarty plik: ");
    Serial.println(path);
    return f;
  }

  // Proba 2: nazwa ze slash - na niektorych bibliotekach tez dziala.
  String pathWithSlash = "/";
  pathWithSlash += path;
  f = SD.open(pathWithSlash.c_str(), FILE_READ);
  if (f) {
    Serial.print("[EQ20 TUNE] Otwarty plik: ");
    Serial.println(pathWithSlash);
    return f;
  }

  return f;
}

static File openAutoEqFileForChannel(char channel)
{
  return openAutoEqFileByPath(autoEqPathForChannel(channel));
}

static File openAutoEqFinalFileForChannel(char channel)
{
  return openAutoEqFileByPath(autoEqFinalPathForChannel(channel));
}

static void printEq20SdRootList()
{
  Serial.println("[EQ20 TUNE] Lista plikow w katalogu glownym SD:");

  File root = SD.open("/");
  if (!root) {
    Serial.println("[EQ20 TUNE] ERROR: nie moge otworzyc katalogu glownego SD");
    return;
  }

  while (true) {
    File entry = root.openNextFile();
    if (!entry) break;

    Serial.print("  ");
    Serial.print(entry.name());
    if (!entry.isDirectory()) {
      Serial.print("  size=");
      Serial.print(entry.size());
    }
    Serial.println();

    entry.close();
  }

  root.close();
}

static int roundFloatToIntDb(float v)
{
  if (v >= 0.0f) return (int)(v + 0.5f);
  return (int)(v - 0.5f);
}

// Jedna para pasma L/R, potem odstep przed nastepna para.
// L i R to dwa osobne, kompletne biquady SafeLoad (5 slow kazdy).
static constexpr unsigned EQ20_PAIR_PAUSE_MS = 25;
static void applyEq20BandPair(int band, float gainL, float gainR)
{
  gEqLDb[band] = clampDb(roundFloatToIntDb(gainL));
  gEqRDb[band] = clampDb(roundFloatToIntDb(gainR));
  dueEsp32LinkSendEq20BandDb('L', (uint8_t)band, gainL);
  dueEsp32LinkSendEq20BandDb('R', (uint8_t)band, gainR);
  redrawLBandOnly(band);
  redrawRBandOnly(band);
  // Odbieraj potwierdzone stany podczas zmiany calej charakterystyki;
  // dlugi blokujacy delay moglby przepelnic bufor UART w DUE.
  const uint32_t pauseStart = millis();
  do {
    dueEsp32LinkUpdate();
    delay(1);
  } while ((uint32_t)(millis() - pauseStart) < EQ20_PAIR_PAUSE_MS);
}

static bool readAutoEqPath(const char* path, char channel, const char* sourceLabel, AutoEqSdData& data)
{
  if (!path || !sourceLabel || (channel != 'L' && channel != 'R')) return false;
  if (!ensureEq20SdReady()) return false;
  if (!aeSdReadResult(path, data)) {
    Serial.print("[EQ20 TUNE] ERROR: niekompletny/bledny plik AutoEQ: ");
    Serial.println(path);
    return false;
  }
  Serial.print("[EQ20 TUNE] zweryfikowano "); Serial.print(path);
  Serial.print(" pasma="); Serial.println(data.count);
  return true;
}

static bool loadAutoEqPair(const char* pathL, const char* pathR, const char* label)
{
  AutoEqSdData dataL, dataR;
  bool okL = readAutoEqPath(pathL, 'L', label, dataL);
  bool okR = readAutoEqPath(pathR, 'R', label, dataR);
  if (!okL || !okR) return false;
  if (!aeSdSameSession(dataL,dataR)) {
    Serial.println("[EQ20 TUNE] ERROR: L/R pochodza z roznych sesji - nastawy bez zmian");
    return false;
  }
  for (int band = 0; band < SLIDER_COUNT; ++band) {
    applyEq20BandPair(band, dataL.gain[band], dataR.gain[band]);
  }
  return true;
}

static bool loadAutoEqLRFromSdToEq20()
{
  Serial.println();
  Serial.println("=================================");
  Serial.println("[EQ20 TUNE] M0 L-R - odczyt AE_L.TXT + AE_R.TXT");
  Serial.println("=================================");

  bool okL = loadAutoEqPair(autoEqPathForChannel('L'), autoEqPathForChannel('R'), "M0 RAW L/R");
  bool okR = okL;

  Serial.println();
  Serial.println("=================================");
  if (okL && okR) {
    Serial.println("[EQ20 TUNE] OK: dane L i R wczytane do EQ20 i wyslane do ESP32");
  } else {
    Serial.println("[EQ20 TUNE] UWAGA: nie udalo sie wczytac kompletu L+R");
    Serial.print("[EQ20 TUNE] L=");
    Serial.print(okL ? "OK" : "ERROR");
    Serial.print(" R=");
    Serial.println(okR ? "OK" : "ERROR");
  }
  Serial.println("=================================");

  if (okL && okR) {
    gActivePreset = AUTOEQ_SOURCE_SEPARATE;
    gTouchPendingLoadSlot = 0;
    gTouchPendingLoadMs = 0;
    drawAllMemoryButtons();
  }

  return okL && okR;
}


static bool loadAutoEqFinalLRFromSdToEq20()
{
  Serial.println();
  Serial.println("=================================");
  Serial.println("[EQ20 TUNE] M0 L/R - odczyt AE_LF.TXT + AE_RF.TXT");
  Serial.println("=================================");

  bool okL = loadAutoEqPair(autoEqFinalPathForChannel('L'), autoEqFinalPathForChannel('R'), "M0 L/R");
  bool okR = okL;

  Serial.println();
  Serial.println("=================================");
  if (okL && okR) {
    Serial.println("[EQ20 TUNE] OK: finalne dane LF/RF wczytane do EQ20 i wyslane do ESP32");
  } else {
    Serial.println("[EQ20 TUNE] UWAGA: nie udalo sie wczytac kompletu FINAL L+R");
    Serial.print("[EQ20 TUNE] LF=");
    Serial.print(okL ? "OK" : "ERROR");
    Serial.print(" RF=");
    Serial.println(okR ? "OK" : "ERROR");
  }
  Serial.println("=================================");

  if (okL && okR) {
    // M0 L-R ma osobny status: po wczytaniu AutoEQ FINAL zdejmujemy zielony
    // z M1..M4 i pokazujemy aktywny preset AutoEQ na M0 L-R.
    gActivePreset = AUTOEQ_SOURCE_SEPARATE;
    gTouchPendingLoadSlot = 0;
    gTouchPendingLoadMs = 0;
    drawAllMemoryButtons();
  }

  return okL && okR;
}


static bool loadAutoEqLrOnlyFromSdToEq20()
{
  Serial.println();
  Serial.println("=================================");
  Serial.println("[EQ20 TUNE] M0 LR - odczyt AE_LR.TXT do obu kanalow");
  Serial.println("=================================");

  // Ten sam wspolny wynik LR trafia identycznie do L i R.
  bool okL = loadAutoEqPair("AE_LR.TXT", "AE_LR.TXT", "M0 LR");
  bool okR = okL;

  Serial.println();
  Serial.println("=================================");
  if (okL && okR) {
    Serial.println("[EQ20 TUNE] OK: AE_LR zastosowany identycznie do L i R");
    gActivePreset = AUTOEQ_SOURCE_LR_ONLY;
    gTouchPendingLoadSlot = 0;
    gTouchPendingLoadMs = 0;
    drawAllMemoryButtons();
  }
  else {
    Serial.println("[EQ20 TUNE] UWAGA: nie udalo sie zastosowac AE_LR do obu kanalow");
    Serial.print("[EQ20 TUNE] L=");
    Serial.print(okL ? "OK" : "ERROR");
    Serial.print(" R=");
    Serial.println(okR ? "OK" : "ERROR");
  }
  Serial.println("=================================");

  return okL && okR;
}

static const char* userPresetPath(int slot)
{
  if (slot == 2) return "M2.TXT";
  if (slot == 3) return "M3.TXT";
  if (slot == 4) return "M4.TXT";
  return "M1.TXT";
}

static void drawAllMemoryButtons()
{
  drawM0TuneButton(false);
  drawM0LrButton(false);
  drawM1Button(false);
  drawM2Button(false);
  drawM3Button(false);
  drawM4Button(false);
}

static void refreshUserPresetExistsFromSd()
{
  if (!ensureEq20SdReady()) {
    for (int i = 1; i <= 4; ++i) gPresetExists[i] = false;
    return;
  }

  for (int i = 1; i <= 4; ++i) {
    gPresetExists[i] = SD.exists(userPresetPath(i));
  }
}

static bool saveUserPresetToSd(int slot)
{
  Serial.print("[EQ20 SAVE] START SLOT=");
  Serial.println(slot);
  if (slot < 1 || slot > 4) return false;

  Serial.println();
  Serial.println("=================================");
  Serial.print("[EQ20 PRESET] SAVE ");
  Serial.println(userPresetPath(slot));
  Serial.println("=================================");

  if (!ensureEq20SdReady()) {
    Serial.println("[EQ20 PRESET] ERROR: SD nie gotowa");
    return false;
  }

  const char* path = userPresetPath(slot);
  if (SD.exists(path)) {
    SD.remove(path);
  }

  File f = SD.open(path, FILE_WRITE);
  if (!f) {
    Serial.print("[EQ20 PRESET] ERROR: nie moge otworzyc do zapisu: ");
    Serial.println(path);
    return false;
  }

  f.println("EQ20 USER PRESET");
  f.print("SLOT=M");
  f.println(slot);
  f.println();

  f.println("[EQ_L]");
  f.println("BAND,DB");
  for (int i = 0; i < SLIDER_COUNT; ++i) {
    f.print(i);
    f.print(',');
    f.println(gEqLDb[i]);
  }
  f.println();

  f.println("[EQ_R]");
  f.println("BAND,DB");
  for (int i = 0; i < SLIDER_COUNT; ++i) {
    f.print(i);
    f.print(',');
    f.println(gEqRDb[i]);
  }

  f.close();

  File verify = SD.open(path, FILE_READ);
  if (!verify) {
    Serial.print("[EQ20 PRESET] ERROR: zapis bez weryfikacji: ");
    Serial.println(path);
    return false;
  }
  Serial.print("[EQ20 PRESET] SAVE OK: ");
  Serial.print(path);
  Serial.print(" size=");
  Serial.println(verify.size());
  verify.close();

  gPresetExists[slot] = true;
  gPresetFlashRed = slot;
  gPresetFlashUntilMs = millis() + 1000UL;
  drawPresetButton(slot, false);
  return true;
}

static bool loadUserPresetFromSd(int slot)
{
  if (slot < 1 || slot > 4) return false;

  Serial.println();
  Serial.println("=================================");
  Serial.print("[EQ20 PRESET] LOAD ");
  Serial.println(userPresetPath(slot));
  Serial.println("=================================");

  if (!ensureEq20SdReady()) {
    Serial.println("[EQ20 PRESET] ERROR: SD nie gotowa");
    return false;
  }

  const char* path = userPresetPath(slot);
  File f = openAutoEqFileByPath(path);
  if (!f) {
    Serial.print("[EQ20 PRESET] ERROR: brak pliku ");
    Serial.println(path);
    gPresetExists[slot] = false;
    drawPresetButton(slot, false);
    return false;
  }

  int tmpL[SLIDER_COUNT];
  int tmpR[SLIDER_COUNT];
  bool gotL[SLIDER_COUNT];
  bool gotR[SLIDER_COUNT];
  for (int i = 0; i < SLIDER_COUNT; ++i) {
    tmpL[i] = 0; tmpR[i] = 0; gotL[i] = false; gotR[i] = false;
  }

  enum Section { SEC_NONE, SEC_L, SEC_R };
  Section sec = SEC_NONE;
  int usedL = 0;
  int usedR = 0;

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) continue;

    if (line == "[EQ_L]") { sec = SEC_L; continue; }
    if (line == "[EQ_R]") { sec = SEC_R; continue; }
    if (line.charAt(0) == '[') { sec = SEC_NONE; continue; }
    if (line.startsWith("BAND")) continue;

    int comma = line.indexOf(',');
    if (comma <= 0) continue;

    int band = line.substring(0, comma).toInt();
    int db = clampDb(line.substring(comma + 1).toInt());
    if (band < 0 || band >= SLIDER_COUNT) continue;

    if (sec == SEC_L) { tmpL[band] = db; gotL[band] = true; ++usedL; }
    else if (sec == SEC_R) { tmpR[band] = db; gotR[band] = true; ++usedR; }
  }

  f.close();

  if (usedL == 0 && usedR == 0) {
    Serial.print("[EQ20 PRESET] ERROR: pusty lub bledny plik ");
    Serial.println(path);
    return false;
  }

  for (int band = 0; band < SLIDER_COUNT; ++band) {
    applyEq20BandPair(band, gotL[band] ? tmpL[band] : 0,
                           gotR[band] ? tmpR[band] : 0);
  }

  gPresetExists[slot] = true;
  gActivePreset = slot;
  drawAllMemoryButtons();

  Serial.print("[EQ20 PRESET] LOAD OK: ");
  Serial.print(path);
  Serial.print(" L=");
  Serial.print(usedL);
  Serial.print(" R=");
  Serial.println(usedR);
  Serial.println("=================================");
  return true;
}

static void processPresetFlash()
{
  if (gPresetFlashRed != 0 && millis() >= gPresetFlashUntilMs) {
    int slot = gPresetFlashRed;
    gPresetFlashRed = 0;
    drawPresetButton(slot, false);
  }
}

static void processTouchPresetMemory()
{
  unsigned long now = millis();

  // Przytrzymanie dotyku przez 2 s zapisuje preset jeszcze przed
  // puszczeniem palca - identyczna logika jak w PEQ4.
  if (gTouchPresetDown && !gTouchPresetSaved &&
      gTouchPresetSlot >= 1 && gTouchPresetSlot <= 4 &&
      now - gTouchPresetDownMs >= PRESET_HOLD_MS) {
    gTouchPresetSaved = true;
    Serial.print("[EQ20 PRESET] TOUCH HOLD SAVE M");
    Serial.println(gTouchPresetSlot);
    saveUserPresetToSd(gTouchPresetSlot);
  }

  // Krotkie klikniecie: LOAD dopiero po niewielkim opoznieniu.
  if (!gTouchPresetDown && gTouchPendingLoadSlot >= 1 &&
      gTouchPendingLoadSlot <= 4 &&
      now - gTouchPendingLoadMs >= TOUCH_LOAD_DELAY_MS) {
    int slot = gTouchPendingLoadSlot;
    gTouchPendingLoadSlot = 0;
    gTouchPendingLoadMs = 0;

    Serial.print("[EQ20 PRESET] TOUCH CLICK LOAD M");
    Serial.println(slot);
    loadUserPresetFromSd(slot);
  }
}

static void processJoystickPresetHold()
{
  processPresetFlash();

  bool swDown = (digitalRead(JOY_SW) == LOW);
  unsigned long now = millis();

  if (!gJoyPresetDown) {
    if (swDown && isPresetFocus(gFocus)) {
      gJoyPresetDown = true;
      gJoyPresetSaved = false;
      gJoyPresetSlot = focusToPresetSlot(gFocus);
      gJoyPresetDownMs = now;
      drawPresetButton(gJoyPresetSlot, true);
    }
    return;
  }

  if (!swDown) {
    int slot = gJoyPresetSlot;
    bool wasSaved = gJoyPresetSaved;
    gJoyPresetDown = false;
    gJoyPresetSaved = false;
    gJoyPresetSlot = 0;

    if (!wasSaved && slot >= 1 && slot <= 4) {
      drawPresetButton(slot, false);
      loadUserPresetFromSd(slot);
    } else if (slot >= 1 && slot <= 4) {
      drawPresetButton(slot, false);
    }
    return;
  }

  if (!gJoyPresetSaved && gJoyPresetSlot >= 1 && gJoyPresetSlot <= 4 &&
      now - gJoyPresetDownMs >= PRESET_HOLD_MS) {
    gJoyPresetSaved = true;
    saveUserPresetToSd(gJoyPresetSlot);
  }
}


static void resetEq20LRToZero()
{
  for (int band = 0; band < SLIDER_COUNT; ++band) {
    applyEq20BandPair(band, 0.0f, 0.0f);
  }

  gActivePreset = -1;
  gTouchPendingLoadSlot = 0;
  gTouchPendingLoadMs = 0;
  drawAllMemoryButtons();
  Serial.println("[EQ20] RESET L+R -> wszystkie pasma 0 dB");
}

} // namespace


void eq20SetBandDbFromEsp32(char channel, uint8_t band, float db)
{
  if (band >= SLIDER_COUNT) return;

  int roundedDb = (int)lroundf(db);
  roundedDb = clampDb(roundedDb);

  if (channel == 'L' || channel == 'l') {
    gEqLDb[band] = roundedDb;
  }
  else if (channel == 'R' || channel == 'r') {
    gEqRDb[band] = roundedDb;
  }
}



bool isSumEq20Changed()
{
  for (int i = 0; i < SLIDER_COUNT; ++i) {
    if (gEqLDb[i] != 0) return true;
    if (gEqRDb[i] != 0) return true;
  }

  return false;
}

void drawEQ20Screen()
{
  gJoyReleased = true;
  gLastMoveMs = 0;
  gFocus = FOCUS_MIXER;
  gEditMode = false;
  gTouchPresetDown = false;
  gTouchPresetSaved = false;
  gTouchPresetSlot = 0;
  gTouchPendingLoadSlot = 0;
  gTouchPendingLoadMs = 0;
  drawStaticScreen();
}

void eq20SetSumVuFromEsp32(float left01, float right01)
{
  gSumVuL = clamp01(left01);
  gSumVuR = clamp01(right01);

  if (currentScreen == EQ20) {
    redrawVuOnly();
  }
}

void handleFramePayload(const String &payload)
{
  (void)payload;
}

void handleEQ20()
{
  processPresetFlash();
  processTouchPresetMemory();
  processJoystickPresetHold();

  Direction dir = readJoystick();

  if (dir == NONE) {
    gJoyReleased = true;
    return;
  }

  if (!gJoyReleased) return;

  unsigned long nowMs = millis();
  if (nowMs - gLastMoveMs < 120) return;
  gLastMoveMs = nowMs;
  gJoyReleased = false;

  // =========================================================
  // TRYB EDYCJI SUWAKA L/R
  // =========================================================
  if (gEditMode) {
    if (isLBandFocus(gFocus)) {
      int band = focusToLBand(gFocus);

      if (dir == UP || dir == RIGHT) {
        int oldDb = gEqLDb[band];
        gEqLDb[band] = clampDb(gEqLDb[band] + 1);

        if (gEqLDb[band] != oldDb) {
          gActivePreset = -1;
          drawAllMemoryButtons();
          redrawLBandOnly(band);
          sendLBandToEsp32(band);
          setLinkedRFromL(band);
        }
        return;
      }

      if (dir == DOWN || dir == LEFT) {
        int oldDb = gEqLDb[band];
        gEqLDb[band] = clampDb(gEqLDb[band] - 1);

        if (gEqLDb[band] != oldDb) {
          gActivePreset = -1;
          drawAllMemoryButtons();
          redrawLBandOnly(band);
          sendLBandToEsp32(band);
          setLinkedRFromL(band);
        }
        return;
      }

      if (dir == PRESS) {
        gEditMode = false;
        redrawLBandOnly(band);
        return;
      }

      return;
    }

    if (isRBandFocus(gFocus)) {
      int band = focusToRBand(gFocus);

      if (dir == UP || dir == RIGHT) {
        int oldDb = gEqRDb[band];
        gEqRDb[band] = clampDb(gEqRDb[band] + 1);

        if (gEqRDb[band] != oldDb) {
          gActivePreset = -1;
          drawAllMemoryButtons();
          redrawRBandOnly(band);
          sendRBandToEsp32(band);
          setLinkedLFromR(band);
        }
        return;
      }

      if (dir == DOWN || dir == LEFT) {
        int oldDb = gEqRDb[band];
        gEqRDb[band] = clampDb(gEqRDb[band] - 1);

        if (gEqRDb[band] != oldDb) {
          gActivePreset = -1;
          drawAllMemoryButtons();
          redrawRBandOnly(band);
          sendRBandToEsp32(band);
          setLinkedLFromR(band);
        }
        return;
      }

      if (dir == PRESS) {
        gEditMode = false;
        redrawRBandOnly(band);
        return;
      }

      return;
    }

    gEditMode = false;
    return;
  }

  // =========================================================
  // RUCH FOCUSA - GEOMETRYCZNIE
  // Joystick lapie najblizszy czynny element w danym kierunku.
  // LEFT/RIGHT porusza sie po najblizszym elemencie poziomo.
  // UP/DOWN przeskakuje do najblizszego elementu nad/pod aktualnym.
  // =========================================================
  if (dir == RIGHT || dir == LEFT || dir == UP || dir == DOWN) {
    moveFocusByGeometry(dir);
    return;
  }

  // =========================================================
  // PRZYCISK SW
  // =========================================================
  if (dir == PRESS) {
    if (gFocus == FOCUS_MIXER) {
      drawMixerButton(true);
      delay(120);
      drawMixerButton(false);
      setScreen(MIXER);
      return;
    }

    if (gFocus == FOCUS_RESET) {
      drawResetButton(true);
      delay(120);
      drawResetButton(false);

      resetEq20LRToZero();

      // po resecie focus zostaje na przycisku Reset
      drawResetButton(false);
      return;
    }

    if (gFocus == FOCUS_LINK) {
      drawLinkButton(true);
      delay(120);
      gEq20LinkLR = !gEq20LinkLR;
      drawLinkButton(false);
      Serial.print("[EQ20] LINK L/R = ");
      Serial.println(gEq20LinkLR ? "ON" : "OFF");
      return;
    }

    if (gFocus == FOCUS_M0_TUNE) {
      drawM0TuneButton(true);
      delay(120);
      drawM0TuneButton(false);
      loadAutoEqLRFromSdToEq20();
      return;
    }

    if (gFocus == FOCUS_M0_LR) {
      drawM0LrButton(true);
      delay(120);
      drawM0LrButton(false);
      loadAutoEqLrOnlyFromSdToEq20();
      return;
    }

    if (isPresetFocus(gFocus)) {
      // M1..M4 sa obslugiwane przez processJoystickPresetHold():
      // krotkie SW = odczyt, przytrzymanie >=2s = zapis.
      return;
    }

    if (isLBandFocus(gFocus)) {
      gEditMode = true;
      redrawLBandOnly(focusToLBand(gFocus));
      return;
    }

    if (isRBandFocus(gFocus)) {
      gEditMode = true;
      redrawRBandOnly(focusToRBand(gFocus));
      return;
    }
  }
}

// =========================================================
// DOTYK EQ20
// =========================================================

static int touchToDb(int yTop, int ty)
{
  int yMin = yTop;
  int yMax = yTop + SLIDER_H;

  if (ty < yMin) ty = yMin;
  if (ty > yMax) ty = yMax;

  float norm = float(yMax - ty) / float(SLIDER_H);
  int db = (int)((norm * 24.0f) - 12.0f + 0.5f);

  return clampDb(db);
}

bool eq20TouchIsSlider(int tx, int ty)
{
  int yTopL = panelSliderTop(PANEL_L);
  int yTopR = panelSliderTop(PANEL_R);

  for (int i = 0; i < SLIDER_COUNT; ++i) {

    int cxL = panelSliderCx(PANEL_L, i);

    if (tx >= cxL - 24 && tx <= cxL + 24 &&
        ty >= yTopL - 20 && ty <= yTopL + SLIDER_H + 20) {
      return true;
    }

    int cxR = panelSliderCx(PANEL_R, i);

    if (tx >= cxR - 24 && tx <= cxR + 24 &&
        ty >= yTopR - 20 && ty <= yTopR + SLIDER_H + 20) {
      return true;
    }
  }

  return false;
}

void handleEQ20SliderTouchDrag(int tx, int ty)
{
  int yTopL = panelSliderTop(PANEL_L);
  int yTopR = panelSliderTop(PANEL_R);

  for (int i = 0; i < SLIDER_COUNT; ++i) {

    int cxL = panelSliderCx(PANEL_L, i);

    if (tx >= cxL - 24 && tx <= cxL + 24 &&
        ty >= yTopL - 20 && ty <= yTopL + SLIDER_H + 20) {

      int newDb = touchToDb(yTopL, ty);

      if (newDb != gEqLDb[i]) {
        gActivePreset = -1;
        drawAllMemoryButtons();
        gEqLDb[i] = newDb;
        redrawLBandOnly(i);
        if (isActiveLBand(i)) dueEsp32LinkQueueEq20BandDb('L', (uint8_t)i, (float)gEqLDb[i]);

        if (gEq20LinkLR) {
          gEqRDb[i] = newDb;
          redrawRBandOnly(i);
          if (isActiveRBand(i)) dueEsp32LinkQueueEq20BandDb('R', (uint8_t)i, (float)gEqRDb[i]);
        }
      }

      setFocusAndRedraw(lBandToFocus(i));
      return;
    }

    int cxR = panelSliderCx(PANEL_R, i);

    if (tx >= cxR - 24 && tx <= cxR + 24 &&
        ty >= yTopR - 20 && ty <= yTopR + SLIDER_H + 20) {

      int newDb = touchToDb(yTopR, ty);

      if (newDb != gEqRDb[i]) {
        gActivePreset = -1;
        drawAllMemoryButtons();
        gEqRDb[i] = newDb;
        redrawRBandOnly(i);
        if (isActiveRBand(i)) dueEsp32LinkQueueEq20BandDb('R', (uint8_t)i, (float)gEqRDb[i]);

        if (gEq20LinkLR) {
          gEqLDb[i] = newDb;
          redrawLBandOnly(i);
          if (isActiveLBand(i)) dueEsp32LinkQueueEq20BandDb('L', (uint8_t)i, (float)gEqLDb[i]);
        }
      }

      setFocusAndRedraw(rBandToFocus(i));
      return;
    }
  }
}

void handleEQ20TouchDown(int tx, int ty)
{
  if (eq20TouchIsSlider(tx, ty)) {
    handleEQ20SliderTouchDrag(tx, ty);
    return;
  }

  if (tx >= BTN_MIXER.x && tx <= rectRight(BTN_MIXER) &&
      ty >= BTN_MIXER.y && ty <= rectBottom(BTN_MIXER)) {

    setFocusAndRedraw(FOCUS_MIXER);
    drawMixerButton(true);
    delay(80);
    drawMixerButton(false);
    setScreen(MIXER);
    return;
  }

  if (tx >= BTN_RESET.x && tx <= rectRight(BTN_RESET) &&
      ty >= BTN_RESET.y && ty <= rectBottom(BTN_RESET)) {

    setFocusAndRedraw(FOCUS_RESET);
    drawResetButton(true);
    delay(80);
    resetEq20LRToZero();
    drawResetButton(false);
    return;
  }

  if (tx >= BTN_LINK.x && tx <= rectRight(BTN_LINK) &&
      ty >= BTN_LINK.y && ty <= rectBottom(BTN_LINK)) {

    setFocusAndRedraw(FOCUS_LINK);
    drawLinkButton(true);
    delay(80);
    gEq20LinkLR = !gEq20LinkLR;
    drawLinkButton(false);
    return;
  }


  if (tx >= BTN_M0_TUNE.x && tx <= rectRight(BTN_M0_TUNE) &&
      ty >= BTN_M0_TUNE.y && ty <= rectBottom(BTN_M0_TUNE)) {

    setFocusAndRedraw(FOCUS_M0_TUNE);
    drawM0TuneButton(true);
    delay(80);
    drawM0TuneButton(false);
    loadAutoEqLRFromSdToEq20();
    return;
  }

  if (tx >= BTN_M0_LR.x && tx <= rectRight(BTN_M0_LR) &&
      ty >= BTN_M0_LR.y && ty <= rectBottom(BTN_M0_LR)) {

    setFocusAndRedraw(FOCUS_M0_LR);
    drawM0LrButton(true);
    delay(80);
    drawM0LrButton(false);
    loadAutoEqLrOnlyFromSdToEq20();
    return;
  }

  for (int slot = 1; slot <= 4; ++slot) {
    const Rect& btn = presetButtonRect(slot);
    if (tx >= btn.x && tx <= rectRight(btn) &&
        ty >= btn.y && ty <= rectBottom(btn)) {

      int focusId = FOCUS_M1;
      if (slot == 2) focusId = FOCUS_M2;
      else if (slot == 3) focusId = FOCUS_M3;
      else if (slot == 4) focusId = FOCUS_M4;

      // Ten sam przycisk podczas jednego ciaglego dotyku nie rozpoczyna
      // ponownie pomiaru czasu przytrzymania.
      if (gTouchPresetDown && gTouchPresetSlot == slot) return;

      // Zmiana przycisku podczas dotyku anuluje poprzednia operacje.
      if (gTouchPresetDown && gTouchPresetSlot != slot) {
        int oldSlot = gTouchPresetSlot;
        gTouchPresetDown = false;
        gTouchPresetSaved = false;
        gTouchPresetSlot = 0;
        if (oldSlot >= 1 && oldSlot <= 4) drawPresetButton(oldSlot, false);
      }

      // Nowy dotyk anuluje ewentualny opozniony LOAD z poprzedniego
      // falszywego RELEASE.
      gTouchPendingLoadSlot = 0;
      gTouchPendingLoadMs = 0;

      setFocusAndRedraw(focusId);
      gTouchPresetDown = true;
      gTouchPresetSaved = false;
      gTouchPresetSlot = slot;
      gTouchPresetDownMs = millis();
      drawPresetButton(slot, true);
      return;
    }
  }
}


void handleEQ20TouchRelease()
{
  dueEsp32LinkFlushEqDrag();
  if (!gTouchPresetDown) return;

  int slot = gTouchPresetSlot;
  bool wasSaved = gTouchPresetSaved;

  gTouchPresetDown = false;
  gTouchPresetSaved = false;
  gTouchPresetSlot = 0;

  if (slot < 1 || slot > 4) return;

  drawPresetButton(slot, false);

  if (!wasSaved) {
    // Krotki klik = LOAD. Niewielkie opoznienie jest takie samo jak w PEQ4
    // i chroni przed sporadycznym falszywym RELEASE GT9271.
    gTouchPendingLoadSlot = slot;
    gTouchPendingLoadMs = millis();
  }
}

