/*  screen_eq6_mic.cpp
 *  Ekran EQ6 MIC - wyglad dopasowany do EQ20.
 *
 *  Zmiany:
 *  - gorne przyciski: Mikser, 0dB, M1, M2
 *  - suwaki stereo pozostaja jako jeden suwak na pasmo
 *  - suwaki zamkniete w ramce/panelu jak w EQ20
 *  - po prawej dwa osobne VU: MIC oraz SUMA
 */

#include <Arduino.h>
#include <LCD.h>
#include <SD.h>
#include <math.h>
#include <string.h>

#include "screen_eq6_mic.h"
#include "screens.h"
#include "joystick.h"
#include "due_esp32_link.h"

extern ER5517Basic ER5517;
extern void setScreen(ScreenID next);
extern ScreenID currentScreen;

#define EQ6_BLACK       0x0000
#define EQ6_WHITE       0xFFFF
#define EQ6_RED         0xF800
#define EQ6_BLUE        0x001F
#define EQ6_GREEN       0x07E0
#define EQ6_YELLOW      0xFFE0
#define EQ6_GREY        0x8410
#define EQ6_DARK_GREY   0x2104
#define EQ6_PANEL       0x1082
#define EQ6_FOCUS_BLUE  0x001F
#define EQ6_EDIT_RED    0xF800

namespace {

struct Rect { int x; int y; int w; int h; };
static inline int rectRight(const Rect& r)  { return r.x + r.w; }
static inline int rectBottom(const Rect& r) { return r.y + r.h; }
static inline float clamp01(float v)        { return (v < 0.0f) ? 0.0f : (v > 1.0f ? 1.0f : v); }

static const int SCREEN_W = 1024;
static const int SCREEN_H = 600;

static const Rect OUTER      = { 10, 10, 1004, 580 };
static const Rect BTN_MIXER  = { 28, 22, 150, 34 };
static const Rect BTN_RESET  = { 200, 22, 150, 34 };
static const Rect BTN_M1     = { 372, 22, 64, 34 };
static const Rect BTN_M2     = { 452, 22, 64, 34 };

static const Rect PANEL_EQ   = { 20, 72, 700, 492 };
static const Rect VU_MIC     = { 742, 72, 118, 492 };
static const Rect VU_SUM     = { 884, 72, 118, 492 };

static const int SLIDER_COUNT = 6;
static const int SLIDER_W     = 12;
static const int SLIDER_H     = 340;
static const int KNOB_W       = 34;
static const int KNOB_H       = 14;
static const int SLIDER_TOP   = PANEL_EQ.y + 76;
static const int LABEL_Y      = PANEL_EQ.y + PANEL_EQ.h - 42;
static const int VALUE_Y      = PANEL_EQ.y + PANEL_EQ.h - 68;

static const char* FREQS[SLIDER_COUNT] = {
  "120Hz", "340Hz", "1kHz", "3k2", "4k5", "6k5"
};

static const int SCALE_VALUES[13] = {
  12, 10, 8, 6, 4, 2, 0, -2, -4, -6, -8, -10, -12
};

static const int BASE_X[SLIDER_COUNT] = {
  PANEL_EQ.x + 78,
  PANEL_EQ.x + 186,
  PANEL_EQ.x + 294,
  PANEL_EQ.x + 402,
  PANEL_EQ.x + 510,
  PANEL_EQ.x + 618
};

// focus: 0=Mikser, 1=0dB, 2=M1, 3=M2, 4..9=suwaki EQ6
static const int FOCUS_MIXER = 0;
static const int FOCUS_RESET = 1;
static const int FOCUS_M1    = 2;
static const int FOCUS_M2    = 3;
static const int FOCUS_FIRST_SLIDER = 4;
static const int FOCUS_LAST_SLIDER  = FOCUS_FIRST_SLIDER + SLIDER_COUNT - 1;
static const int FOCUS_MAX = FOCUS_LAST_SLIDER;

static int gFocus = FOCUS_MIXER;
static bool gJoyReleased = true;
static bool gEditMode = false;
static unsigned long gLastMoveMs = 0;
// Stan startowy GUI zgodny z domyslnymi ustawieniami EQ6 MIC w SigmaStudio:
// 120/340/1000/3200 Hz = 0 dB, 4500 Hz = +3 dB, 6500 Hz = +5 dB.
static float gEqDb[SLIDER_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f, 3.0f, 5.0f };

// Pamieci M1/M2 dla EQ6 MIC.
// Krotkie klikniecie = LOAD, przytrzymanie >= 2 s = SAVE.
// Presety sa zapisywane na karcie SD, wiec pozostaja po restarcie DUE.
static const uint8_t MIC_EQ6_SD_CS = 5;
static bool gMicEq6SdReady = false;

static bool gTouchMemDown = false;
static bool gTouchMemSaved = false;
static int  gTouchMemSlot = 0;
static unsigned long gTouchMemDownMs = 0;
static int  gTouchPendingLoadSlot = 0;
static unsigned long gTouchPendingLoadMs = 0;

static bool gJoyMemDown = false;
static bool gJoyMemSaved = false;
static int  gJoyMemSlot = 0;
static unsigned long gJoyMemDownMs = 0;

static int gMemoryFlashSlot = 0;
static uint16_t gMemoryFlashColor = EQ6_BLACK;
static unsigned long gMemoryFlashUntilMs = 0;

static const unsigned long MEMORY_HOLD_MS = 2000UL;
static const unsigned long TOUCH_LOAD_DELAY_MS = 220UL;
static const unsigned long MEMORY_FLASH_MS = 900UL;


static float gMicVuL = 0.0f;
static float gMicVuR = 0.0f;
static float gSumVuL = 0.0f;
static float gSumVuR = 0.0f;
static int gLastMicBarsL = -1;
static int gLastMicBarsR = -1;
static int gLastSumBarsL = -1;
static int gLastSumBarsR = -1;
static bool gMicVuNeedsRedraw = false;
static bool gSumVuNeedsRedraw = false;

static int dbToY(float db)
{
  if (db > 12.0f) db = 12.0f;
  if (db < -12.0f) db = -12.0f;
  return SLIDER_TOP + (int)(((12.0f - db) * (float)SLIDER_H) / 24.0f + 0.5f);
}

static void drawRectLinesColor(int x1, int y1, int x2, int y2, uint16_t color)
{
  ER5517.Foreground_color_65k(color);
  ER5517.Line_Start_XY(x1, y1); ER5517.Line_End_XY(x2, y1); ER5517.Start_Line();
  ER5517.Line_Start_XY(x2, y1); ER5517.Line_End_XY(x2, y2); ER5517.Start_Line();
  ER5517.Line_Start_XY(x2, y2); ER5517.Line_End_XY(x1, y2); ER5517.Start_Line();
  ER5517.Line_Start_XY(x1, y2); ER5517.Line_End_XY(x1, y1); ER5517.Start_Line();
}

static void drawRectLines(const Rect& r, uint16_t color = EQ6_WHITE)
{
  drawRectLinesColor(r.x, r.y, rectRight(r), rectBottom(r), color);
}

static void fillRectArea(int x1, int y1, int x2, int y2, uint16_t color)
{
  ER5517.DrawSquare_Fill(x1, y1, x2, y2, color);
}

static void drawTextRaw(int x, int y, const char* text, uint16_t fg = EQ6_WHITE, uint16_t bg = EQ6_BLACK)
{
  ER5517.Foreground_color_65k(fg);
  ER5517.Background_color_65k(bg);
  ER5517.Goto_Text_XY(x, y);
  ER5517.Show_String((char*)text);
}

static void drawTextCentered(int x, int y, int w, const char* text, uint16_t fg = EQ6_WHITE, uint16_t bg = EQ6_BLACK)
{
  const int len = (int)strlen(text);
  int tx = x + (w - 8 * len) / 2;
  if (tx < x + 2) tx = x + 2;
  drawTextRaw(tx, y, text, fg, bg);
}

static void drawButton(const Rect& r, const char* label, bool focused)
{
  fillRectArea(r.x - 8, r.y - 8, rectRight(r) + 8, rectBottom(r) + 8, EQ6_BLACK);
  drawRectLines(r, EQ6_WHITE);

  if (focused) {
    drawRectLinesColor(r.x - 3, r.y - 3, rectRight(r) + 3, rectBottom(r) + 3, EQ6_FOCUS_BLUE);
    drawRectLinesColor(r.x - 5, r.y - 5, rectRight(r) + 5, rectBottom(r) + 5, EQ6_FOCUS_BLUE);
  }

  drawTextCentered(r.x, r.y + 9, r.w, label);
}

static bool pointInRect(const Rect& r, int x, int y, int margin = 0)
{
  return (x >= r.x - margin && x <= rectRight(r) + margin &&
          y >= r.y - margin && y <= rectBottom(r) + margin);
}

static Rect sliderFocusRect(int idx)
{
  const int cx = BASE_X[idx];
  Rect r = { cx - 40, SLIDER_TOP - 12, 80, SLIDER_H + 24 };
  return r;
}

static Rect focusRect(int idx)
{
  if (idx == FOCUS_MIXER) return BTN_MIXER;
  if (idx == FOCUS_RESET) return BTN_RESET;
  if (idx == FOCUS_M1)    return BTN_M1;
  if (idx == FOCUS_M2)    return BTN_M2;

  if (idx >= FOCUS_FIRST_SLIDER && idx <= FOCUS_LAST_SLIDER) {
    return sliderFocusRect(idx - FOCUS_FIRST_SLIDER);
  }

  return BTN_MIXER;
}

static int rectCenterX(const Rect& r) { return r.x + r.w / 2; }
static int rectCenterY(const Rect& r) { return r.y + r.h / 2; }

static void drawScaleLabel(int x, int y, int value)
{
  char buf[8];
  if (value == 0) snprintf(buf, sizeof(buf), "0dB");
  else snprintf(buf, sizeof(buf), "%d", value);
  drawTextRaw(x, y, buf);
}

static bool memorySlotPressed(int slot)
{
  return (gTouchMemDown && gTouchMemSlot == slot) ||
         (gJoyMemDown && gJoyMemSlot == slot);
}

static void drawMemoryButton(const Rect& r, const char* label, bool focused, int slot)
{
  fillRectArea(r.x - 8, r.y - 8, rectRight(r) + 8, rectBottom(r) + 8, EQ6_BLACK);

  uint16_t fill = EQ6_BLACK;
  uint16_t text = EQ6_WHITE;

  if (gMemoryFlashSlot == slot && millis() < gMemoryFlashUntilMs) {
    fill = gMemoryFlashColor;
    text = EQ6_BLACK;
  }
  else if (memorySlotPressed(slot)) {
    fill = EQ6_FOCUS_BLUE;
    text = EQ6_WHITE;
  }

  fillRectArea(r.x + 1, r.y + 1, rectRight(r) - 1, rectBottom(r) - 1, fill);
  drawRectLines(r, EQ6_WHITE);
  if (focused) {
    drawRectLinesColor(r.x - 3, r.y - 3, rectRight(r) + 3, rectBottom(r) + 3, EQ6_FOCUS_BLUE);
    drawRectLinesColor(r.x - 5, r.y - 5, rectRight(r) + 5, rectBottom(r) + 5, EQ6_FOCUS_BLUE);
  }
  drawTextCentered(r.x, r.y + 9, r.w, label, text, fill);
}

static void drawTopButtons()
{
  drawButton(BTN_MIXER, "Mikser", gFocus == FOCUS_MIXER);
  drawButton(BTN_RESET, "0dB",    gFocus == FOCUS_RESET);
  drawMemoryButton(BTN_M1, "M1", gFocus == FOCUS_M1, 1);
  drawMemoryButton(BTN_M2, "M2", gFocus == FOCUS_M2, 2);
}

static void drawSliderPanelFrame()
{
  fillRectArea(PANEL_EQ.x + 1, PANEL_EQ.y + 1, rectRight(PANEL_EQ) - 1, rectBottom(PANEL_EQ) - 1, EQ6_BLACK);
  drawRectLines(PANEL_EQ, EQ6_GREY);
  drawTextCentered(PANEL_EQ.x + 10, PANEL_EQ.y + 16, PANEL_EQ.w - 20, "EQ6 Microphone", EQ6_WHITE, EQ6_BLACK);

  ER5517.Foreground_color_65k(EQ6_GREY);
  ER5517.Line_Start_XY(PANEL_EQ.x + 20, PANEL_EQ.y + 50);
  ER5517.Line_End_XY(rectRight(PANEL_EQ) - 20, PANEL_EQ.y + 50);
  ER5517.Start_Line();
}

static void clearSliderArea(int idx)
{
  const int cx = BASE_X[idx];
  fillRectArea(cx - 48, SLIDER_TOP - 16, cx + 66, SLIDER_TOP + SLIDER_H + 78, EQ6_BLACK);
}

static void drawOneSlider(int idx)
{
  if (idx < 0 || idx >= SLIDER_COUNT) return;

  const int cx = BASE_X[idx];
  const int x1 = cx - SLIDER_W / 2;
  const int x2 = x1 + SLIDER_W;
  const bool focused = (gFocus == idx + FOCUS_FIRST_SLIDER);

  clearSliderArea(idx);

  Rect sliderFrame = { cx - 40, SLIDER_TOP - 12, 80, SLIDER_H + 24 };
  drawRectLines(sliderFrame, EQ6_DARK_GREY);

  Rect slot = { x1, SLIDER_TOP, SLIDER_W, SLIDER_H };
  drawRectLines(slot, EQ6_WHITE);

  ER5517.Foreground_color_65k(EQ6_WHITE);
  for (int i = 0; i < 13; ++i) {
    const int yy = SLIDER_TOP + (SLIDER_H * i) / 12;
    ER5517.Line_Start_XY(cx - 23, yy);
    ER5517.Line_End_XY(cx + 23, yy);
    ER5517.Start_Line();

    if (idx == 0 || idx == SLIDER_COUNT - 1) {
      drawScaleLabel(cx + 30, yy - 6, SCALE_VALUES[i]);
    }
  }

  const int zeroY = dbToY(0.0f);
  ER5517.Foreground_color_65k(EQ6_GREY);
  ER5517.Line_Start_XY(cx - 30, zeroY);
  ER5517.Line_End_XY(cx + 30, zeroY);
  ER5517.Start_Line();

  const int knobY = dbToY(gEqDb[idx]);
  fillRectArea(cx - KNOB_W / 2 + 2, knobY - KNOB_H / 2 + 2,
               cx + KNOB_W / 2 - 2, knobY + KNOB_H / 2 - 2, EQ6_RED);
  drawRectLinesColor(cx - KNOB_W / 2, knobY - KNOB_H / 2,
                     cx + KNOB_W / 2, knobY + KNOB_H / 2, EQ6_WHITE);
  drawRectLinesColor(cx - 4, knobY - 12, cx + 4, knobY + 12, EQ6_WHITE);

  if (focused) {
    const uint16_t focusCol = gEditMode ? EQ6_EDIT_RED : EQ6_FOCUS_BLUE;
    drawRectLinesColor(sliderFrame.x - 3, sliderFrame.y - 3,
                       rectRight(sliderFrame) + 3, rectBottom(sliderFrame) + 3, focusCol);
    drawRectLinesColor(sliderFrame.x - 5, sliderFrame.y - 5,
                       rectRight(sliderFrame) + 5, rectBottom(sliderFrame) + 5, focusCol);
  }

  char valText[12];
  snprintf(valText, sizeof(valText), "%.0fdB", gEqDb[idx]);
  drawTextCentered(cx - 38, VALUE_Y, 76, valText, EQ6_WHITE, EQ6_BLACK);
  drawTextCentered(cx - 38, LABEL_Y, 76, FREQS[idx], EQ6_WHITE, EQ6_BLACK);
}

static int vuBarsFromValue(float value01, int segments)
{
  value01 = clamp01(value01);
  int bars = (int)(value01 * (float)segments + 0.5f);
  if (bars < 0) bars = 0;
  if (bars > segments) bars = segments;
  return bars;
}

static uint16_t vuColorForBar(int barIndexFromBottom, int segments)
{
  const int yellowStart = segments - 4;
  const int redStart = segments - 1;

  if (barIndexFromBottom >= redStart) return EQ6_RED;
  if (barIndexFromBottom >= yellowStart) return EQ6_YELLOW;
  return EQ6_GREEN;
}

static void drawVuStatic(const Rect& r, const char* title)
{
  fillRectArea(r.x + 1, r.y + 1, rectRight(r) - 1, rectBottom(r) - 1, EQ6_BLACK);
  drawRectLines(r, EQ6_GREY);
  drawTextCentered(r.x + 6, r.y + 14, r.w - 12, title, EQ6_WHITE, EQ6_BLACK);

  ER5517.Foreground_color_65k(EQ6_GREY);
  ER5517.Line_Start_XY(r.x + 12, r.y + 44);
  ER5517.Line_End_XY(rectRight(r) - 12, r.y + 44);
  ER5517.Start_Line();
}

static void drawVuBars(const Rect& r, float left01, float right01, int &lastL, int &lastR, bool force)
{
  const int segments = 18;
  const int gap = 3;
  const int meterTop = r.y + 70;
  const int meterBottom = rectBottom(r) - 28;
  const int meterH = meterBottom - meterTop;
  const int segH = (meterH - (segments - 1) * gap) / segments;
  const int colW = 26;
  const int colGap = 8;
  const int leftX = r.x + (r.w - (colW * 2 + colGap)) / 2;
  const int rightX = leftX + colW + colGap;

  int barsL = vuBarsFromValue(left01, segments);
  int barsR = vuBarsFromValue(right01, segments);

  if (!force && barsL == lastL && barsR == lastR) return;

  for (int i = 0; i < segments; ++i) {
    const int y2 = meterBottom - i * (segH + gap);
    const int y1 = y2 - segH;
    const bool onL = i < barsL;
    const bool onR = i < barsR;

    const uint16_t cL = onL ? vuColorForBar(i, segments) : EQ6_BLACK;
    const uint16_t cR = onR ? vuColorForBar(i, segments) : EQ6_BLACK;

    if (force || lastL < 0 || (i < lastL) != onL)
      fillRectArea(leftX + 2, y1 + 2, leftX + colW - 2, y2 - 2, cL);
    if (force || lastR < 0 || (i < lastR) != onR)
      fillRectArea(rightX + 2, y1 + 2, rightX + colW - 2, y2 - 2, cR);

    if (force || lastL < 0) drawRectLinesColor(leftX, y1, leftX + colW, y2, EQ6_WHITE);
    if (force || lastR < 0) drawRectLinesColor(rightX, y1, rightX + colW, y2, EQ6_WHITE);
  }

  if (force || lastL < 0) drawTextCentered(leftX - 2, meterBottom + 8, colW + 4, "L", EQ6_WHITE, EQ6_BLACK);
  if (force || lastR < 0) drawTextCentered(rightX - 2, meterBottom + 8, colW + 4, "R", EQ6_WHITE, EQ6_BLACK);

  lastL = barsL;
  lastR = barsR;
}

static void redrawMicVuOnly(bool force = false)
{
  drawVuBars(VU_MIC, gMicVuL, gMicVuR, gLastMicBarsL, gLastMicBarsR, force);
}

static void redrawSumVuOnly(bool force = false)
{
  drawVuBars(VU_SUM, gSumVuL, gSumVuR, gLastSumBarsL, gLastSumBarsR, force);
}

static void drawVuPanels()
{
  drawVuStatic(VU_MIC, "MIC VU");
  drawVuStatic(VU_SUM, "SUMA VU");

  gLastMicBarsL = -1;
  gLastMicBarsR = -1;
  gLastSumBarsL = -1;
  gLastSumBarsR = -1;

  redrawMicVuOnly(true);
  redrawSumVuOnly(true);
}

static void sendOneBand(int idx)
{
  if (idx < 0 || idx >= SLIDER_COUNT) return;
  dueEsp32LinkSendMicEq6BandDb((uint8_t)idx, gEqDb[idx]);
}

static const char* memoryPresetPath(int slot)
{
  return slot == 2 ? "MICM2.TXT" : "MICM1.TXT";
}

static bool ensureMicEq6SdReady()
{
  if (gMicEq6SdReady) return true;
  if (!SD.begin(MIC_EQ6_SD_CS)) {
    Serial.println("[EQ6 MIC MEM] SD.begin ERROR");
    return false;
  }
  gMicEq6SdReady = true;
  return true;
}

static void flashMemoryButton(int slot, uint16_t color)
{
  gMemoryFlashSlot = slot;
  gMemoryFlashColor = color;
  gMemoryFlashUntilMs = millis() + MEMORY_FLASH_MS;
  drawTopButtons();
}

static bool saveMemoryPreset(int slot)
{
  if (slot < 1 || slot > 2) return false;
  if (!ensureMicEq6SdReady()) { flashMemoryButton(slot, EQ6_YELLOW); return false; }
  const char* path = memoryPresetPath(slot);
  if (SD.exists(path) && !SD.remove(path)) { flashMemoryButton(slot, EQ6_YELLOW); return false; }
  File f = SD.open(path, FILE_WRITE);
  if (!f) { flashMemoryButton(slot, EQ6_YELLOW); return false; }
  f.println("EQ6 MIC PRESET");
  f.print("SLOT=M"); f.println(slot);
  f.println("BAND,GAIN_DB");
  for (int i = 0; i < SLIDER_COUNT; ++i) {
    f.print(i); f.print(','); f.println(gEqDb[i], 1);
  }
  f.flush();
  bool ok = (f.getWriteError() == 0);
  f.close();
  Serial.print("[EQ6 MIC MEM] SAVE "); Serial.print(ok ? "OK M" : "ERROR M"); Serial.println(slot);
  flashMemoryButton(slot, ok ? EQ6_RED : EQ6_YELLOW);
  return ok;
}

static bool loadMemoryPreset(int slot)
{
  if (slot < 1 || slot > 2) return false;
  if (!ensureMicEq6SdReady()) { flashMemoryButton(slot, EQ6_YELLOW); return false; }
  File f = SD.open(memoryPresetPath(slot), FILE_READ);
  if (!f) { flashMemoryButton(slot, EQ6_YELLOW); return false; }
  float values[SLIDER_COUNT];
  bool got[SLIDER_COUNT] = { false };
  bool invalid = false;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("EQ6 MIC PRESET") ||
        line.startsWith("SLOT=") || line.startsWith("BAND,")) continue;
    int band = -1; float db = 0.0f; char extra;
    if (sscanf(line.c_str(), "%d,%f %c", &band, &db, &extra) != 2 ||
        band < 0 || band >= SLIDER_COUNT || !isfinite(db) || db < -12.0f || db > 12.0f) {
      invalid = true; break;
    }
    if (got[band]) { invalid = true; break; }
    values[band] = db; got[band] = true;
  }
  f.close();
  for (int i = 0; i < SLIDER_COUNT; ++i) if (!got[i]) invalid = true;
  if (invalid) { flashMemoryButton(slot, EQ6_YELLOW); return false; }
  gEditMode = false;
  for (int i = 0; i < SLIDER_COUNT; ++i) {
    gEqDb[i] = values[i];
    sendOneBand(i);
    delay(5);
    drawOneSlider(i);
  }
  Serial.print("[EQ6 MIC MEM] LOAD OK M"); Serial.println(slot);
  flashMemoryButton(slot, EQ6_GREEN);
  return true;
}

static void startTouchMemoryPress(int slot)
{
  if (slot < 1 || slot > 2) return;

  // Ewentualny opozniony LOAD z poprzedniego falszywego RELEASE anulujemy.
  gTouchPendingLoadSlot = 0;
  gTouchPendingLoadMs = 0;

  gTouchMemDown = true;
  gTouchMemSaved = false;
  gTouchMemSlot = slot;
  gTouchMemDownMs = millis();
  drawTopButtons();
}

static void releaseTouchMemoryPress()
{
  if (!gTouchMemDown) return;

  int slot = gTouchMemSlot;
  bool wasSaved = gTouchMemSaved;

  gTouchMemDown = false;
  gTouchMemSaved = false;
  gTouchMemSlot = 0;
  drawTopButtons();

  if (!wasSaved && slot >= 1 && slot <= 2) {
    // Krotkie opoznienie chroni przed falszywym RELEASE GT9271.
    gTouchPendingLoadSlot = slot;
    gTouchPendingLoadMs = millis();
  }
}

static void processMemoryButtons()
{
  unsigned long now = millis();

  if (gMemoryFlashSlot != 0 && now >= gMemoryFlashUntilMs) {
    gMemoryFlashSlot = 0;
    drawTopButtons();
  }

  // Dotyk: przytrzymanie 2 s zapisuje jeszcze przed puszczeniem palca.
  if (gTouchMemDown && !gTouchMemSaved &&
      now - gTouchMemDownMs >= MEMORY_HOLD_MS) {
    gTouchMemSaved = true;
    saveMemoryPreset(gTouchMemSlot);
  }

  // Krotki dotyk: LOAD dopiero po krotkim oknie ochronnym.
  if (!gTouchMemDown && gTouchPendingLoadSlot != 0 &&
      now - gTouchPendingLoadMs >= TOUCH_LOAD_DELAY_MS) {
    int slot = gTouchPendingLoadSlot;
    gTouchPendingLoadSlot = 0;
    gTouchPendingLoadMs = 0;
    loadMemoryPreset(slot);
  }

  // Joystick: surowy stan SW pozwala odroznic klik od przytrzymania.
  bool swDown = (digitalRead(JOY_SW) == LOW);

  if (!gJoyMemDown) {
    int slot = 0;
    if (gFocus == FOCUS_M1) slot = 1;
    else if (gFocus == FOCUS_M2) slot = 2;

    if (swDown && slot != 0) {
      gJoyMemDown = true;
      gJoyMemSaved = false;
      gJoyMemSlot = slot;
      gJoyMemDownMs = now;
      drawTopButtons();
    }
  }
  else {
    if (swDown) {
      if (!gJoyMemSaved && now - gJoyMemDownMs >= MEMORY_HOLD_MS) {
        gJoyMemSaved = true;
        saveMemoryPreset(gJoyMemSlot);
      }
    }
    else {
      int slot = gJoyMemSlot;
      bool wasSaved = gJoyMemSaved;
      gJoyMemDown = false;
      gJoyMemSaved = false;
      gJoyMemSlot = 0;
      drawTopButtons();

      if (!wasSaved && slot >= 1 && slot <= 2) {
        loadMemoryPreset(slot);
      }
    }
  }
}

static void resetAllBandsToZero()
{
  gEditMode = false;
  Serial.println("[EQ6 MIC] 0dB - zerowanie wszystkich filtrow EQ6 Mic");

  for (int i = 0; i < SLIDER_COUNT; ++i) {
    gEqDb[i] = 0.0f;
    sendOneBand(i);
    drawOneSlider(i);
  }

  drawTopButtons();
}

static void redrawFocusElement(int idx)
{
  if (idx == FOCUS_MIXER) { drawButton(BTN_MIXER, "Mikser", gFocus == FOCUS_MIXER); return; }
  if (idx == FOCUS_RESET) { drawButton(BTN_RESET, "0dB",    gFocus == FOCUS_RESET); return; }
  if (idx == FOCUS_M1)    { drawMemoryButton(BTN_M1, "M1", gFocus == FOCUS_M1, 1);    return; }
  if (idx == FOCUS_M2)    { drawMemoryButton(BTN_M2, "M2", gFocus == FOCUS_M2, 2);    return; }

  if (idx >= FOCUS_FIRST_SLIDER && idx <= FOCUS_LAST_SLIDER) {
    drawOneSlider(idx - FOCUS_FIRST_SLIDER);
  }
}

static void setFocusTo(int newFocus)
{
  if (newFocus < 0 || newFocus > FOCUS_MAX) return;
  if (gFocus == newFocus) return;

  int oldFocus = gFocus;
  gFocus = newFocus;
  gEditMode = false;

  redrawFocusElement(oldFocus);
  redrawFocusElement(gFocus);
}

static void moveFocusLinear(int delta)
{
  if (gEditMode) return;

  int next = gFocus + delta;
  if (next < 0) next = FOCUS_MAX;
  if (next > FOCUS_MAX) next = 0;
  setFocusTo(next);
}

static void moveFocusByGeometry(Direction dir)
{
  if (gEditMode) return;

  const Rect cur = focusRect(gFocus);
  const int cx = rectCenterX(cur);
  const int cy = rectCenterY(cur);

  int best = -1;
  long bestScore = 2147483647L;

  for (int i = 0; i <= FOCUS_MAX; ++i) {
    if (i == gFocus) continue;

    const Rect r = focusRect(i);
    const int tx = rectCenterX(r);
    const int ty = rectCenterY(r);
    const int dx = tx - cx;
    const int dy = ty - cy;

    bool ok = false;
    long primary = 0;
    long secondary = 0;

    if (dir == RIGHT && dx > 8) { ok = true; primary = dx; secondary = abs(dy); }
    if (dir == LEFT  && dx < -8) { ok = true; primary = -dx; secondary = abs(dy); }
    if (dir == DOWN  && dy > 8) { ok = true; primary = dy; secondary = abs(dx); }
    if (dir == UP    && dy < -8) { ok = true; primary = -dy; secondary = abs(dx); }

    if (!ok) continue;

    long score = primary * 100L + secondary * 3L;
    if (score < bestScore) {
      bestScore = score;
      best = i;
    }
  }

  // Jeżeli geometria nie znajdzie elementu, zachowujemy stare, bezpieczne LEFT/RIGHT.
  if (best < 0) {
    if (dir == RIGHT) moveFocusLinear(1);
    if (dir == LEFT)  moveFocusLinear(-1);
    return;
  }

  setFocusTo(best);
}

static float clampDb(float db)
{
  if (db > 12.0f) return 12.0f;
  if (db < -12.0f) return -12.0f;
  return db;
}

static void setSliderDbFromTouch(int idx, uint16_t y)
{
  if (idx < 0 || idx >= SLIDER_COUNT) return;

  int yy = (int)y;
  if (yy < SLIDER_TOP) yy = SLIDER_TOP;
  if (yy > SLIDER_TOP + SLIDER_H) yy = SLIDER_TOP + SLIDER_H;

  float db = 12.0f - ((float)(yy - SLIDER_TOP) * 24.0f / (float)SLIDER_H);
  db = roundf(db);
  db = clampDb(db);

  if (db == gEqDb[idx]) return;

  gEqDb[idx] = db;
  drawOneSlider(idx);
  dueEsp32LinkQueueMicEq6BandDb((uint8_t)idx, gEqDb[idx]);
}

static void changeFocusedSlider(float delta)
{
  if (gFocus < FOCUS_FIRST_SLIDER || gFocus > FOCUS_LAST_SLIDER) return;

  int idx = gFocus - FOCUS_FIRST_SLIDER;
  float next = gEqDb[idx] + delta;
  if (next > 12.0f) next = 12.0f;
  if (next < -12.0f) next = -12.0f;
  if (next == gEqDb[idx]) return;

  gEqDb[idx] = next;
  drawOneSlider(idx);
  sendOneBand(idx);
}

} // namespace


void eq6MicSetBandDbFromEsp32(uint8_t band, float db)
{
  if (band >= SLIDER_COUNT) return;
  gEqDb[band] = clampDb(db);
}



bool isEQ6MicActive()
{
  for (int i = 0; i < SLIDER_COUNT; ++i) {
    if (gEqDb[i] > 0.05f || gEqDb[i] < -0.05f) return true;
  }
  return false;
}

void eq6MicSetMicVuFromEsp32(float left01, float right01)
{
  gMicVuL = clamp01(left01);
  gMicVuR = clamp01(right01);
  gMicVuNeedsRedraw = true;
}

void eq6MicSetSumVuFromEsp32(float left01, float right01)
{
  gSumVuL = clamp01(left01);
  gSumVuR = clamp01(right01);
  gSumVuNeedsRedraw = true;
}

static int touchSliderIndex(uint16_t x, uint16_t y)
{
  for (int i = 0; i < SLIDER_COUNT; ++i) {
    if (pointInRect(sliderFocusRect(i), (int)x, (int)y, 12)) {
      return i;
    }
  }

  return -1;
}

bool eq6MicTouchIsSlider(uint16_t x, uint16_t y)
{
  if (currentScreen != SCREEN_EQ6_MIC) return false;
  return touchSliderIndex(x, y) >= 0;
}

void handleEQ6MicSliderTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != SCREEN_EQ6_MIC) return;

  // Najpierw sprawdzamy, NAD KTORYM suwakiem jest teraz palec.
  // W poprzedniej wersji, jezeli focus byl juz na suwaku 120Hz,
  // funkcja caly czas uzywala tego starego focusu. Dlatego dotyk
  // na innym suwaku nadal regulowal 120Hz.
  int idx = touchSliderIndex(x, y);

  // Jezeli palec jest chwilowo pomiedzy suwakami, zostawiamy
  // aktualnie edytowany suwak, zeby regulacja nie przerywala sie
  // przy minimalnym drgnieciu palca.
  if (idx < 0 && gFocus >= FOCUS_FIRST_SLIDER && gFocus <= FOCUS_LAST_SLIDER) {
    idx = gFocus - FOCUS_FIRST_SLIDER;
  }

  if (idx < 0 || idx >= SLIDER_COUNT) return;

  const int wantedFocus = FOCUS_FIRST_SLIDER + idx;
  if (gFocus != wantedFocus) {
    setFocusTo(wantedFocus);
  }

  gEditMode = true;
  setSliderDbFromTouch(idx, y);
  redrawFocusElement(gFocus);
}

void handleEQ6MicTouchRelease()
{
  dueEsp32LinkFlushEqDrag();
  if (currentScreen != SCREEN_EQ6_MIC) return;

  if (gTouchMemDown) { releaseTouchMemoryPress(); return; }

  if (gEditMode) {
    gEditMode = false;
    redrawFocusElement(gFocus);
  }
}

void handleEQ6MicTouchDown(uint16_t x, uint16_t y)
{
  if (currentScreen != SCREEN_EQ6_MIC) return;

  if (pointInRect(BTN_MIXER, x, y, 8)) {
    if (gFocus == FOCUS_MIXER) {
      setScreen(MIXER);
    } else {
      setFocusTo(FOCUS_MIXER);
    }
    return;
  }

  if (pointInRect(BTN_RESET, x, y, 8)) {
    if (gFocus == FOCUS_RESET) {
      resetAllBandsToZero();
    } else {
      setFocusTo(FOCUS_RESET);
    }
    return;
  }

  if (pointInRect(BTN_M1, x, y, 8)) {
    setFocusTo(FOCUS_M1);
    startTouchMemoryPress(1);
    return;
  }
  if (pointInRect(BTN_M2, x, y, 8)) {
    setFocusTo(FOCUS_M2);
    startTouchMemoryPress(2);
    return;
  }

  int idx = touchSliderIndex(x, y);
  if (idx >= 0) {
    const int wantedFocus = FOCUS_FIRST_SLIDER + idx;

    if (gFocus != wantedFocus) {
      setFocusTo(wantedFocus);
      return;
    }

    gEditMode = true;
    setSliderDbFromTouch(idx, y);
    redrawFocusElement(gFocus);
    return;
  }
}

void drawEQ6MicScreen()
{
  gFocus = FOCUS_MIXER;
  gEditMode = false;
  gJoyReleased = true;
  gLastMoveMs = 0;

  gTouchMemDown = false;
  gTouchMemSaved = false;
  gTouchMemSlot = 0;
  gTouchPendingLoadSlot = 0;
  gTouchPendingLoadMs = 0;

  gJoyMemDown = false;
  gJoyMemSaved = false;
  gJoyMemSlot = 0;

  gMemoryFlashSlot = 0;
  gMemoryFlashUntilMs = 0;

  fillRectArea(0, 0, SCREEN_W - 1, SCREEN_H - 1, EQ6_BLACK);
  drawRectLines(OUTER, EQ6_GREY);

  drawTopButtons();
  drawSliderPanelFrame();

  for (int i = 0; i < SLIDER_COUNT; ++i) {
    drawOneSlider(i);
  }

  drawVuPanels();
}

void updateEQ6MicScreen()
{
  if (currentScreen != SCREEN_EQ6_MIC) return;
  processMemoryButtons();

  if (gMicVuNeedsRedraw) {
    redrawMicVuOnly(false);
    gMicVuNeedsRedraw = false;
  }

  if (gSumVuNeedsRedraw) {
    redrawSumVuOnly(false);
    gSumVuNeedsRedraw = false;
  }
}

void handleEQ6MicScreen()
{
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

  if (gEditMode) {
    if (dir == UP) {
      changeFocusedSlider(1.0f);
      return;
    }

    if (dir == DOWN) {
      changeFocusedSlider(-1.0f);
      return;
    }

    // W trybie edycji LEFT/RIGHT nie moga blokowac focusu na jednym suwaku.
    // Najpierw wychodzimy z edycji aktualnego suwaka, a potem przesuwamy focus
    // geometrycznie na sasiedni element.
    if (dir == LEFT || dir == RIGHT) {
      gEditMode = false;
      redrawFocusElement(gFocus);
      moveFocusByGeometry(dir);
      return;
    }

    if (dir == PRESS) {
      gEditMode = false;
      redrawFocusElement(gFocus);
      return;
    }

    return;
  }

  if (dir == LEFT || dir == RIGHT || dir == UP || dir == DOWN) {
    moveFocusByGeometry(dir);
    return;
  }

  if (dir == PRESS) {
    if (gFocus == FOCUS_MIXER) {
      setScreen(MIXER);
      return;
    }

    if (gFocus == FOCUS_RESET) {
      resetAllBandsToZero();
      return;
    }

    // Krotki SW = LOAD, SW >= 2 s = SAVE; obsluga w updateEQ6MicScreen().
    if (gFocus == FOCUS_M1 || gFocus == FOCUS_M2) return;

    if (gFocus >= FOCUS_FIRST_SLIDER && gFocus <= FOCUS_LAST_SLIDER) {
      gEditMode = true;
      redrawFocusElement(gFocus);
      return;
    }
  }
}
