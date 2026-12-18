/* -------------------------------------------------
 * screen_eq5_line.cpp
 * Parametryczny EQ4 Line
 *
 * - 4 punkty PEQ: X = czestotliwosc, Y = Gain
 * - 4 uchwyty Q pod wykresem; szerokosc reprezentuje pasmo/Q
 * - dotyk: przeciaganie punktu zmienia F + Gain, przeciaganie uchwytu zmienia Q
 * - joystick: PRESS = edycja; punkt: L/R=F, U/D=Gain; Q: L/R=Q
 * - po prawej pozostaja dwa zwezone VU
 * ------------------------------------------------- */

#include <Arduino.h>
#include <LCD.h>
#include <SD.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "screen_eq5_line.h"
#include "screens.h"
#include "joystick.h"
#include "due_esp32_link.h"

extern ER5517Basic ER5517;
extern void setScreen(ScreenID next);
extern ScreenID currentScreen;
extern bool guiTouchIsDown();

#define EQP_BLACK       0x0000
#define EQP_WHITE       0xFFFF
#define EQP_RED         0xF800
#define EQP_BLUE        0x001F
#define EQP_GREEN       0x07E0
#define EQP_YELLOW      0xFFE0
#define EQP_GREY        0x8410
#define EQP_DARK_GREY   0x2104
#define EQP_PANEL       0x1082
#define EQP_FILL_GREEN  0x0240  // ciemna zielen RGB565
#define EQP_CYAN        0x07FF
#define EQP_ORANGE      0xFD20
#define EQP_MAGENTA     0xF81F
#define EQP_FOCUS_BLUE  0x001F
#define EQP_EDIT_RED    0xF800

namespace {

struct Rect { int x; int y; int w; int h; };
struct Biquad { float b0, b1, b2, a1, a2; };

enum TouchMode { TOUCH_NONE = 0, TOUCH_POINT, TOUCH_Q };

static inline int rectRight(const Rect& r)  { return r.x + r.w; }
static inline int rectBottom(const Rect& r) { return r.y + r.h; }
static inline float clamp01(float v)        { return (v < 0.0f) ? 0.0f : (v > 1.0f ? 1.0f : v); }
static inline float clampfLocal(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static const int SCREEN_W = 1024;
static const int SCREEN_H = 600;

static const Rect OUTER      = { 10, 10, 1004, 580 };
static const Rect BTN_MIXER  = { 28, 22, 132, 34 };
static const Rect BTN_RESET  = { 178, 22, 132, 34 };
static const Rect BTN_M1     = { 328, 22, 92, 34 };
static const Rect BTN_M2     = { 438, 22, 92, 34 };

// Wiekszy obszar EQ, zwezone VU po prawej.
static const Rect PANEL_EQ   = { 20, 72, 800, 492 };
static const Rect VU_CH      = { 834, 72, 80, 492 };
static const Rect VU_SUM     = { 924, 72, 80, 492 };

static const int PLOT_X1 = 58;
static const int PLOT_X2 = 804;
static const int PLOT_Y1 = 118;
static const int PLOT_Y2 = 338;
static const int PLOT_W  = PLOT_X2 - PLOT_X1;
static const int PLOT_H  = PLOT_Y2 - PLOT_Y1;

static const int BAND_COUNT = 4;
static const float FREQ_MIN_HZ = 20.0f;
static const float FREQ_MAX_HZ = 20000.0f;
static const float GAIN_MIN_DB = -12.0f;
static const float GAIN_MAX_DB =  12.0f;
static const float Q_MIN = 0.30f;
static const float Q_MAX = 10.0f;
static const float Q_DEFAULT = 1.41f;

static const float DEFAULT_FREQ[BAND_COUNT] = { 80.0f, 340.0f, 3300.0f, 8000.0f };
static const uint16_t BAND_COLOR[BAND_COUNT] = { EQP_RED, EQP_ORANGE, EQP_MAGENTA, EQP_YELLOW };
static const int Q_LANE_Y[BAND_COUNT] = { 392, 418, 444, 470 };

// focus:
// 0..3  = przyciski gorne
// 4..7  = punkty PEQ1..PEQ4
// 8..11 = regulatory Q1..Q4
static const int FOCUS_MIXER = 0;
static const int FOCUS_RESET = 1;
static const int FOCUS_M1    = 2;
static const int FOCUS_M2    = 3;
static const int FOCUS_POINT_FIRST = 4;
static const int FOCUS_Q_FIRST = 8;
static const int FOCUS_LAST = 11;

static int  gFocus = FOCUS_MIXER;
static bool gEditMode = false;
static bool gJoyReleased = true;
static unsigned long gLastMoveMs = 0;
static int gSelectedBand = 0;

static float gFreqHz[BAND_COUNT] = { 80.0f, 340.0f, 3300.0f, 8000.0f };
static float gQ[BAND_COUNT]      = { 1.41f, 1.41f, 1.41f, 1.41f };
static float gGainDb[BAND_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f };

static float gChVuL = 0.0f;
static float gChVuR = 0.0f;
static float gSumVuL = 0.0f;
static float gSumVuR = 0.0f;
static int gLastChBarsL = -1;
static int gLastChBarsR = -1;
static int gLastSumBarsL = -1;
static int gLastSumBarsR = -1;

static TouchMode gTouchMode = TOUCH_NONE;
static int gTouchBand = -1;

// Pamieci M1/M2 dla PEQ4 LINE.
// Krotkie klikniecie = LOAD, przytrzymanie >= 2 s = SAVE.
// Presety sa zapisywane na karcie SD, wiec pozostaja po restarcie DUE.
static const uint8_t PEQ4_SD_CS = 5;
static bool gPeq4SdReady = false;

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
static uint16_t gMemoryFlashColor = EQP_BLACK;
static unsigned long gMemoryFlashUntilMs = 0;

static const unsigned long MEMORY_HOLD_MS = 2000UL;
static const unsigned long TOUCH_LOAD_DELAY_MS = 220UL;
static const unsigned long MEMORY_FLASH_MS = 900UL;

// Odswiezanie EQ jest oddzielone od probkowania dotyku.
// DUE sledzi palec szybciej, ale ekran dostaje maksymalnie ok. 30 klatek/s.
static const unsigned long EQ_REDRAW_INTERVAL_MS = 33;
static unsigned long gLastEqRedrawMs = 0;
static bool gEqRedrawPending = false;
static bool gEqRedrawNeedsQ = true;

static const unsigned long EQ_FILL_IDLE_MS = 250UL;
static unsigned long gLastEqInputMs = 0;
static bool gEqFillVisible = true;
static bool gGraphValid = false;
static bool gGraphFill = false;
static int gDrawnFocus = FOCUS_MIXER;
static float gDrawnFreq[BAND_COUNT], gDrawnQ[BAND_COUNT], gDrawnGain[BAND_COUNT];

static bool graphParametersChanged()
{
  if (!gGraphValid) return true;
  for (int i = 0; i < BAND_COUNT; ++i)
    if (gDrawnFreq[i] != gFreqHz[i] || gDrawnQ[i] != gQ[i] ||
        gDrawnGain[i] != gGainDb[i]) return true;
  return false;
}

// readJoystick() zwraca zdarzenia, a nie stan przytrzymanej osi.
// Odczyt fizyczny nie konsumuje zdarzen joysticka.
static bool eqInputIsActive()
{
  if (guiTouchIsDown() || digitalRead(JOY_SW) == LOW) return true;
  const int x = analogRead(JOY_X);
  const int y = analogRead(JOY_Y);
  return x < 400 || x > 600 || y < 400 || y > 600;
}

// Mniej punktow krzywej = wyraznie mniej obliczen i komend rysowania,
// bez widocznej utraty plynnosci na wykresie 746 px.
static const int CURVE_SAMPLES = 64;

// Os czasu jest stala, dlatego trygonometrie dla probek krzywej
// liczymy tylko raz, a nie przy kazdym ruchu palca.
static int   gCurveX[CURVE_SAMPLES + 1];
static float gCurveC1[CURVE_SAMPLES + 1];
static float gCurveS1[CURVE_SAMPLES + 1];
static float gCurveC2[CURVE_SAMPLES + 1];
static float gCurveS2[CURVE_SAMPLES + 1];
static bool  gCurveAxisReady = false;

// Layer2 trzyma CZYSTE statyczne tlo obszarow dynamicznych.
// Przy kazdej klatce przywracamy tlo sprzetowym BTE do layer1,
// a potem rysujemy tylko aktualna krzywa/punkty/Q.
// Nie ma kasowania starej geometrii linia-po-linii, wiec nie ma "duchow".
static bool gEqStaticBgReady = false;

// VU nie musza konkurowac z rysowaniem EQ podczas drag.
static const unsigned long VU_REDRAW_INTERVAL_MS = 50;
static unsigned long gLastVuRedrawMs = 0;


// ---------- szybkie kopiowanie SDRAM -> SDRAM w ER5517 ----------
static void bteCopy16(unsigned long srcAddr, unsigned long dstAddr,
                      int x, int y, int w, int h)
{
  if (w <= 0 || h <= 0) return;

  ER5517.BTE_S0_Color_16bpp();
  ER5517.BTE_Destination_Color_16bpp();

  ER5517.BTE_S0_Memory_Start_Address(srcAddr);
  ER5517.BTE_S0_Image_Width(LCD_XSIZE_TFT);
  ER5517.BTE_S0_Window_Start_XY((unsigned short)x, (unsigned short)y);

  ER5517.BTE_Destination_Memory_Start_Address(dstAddr);
  ER5517.BTE_Destination_Image_Width(LCD_XSIZE_TFT);
  ER5517.BTE_Destination_Window_Start_XY((unsigned short)x, (unsigned short)y);

  ER5517.BTE_ROP_Code(12);          // destination = S0
  ER5517.BTE_Operation_Code(0x02);  // memory copy, kierunek dodatni
  ER5517.BTE_Window_Size((unsigned short)w, (unsigned short)h);
  ER5517.BTE_Enable();
  ER5517.Check_BTE_Busy();
}

static void bteCopyRect(unsigned long srcAddr, unsigned long dstAddr,
                        int x1, int y1, int x2, int y2)
{
  if (x2 < x1 || y2 < y1) return;
  bteCopy16(srcAddr, dstAddr, x1, y1, x2 - x1 + 1, y2 - y1 + 1);
}

// Obszary, w ktorych cokolwiek dynamicznego moze pozostawic slad.
// Kopiujemy tylko te prostokaty, nie caly PANEL_EQ.
static const int BG_PLOT_X1 = 22;
static const int BG_PLOT_Y1 = 92;
static const int BG_PLOT_X2 = 818;
static const int BG_PLOT_Y2 = 366;

static const int BG_Q_X1 = 40;
static const int BG_Q_Y1 = 374;
static const int BG_Q_X2 = 818;
static const int BG_Q_Y2 = 493;

static const int BG_INFO_X1 = 50;
static const int BG_INFO_Y1 = 496;
static const int BG_INFO_X2 = 818;
static const int BG_INFO_Y2 = 558;

static void cacheEqStaticBackground()
{
  // layer1 w tym momencie zawiera tylko statyczny ekran EQ.
  // Zapisujemy tlo Q/info; obszar wykresu aktualizuje pozniej cacheGraph().
  bteCopyRect(layer1_start_addr, layer2_start_addr,
              BG_PLOT_X1, BG_PLOT_Y1, BG_PLOT_X2, BG_PLOT_Y2);
  bteCopyRect(layer1_start_addr, layer2_start_addr,
              BG_Q_X1, BG_Q_Y1, BG_Q_X2, BG_Q_Y2);
  bteCopyRect(layer1_start_addr, layer2_start_addr,
              BG_INFO_X1, BG_INFO_Y1, BG_INFO_X2, BG_INFO_Y2);
  gEqStaticBgReady = true;
}

static void restoreEqStaticBackground(bool refreshQ)
{
  if (!gEqStaticBgReady) return;


  // Q trzeba odtwarzac tylko, gdy rusza sie F/Q albo zmienia focus.
  if (refreshQ) {
    bteCopyRect(layer2_start_addr, layer1_start_addr,
                BG_Q_X1, BG_Q_Y1, BG_Q_X2, BG_Q_Y2);
  }

  // Linia informacji o aktywnym pasmie zmienia sie przy kazdym drag.
  bteCopyRect(layer2_start_addr, layer1_start_addr,
              BG_INFO_X1, BG_INFO_Y1, BG_INFO_X2, BG_INFO_Y2);
}


static void fillRectArea(int x1, int y1, int x2, int y2, uint16_t color)
{
  ER5517.DrawSquare_Fill(x1, y1, x2, y2, color);
}

static void drawLine(int x1, int y1, int x2, int y2, uint16_t color)
{
  ER5517.Foreground_color_65k(color);
  ER5517.Line_Start_XY(x1, y1);
  ER5517.Line_End_XY(x2, y2);
  ER5517.Start_Line();
}

static void drawRectLines(const Rect& r, uint16_t color)
{
  drawLine(r.x, r.y, rectRight(r), r.y, color);
  drawLine(rectRight(r), r.y, rectRight(r), rectBottom(r), color);
  drawLine(rectRight(r), rectBottom(r), r.x, rectBottom(r), color);
  drawLine(r.x, rectBottom(r), r.x, r.y, color);
}

static void drawFocusBorder(const Rect& r, uint16_t color)
{
  Rect r1 = { r.x - 3, r.y - 3, r.w + 6, r.h + 6 };
  Rect r2 = { r.x - 5, r.y - 5, r.w + 10, r.h + 10 };
  drawRectLines(r1, color);
  drawRectLines(r2, color);
}

static void drawText(int x, int y, const char* text, uint16_t fg = EQP_WHITE, uint16_t bg = EQP_BLACK)
{
  ER5517.Foreground_color_65k(fg);
  ER5517.Background_color_65k(bg);
  ER5517.Goto_Text_XY(x, y);
  ER5517.Show_String((char*)text);
}

static void drawTextCentered(int x, int y, int w, const char* text, uint16_t fg = EQP_WHITE, uint16_t bg = EQP_BLACK)
{
  int len = (int)strlen(text);
  int tx = x + (w - 8 * len) / 2;
  if (tx < x + 2) tx = x + 2;
  drawText(tx, y, text, fg, bg);
}

static bool pointInRect(const Rect& r, int x, int y, int margin = 0)
{
  return (x >= r.x - margin && x <= rectRight(r) + margin &&
          y >= r.y - margin && y <= rectBottom(r) + margin);
}

static void fillCircle(int cx, int cy, int r, uint16_t color)
{
  for (int yy = -r; yy <= r; ++yy) {
    int xx = (int)sqrtf((float)(r * r - yy * yy));
    drawLine(cx - xx, cy + yy, cx + xx, cy + yy, color);
  }
}

static void drawCircleOutline(int cx, int cy, int r, uint16_t color)
{
  int lastX = cx + r;
  int lastY = cy;
  for (int deg = 15; deg <= 360; deg += 15) {
    float a = (float)deg * 3.1415926535f / 180.0f;
    int x = cx + (int)(cosf(a) * r);
    int y = cy + (int)(sinf(a) * r);
    drawLine(lastX, lastY, x, y, color);
    lastX = x;
    lastY = y;
  }
}

static int freqToX(float hz)
{
  hz = clampfLocal(hz, FREQ_MIN_HZ, FREQ_MAX_HZ);
  float a = log10f(FREQ_MIN_HZ);
  float b = log10f(FREQ_MAX_HZ);
  float t = (log10f(hz) - a) / (b - a);
  return PLOT_X1 + (int)(t * (float)PLOT_W + 0.5f);
}

static float xToFreq(int x)
{
  if (x < PLOT_X1) x = PLOT_X1;
  if (x > PLOT_X2) x = PLOT_X2;
  float t = (float)(x - PLOT_X1) / (float)PLOT_W;
  float a = log10f(FREQ_MIN_HZ);
  float b = log10f(FREQ_MAX_HZ);
  return powf(10.0f, a + t * (b - a));
}

static int gainToY(float db)
{
  db = clampfLocal(db, GAIN_MIN_DB, GAIN_MAX_DB);
  float t = (GAIN_MAX_DB - db) / (GAIN_MAX_DB - GAIN_MIN_DB);
  return PLOT_Y1 + (int)(t * (float)PLOT_H + 0.5f);
}

static float yToGain(int y)
{
  if (y < PLOT_Y1) y = PLOT_Y1;
  if (y > PLOT_Y2) y = PLOT_Y2;
  float t = (float)(y - PLOT_Y1) / (float)PLOT_H;
  float db = GAIN_MAX_DB - t * (GAIN_MAX_DB - GAIN_MIN_DB);
  // Dotyk: krok 0.1 dB.
  return roundf(db * 10.0f) * 0.1f;
}

static int qHalfWidth(float q)
{
  q = clampfLocal(q, Q_MIN, Q_MAX);
  const float minHalf = 14.0f;
  const float maxHalf = 70.0f;
  float t = (logf(q) - logf(Q_MIN)) / (logf(Q_MAX) - logf(Q_MIN));
  return (int)(maxHalf - t * (maxHalf - minHalf) + 0.5f);
}

static float halfWidthToQ(int half)
{
  const float minHalf = 14.0f;
  const float maxHalf = 70.0f;
  if (half < (int)minHalf) half = (int)minHalf;
  if (half > (int)maxHalf) half = (int)maxHalf;
  float t = (maxHalf - (float)half) / (maxHalf - minHalf);
  float q = expf(logf(Q_MIN) + t * (logf(Q_MAX) - logf(Q_MIN)));
  return roundf(q * 100.0f) * 0.01f;
}

static Rect buttonRectForFocus(int focus)
{
  if (focus == FOCUS_MIXER) return BTN_MIXER;
  if (focus == FOCUS_RESET) return BTN_RESET;
  if (focus == FOCUS_M1) return BTN_M1;
  return BTN_M2;
}

static bool isPointFocus(int focus) { return focus >= FOCUS_POINT_FIRST && focus < FOCUS_POINT_FIRST + BAND_COUNT; }
static bool isQFocus(int focus) { return focus >= FOCUS_Q_FIRST && focus < FOCUS_Q_FIRST + BAND_COUNT; }
static int focusBand(int focus)
{
  if (isPointFocus(focus)) return focus - FOCUS_POINT_FIRST;
  if (isQFocus(focus)) return focus - FOCUS_Q_FIRST;
  return -1;
}

static Rect pointFocusRect(int idx)
{
  int x = freqToX(gFreqHz[idx]);
  int y = gainToY(gGainDb[idx]);
  Rect r = { x - 18, y - 18, 36, 36 };
  return r;
}

static Rect qFocusRect(int idx)
{
  int x = freqToX(gFreqHz[idx]);
  int hw = qHalfWidth(gQ[idx]);
  int left = x - hw;
  int right = x + hw;
  if (left < PLOT_X1) left = PLOT_X1;
  if (right > PLOT_X2) right = PLOT_X2;
  Rect r = { left - 8, Q_LANE_Y[idx] - 10, (right - left) + 16, 20 };
  return r;
}

static Rect focusRect(int focus)
{
  if (isPointFocus(focus)) return pointFocusRect(focusBand(focus));
  if (isQFocus(focus)) return qFocusRect(focusBand(focus));
  return buttonRectForFocus(focus);
}

static int focusCenterX(int focus)
{
  Rect r = focusRect(focus);
  return r.x + r.w / 2;
}

static int focusCenterY(int focus)
{
  Rect r = focusRect(focus);
  return r.y + r.h / 2;
}

static void drawButton(const Rect& r, const char* label, bool focused)
{
  fillRectArea(r.x - 8, r.y - 8, rectRight(r) + 8, rectBottom(r) + 8, EQP_BLACK);
  drawRectLines(r, EQP_WHITE);
  if (focused) drawFocusBorder(r, EQP_FOCUS_BLUE);
  drawTextCentered(r.x, r.y + 9, r.w, label);
}

static bool memorySlotPressed(int slot)
{
  return (gTouchMemDown && gTouchMemSlot == slot) ||
         (gJoyMemDown && gJoyMemSlot == slot);
}

static void drawMemoryButton(const Rect& r, const char* label, bool focused, int slot)
{
  fillRectArea(r.x - 8, r.y - 8, rectRight(r) + 8, rectBottom(r) + 8, EQP_BLACK);

  uint16_t fill = EQP_BLACK;
  uint16_t text = EQP_WHITE;

  if (gMemoryFlashSlot == slot && millis() < gMemoryFlashUntilMs) {
    fill = gMemoryFlashColor;
    text = EQP_BLACK;
  }
  else if (memorySlotPressed(slot)) {
    fill = EQP_FOCUS_BLUE;
    text = EQP_WHITE;
  }

  fillRectArea(r.x + 1, r.y + 1, rectRight(r) - 1, rectBottom(r) - 1, fill);
  drawRectLines(r, EQP_WHITE);
  if (focused) drawFocusBorder(r, EQP_FOCUS_BLUE);
  drawTextCentered(r.x, r.y + 9, r.w, label, text, fill);
}

static void redrawTopButtons()
{
  drawButton(BTN_MIXER, "Mikser", gFocus == FOCUS_MIXER);
  drawButton(BTN_RESET, "0dB", gFocus == FOCUS_RESET);
  drawMemoryButton(BTN_M1, "M1", gFocus == FOCUS_M1, 1);
  drawMemoryButton(BTN_M2, "M2", gFocus == FOCUS_M2, 2);
}

static void calcPeaking(float f0, float q, float db, Biquad& c)
{
  const float fs = 48000.0f;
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

  c.b0 = b0 / a0;
  c.b1 = b1 / a0;
  c.b2 = b2 / a0;
  c.a1 = a1 / a0;
  c.a2 = a2 / a0;
}

static float combinedResponseDbTrig(float c1, float s1, float c2, float s2,
                                    const Biquad coeff[BAND_COUNT])
{
  float totalMag2 = 1.0f;

  for (int i = 0; i < BAND_COUNT; ++i) {
    const Biquad& b = coeff[i];
    float nr = b.b0 + b.b1 * c1 + b.b2 * c2;
    float ni = -b.b1 * s1 - b.b2 * s2;
    float dr = 1.0f + b.a1 * c1 + b.a2 * c2;
    float di = -b.a1 * s1 - b.a2 * s2;
    float n2 = nr * nr + ni * ni;
    float d2 = dr * dr + di * di;
    if (d2 < 1.0e-12f) d2 = 1.0e-12f;
    totalMag2 *= n2 / d2;
  }

  if (totalMag2 < 1.0e-12f) totalMag2 = 1.0e-12f;
  return 10.0f * log10f(totalMag2);
}

static void ensureCurveAxisCache()
{
  if (gCurveAxisReady) return;

  for (int i = 0; i <= CURVE_SAMPLES; ++i) {
    int x = PLOT_X1 + (PLOT_W * i) / CURVE_SAMPLES;
    float hz = xToFreq(x);
    float w = 2.0f * 3.1415926535f * hz / 48000.0f;
    float c1 = cosf(w);
    float s1 = sinf(w);

    gCurveX[i] = x;
    gCurveC1[i] = c1;
    gCurveS1[i] = s1;
    gCurveC2[i] = c1 * c1 - s1 * s1;
    gCurveS2[i] = 2.0f * s1 * c1;
  }

  gCurveAxisReady = true;
}

static void drawGraphGrid()
{
  drawRectLines({ PLOT_X1, PLOT_Y1, PLOT_W, PLOT_H }, EQP_GREY);

  const float dbTicks[] = { 12.0f, 6.0f, 0.0f, -6.0f, -12.0f };
  for (int i = 0; i < 5; ++i) {
    int y = gainToY(dbTicks[i]);
    uint16_t col = (dbTicks[i] == 0.0f) ? EQP_WHITE : EQP_DARK_GREY;
    drawLine(PLOT_X1, y, PLOT_X2, y, col);
    char buf[8];
    if (dbTicks[i] > 0) snprintf(buf, sizeof(buf), "+%.0f", dbTicks[i]);
    else snprintf(buf, sizeof(buf), "%.0f", dbTicks[i]);
    drawText(24, y - 6, buf, EQP_GREY);
  }

  const float fTicks[] = { 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 };
  const char* labels[] = { "20", "50", "100", "200", "500", "1k", "2k", "5k", "10k", "20k" };
  for (int i = 0; i < 10; ++i) {
    int x = freqToX(fTicks[i]);
    drawLine(x, PLOT_Y1, x, PLOT_Y2, EQP_DARK_GREY);
    drawTextCentered(x - 18, PLOT_Y2 + 7, 36, labels[i], EQP_GREY);
  }
}


static void drawResponseCurve()
{
  ensureCurveAxisCache();

  Biquad coeff[BAND_COUNT];
  for (int i = 0; i < BAND_COUNT; ++i) {
    calcPeaking(gFreqHz[i], gQ[i], gGainDb[i], coeff[i]);
  }

  int curveY[CURVE_SAMPLES + 1];
  for (int i = 0; i <= CURVE_SAMPLES; ++i) {
    const float db = clampfLocal(
        combinedResponseDbTrig(gCurveC1[i], gCurveS1[i], gCurveC2[i], gCurveS2[i], coeff),
        GAIN_MIN_DB, GAIN_MAX_DB);
    curveY[i] = gainToY(db);
  }

  // Wypelnienie tylko w spoczynku, poza cache czystego tla (layer2).
  if (gEqFillVisible) {
    const int zeroY = gainToY(0.0f);
    for (int i = 1; i <= CURVE_SAMPLES; ++i) {
      const int x0 = gCurveX[i - 1];
      const int x1 = gCurveX[i];
      for (int x = x0; x < x1; ++x) {
        if (x <= PLOT_X1 || x >= PLOT_X2) continue;
        const int y = (int)lroundf(curveY[i - 1] +
            (float)(curveY[i] - curveY[i - 1]) * (x - x0) / (x1 - x0));
        if (y != zeroY) drawLine(x, zeroY, x, y, EQP_FILL_GREEN);
      }
    }
    // Siatka i linia 0 dB musza pozostac nad wypelnieniem.
    drawGraphGrid();
  }
  for (int i = 1; i <= CURVE_SAMPLES; ++i) {
    drawLine(gCurveX[i - 1], curveY[i - 1], gCurveX[i], curveY[i], EQP_CYAN);
  }
}

// Layer2 przechowuje aktualny wykres BEZ punktow i ramek focusu.
// Dzieki temu zmiana zaznaczenia odtwarza tylko maly prostokat.
static void cacheGraph()
{
  bteCopyRect(layer1_start_addr, layer2_start_addr,
              BG_PLOT_X1, BG_PLOT_Y1, BG_PLOT_X2, BG_PLOT_Y2);
  for (int i = 0; i < BAND_COUNT; ++i) {
    gDrawnFreq[i] = gFreqHz[i];
    gDrawnQ[i] = gQ[i];
    gDrawnGain[i] = gGainDb[i];
  }
  gGraphFill = gEqFillVisible;
  gGraphValid = true;
}

static void drawBandPoint(int idx)
{
  int x = freqToX(gFreqHz[idx]);
  int y = gainToY(gGainDb[idx]);
  uint16_t col = BAND_COLOR[idx];
  fillCircle(x, y, 10, col);
  drawCircleOutline(x, y, 11, EQP_WHITE);

  char num[3];
  snprintf(num, sizeof(num), "%d", idx + 1);
  drawText(x - 4, y - 7, num, EQP_WHITE, col);

  int focus = FOCUS_POINT_FIRST + idx;
  if (gFocus == focus) drawFocusBorder(pointFocusRect(idx), gEditMode ? EQP_EDIT_RED : EQP_FOCUS_BLUE);
}

static void drawQControl(int idx)
{
  int x = freqToX(gFreqHz[idx]);
  int y = Q_LANE_Y[idx];
  int hw = qHalfWidth(gQ[idx]);
  int left = x - hw;
  int right = x + hw;
  if (left < PLOT_X1) left = PLOT_X1;
  if (right > PLOT_X2) right = PLOT_X2;
  uint16_t col = BAND_COLOR[idx];

  drawLine(left, y, right, y, col);
  drawLine(left, y - 5, left, y + 5, EQP_WHITE);
  drawLine(right, y - 5, right, y + 5, EQP_WHITE);
  fillCircle(x, y, 4, col);

  char buf[24];
  snprintf(buf, sizeof(buf), "%d Q=%.2f", idx + 1, gQ[idx]);
  int tx = right + 8;
  if (tx + 72 > PANEL_EQ.x + PANEL_EQ.w) tx = left - 78;
  drawText(tx, y - 7, buf, col);

  int focus = FOCUS_Q_FIRST + idx;
  if (gFocus == focus) drawFocusBorder(qFocusRect(idx), gEditMode ? EQP_EDIT_RED : EQP_FOCUS_BLUE);
}

static void drawSelectedInfo()
{
  int i = gSelectedBand;
  if (i < 0 || i >= BAND_COUNT) i = 0;

  char fbuf[20];
  if (gFreqHz[i] >= 1000.0f) snprintf(fbuf, sizeof(fbuf), "%.2fkHz", gFreqHz[i] / 1000.0f);
  else snprintf(fbuf, sizeof(fbuf), "%.0fHz", gFreqHz[i]);

  char info[96];
  snprintf(info, sizeof(info), "BAND %d   F: %s   G: %+.1fdB   Q: %.2f", i + 1, fbuf, gGainDb[i], gQ[i]);
  drawText(60, 507, info, BAND_COLOR[i]);
}

static void drawEqHelpText()
{
  drawText(60, 533, "Punkt: X=F  Y=Gain     Uchwyt pod wykresem: szerokosc=Q", EQP_GREY);
}

static void redrawEqPanel()
{
  // Najpierw rysujemy TYLKO statyczne tlo.
  fillRectArea(PANEL_EQ.x + 1, PANEL_EQ.y + 1, rectRight(PANEL_EQ) - 1, rectBottom(PANEL_EQ) - 1, EQP_BLACK);
  drawRectLines(PANEL_EQ, EQP_GREY);
  drawTextCentered(PANEL_EQ.x, 86, PANEL_EQ.w, "Parametric EQ4 Line");
  drawGraphGrid();
  drawEqHelpText();

  // Zapamietujemy czyste tlo w layer2 PRZED narysowaniem elementow dynamicznych.
  cacheEqStaticBackground();

  // Elementy dynamiczne trafiaja juz tylko na widoczny layer1.
  drawResponseCurve();
  cacheGraph();
  gDrawnFocus = gFocus;
  for (int i = 0; i < BAND_COUNT; ++i) drawBandPoint(i);
  for (int i = 0; i < BAND_COUNT; ++i) drawQControl(i);
  drawSelectedInfo();

  gEqRedrawPending = false;
  gEqRedrawNeedsQ = false;
  gLastEqRedrawMs = millis();
}

// Pelny wykres odswiezamy tylko po zmianie parametrow lub wypelnienia.
// Zmiana focusu odtwarza jedynie lokalna ramke z cache aktualnego wykresu.
static void redrawEqDynamic(bool refreshQ)
{
  if (!gEqStaticBgReady) {
    redrawEqPanel();
    return;
  }

  restoreEqStaticBackground(refreshQ);

  if (graphParametersChanged() || gGraphFill != gEqFillVisible) {
    fillRectArea(BG_PLOT_X1, BG_PLOT_Y1, BG_PLOT_X2, BG_PLOT_Y2, EQP_BLACK);
    drawTextCentered(PANEL_EQ.x, 86, PANEL_EQ.w, "Parametric EQ4 Line");
    drawGraphGrid();
    drawResponseCurve();
    cacheGraph();
  } else if (isPointFocus(gDrawnFocus)) {
    const Rect r = pointFocusRect(focusBand(gDrawnFocus));
    bteCopyRect(layer2_start_addr, layer1_start_addr,
                r.x - 3, r.y - 3, rectRight(r) + 3, rectBottom(r) + 3);
  }
  gDrawnFocus = gFocus;
  for (int i = 0; i < BAND_COUNT; ++i) drawBandPoint(i);
  if (refreshQ) {
    for (int i = 0; i < BAND_COUNT; ++i) drawQControl(i);
  }
  drawSelectedInfo();

  gLastEqRedrawMs = millis();
}

static void flushEqRedraw(bool force)
{
  if (!gEqRedrawPending) return;
  unsigned long now = millis();
  if (!force && (now - gLastEqRedrawMs < EQ_REDRAW_INTERVAL_MS)) return;

  bool q = gEqRedrawNeedsQ;
  gEqRedrawPending = false;
  gEqRedrawNeedsQ = false;
  redrawEqDynamic(q);
}

static void requestEqRedraw(bool refreshQ, bool immediate = false)
{
  // Tylko rzeczywista zmiana F/Gain/Q rozpoczyna cykl bez wypelnienia.
  if (graphParametersChanged()) {
    gLastEqInputMs = millis();
    gEqFillVisible = false;
  }
  gEqRedrawPending = true;
  if (refreshQ) gEqRedrawNeedsQ = true;
  flushEqRedraw(immediate);
}

static void drawVuStatic(const Rect& r, const char* title)
{
  fillRectArea(r.x - 2, r.y - 2, rectRight(r) + 2, rectBottom(r) + 2, EQP_BLACK);
  drawRectLines(r, EQP_GREY);
  drawTextCentered(r.x, r.y + 10, r.w, title);

  const int segments = 18;
  const int gap = 3;
  const int barW = 18;
  const int innerTop = r.y + 56;
  const int innerBottom = rectBottom(r) - 24;
  const int innerH = innerBottom - innerTop;
  const int segH = (innerH - (segments - 1) * gap) / segments;
  const int lx = r.x + 13;
  const int rx = r.x + r.w - 13 - barW;

  Rect inner = { r.x + 7, innerTop - 4, r.w - 14, innerH + 8 };
  drawRectLines(inner, EQP_GREY);
  for (int i = 0; i < segments; ++i) {
    int y2 = innerBottom - i * (segH + gap);
    int y1 = y2 - segH;
    drawRectLines({ lx, y1, barW, segH }, EQP_GREY);
    drawRectLines({ rx, y1, barW, segH }, EQP_GREY);
  }
  drawText(lx + 5, rectBottom(r) - 18, "L");
  drawText(rx + 5, rectBottom(r) - 18, "R");
}

static void drawVuBarsInRect(const Rect& r, float l01, float r01, int& lastL, int& lastR)
{
  const int segments = 18;
  const int gap = 3;
  const int barW = 18;
  const int innerTop = r.y + 56;
  const int innerBottom = rectBottom(r) - 24;
  const int innerH = innerBottom - innerTop;
  const int segH = (innerH - (segments - 1) * gap) / segments;
  const int lx = r.x + 13;
  const int rx = r.x + r.w - 13 - barW;

  int barsL = (int)(clamp01(l01) * segments + 0.5f);
  int barsR = (int)(clamp01(r01) * segments + 0.5f);
  if (barsL == lastL && barsR == lastR) return;

  for (int i = 0; i < segments; ++i) {
    int y2 = innerBottom - i * (segH + gap);
    int y1 = y2 - segH;
    uint16_t col = (i >= segments - 3) ? EQP_RED : ((i >= segments - 6) ? EQP_YELLOW : EQP_GREEN);

    bool oldOnL = (i < lastL);
    bool newOnL = (i < barsL);
    if (oldOnL != newOnL) fillRectArea(lx + 1, y1 + 1, lx + barW - 1, y2 - 1, newOnL ? col : EQP_BLACK);

    bool oldOnR = (i < lastR);
    bool newOnR = (i < barsR);
    if (oldOnR != newOnR) fillRectArea(rx + 1, y1 + 1, rx + barW - 1, y2 - 1, newOnR ? col : EQP_BLACK);
  }
  lastL = barsL;
  lastR = barsR;
}

static void redrawChVuOnly() { drawVuBarsInRect(VU_CH, gChVuL, gChVuR, gLastChBarsL, gLastChBarsR); }
static void redrawSumVuOnly() { drawVuBarsInRect(VU_SUM, gSumVuL, gSumVuR, gLastSumBarsL, gLastSumBarsR); }

static void sendBand(int idx)
{
  if (idx < 0 || idx >= BAND_COUNT) return;
  dueEsp32LinkSendLinePeq4Band((uint8_t)idx, gFreqHz[idx], gQ[idx], gGainDb[idx]);
}

static const char* memoryPresetPath(int slot)
{
  if (slot == 2) return "LNM2.TXT";
  return "LNM1.TXT";
}

static bool ensurePeq4SdReady()
{
  if (gPeq4SdReady) return true;
  if (!SD.begin(PEQ4_SD_CS)) {
    Serial.println("[PEQ4 LINE MEM] SD.begin ERROR");
    return false;
  }
  gPeq4SdReady = true;
  return true;
}

static void flashMemoryButton(int slot, uint16_t color)
{
  gMemoryFlashSlot = slot;
  gMemoryFlashColor = color;
  gMemoryFlashUntilMs = millis() + MEMORY_FLASH_MS;
  redrawTopButtons();
}

static bool saveMemoryPreset(int slot)
{
  if (slot < 1 || slot > 2) return false;
  if (!ensurePeq4SdReady()) return false;

  const char* path = memoryPresetPath(slot);
  if (SD.exists(path)) SD.remove(path);

  File f = SD.open(path, FILE_WRITE);
  if (!f) {
    Serial.print("[PEQ4 LINE MEM] SAVE ERROR ");
    Serial.println(path);
    return false;
  }

  f.println("PEQ4 LINE PRESET");
  f.print("SLOT=M");
  f.println(slot);
  f.println("BAND,FREQ_HZ,Q,GAIN_DB");

  for (int i = 0; i < BAND_COUNT; ++i) {
    f.print(i);
    f.print(',');
    f.print(gFreqHz[i], 1);
    f.print(',');
    f.print(gQ[i], 2);
    f.print(',');
    f.println(gGainDb[i], 1);
  }
  f.close();

  Serial.print("[PEQ4 LINE MEM] SAVE OK M");
  Serial.print(slot);
  Serial.print(" -> ");
  Serial.println(path);
  flashMemoryButton(slot, EQP_RED);
  return true;
}

static bool loadMemoryPreset(int slot)
{
  if (slot < 1 || slot > 2) return false;
  if (!ensurePeq4SdReady()) return false;

  const char* path = memoryPresetPath(slot);
  File f = SD.open(path, FILE_READ);
  if (!f) {
    Serial.print("[PEQ4 LINE MEM] LOAD - brak ");
    Serial.println(path);
    flashMemoryButton(slot, EQP_YELLOW);
    return false;
  }

  float newFreq[BAND_COUNT];
  float newQ[BAND_COUNT];
  float newGain[BAND_COUNT];
  bool got[BAND_COUNT];

  for (int i = 0; i < BAND_COUNT; ++i) {
    newFreq[i] = gFreqHz[i];
    newQ[i] = gQ[i];
    newGain[i] = gGainDb[i];
    got[i] = false;
  }

  int valid = 0;
  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("PEQ4") ||
        line.startsWith("SLOT=") || line.startsWith("BAND,")) continue;

    int p1 = line.indexOf(',');
    int p2 = (p1 >= 0) ? line.indexOf(',', p1 + 1) : -1;
    int p3 = (p2 >= 0) ? line.indexOf(',', p2 + 1) : -1;
    if (p1 <= 0 || p2 <= p1 || p3 <= p2) continue;

    int band = line.substring(0, p1).toInt();
    if (band < 0 || band >= BAND_COUNT) continue;

    newFreq[band] = clampfLocal(line.substring(p1 + 1, p2).toFloat(), FREQ_MIN_HZ, FREQ_MAX_HZ);
    newQ[band] = clampfLocal(line.substring(p2 + 1, p3).toFloat(), Q_MIN, Q_MAX);
    newGain[band] = clampfLocal(line.substring(p3 + 1).toFloat(), GAIN_MIN_DB, GAIN_MAX_DB);
    if (!got[band]) ++valid;
    got[band] = true;
  }
  f.close();

  if (valid == 0) {
    Serial.print("[PEQ4 LINE MEM] LOAD ERROR - bledny/pusty ");
    Serial.println(path);
    flashMemoryButton(slot, EQP_YELLOW);
    return false;
  }

  gEditMode = false;
  for (int i = 0; i < BAND_COUNT; ++i) {
    if (!got[i]) continue;
    gFreqHz[i] = newFreq[i];
    gQ[i] = newQ[i];
    gGainDb[i] = newGain[i];
    sendBand(i);
    delay(5);
  }

  requestEqRedraw(true, true);
  Serial.print("[PEQ4 LINE MEM] LOAD OK M");
  Serial.print(slot);
  Serial.print(" <- ");
  Serial.println(path);
  flashMemoryButton(slot, EQP_GREEN);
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
  redrawTopButtons();
}

static void releaseTouchMemoryPress()
{
  if (!gTouchMemDown) return;

  int slot = gTouchMemSlot;
  bool wasSaved = gTouchMemSaved;

  gTouchMemDown = false;
  gTouchMemSaved = false;
  gTouchMemSlot = 0;
  redrawTopButtons();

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
    redrawTopButtons();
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
      redrawTopButtons();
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
      redrawTopButtons();

      if (!wasSaved && slot >= 1 && slot <= 2) {
        loadMemoryPreset(slot);
      }
    }
  }
}

static void resetGainsToZero()
{
  gEditMode = false;
  for (int i = 0; i < BAND_COUNT; ++i) {
    gGainDb[i] = 0.0f;
    sendBand(i);
  }
  redrawTopButtons();
  requestEqRedraw(true, true);
}

static void setFocus(int newFocus)
{
  if (newFocus < FOCUS_MIXER) newFocus = FOCUS_MIXER;
  if (newFocus > FOCUS_LAST) newFocus = FOCUS_LAST;
  if (newFocus == gFocus) return;

  int old = gFocus;
  gEditMode = false;
  gFocus = newFocus;
  int b = focusBand(gFocus);
  if (b >= 0) gSelectedBand = b;

  bool oldTop = old <= FOCUS_M2;
  bool newTop = gFocus <= FOCUS_M2;
  if (oldTop || newTop) redrawTopButtons();
  if (!oldTop || !newTop) requestEqRedraw(true, true);
}

static int findNearestFocus(Direction dir)
{
  int cx = focusCenterX(gFocus);
  int cy = focusCenterY(gFocus);
  int best = gFocus;
  long bestScore = 2147483647L;

  for (int f = FOCUS_MIXER; f <= FOCUS_LAST; ++f) {
    if (f == gFocus) continue;
    int dx = focusCenterX(f) - cx;
    int dy = focusCenterY(f) - cy;
    bool ok = false;
    if (dir == RIGHT && dx > 0) ok = true;
    if (dir == LEFT  && dx < 0) ok = true;
    if (dir == DOWN  && dy > 0) ok = true;
    if (dir == UP    && dy < 0) ok = true;
    if (!ok) continue;
    long primary = (dir == RIGHT || dir == LEFT) ? labs(dx) : labs(dy);
    long secondary = (dir == RIGHT || dir == LEFT) ? labs(dy) : labs(dx);
    long score = primary * 1000L + secondary;
    if (score < bestScore) { bestScore = score; best = f; }
  }
  return best;
}

static void moveFocusByGeometry(Direction dir) { setFocus(findNearestFocus(dir)); }

static void changePointByJoystick(int idx, Direction dir)
{
  if (idx < 0 || idx >= BAND_COUNT) return;
  bool changed = false;
  bool freqChanged = false;

  if (dir == UP) { gGainDb[idx] = clampfLocal(gGainDb[idx] + 0.5f, GAIN_MIN_DB, GAIN_MAX_DB); changed = true; }
  if (dir == DOWN) { gGainDb[idx] = clampfLocal(gGainDb[idx] - 0.5f, GAIN_MIN_DB, GAIN_MAX_DB); changed = true; }
  if (dir == LEFT || dir == RIGHT) {
    const float step = 1.0293022366f; // 1/24 oktawy
    gFreqHz[idx] = (dir == RIGHT) ? gFreqHz[idx] * step : gFreqHz[idx] / step;
    gFreqHz[idx] = clampfLocal(gFreqHz[idx], FREQ_MIN_HZ, FREQ_MAX_HZ);
    changed = true;
    freqChanged = true;
  }

  if (changed) {
    sendBand(idx);
    requestEqRedraw(freqChanged, true); // joystick jest wolny (120 ms), wiec odswiezamy od razu
  }
}

static void changeQByJoystick(int idx, Direction dir)
{
  if (idx < 0 || idx >= BAND_COUNT) return;
  if (dir != LEFT && dir != RIGHT) return;
  float factor = 1.08f;
  gQ[idx] = (dir == RIGHT) ? gQ[idx] * factor : gQ[idx] / factor;
  gQ[idx] = clampfLocal(gQ[idx], Q_MIN, Q_MAX);
  gQ[idx] = roundf(gQ[idx] * 100.0f) * 0.01f;
  sendBand(idx);
  requestEqRedraw(true, true);
}

static int nearestPointBand(int x, int y)
{
  int best = -1;
  long bestD2 = 999999L;
  for (int i = 0; i < BAND_COUNT; ++i) {
    int dx = x - freqToX(gFreqHz[i]);
    int dy = y - gainToY(gGainDb[i]);
    long d2 = (long)dx * dx + (long)dy * dy;
    if (d2 < bestD2 && d2 <= 40L * 40L) { bestD2 = d2; best = i; }
  }
  return best;
}

static int qBandFromTouch(int x, int y)
{
  for (int i = 0; i < BAND_COUNT; ++i) {
    Rect r = qFocusRect(i);
    if (pointInRect(r, x, y, 8)) return i;
  }
  return -1;
}

static bool interactiveHit(int x, int y)
{
  return nearestPointBand(x, y) >= 0 || qBandFromTouch(x, y) >= 0;
}

static void beginTouchIfNeeded(int x, int y)
{
  if (gTouchMode != TOUCH_NONE) return;

  int qBand = qBandFromTouch(x, y);
  if (qBand >= 0) {
    int oldFocus = gFocus;
    gTouchMode = TOUCH_Q;
    gTouchBand = qBand;
    gSelectedBand = qBand;
    gFocus = FOCUS_Q_FIRST + qBand;
    gEditMode = true;
    if (oldFocus <= FOCUS_M2) redrawTopButtons();
    return;
  }

  int pBand = nearestPointBand(x, y);
  if (pBand >= 0) {
    int oldFocus = gFocus;
    gTouchMode = TOUCH_POINT;
    gTouchBand = pBand;
    gSelectedBand = pBand;
    gFocus = FOCUS_POINT_FIRST + pBand;
    gEditMode = true;
    if (oldFocus <= FOCUS_M2) redrawTopButtons();
  }
}

static void applyTouchDrag(int x, int y)
{
  beginTouchIfNeeded(x, y);
  if (gTouchBand < 0 || gTouchBand >= BAND_COUNT) return;
  int i = gTouchBand;

  if (gTouchMode == TOUCH_POINT) {
    float newFreq = clampfLocal(xToFreq(x), FREQ_MIN_HZ, FREQ_MAX_HZ);
    float newGain = clampfLocal(yToGain(y), GAIN_MIN_DB, GAIN_MAX_DB);

    bool freqChanged = fabsf(newFreq - gFreqHz[i]) > 0.01f;
    bool gainChanged = fabsf(newGain - gGainDb[i]) > 0.001f;
    if (!freqChanged && !gainChanged) return;

    gFreqHz[i] = newFreq;
    gGainDb[i] = newGain;
    dueEsp32LinkQueueLinePeq4Band((uint8_t)i, gFreqHz[i], gQ[i], gGainDb[i]);
    requestEqRedraw(freqChanged, false); // laczymy szybkie probki dotyku do ~30 FPS
  }
  else if (gTouchMode == TOUCH_Q) {
    int center = freqToX(gFreqHz[i]);
    int half = abs(x - center);
    float newQ = halfWidthToQ(half);
    if (fabsf(newQ - gQ[i]) < 0.001f) return;

    gQ[i] = newQ;
    dueEsp32LinkQueueLinePeq4Band((uint8_t)i, gFreqHz[i], gQ[i], gGainDb[i]);
    requestEqRedraw(true, false);
  }
}

static void drawStaticScreen()
{
  fillRectArea(0, 0, SCREEN_W - 1, SCREEN_H - 1, EQP_BLACK);
  drawRectLines(OUTER, EQP_GREY);
  redrawTopButtons();
  redrawEqPanel();
  drawVuStatic(VU_CH, "LINE VU");
  drawVuStatic(VU_SUM, "SUM VU");
  gLastChBarsL = gLastChBarsR = gLastSumBarsL = gLastSumBarsR = -1;
  redrawChVuOnly();
  redrawSumVuOnly();
}

} // namespace


void eq5LineSetPeq4BandFromEsp32(uint8_t band, float freqHz, float q, float db)
{
  if (band >= BAND_COUNT) return;

  gFreqHz[band] = clampfLocal(freqHz, FREQ_MIN_HZ, FREQ_MAX_HZ);
  gQ[band]      = clampfLocal(q, Q_MIN, Q_MAX);
  gGainDb[band] = clampfLocal(db, GAIN_MIN_DB, GAIN_MAX_DB);
}



bool isEQ5LineActive()
{
  for (int i = 0; i < BAND_COUNT; ++i) {
    if (fabsf(gGainDb[i]) > 0.05f) return true;
  }
  return false;
}

void drawEQ5LineScreen()
{
  gFocus = FOCUS_MIXER;
  gEditMode = false;
  gJoyReleased = true;
  gLastMoveMs = 0;
  gSelectedBand = 0;
  gTouchMode = TOUCH_NONE;
  gTouchBand = -1;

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

  gEqFillVisible = true;
  gGraphValid = false;
  gDrawnFocus = FOCUS_MIXER;
  gLastEqInputMs = millis();
  gEqStaticBgReady = false;
  gLastVuRedrawMs = 0;
  gEqRedrawPending = false;
  gEqRedrawNeedsQ = true;
  drawStaticScreen();
}

void updateEQ5LineScreen()
{
  // Gotowego wypelnienia nie usuwamy po dotknieciu dowolnego elementu.
  // Wejscie sluzy tylko do zakonczenia oczekiwania po zmianie parametrow.
  if (!gEqFillVisible && !eqInputIsActive() &&
      millis() - gLastEqInputMs >= EQ_FILL_IDLE_MS) {
    gEqFillVisible = true;
    gEqRedrawPending = true;
  }
  processMemoryButtons();
  flushEqRedraw(false);

  // Podczas przeciagania EQ priorytet ma palec i rysowanie krzywej.
  // VU tylko zapamietuja nowe wartosci i nadrabiaja po puszczeniu palca.
  unsigned long now = millis();
  if (gTouchMode == TOUCH_NONE && (now - gLastVuRedrawMs >= VU_REDRAW_INTERVAL_MS)) {
    redrawChVuOnly();
    redrawSumVuOnly();
    gLastVuRedrawMs = now;
  }
}

void eq5LineSetLineVuFromEsp32(float left01, float right01)
{
  gChVuL = clamp01(left01);
  gChVuR = clamp01(right01);
}

void eq5LineSetSumVuFromEsp32(float left01, float right01)
{
  gSumVuL = clamp01(left01);
  gSumVuR = clamp01(right01);
}

bool eq5LineTouchIsSlider(uint16_t x, uint16_t y)
{
  if (currentScreen != SCREEN_EQ5_LINE) return false;
  return interactiveHit((int)x, (int)y);
}

void handleEQ5LineSliderTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != SCREEN_EQ5_LINE) return;
  applyTouchDrag((int)x, (int)y);
}

void handleEQ5LineTouchRelease()
{
  dueEsp32LinkFlushEqDrag();
  if (currentScreen != SCREEN_EQ5_LINE) return;

  if (gTouchMemDown) {
    releaseTouchMemoryPress();
    return;
  }

  gTouchMode = TOUCH_NONE;
  gTouchBand = -1;
  if (gEditMode) { gEditMode = false; requestEqRedraw(true, true); }
}

void handleEQ5LineTouchDown(uint16_t x, uint16_t y)
{
  if (currentScreen != SCREEN_EQ5_LINE) return;

  if (pointInRect(BTN_MIXER, x, y, 0)) {
    if (gFocus == FOCUS_MIXER) setScreen(MIXER); else setFocus(FOCUS_MIXER);
    return;
  }
  if (pointInRect(BTN_RESET, x, y, 0)) {
    if (gFocus == FOCUS_RESET) resetGainsToZero(); else setFocus(FOCUS_RESET);
    return;
  }
  if (pointInRect(BTN_M1, x, y, 0)) {
    setFocus(FOCUS_M1);
    startTouchMemoryPress(1);
    return;
  }
  if (pointInRect(BTN_M2, x, y, 0)) {
    setFocus(FOCUS_M2);
    startTouchMemoryPress(2);
    return;
  }
}

void handleEQ5LineScreen()
{
  Direction dir = readJoystick();
  if (dir == NONE) { gJoyReleased = true; return; }
  if (!gJoyReleased) return;

  unsigned long nowMs = millis();
  if (nowMs - gLastMoveMs < 120) return;
  gLastMoveMs = nowMs;
  gJoyReleased = false;

  if (gEditMode) {
    int b = focusBand(gFocus);
    if (isPointFocus(gFocus)) {
      if (dir == PRESS) { gEditMode = false; requestEqRedraw(isQFocus(gFocus), true); return; }
      changePointByJoystick(b, dir);
      return;
    }
    if (isQFocus(gFocus)) {
      if (dir == PRESS) { gEditMode = false; requestEqRedraw(isQFocus(gFocus), true); return; }
      if (dir == LEFT || dir == RIGHT) { changeQByJoystick(b, dir); return; }
      return;
    }
    gEditMode = false;
  }

  if (dir == LEFT || dir == RIGHT || dir == UP || dir == DOWN) {
    moveFocusByGeometry(dir);
    return;
  }

  if (dir == PRESS) {
    if (gFocus == FOCUS_MIXER) { setScreen(MIXER); return; }
    if (gFocus == FOCUS_RESET) { resetGainsToZero(); return; }
    // M1/M2 sa obslugiwane przez processMemoryButtons():
    // krotki SW = LOAD, SW >= 2 s = SAVE.
    if (gFocus == FOCUS_M1 || gFocus == FOCUS_M2) return;
    if (isPointFocus(gFocus) || isQFocus(gFocus)) {
      gEditMode = true;
      int b = focusBand(gFocus);
      if (b >= 0) gSelectedBand = b;
      requestEqRedraw(isQFocus(gFocus), true);
      return;
    }
  }
}
