#include "touch_gt9271.h"
/* -------------------------------------------------
 * screen_mikser.cpp – Mixer
 *
 * Uporządkowana wersja:
 * - osobne sekcje geometrii
 * - osobne funkcje rysujące Bluetooth i SUMA
 * - jedno miejsce definiowania aktywnych elementów focusu
 * - odświeżanie tylko potrzebnych obszarów
 * ------------------------------------------------- */
#include <Arduino.h>
#include <LCD.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

#ifndef M_PI
  #define M_PI 3.14159265358979323846
#endif

#include "screen_mikser.h"
#include "screens.h"
#include "limiter_hold.h"
#include "mixer_focus_manager.h"
#include "joystick.h"
#include "due_esp32_link.h"
#include "screen_eq6_mic.h"
#include "screen_eq5_bt.h"
#include "screen_eq5_line.h"
#include "screen_eq20.h"

extern ER5517Basic ER5517;

#define Black       0x0000
#define White       0xFFFF
#define Red         0xF800
#define Green       0x07E0
#define Blue        0x041F
#define Yellow      0xFFE0
#define Gray        0x8410
#define Ecru        0xFF9C
#define LimiterOnColor 0xE4FE  // RGB 228,156,243 (#E49CF3)
#define LimiterOffColor 0xFFE6  // RGB 252,252,153 (#FCFC99)
#define Seledyn     0x7D7C
#define PreEq20Color  0x0F1F  // RGB 9,225,251 (#09E1FB)
#define PostEq20Color 0x77C5  // RGB 117,248,45 (#75F82D)

namespace {

struct Rect {
  int x;
  int y;
  int w;
  int h;
};

struct MixerLevels {
  float fader[5];
  float vuL[5];
  float vuR[5];
};

static inline int rectRight(const Rect& r)  { return r.x + r.w; }
static inline int rectBottom(const Rect& r) { return r.y + r.h; }
static inline float clamp01(float v)        { return (v < 0.0f) ? 0.0f : (v > 1.0f ? 1.0f : v); }
static inline int iMax(int a, int b)        { return (a > b) ? a : b; }

// ===== Kolory / limity =====
static const float MASTER_DB_MIN     = -40.0f;
static const float MASTER_DB_MAX     =  12.0f;

static const float MIC_GAIN_DB_MIN   = -20.0f;
static const float MIC_GAIN_DB_MAX   =  40.0f;
static const float BT_GAIN_DB_MIN    = -20.0f;
static const float BT_GAIN_DB_MAX    =  30.0f;
static const float LINE_GAIN_DB_MIN  = -20.0f;
static const float LINE_GAIN_DB_MAX  =  30.0f;

static const float LINE_FADER_DB_MIN = -40.0f;
static const float LINE_FADER_DB_MAX =  12.0f;

// ===== Geometria główna =====
static const int SCREEN_W  = 1024;
static const int SCREEN_H  = 600;
static const int PX_25MM   = 130;
static const int MARGIN    = 12;
static const int INSET     = 8;
static const int BT_LINE_FADER_TOP_TRIM_PX    = 16;  // ok. 3 mm
static const int BT_LINE_FADER_BOTTOM_TRIM_PX = 5;   // ok. 1 mm

static const Rect OUTER = { MARGIN, MARGIN, SCREEN_W - 2 * MARGIN, SCREEN_H - 2 * MARGIN };
static const Rect INNER = { OUTER.x + INSET, OUTER.y + INSET, OUTER.w - 2 * INSET, OUTER.h - 2 * INSET };

static const int BTN_W      = 42;
static const int BTN_GAP_L  = 18;
static const int BTN_GAP_R  = 18;
static const int BTN_STRIP  = BTN_GAP_L + BTN_W + BTN_GAP_R;

static const int PANEL_W = (INNER.w - BTN_STRIP) / 2;
static const Rect LEFT_PANEL  = { INNER.x, INNER.y, PANEL_W, INNER.h };
static const Rect RIGHT_PANEL = { INNER.x + PANEL_W + BTN_STRIP, INNER.y, PANEL_W, INNER.h };

static const int LEFT_COL_W  = LEFT_PANEL.w / 3;
static const int LEFT_COL1_X = LEFT_PANEL.x;
static const int LEFT_COL2_X = LEFT_PANEL.x + LEFT_COL_W;
static const int LEFT_COL3_X = LEFT_PANEL.x + 2 * LEFT_COL_W;

static const int BTN_H       = 120;
static const int BTN_GAP_V   = 24;
static const int BTN_SLOT_COUNT = 3;  // srodkowy slot pozostaje pusty
static const int BTN_TOTAL_H = BTN_SLOT_COUNT * BTN_H + (BTN_SLOT_COUNT - 1) * BTN_GAP_V;
static const int BTN_X       = LEFT_PANEL.x + LEFT_PANEL.w + BTN_GAP_L;
static const int BTN_TOP     = INNER.y + (INNER.h - BTN_TOTAL_H) / 2;

static const Rect BTN_SETTING = { BTN_X, BTN_TOP, BTN_W, BTN_H };
// Zachowujemy dotychczasowe polozenie SETING i TUNING.
static const Rect BTN_TUNING  = { BTN_X, BTN_TOP + 2 * (BTN_H + BTN_GAP_V), BTN_W, BTN_H };

static const int RIGHT_COL_GAP = 12;
static const int RIGHT_COL_W   = (RIGHT_PANEL.w - RIGHT_COL_GAP) / 2;
static const Rect RIGHT_LEFT_COL  = { RIGHT_PANEL.x, RIGHT_PANEL.y, RIGHT_COL_W, RIGHT_PANEL.h };
static const Rect RIGHT_RIGHT_COL = { RIGHT_PANEL.x + RIGHT_COL_W + RIGHT_COL_GAP, RIGHT_PANEL.y, RIGHT_COL_W, RIGHT_PANEL.h };

static const Rect SUB_BASS_PANEL = { RIGHT_LEFT_COL.x, RIGHT_LEFT_COL.y, RIGHT_LEFT_COL.w, PX_25MM };
static const Rect AUX_PANEL      = { RIGHT_LEFT_COL.x, RIGHT_LEFT_COL.y + PX_25MM + 12, RIGHT_LEFT_COL.w, RIGHT_LEFT_COL.h - PX_25MM - 12 };
static const Rect SUM_PANEL      = { RIGHT_RIGHT_COL.x, RIGHT_RIGHT_COL.y, RIGHT_RIGHT_COL.w, RIGHT_RIGHT_COL.h };

// Pozycje przyciskow w grupie SUMA.
// Limiter i Equalizer 20 ON/OFF zostaja w starych miejscach,
// Equalizer 20 oraz VU sa rownomiernie rozsuniete pomiedzy nimi.
static const int SUM_BTN_LIMITER_Y = SUM_PANEL.y + 14;
static const int SUM_BTN_EQ20_Y    = SUM_PANEL.y + 61;
static const int SUM_BTN_VU_Y      = SUM_PANEL.y + 109;
static const int SUM_BTN_PREPOST_Y = SUM_PANEL.y + 156;

// ===== Kanały =====
static const int CH_STRIP_COUNT = 5;
static const int CH_MIC         = 0;
static const int CH_BLUETOOTH   = 1;
static const int CH_LINE        = 2;
static const int CH_AUX         = 3;
static const int CH_SUM         = 4;

// ===== Focus =====
static const int MIX_FOCUS_SETTING    = 0;
static const int MIX_FOCUS_TUNING     = 1;
static const int MIX_FOCUS_MIC_GAIN   = 2;
static const int MIX_FOCUS_MIC_FADER  = 3;
static const int MIX_FOCUS_BT_GAIN    = 4;
static const int MIX_FOCUS_BT_FADER   = 5;
static const int MIX_FOCUS_LINE_GAIN  = 6;
static const int MIX_FOCUS_LINE_FADER = 7;
static const int MIX_FOCUS_AUX_FADER  = 8;
static const int MIX_FOCUS_SUM        = 9;
static const int MIX_FOCUS_MIC_LIMITER  = 10;
static const int MIX_FOCUS_BT_LIMITER   = 11;
static const int MIX_FOCUS_LINE_LIMITER = 12;
static const int MIX_FOCUS_SUM_LIMITER  = 13;
static const int MIX_FOCUS_MIC_EQ       = 14;
static const int MIX_FOCUS_BT_EQ        = 15;
static const int MIX_FOCUS_LINE_EQ      = 16;
static const int MIX_FOCUS_MIC_DOUBLER  = 17;
static const int MIX_FOCUS_MIC_SWITCH   = 18;
static const int MIX_FOCUS_BT_SWITCH    = 19;
static const int MIX_FOCUS_LINE_SWITCH  = 20;
static const int MIX_FOCUS_AUX_SWITCH   = 21;
static const int MIX_FOCUS_SUM_SWITCH   = 22;
static const int MIX_FOCUS_SUM_VU       = 23;
static const int MIX_FOCUS_AUX_PREPOST  = 24;
static const int MIX_FOCUS_SUM_PREPOST  = 25;
static const int MIX_FOCUS_SUM_EQ20     = 26;
static const int MIX_FOCUS_SUB_BASS_HZ  = 27;
static const int MIX_FOCUS_SUB_BASS_DB  = 28;

static const int MIX_FOCUS_LINE_SOURCE = 29;
static MixerFocusElement mixerElements[30];
static const int mixerElementCount = 30;
static uint32_t gMixerDirty = 0;
static bool gMixerFocusDirty = false;
static int gPaintedFocus = -1;
static uint8_t gMixerClipDirty = 0;
static bool gMixerVuDirty[CH_STRIP_COUNT] = {};
static bool gPopupValueDirty = false;
static int gLimiterPaintedBars = -1;
static void paintLineButtonRow();
static void requestMixerElement(int idx) {
  if (currentScreen != MIXER || idx < 0 || idx >= mixerElementCount) return;
  if (idx == MIX_FOCUS_LINE_SOURCE) idx = MIX_FOCUS_LINE_SWITCH;
  gMixerDirty |= (uint32_t(1) << idx);
}
static void requestMixerClip(int ch) {
  if (currentScreen == MIXER) gMixerClipDirty |= uint8_t(1u << ch);
}

// Zapamiętany focus ekranu Mikser.
// Po starcie programu domyślnie SETING, a po powrocie z innych ekranów
// wracamy na ostatni aktywny element.
static int gLastMixerFocusIndex = MIX_FOCUS_SETTING;

// A/D occupies the right end of the old LINE switch row.
static Rect lineSwitchRect() {
  const int x=LEFT_PANEL.x+CH_LINE*LEFT_COL_W+15;
  return {x,rectBottom(LEFT_PANEL)-42,LEFT_COL_W-78,30};
}
static Rect lineSourceRect() {
  const Rect a=lineSwitchRect();
  return {a.x+a.w+8,a.y,40,30};
}
static bool gLineSourceDigital=false,gLineSourceKnown=false,gLineSourcePending=false;
static bool gLineSourceWanted=false,gLineSourceDirty=false;
static bool gLineGainDirty=false;
// Timeout counts unanswered queries, not time spent outside the MIXER GUI.
static uint32_t gLineSourceSent=0,gLineSourcePoll=0,gLineSourceCheckSince=0;
static bool gLineSourceChecking=false;
static void redrawLineSourceButton();
static void redrawLineButtonRow();
static bool redrawLineSourceBackground();
static int gLinePaintedBackground=-1;
static void serviceLineSource();
static void toggleLineSource();

// ===== Stan =====
static MixerLevels gLevels = {
  {0,0,0,0,0},
  {0,0,0,0,0},
  {0,0,0,0,0}
};

static float gLastSumRmsRaw    = 0.0f;
static float gLastSumPeakRaw   = 0.0f;
static float gSumLimiterVu01 = 0.0f;

// aktualny poziom wyświetlany na VU SUMY
static float gSumVuDisplay = 0.0f;

static float sumRawTo01(float raw)
{
  if (raw < 0.0f) raw = -raw;

  const float rawFloor = 0.00120f;
  const float rawTop   = 0.00320f;

  if (raw <= rawFloor) return 0.0f;
  if (raw >= rawTop)   return 1.0f;

  float v = (raw - rawFloor) / (rawTop - rawFloor);
  v = v * v;

  if (v < 0.0f) v = 0.0f;
  if (v > 1.0f) v = 1.0f;
  return v;
}

static float gMasterDb = -40.0f;
static bool  gMasterEditMode = false;
static bool gNavJoystickReleased = true;
static unsigned long gLastNavMoveMs = 0;

static float gMicGainDb = 12.0f;
static bool  gMicGainEditMode = false;
static bool  gMicSignalReadbackIsOne = true;   // 1 = obecny kolor, 0 = zielony
static bool  gMicClipActive = false;           

static float gMicFaderDb = -40.0f;
static bool  gMicFaderEditMode = false;

static float gBluetoothDb = 12.0f;
static bool  gBluetoothEditMode = false;
static bool  gBluetoothClipActive = false;

static float gBluetoothFaderDb = -40.0f;
static bool  gBluetoothFaderEditMode = false;
static bool  gBluetoothSignalReadbackIsOne = true;   // 1 = obecny kolor, 0 = zielony

// Gain_2 LINE stereo (aktualny adres ADAU 0x005C); wartosc aktywnego zrodla AN/DI
static float gLineGainDb = 12.0f;
static bool  gLineGainEditMode = false;
static bool  gLineSignalReadbackIsOne = true;   // 1 = obecny kolor, 0 = zielony
static bool  gLineClipActive = false;

// Suwak kanału Line stereo (Multiple 1_6)
static float gLineFaderDb = -40.0f;
static bool  gLineFaderEditMode = false;

// Suwak kanału Aux XLR (SUMA_2)
static float gAuxFaderDb = -40.0f;
static bool  gAuxFaderEditMode = false;

static bool gMicSwitchOn = false;
static bool gBluetoothSwitchOn = false;
static bool gLineSwitchOn = false;
static bool gAuxSwitchOn = false;
static bool gSumSwitchOn = false;

static bool gMicLimiterOn = true;
static bool gBluetoothLimiterOn = true;
static bool gLineLimiterOn = true;
static bool gSumLimiterOn = true;
static bool gMicDoublerOn = false;
static float gMicDoublerStrengthDb = -36.0f; // zgodnie z Gain_6 w SigmaStudio/ESP32
static bool  gMicDoublerEditMode = false;
static bool gAuxEq20Off = false;    // false = Equalizer 20 ON, true = Equalizer 20 OFF
static bool gSumEq20Off = false;    // false = Equalizer 20 ON, true = Equalizer 20 OFF

// Sub Bass - blok SigmaStudio Mid Filter1_23.
// Dwie regulacje: czestotliwosc Hz oraz poziom dB.
static const float SUB_BASS_FREQ_MIN_HZ = 40.0f;
static const float SUB_BASS_FREQ_MAX_HZ = 160.0f;
static const float SUB_BASS_DB_MIN      = -12.0f;
static const float SUB_BASS_DB_MAX      =  12.0f;
static float gSubBassFreqHz = 80.0f;
static float gSubBassDb     = 0.0f;
static bool  gSubBassFreqEditMode = false;
static bool  gSubBassDbEditMode   = false;

// ===== Prototypy =====
static void redrawMixerFocusElement(int idx);
static void redrawMicGainArea();
static void redrawMicClipOnly();
static void redrawMicFaderArea();

static void redrawBluetoothGainArea();
static void redrawBluetoothClipOnly();
static void redrawBluetoothFaderArea();
static void redrawLineGainArea();
static void redrawLineClipOnly();
static void redrawLineFaderArea();
static void redrawSumArea();
static void redrawSumVuOnly();
static void redrawAuxFaderArea();
static void redrawSumFaderArea();
static void redrawAuxVuOnly();
static void drawAuxPanel();
static void redrawSubBassHzOnly();
static void redrawSubBassDbOnly();
static void redrawMicLimiterButton();
static void redrawBluetoothLimiterButton();
static void redrawLineLimiterButton();
static void redrawSumLimiterButton();
static void redrawSumVuButton();
static void redrawMicEqButton();
static void redrawBluetoothEqButton();
static void redrawLineEqButton();
static void redrawMicSwitchButton();
static void drawMicDoublerPopup();
static void enterMicDoublerEditMode();
static void leaveMicDoublerEditMode();
static void redrawBluetoothSwitchButton();
static void redrawLineSwitchButton();
static void redrawAuxSwitchButton();
static void redrawSumSwitchButton();
static void enterSubBassFreqEditMode();
static void leaveSubBassFreqEditMode();
static void enterSubBassDbEditMode();
static void leaveSubBassDbEditMode();

static Rect getSumFaderFocusRect();
static Rect getSumVuRect();

static void redrawMicGainArea() { requestMixerElement(MIX_FOCUS_MIC_GAIN); }
static void redrawBluetoothGainArea() { requestMixerElement(MIX_FOCUS_BT_GAIN); }
static void redrawLineGainArea() { requestMixerElement(MIX_FOCUS_LINE_GAIN); }
static void redrawMicFaderArea() { requestMixerElement(MIX_FOCUS_MIC_FADER); }
static void redrawBluetoothFaderArea() { requestMixerElement(MIX_FOCUS_BT_FADER); }
static void redrawLineFaderArea() { requestMixerElement(MIX_FOCUS_LINE_FADER); }
static void redrawAuxFaderArea() { requestMixerElement(MIX_FOCUS_AUX_FADER); }
static void redrawSumFaderArea() { requestMixerElement(MIX_FOCUS_SUM); }
static void redrawSubBassHzOnly() { requestMixerElement(MIX_FOCUS_SUB_BASS_HZ); }
static void redrawSubBassDbOnly() { requestMixerElement(MIX_FOCUS_SUB_BASS_DB); }
static void redrawMicLimiterButton() { requestMixerElement(MIX_FOCUS_MIC_LIMITER); }
static void redrawBluetoothLimiterButton() { requestMixerElement(MIX_FOCUS_BT_LIMITER); }
static void redrawLineLimiterButton() { requestMixerElement(MIX_FOCUS_LINE_LIMITER); }
static void redrawSumLimiterButton() { requestMixerElement(MIX_FOCUS_SUM_LIMITER); }
static void redrawMicEqButton() { requestMixerElement(MIX_FOCUS_MIC_EQ); }
static void redrawBluetoothEqButton() { requestMixerElement(MIX_FOCUS_BT_EQ); }
static void redrawLineEqButton() { requestMixerElement(MIX_FOCUS_LINE_EQ); }
static void redrawSumEq20Button() { requestMixerElement(MIX_FOCUS_SUM_EQ20); }
static void redrawMicDoublerButton() { requestMixerElement(MIX_FOCUS_MIC_DOUBLER); }
static void redrawSumVuButton() { requestMixerElement(MIX_FOCUS_SUM_VU); }
static void redrawAuxPrePostEq20Button() { requestMixerElement(MIX_FOCUS_AUX_PREPOST); }
static void redrawSumPrePostEq20Button() { requestMixerElement(MIX_FOCUS_SUM_PREPOST); }
static void redrawMicSwitchButton() { requestMixerElement(MIX_FOCUS_MIC_SWITCH); }
static void redrawBluetoothSwitchButton() { requestMixerElement(MIX_FOCUS_BT_SWITCH); }
static void redrawAuxSwitchButton() { requestMixerElement(MIX_FOCUS_AUX_SWITCH); }
static void redrawSumSwitchButton() { requestMixerElement(MIX_FOCUS_SUM_SWITCH); }
static void redrawLineButtonRow() { requestMixerElement(MIX_FOCUS_LINE_SWITCH); }

// ===== Niskopoziomowe rysowanie =====
static void drawRect(int x1, int y1, int x2, int y2)
{
  ER5517.Foreground_color_65k(White);
  ER5517.Line_Start_XY(x1, y1); ER5517.Line_End_XY(x2, y1); ER5517.Start_Line();
  ER5517.Line_Start_XY(x2, y1); ER5517.Line_End_XY(x2, y2); ER5517.Start_Line();
  ER5517.Line_Start_XY(x2, y2); ER5517.Line_End_XY(x1, y2); ER5517.Start_Line();
  ER5517.Line_Start_XY(x1, y2); ER5517.Line_End_XY(x1, y1); ER5517.Start_Line();
}

static void drawRect(const Rect& r)
{
  drawRect(r.x, r.y, rectRight(r), rectBottom(r));
}

// Dark green RGB565 background, only for the confirmed digital LINE source.
static uint16_t lineBackground() {
  return (gLineSourceKnown && gLineSourceDigital)?0x0183:Black;
}
static uint16_t backgroundAt(int x,int y,uint16_t color) {
  const int left=LEFT_PANEL.x+CH_LINE*LEFT_COL_W;
  if(color==Black && currentScreen==MIXER &&
     x>left && x<left+LEFT_COL_W && y>LEFT_PANEL.y && y<rectBottom(LEFT_PANEL))
    return lineBackground();
  return color;
}

static void fillRect(int x1, int y1, int x2, int y2, uint16_t color)
{
  if (color != Black || lineBackground() == Black || currentScreen != MIXER) {
    ER5517.DrawSquare_Fill(x1,y1,x2,y2,color);
    return;
  }
  const int left=LEFT_PANEL.x+CH_LINE*LEFT_COL_W;
  const int a=iMax(x1,left+1), b=(x2<left+LEFT_COL_W-1?x2:left+LEFT_COL_W-1);
  const int c=iMax(y1,LEFT_PANEL.y+1), d=(y2<rectBottom(LEFT_PANEL)-1?y2:rectBottom(LEFT_PANEL)-1);
  if (a>b || c>d) { ER5517.DrawSquare_Fill(x1,y1,x2,y2,Black); return; }
  if (y1<c) ER5517.DrawSquare_Fill(x1,y1,x2,c-1,Black);
  if (d<y2) ER5517.DrawSquare_Fill(x1,d+1,x2,y2,Black);
  if (x1<a) ER5517.DrawSquare_Fill(x1,c,a-1,d,Black);
  if (b<x2) ER5517.DrawSquare_Fill(b+1,c,x2,d,Black);
  ER5517.DrawSquare_Fill(a,c,b,d,lineBackground());
}

static void fillRect(const Rect& r, uint16_t color)
{
  fillRect(r.x, r.y, rectRight(r), rectBottom(r), color);
}


// ===== Globalne sterowanie wygladem czcionek dla ekranu miksera =====
enum MixerFontWeight {
  MIXER_FONT_NORMAL = 0,
  MIXER_FONT_MEDIUM = 1,
  MIXER_FONT_BOLD   = 2
};

static const MixerFontWeight MIXER_FONT_DEFAULT_WEIGHT = MIXER_FONT_NORMAL;
static const MixerFontWeight MIXER_FONT_ACTIVE_BUTTON_WEIGHT = MIXER_FONT_BOLD;

static void drawMixerText(int x, int y, const char* text,
                          uint16_t fg, uint16_t bg,
                          MixerFontWeight weight = MIXER_FONT_DEFAULT_WEIGHT,
                          bool usePanelBackground = true)
{
  ER5517.Foreground_color_65k(fg);
  ER5517.Background_color_65k(usePanelBackground ? backgroundAt(x,y,bg) : bg);

  ER5517.Goto_Text_XY(x, y);
  ER5517.Show_String((char*)text);

  if (weight >= MIXER_FONT_MEDIUM) {
    ER5517.Goto_Text_XY(x + 1, y);
    ER5517.Show_String((char*)text);
  }

  if (weight >= MIXER_FONT_BOLD) {
    ER5517.Goto_Text_XY(x, y + 1);
    ER5517.Show_String((char*)text);
    ER5517.Goto_Text_XY(x + 1, y + 1);
    ER5517.Show_String((char*)text);
  }
}

static void drawTextCentered(int x, int y, int w, const char* text, uint16_t fg = White, uint16_t bg = Black)
{
  int len = (int)strlen(text);
  int tx = x + (w - 8 * len) / 2;
  if (tx < x + 2) tx = x + 2;

  drawMixerText(tx, y, text, fg, bg, MIXER_FONT_DEFAULT_WEIGHT);
}

static void drawBlueValueText(int x, int y, const char* text)
{
  drawMixerText(x, y, text, Blue, Black, MIXER_FONT_DEFAULT_WEIGHT);
}

static void drawFocusBorder(int x, int y, int w, int h, uint16_t color)
{
  ER5517.Foreground_color_65k(color);
  ER5517.Line_Start_XY(x - 2,     y - 2);     ER5517.Line_End_XY(x + w + 2, y - 2);     ER5517.Start_Line();
  ER5517.Line_Start_XY(x + w + 2, y - 2);     ER5517.Line_End_XY(x + w + 2, y + h + 2); ER5517.Start_Line();
  ER5517.Line_Start_XY(x + w + 2, y + h + 2); ER5517.Line_End_XY(x - 2,     y + h + 2); ER5517.Start_Line();
  ER5517.Line_Start_XY(x - 2,     y + h + 2); ER5517.Line_End_XY(x - 2,     y - 2);     ER5517.Start_Line();
}

static void drawFocusBorder(const Rect& r, uint16_t color)
{
  drawFocusBorder(r.x, r.y, r.w, r.h, color);
}

static void drawVerticalButton(const Rect& r, const char* label, bool pressed)
{
  fillRect(r.x, r.y, rectRight(r) - 1, rectBottom(r) - 1, pressed ? White : Black);
  drawRect(r);

  const int lineH = 18;   // mniejsze litery/odstep dla SETING, EQ20, TUNING
  int textCount = (int)strlen(label);
  int totalH = textCount * lineH;
  int startY = r.y + (r.h - totalH) / 2 + 2;

  for (int i = 0; i < textCount; ++i) {
    char c[2] = { label[i], 0 };
    drawMixerText(r.x + (r.w / 2 - 6), startY + i * lineH, c,
                  pressed ? Black : White,
                  pressed ? White : Black,
                  pressed ? MIXER_FONT_ACTIVE_BUTTON_WEIGHT : MIXER_FONT_DEFAULT_WEIGHT);
  }
}

static void drawSquareButton(int x, int y, int w, int h, const char* label, bool pressed, uint16_t activeBg = White)
{
  fillRect(x, y, x + w - 1, y + h - 1, pressed ? activeBg : Black);
  drawRect(x, y, x + w, y + h);

  int len = (int)strlen(label);
  int tx = x + (w - 8 * len) / 2;
  if (tx < x + 4) tx = x + 4;

  int ty = y + (h - 16) / 2;
  drawMixerText(tx, ty, label,
                pressed ? Black : White,
                pressed ? activeBg : Black,
                pressed ? MIXER_FONT_ACTIVE_BUTTON_WEIGHT : MIXER_FONT_DEFAULT_WEIGHT);
}


// Osobna funkcja tylko dla przyciskow Limiter.
// Nie zmieniamy drawSquareButton(), bo uzywaja go tez przyciski EQ.
// Dla EQ kolor seledynowy ma sie pojawiac tylko wtedy, gdy EQ jest zmienione.
// Limiter ma miec osobny kolor zarowno dla ON, jak i dla OFF.
static void drawLimiterButton(int x, int y, int w, int h, const char* label, bool limiterOn)
{
  uint16_t bg = limiterOn ? LimiterOnColor : LimiterOffColor;

  fillRect(x, y, x + w - 1, y + h - 1, bg);
  drawRect(x, y, x + w, y + h);

  int len = (int)strlen(label);
  int tx = x + (w - 8 * len) / 2;
  if (tx < x + 4) tx = x + 4;

  int ty = y + (h - 16) / 2;
  drawMixerText(tx, ty, label,
                Black,
                bg,
                limiterOn ? MIXER_FONT_ACTIVE_BUTTON_WEIGHT : MIXER_FONT_DEFAULT_WEIGHT);
}

static void drawPrePostEq20Button(int x, int y, int w, int h, const char* label, uint16_t bg)
{
  fillRect(x, y, x + w - 1, y + h - 1, bg);
  drawRect(x, y, x + w, y + h);

  int len = (int)strlen(label);
  int tx = x + (w - 8 * len) / 2;
  if (tx < x + 4) tx = x + 4;

  int ty = y + (h - 16) / 2;

  uint16_t textColor = (bg == Black) ? White : Black;

  drawMixerText(tx, ty, label, textColor, bg, MIXER_FONT_ACTIVE_BUTTON_WEIGHT);
}

static void fillCircle(int cx, int cy, int r, uint16_t color)
{
  ER5517.Foreground_color_65k(backgroundAt(cx,cy,color));
  for (int dy = -r; dy <= r; ++dy) {
    int dx = (int)round(sqrt((double)r * r - (double)dy * dy));
    ER5517.Line_Start_XY(cx - dx, cy + dy);
    ER5517.Line_End_XY  (cx + dx, cy + dy);
    ER5517.Start_Line();
  }
}

static void drawArcBandSolid(int cx, int cy, int rIn, int rOut, double a0, double a1, uint16_t color)
{
  if (a1 < a0) {
    double t = a0;
    a0 = a1;
    a1 = t;
  }

  const double step1 = M_PI / 180.0 * 0.35;
  const double step2 = M_PI / 180.0 * 0.18;

  // Merge the two original angle streams. Equal raster endpoints produce
  // the exact same pixels, so do not send the same line twice to LT7683.
  // The angle grid and the shape/colour remain unchanged.
  double aFirst=a0, aSecond=a0+step2;
  int lastX1=0,lastY1=0,lastX2=0,lastY2=0;
  bool haveLast=false;
  ER5517.Foreground_color_65k(color);
  while (aFirst<=a1 || aSecond<=a1) {
    double a;
    if (aFirst<=aSecond) {a=aFirst; aFirst+=step1;}
    else {a=aSecond; aSecond+=step1;}
    const int x1=cx+(int)round(rIn*cos(a));
    const int y1=cy+(int)round(rIn*sin(a));
    const int x2=cx+(int)round(rOut*cos(a));
    const int y2=cy+(int)round(rOut*sin(a));
    if (haveLast && x1==lastX1 && y1==lastY1 && x2==lastX2 && y2==lastY2) continue;
    ER5517.Line_Start_XY(x1,y1); ER5517.Line_End_XY(x2,y2); ER5517.Start_Line();
    lastX1=x1; lastY1=y1; lastX2=x2; lastY2=y2; haveLast=true;
  }
}

static bool pointInRect(const Rect& r, uint16_t x, uint16_t y)
{
  return x >= r.x && x <= rectRight(r) &&
         y >= r.y && y <= rectBottom(r);
}

static void drawRingKnobLabeled(int cx, int cy, int r, int thick,
                                float value01, const char* centerValue, const char* bottomLabel,
                                uint16_t ringColor = White)
{
  const double aMin = -140.0 * M_PI / 180.0;
  const double aMax =  140.0 * M_PI / 180.0;
  const double rot  =  -90.0 * M_PI / 180.0;

  const int rOut = r;
  const int rIn  = r - thick;

  ER5517.Foreground_color_65k(ringColor);
  for (double a = aMin; a <= aMax; a += M_PI / 180.0 * 4.0) {
    double ar = a + rot;
    int x1 = cx + (int)round(rIn  * cos(ar));
    int y1 = cy + (int)round(rIn  * sin(ar));
    int x2 = cx + (int)round(rOut * cos(ar));
    int y2 = cy + (int)round(rOut * sin(ar));
    ER5517.Line_Start_XY(x1, y1); ER5517.Line_End_XY(x2, y2); ER5517.Start_Line();
  }

  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  double aVal = aMin + (aMax - aMin) * value01;
  drawArcBandSolid(cx, cy, rIn, rOut, aMin + rot, aVal + rot, ringColor);
  fillCircle(cx, cy, rIn - 1, Black);

  double aMark = aVal + rot;
  int xk1 = cx + (int)round((rIn - 10) * cos(aMark));
  int yk1 = cy + (int)round((rIn - 10) * sin(aMark));
  int xk2 = cx + (int)round((rIn -  2) * cos(aMark));
  int yk2 = cy + (int)round((rIn -  2) * sin(aMark));

  ER5517.Foreground_color_65k(ringColor);
  ER5517.Line_Start_XY(xk1, yk1);
  ER5517.Line_End_XY  (xk2, yk2);
  ER5517.Start_Line();

  if (centerValue && centerValue[0]) drawTextCentered(cx - r, cy - 8, 2 * r, centerValue, Blue, Black);
  if (bottomLabel && bottomLabel[0]) drawTextCentered(cx - r, cy + r + 10, 2 * r, bottomLabel, White, Black);
}

static void drawSmallClipDot(int cx, int cy, bool active)
{
  fillCircle(cx, cy, 8, active ? Red : Black);

  fillCircle(cx, cy - 8, 1, White);
  fillCircle(cx + 6, cy - 6, 1, White);
  fillCircle(cx + 8, cy, 1, White);
  fillCircle(cx + 6, cy + 6, 1, White);
  fillCircle(cx, cy + 8, 1, White);
  fillCircle(cx - 6, cy + 6, 1, White);
  fillCircle(cx - 8, cy, 1, White);
  fillCircle(cx - 6, cy - 6, 1, White);

  ER5517.Foreground_color_65k(White);
  ER5517.Background_color_65k(backgroundAt(cx-16,cy+14,Black));
  ER5517.Goto_Text_XY(cx - 16, cy + 14);
  ER5517.Show_String((char*)"Clip");
}

static void drawSmallClipDot(int cx, int cy)
{
  drawSmallClipDot(cx, cy, false);
}

// ===== Skale =====
static float clampMasterDb(float db)
{
  if (db < MASTER_DB_MIN) return MASTER_DB_MIN;
  if (db > MASTER_DB_MAX) return MASTER_DB_MAX;
  return db;
}

static float masterDbTo01(float db)
{
  db = clampMasterDb(db);
  return (db - MASTER_DB_MIN) / (MASTER_DB_MAX - MASTER_DB_MIN);
}

static float clampMicGainDb(float db)
{
  if (db < MIC_GAIN_DB_MIN) return MIC_GAIN_DB_MIN;
  if (db > MIC_GAIN_DB_MAX) return MIC_GAIN_DB_MAX;
  return db;
}

static float micGainDbTo01(float db)
{
  db = clampMicGainDb(db);
  return (db - MIC_GAIN_DB_MIN) / (MIC_GAIN_DB_MAX - MIC_GAIN_DB_MIN);
}

static float clampMicFaderDb(float db)
{
  if (db < LINE_FADER_DB_MIN) return LINE_FADER_DB_MIN;
  if (db > LINE_FADER_DB_MAX) return LINE_FADER_DB_MAX;
  return db;
}

static float micFaderDbTo01(float db)
{
  db = clampMicFaderDb(db);
  return (db - LINE_FADER_DB_MIN) / (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);
}

static float micFaderDbToLinear(float db)
{
  db = clampMicFaderDb(db);

  if (db <= LINE_FADER_DB_MIN + 0.01f) {
    return 0.0f;
  }

  return pow(10.0f, db / 20.0f);
}

static float clampBluetoothDb(float db)
{
  if (db < BT_GAIN_DB_MIN) return BT_GAIN_DB_MIN;
  if (db > BT_GAIN_DB_MAX) return BT_GAIN_DB_MAX;
  return db;
}

static float bluetoothDbTo01(float db)
{
  db = clampBluetoothDb(db);
  return (db - BT_GAIN_DB_MIN) / (BT_GAIN_DB_MAX - BT_GAIN_DB_MIN);
}

static float clampLineGainDb(float db)
{
  if (db < LINE_GAIN_DB_MIN) return LINE_GAIN_DB_MIN;
  if (db > LINE_GAIN_DB_MAX) return LINE_GAIN_DB_MAX;
  return db;
}

static float lineGainDbTo01(float db)
{
  db = clampLineGainDb(db);
  return (db - LINE_GAIN_DB_MIN) / (LINE_GAIN_DB_MAX - LINE_GAIN_DB_MIN);
}

static float lineGainDbToLinear(float db)
{
  db = clampLineGainDb(db);
  return pow(10.0f, db / 20.0f);
}

static float clampLineFaderDb(float db)
{
  if (db < LINE_FADER_DB_MIN) return LINE_FADER_DB_MIN;
  if (db > LINE_FADER_DB_MAX) return LINE_FADER_DB_MAX;
  return db;
}

static float lineFaderDbTo01(float db)
{
  db = clampLineFaderDb(db);
  return (db - LINE_FADER_DB_MIN) / (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);
}

static float lineFaderDbToLinear(float db)
{
  db = clampLineFaderDb(db);

  if (db <= LINE_FADER_DB_MIN + 0.01f) {
    return 0.0f;
  }

  return pow(10.0f, db / 20.0f);
}

static float clampAuxFaderDb(float db)
{
  return clampLineFaderDb(db);
}

static float auxFaderDbTo01(float db)
{
  return lineFaderDbTo01(db);
}

static float auxFaderDbToLinear(float db)
{
  return lineFaderDbToLinear(db);
}

static float clampBluetoothFaderDb(float db)
{
  if (db < LINE_FADER_DB_MIN) return LINE_FADER_DB_MIN;
  if (db > LINE_FADER_DB_MAX) return LINE_FADER_DB_MAX;
  return db;
}

static float bluetoothFaderDbTo01(float db)
{
  db = clampBluetoothFaderDb(db);
  return (db - LINE_FADER_DB_MIN) / (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);
}

static float bluetoothFaderDbToLinear(float db)
{
  db = clampBluetoothFaderDb(db);

  if (db <= LINE_FADER_DB_MIN + 0.01f) {
    return 0.0f;
  }

  return pow(10.0f, db / 20.0f);
}

static int scaleDbToY(int y, int h, float db)
{
  if (db > LINE_FADER_DB_MAX) db = LINE_FADER_DB_MAX;
  if (db < LINE_FADER_DB_MIN) db = LINE_FADER_DB_MIN;
  float pos = (LINE_FADER_DB_MAX - db) / (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);
  return y + (int)round(pos * h);
}

// ===== Wspólne elementy kanałów =====
static void drawFader(int x, int y, int h, int handleW, int handleH, float value01)
{
  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  const int axisX = x + 10;
  const int topY  = y;
  const int botY  = y + h;

  const float zero01 = (0.0f - LINE_FADER_DB_MIN) / (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);
  const int zeroY = y + h - (int)round(zero01 * h);

  const int handleY = y + h - handleH - (int)round(value01 * (h - handleH));
  const int handleX = axisX - handleW / 2;

  ER5517.Foreground_color_65k(White);
  ER5517.Line_Start_XY(axisX, topY);
  ER5517.Line_End_XY(axisX, botY);
  ER5517.Start_Line();

  ER5517.Line_Start_XY(axisX - 18, zeroY);
  ER5517.Line_End_XY(axisX + 10, zeroY);
  ER5517.Start_Line();

  for (int i = 1; i <= 4; ++i) {
    int yyUp = zeroY - (i * (zeroY - topY)) / 5;
    int yyDn = zeroY + (i * (botY - zeroY)) / 5;

    ER5517.Line_Start_XY(axisX - 10, yyUp);
    ER5517.Line_End_XY(axisX,      yyUp);
    ER5517.Start_Line();

    ER5517.Line_Start_XY(axisX - 10, yyDn);
    ER5517.Line_End_XY(axisX,      yyDn);
    ER5517.Start_Line();
  }

  drawRect(handleX, handleY, handleX + handleW, handleY + handleH);

  const int tabW = handleW / 3;
  drawRect(axisX - tabW / 2, handleY + handleH, axisX + tabW / 2, handleY + handleH + 10);
}

static uint16_t vuSegmentColor(int indexFromBottom, int segments)
{
  if (segments <= 0) return Green;

  const int redCount = (segments >= 10) ? 2 : 1;
  const int yellowCount = (segments >= 8) ? 3 : 2;
  const int yellowStart = segments - redCount - yellowCount;
  const int redStart = segments - redCount;

  if (indexFromBottom >= redStart) return Red;
  if (indexFromBottom >= yellowStart) return Yellow;
  return Green;
}

// Cache dotyczy tylko wypelnien VU, nigdy stanu audio.
// Cache jest lokalny dla kazdego miernika. Pelny ekran uniewaznia wszystkie.
struct VuFillCache {
  bool used;
  int x, y, w, h, segments, left, right;
};
static VuFillCache gVuFillCache[5] = {};
static void invalidateVuFillCache()
{
  for (int i = 0; i < 5; ++i) gVuFillCache[i].used = false;
  gLimiterPaintedBars = -1;
}
static VuFillCache* vuFillCacheFor(int x, int y, int w, int h, int segments)
{
  for (int i = 0; i < 5; ++i) {
    VuFillCache& c = gVuFillCache[i];
    if (c.used && c.x == x && c.y == y && c.w == w && c.h == h && c.segments == segments)
      return &c;
  }
  for (int i = 0; i < 5; ++i) {
    if (!gVuFillCache[i].used) {
      gVuFillCache[i] = { true, x, y, w, h, segments, -1, -1 };
      return &gVuFillCache[i];
    }
  }
  return nullptr; // Bez cache nadal wykonujemy pelne odswiezenie.
}

// Zachowujemy wyglad: zapalona kratka jednolita, zgaszona z biala ramka.
static int vuLit(float value, int segments) {
  return (int)(clamp01(value) * segments + 0.999f);
}
static void paintVuSegment(int x, int yTop, int w, int yBottom, bool lit, uint16_t color) {
  if (lit) fillRect(x,yTop,x+w,yBottom,color);
  else {
    // Dwa prostokaty sprzetowe zamiast czterech linii + czyszczenia.
    fillRect(x,yTop,x+w,yBottom,White);
    fillRect(x+1,yTop+1,x+w-1,yBottom-1,Black);
  }
}
static void drawVuMeterStereo(int x, int y, int w, int h, int segments, float valueL01, float valueR01)
{
  if (segments < 1) return;
  const int gap=3, colGap=4;
  const int segW=(w-colGap)/2, segH=(h-(segments-1)*gap)/segments;
  if (segW<=2 || segH<=2) return;
  const int litL=vuLit(valueL01,segments), litR=vuLit(valueR01,segments);
  for (int i=0;i<segments;++i) {
    const int bottom=y+h-i*(segH+gap), top=bottom-segH;
    const uint16_t color=vuSegmentColor(i,segments);
    paintVuSegment(x,top,segW,bottom,i<litL,color);
    paintVuSegment(x+segW+colGap,top,segW,bottom,i<litR,color);
  }
  VuFillCache* cache=vuFillCacheFor(x,y,w,h,segments);
  if (cache) { cache->left=litL; cache->right=litR; }
}


static void updateVuMeterStereoFillOnly(int x, int y, int w, int h, int segments, float valueL01, float valueR01)
{
  if (segments < 1) return;
  const int gap=3, colGap=4;
  const int segW=(w-colGap)/2, segH=(h-(segments-1)*gap)/segments;
  if (segW<=2 || segH<=2) return;
  const int litL=vuLit(valueL01,segments), litR=vuLit(valueR01,segments);
  VuFillCache* cache=vuFillCacheFor(x,y,w,h,segments);
  const int oldL=cache?cache->left:-1, oldR=cache?cache->right:-1;
  if (oldL==litL && oldR==litR) return;
  for (int i=0;i<segments;++i) {
    const int bottom=y+h-i*(segH+gap), top=bottom-segH;
    const uint16_t color=vuSegmentColor(i,segments);
    if (oldL<0 || (i<oldL)!=(i<litL)) paintVuSegment(x,top,segW,bottom,i<litL,color);
    if (oldR<0 || (i<oldR)!=(i<litR)) paintVuSegment(x+segW+colGap,top,segW,bottom,i<litR,color);
  }
  if (cache) { cache->left=litL; cache->right=litR; }
}

static uint16_t sumLimiterVuSegmentColor(int i, int segments)
{
  // i = 0 oznacza najwyzszy segment.
  // Wybrana grafika VU Limitera:
  // zielone segmenty sa na gorze, potem zolte/pomaranczowe,
  // nizej czerwone, a ostatni dolny segment jest purpurowy.
  // Sam VU zapala sie od gory do dolu.
  (void)segments;

  static const uint16_t LimOrange = 0xFB40; // mocniejszy pomaranczowy
  static const uint16_t LimPurple = 0xC919; // RGB 201,32,201 (#C920C9)

  if (i < 4)  return Green;     // gora
  if (i < 7)  return Yellow;
  if (i < 10) return LimOrange;
  if (i < 13) return Red;
  return LimPurple;             // dol
}

static void updateSumLimiterVuFillOnly(int x, int y, int w, int h, int segments, float value01)
{
  if (segments < 1) return;
  const int gap=3, segH=(h-(segments-1)*gap)/segments;
  if (w<=4 || segH<=4) return;
  const int lit=vuLit(value01,segments);
  const int old=gLimiterPaintedBars;
  if (old==lit) return;
  for (int i=0;i<segments;++i) {
    const int top=y+i*(segH+gap), bottom=top+segH;
    if (old<0) fillRect(x+1,top+1,x+w-1,bottom-1,White);
    if (old<0 || (i<old)!=(i<lit))
      fillRect(x+2,top+2,x+w-2,bottom-2,i<lit?sumLimiterVuSegmentColor(i,segments):Black);
  }
  gLimiterPaintedBars=lit;
}

static void drawCurrentDbValue(int x, int y, int h, float db)
{
  int yy = scaleDbToY(y, h, db);

  ER5517.Foreground_color_65k(White);
  ER5517.Line_Start_XY(x - 18, yy);
  ER5517.Line_End_XY(x + 12, yy);
  ER5517.Start_Line();

  char buf[20];
  if (fabs(db) < 0.05f) snprintf(buf, sizeof(buf), "0dB");
  else                  snprintf(buf, sizeof(buf), "%+.0fdB", db);

  drawBlueValueText(x + 18, yy - 12, buf);
}

// ===== Rysowanie sekcji =====
static const char* micLimiterLabel() { return gMicLimiterOn ? "Limiter ON" : "Limiter OFF"; }
static const char* btLimiterLabel() { return gBluetoothLimiterOn ? "Limiter ON" : "Limiter OFF"; }
static const char* lineLimiterLabel() { return gLineLimiterOn ? "Limiter ON" : "Limiter OFF"; }
static const char* sumLimiterLabel() { return gSumLimiterOn ? "Limiter ON" : "Limiter OFF"; }

static const char* micSwitchLabel() { return gMicSwitchOn ? "Mic ON" : "Mic OFF"; }
static const char* btSwitchLabel() { return gBluetoothSwitchOn ? "Bluetooth ON" : "Bluetooth OFF"; }
static const char* lineSwitchLabel() { return gLineSwitchOn ? "Line ON" : "Line OFF"; }
static const char* auxSwitchLabel() { return gAuxSwitchOn ? "Aux ON" : "Aux OFF"; }
static const char* sumSwitchLabel()   { return gSumSwitchOn ? "SUMA ON" : "SUMA OFF"; }
static const char* micDoublerLabel()  { return gMicDoublerOn ? "Doubler ON" : "Doubler OFF"; }
static const char* auxEq20PrePostLabel() { return gAuxEq20Off ? "Equalizer 20 OFF" : "Equalizer 20 ON"; }
static const char* sumEq20PrePostLabel() { return gSumEq20Off ? "Equalizer 20 OFF" : "Equalizer 20 ON"; }
static uint16_t auxEq20PrePostColor() { return gAuxEq20Off ? Black : Green; }
static uint16_t sumEq20PrePostColor() { return gSumEq20Off ? Black : Green; }

// Kolor przyciskow EQ:
// jesli ktorykolwiek suwak danego EQ jest rozny od 0 dB,
// przycisk EQ w Mikserze ma tlo seledynowe.
static bool isMicEqChanged()       { return isEQ6MicActive(); }
static bool isBluetoothEqChanged() { return isEQ5BtActive(); }
static bool isLineEqChanged()      { return isEQ5LineActive(); }

static void drawLeftPanelSeparators()
{
  ER5517.Foreground_color_65k(White);
  ER5517.Line_Start_XY(LEFT_COL2_X, LEFT_PANEL.y); ER5517.Line_End_XY(LEFT_COL2_X, rectBottom(LEFT_PANEL)); ER5517.Start_Line();
  ER5517.Line_Start_XY(LEFT_COL3_X, LEFT_PANEL.y); ER5517.Line_End_XY(LEFT_COL3_X, rectBottom(LEFT_PANEL)); ER5517.Start_Line();
}

static void drawChannelStrip(int idx, const char* bottomLabel, const char* eqLabel, bool hasDoubler, bool showClip)
{
  const int colX = LEFT_PANEL.x + idx * LEFT_COL_W;
  const int center = colX + LEFT_COL_W / 2;

  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int clipX = center + 58;
  const int clipY = LEFT_PANEL.y + 18;

  const bool isMic       = (idx == CH_MIC);
  const bool isBluetooth = (idx == CH_BLUETOOTH);
  const bool isLine      = (idx == CH_LINE);

  float knob01 = 0.56f;

  char knobValue[16];
  snprintf(knobValue, sizeof(knobValue), "0dB");

  if (isMic) {
    knob01 = micGainDbTo01(gMicGainDb);
    snprintf(knobValue, sizeof(knobValue), "%+.0f", gMicGainDb);
  } else if (isBluetooth) {
    knob01 = bluetoothDbTo01(gBluetoothDb);
    snprintf(knobValue, sizeof(knobValue), "%+.0f", gBluetoothDb);
  } else if (isLine) {
    knob01 = lineGainDbTo01(gLineGainDb);
    snprintf(knobValue, sizeof(knobValue), "%+.0f", gLineGainDb);
  }

  uint16_t knobColor = White;

 if (isMic && !gMicSignalReadbackIsOne) {
    knobColor = Green;
  }

  if (isBluetooth && !gBluetoothSignalReadbackIsOne) {
    knobColor = Green;
  }

  if (isLine && !gLineSignalReadbackIsOne) {
    knobColor = Green;
  }


  drawRingKnobLabeled(center, knobY, knobR, 12, knob01, knobValue, "Gain", knobColor);
  if (showClip) {
    if (isMic) drawSmallClipDot(clipX, clipY, gMicClipActive);
    else if (isBluetooth) drawSmallClipDot(clipX, clipY, gBluetoothClipActive);
    else if (isLine) drawSmallClipDot(clipX, clipY, gLineClipActive);
    else drawSmallClipDot(clipX, clipY);
  }

  if (isMic && mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_GAIN) {
    Rect focusRect = { center - 56, knobY - 56, 112, 112 };
    uint16_t focusColor = gMicGainEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }

  if (isBluetooth && mixerFocusManager.getFocusIndex() == MIX_FOCUS_BT_GAIN) {
    Rect focusRect = { center - 56, knobY - 56, 112, 112 };
    uint16_t focusColor = gBluetoothEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }

  if (isLine && mixerFocusManager.getFocusIndex() == MIX_FOCUS_LINE_GAIN) {
    Rect focusRect = { center - 56, knobY - 56, 112, 112 };
    uint16_t focusColor = gLineGainEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }

  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  int y = knobY + knobR + 30;

  const char* limiterLabel = "Limiter OFF";
  bool limiterPressed = false;
  int limiterFocusIdx = -1;
  if (isMic) { limiterLabel = micLimiterLabel(); limiterPressed = gMicLimiterOn; limiterFocusIdx = MIX_FOCUS_MIC_LIMITER; }
  else if (isBluetooth) { limiterLabel = btLimiterLabel(); limiterPressed = gBluetoothLimiterOn; limiterFocusIdx = MIX_FOCUS_BT_LIMITER; }
  else if (isLine) { limiterLabel = lineLimiterLabel(); limiterPressed = gLineLimiterOn; limiterFocusIdx = MIX_FOCUS_LINE_LIMITER; }

  drawLimiterButton(btnX, y, btnW, 32, limiterLabel, limiterPressed);
  if (limiterFocusIdx >= 0 && mixerFocusManager.getFocusIndex() == limiterFocusIdx) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
  y += 40;

  int eqFocusIdx = -1;
  if (isMic) eqFocusIdx = MIX_FOCUS_MIC_EQ;
  else if (isBluetooth) eqFocusIdx = MIX_FOCUS_BT_EQ;
  else if (isLine) eqFocusIdx = MIX_FOCUS_LINE_EQ;

  bool eqChanged = false;
  if (isMic) eqChanged = isMicEqChanged();
  else if (isBluetooth) eqChanged = isBluetoothEqChanged();
  else if (isLine) eqChanged = isLineEqChanged();

  drawSquareButton(btnX, y, btnW, 32, eqLabel, eqChanged, Seledyn);
  if (eqFocusIdx >= 0 && mixerFocusManager.getFocusIndex() == eqFocusIdx) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
  y += 40;

  if (hasDoubler) {
    drawSquareButton(btnX, y, btnW, 32, micDoublerLabel(), gMicDoublerOn, Ecru);
    if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_DOUBLER) {
      Rect r = { btnX, y, btnW, 32 };
      drawFocusBorder(r, Blue);
      drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
    }
    y += 46;
  }

   int faderTop = y;
  const int bottomBtnH = 30;
  const int bottomBtnTop = rectBottom(LEFT_PANEL) - 12 - bottomBtnH;
  int faderH = iMax(60, bottomBtnTop - 12 - faderTop);

  if (isBluetooth || isLine) {
    faderTop += BT_LINE_FADER_TOP_TRIM_PX;
    faderH   -= (BT_LINE_FADER_TOP_TRIM_PX + BT_LINE_FADER_BOTTOM_TRIM_PX);
    if (faderH < 60) faderH = 60;
  }

  const int faderX = colX + 23;
  const int vuX = faderX + 71;

  drawFader(faderX, faderTop, faderH, 30, 18, gLevels.fader[idx]);
  drawVuMeterStereo(vuX, faderTop, 44, faderH, 14, gLevels.vuL[idx], gLevels.vuR[idx]);

  float shownDb = 0.0f;
  if (isMic)       shownDb = gMicFaderDb;
  if (isBluetooth) shownDb = gBluetoothFaderDb;
  if (isLine)      shownDb = gLineFaderDb;

  if (isMic || isBluetooth || isLine) {
    drawCurrentDbValue(faderX, faderTop, faderH, shownDb);
  } else {
    drawCurrentDbValue(faderX + 6, faderTop, faderH, shownDb);
  }

  if (isMic && mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_FADER) {
    Rect focusRect = { faderX - 18, faderTop - 6, 52, faderH + 12 };
    uint16_t focusColor = gMicFaderEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }

  if (isLine && mixerFocusManager.getFocusIndex() == MIX_FOCUS_LINE_FADER) {
    Rect focusRect = { faderX - 18, faderTop - 6, 52, faderH + 12 };
    uint16_t focusColor = gLineFaderEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }

  if (isBluetooth && mixerFocusManager.getFocusIndex() == MIX_FOCUS_BT_FADER) {
    Rect focusRect = { faderX - 16, faderTop - 6, 44, faderH + 12 };
    uint16_t focusColor = gBluetoothFaderEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }

  const char* finalBottomLabel = bottomLabel;
  bool switchPressed = false;
  if (isMic) { finalBottomLabel = micSwitchLabel(); switchPressed = gMicSwitchOn; }
  else if (isBluetooth) { finalBottomLabel = btSwitchLabel(); switchPressed = gBluetoothSwitchOn; }
  if (isLine) paintLineButtonRow();
  else drawSquareButton(btnX, bottomBtnTop, btnW, bottomBtnH, finalBottomLabel, switchPressed, Ecru);
}

static float subBassFreqTo01(float hz)
{
  if (hz < SUB_BASS_FREQ_MIN_HZ) hz = SUB_BASS_FREQ_MIN_HZ;
  if (hz > SUB_BASS_FREQ_MAX_HZ) hz = SUB_BASS_FREQ_MAX_HZ;
  return (hz - SUB_BASS_FREQ_MIN_HZ) / (SUB_BASS_FREQ_MAX_HZ - SUB_BASS_FREQ_MIN_HZ);
}

static float subBassDbTo01(float db)
{
  if (db < SUB_BASS_DB_MIN) db = SUB_BASS_DB_MIN;
  if (db > SUB_BASS_DB_MAX) db = SUB_BASS_DB_MAX;
  return (db - SUB_BASS_DB_MIN) / (SUB_BASS_DB_MAX - SUB_BASS_DB_MIN);
}

static float clampSubBassFreqHz(float hz)
{
  if (hz < SUB_BASS_FREQ_MIN_HZ) hz = SUB_BASS_FREQ_MIN_HZ;
  if (hz > SUB_BASS_FREQ_MAX_HZ) hz = SUB_BASS_FREQ_MAX_HZ;
  return hz;
}

static float clampSubBassDb(float db)
{
  if (db < SUB_BASS_DB_MIN) db = SUB_BASS_DB_MIN;
  if (db > SUB_BASS_DB_MAX) db = SUB_BASS_DB_MAX;
  return db;
}

static void drawSubBassPanel()
{
  drawRect(SUB_BASS_PANEL);

  const int kCY = SUB_BASS_PANEL.y + 56;
  const int subW = SUB_BASS_PANEL.w;
  const int hzCX = SUB_BASS_PANEL.x + subW / 4;
  const int dbCX = SUB_BASS_PANEL.x + 3 * subW / 4;

  char hzText[16];
  char dbText[16];
  snprintf(hzText, sizeof(hzText), "%.0fHz", gSubBassFreqHz);
  snprintf(dbText, sizeof(dbText), "%.1fdB", gSubBassDb);

  drawRingKnobLabeled(hzCX, kCY, 42, 12, subBassFreqTo01(gSubBassFreqHz), hzText, "");
  drawRingKnobLabeled(dbCX, kCY, 42, 12, subBassDbTo01(gSubBassDb), dbText, "");

  // Focus dla Sub Bass rysujemy CEL0WO wewnatrz panelu.
  // Poprzednia ramka wychodzila 2 px poza panel i dlatego po zmianie focusa
  // zostawala na ekranie jako stary, nieczyszczony slad.
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUB_BASS_HZ) {
    Rect r = { hzCX - 50, kCY - 50, 100, 100 };
    uint16_t c = gSubBassFreqEditMode ? Red : Blue;
    drawFocusBorder(r, c);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, c);
  }

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUB_BASS_DB) {
    Rect r = { dbCX - 50, kCY - 50, 100, 100 };
    uint16_t c = gSubBassDbEditMode ? Red : Blue;
    drawFocusBorder(r, c);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, c);
  }

  drawTextCentered(SUB_BASS_PANEL.x + 10, SUB_BASS_PANEL.y + 92, subW - 20, "Sub Bass", White, Black);
}



static void paintSubBassHzOnly()
{
  const int kCY = SUB_BASS_PANEL.y + 56;
  const int subW = SUB_BASS_PANEL.w;
  const int hzCX = SUB_BASS_PANEL.x + subW / 4;

  Rect r = { hzCX - 50, kCY - 50, 100, 100 };

  fillRect(r.x - 4, r.y - 4, r.x + r.w + 4, r.y + r.h + 4, Black);

  char hzText[16];
  snprintf(hzText, sizeof(hzText), "%.0fHz", gSubBassFreqHz);

  drawRingKnobLabeled(hzCX, kCY, 42, 12, subBassFreqTo01(gSubBassFreqHz), hzText, "");

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUB_BASS_HZ) {
    uint16_t c = gSubBassFreqEditMode ? Red : Blue;
    drawFocusBorder(r, c);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, c);
  }

  drawTextCentered(SUB_BASS_PANEL.x + 10, SUB_BASS_PANEL.y + 92, subW - 20, "Sub Bass", White, Black);
}

static void paintSubBassDbOnly()
{
  const int kCY = SUB_BASS_PANEL.y + 56;
  const int subW = SUB_BASS_PANEL.w;
  const int dbCX = SUB_BASS_PANEL.x + 3 * subW / 4;

  Rect r = { dbCX - 50, kCY - 50, 100, 100 };

  fillRect(r.x - 4, r.y - 4, r.x + r.w + 4, r.y + r.h + 4, Black);

  char dbText[16];
  snprintf(dbText, sizeof(dbText), "%.1fdB", gSubBassDb);

  drawRingKnobLabeled(dbCX, kCY, 42, 12, subBassDbTo01(gSubBassDb), dbText, "");

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUB_BASS_DB) {
    uint16_t c = gSubBassDbEditMode ? Red : Blue;
    drawFocusBorder(r, c);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, c);
  }

  drawTextCentered(SUB_BASS_PANEL.x + 10, SUB_BASS_PANEL.y + 92, subW - 20, "Sub Bass", White, Black);
}

static void drawAuxPanel()
{
  drawRect(AUX_PANEL);

  drawPrePostEq20Button(AUX_PANEL.x + 22, AUX_PANEL.y + 12, AUX_PANEL.w - 44, 28, auxEq20PrePostLabel(), auxEq20PrePostColor());
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_AUX_PREPOST) {
    Rect r = { AUX_PANEL.x + 22, AUX_PANEL.y + 12, AUX_PANEL.w - 44, 28 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }

  const int faderTop = AUX_PANEL.y + 84;
  const int bottomBtnY = rectBottom(AUX_PANEL) - 14 - 34;
  const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
  const int faderX = AUX_PANEL.x + 30;
  const int vuX = faderX + 99; // przesuniecie VU AUX ~5mm w prawo

  drawFader(faderX, faderTop, faderH, 30, 18, gLevels.fader[CH_AUX]);

  const int baseSegments = 12;
  const int vuSegments   = 14;
  const int vuGap        = 3;

  const int sumFaderTop = SUM_PANEL.y + 228;
  const int sumBottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
  const int sumFaderH = iMax(60, sumBottomBtnY - 12 - sumFaderTop);

  const int segHFromSum = (sumFaderH - (baseSegments - 1) * vuGap) / baseSegments;
  const int vuH = segHFromSum * vuSegments + (vuSegments - 1) * vuGap;
  const int vuY = faderTop + faderH - vuH;

  drawVuMeterStereo(vuX, vuY, 44, vuH, vuSegments, gLevels.vuL[CH_AUX], gLevels.vuR[CH_AUX]);

  drawCurrentDbValue(faderX + 6, faderTop, faderH, gAuxFaderDb);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_AUX_FADER) {
    Rect focusRect = { faderX - 6, faderTop - 6, 42, faderH + 12 };
    uint16_t focusColor = gAuxFaderEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }

  drawSquareButton(AUX_PANEL.x + 24, bottomBtnY, AUX_PANEL.w - 48, 34, auxSwitchLabel(), gAuxSwitchOn, Ecru);
}

static void paintAuxFaderArea()
{
  const int faderTop = AUX_PANEL.y + 84;
  const int bottomBtnY = rectBottom(AUX_PANEL) - 14 - 34;
  const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
  const int faderX = AUX_PANEL.x + 30;

  // Tak samo jak w grupie SUMA: przy ruchu suwaka
  // czyścimy i rysujemy tylko obszar suwaka AUX,
  // a nie cały panel AUX. Dzięki temu nie migają przyciski
  // i VU znajdujące się w tej samej grupie.
  Rect r;
  r.x = faderX - 6;
  r.y = faderTop - 6;
  r.w = 30 + 12;
  r.h = faderH + 12;

  fillRect(r.x - 6, r.y - 6, r.x + r.w + 36, faderTop + faderH + 10, Black);

  drawFader(faderX, faderTop, faderH, 30, 18, gLevels.fader[CH_AUX]);
  drawCurrentDbValue(faderX + 6, faderTop, faderH, gAuxFaderDb);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_AUX_FADER) {
    uint16_t focusColor = gAuxFaderEditMode ? Red : Blue;

    drawFocusBorder(r.x, r.y, r.w, r.h, focusColor);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, focusColor);
  }
}

static void redrawAuxVuOnly()
{
  const int faderTop = AUX_PANEL.y + 84;
  const int bottomBtnY = rectBottom(AUX_PANEL) - 14 - 34;
  const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
  const int faderX = AUX_PANEL.x + 30;
  const int vuX = faderX + 99; // przesuniecie VU AUX ~5mm w prawo

  const int baseSegments = 12;
  const int vuSegments   = 14;
  const int vuGap        = 3;

  const int sumFaderTop = SUM_PANEL.y + 228;
  const int sumBottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
  const int sumFaderH = iMax(60, sumBottomBtnY - 12 - sumFaderTop);

  const int segHFromSum = (sumFaderH - (baseSegments - 1) * vuGap) / baseSegments;
  const int vuH = segHFromSum * vuSegments + (vuSegments - 1) * vuGap;
  const int vuY = faderTop + faderH - vuH;

  updateVuMeterStereoFillOnly(vuX, vuY, 44, vuH, vuSegments, gLevels.vuL[CH_AUX], gLevels.vuR[CH_AUX]);
}

static void paintSumFaderArea()
{
  const int faderTop = SUM_PANEL.y + 228;
  const int bottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
  const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
  const int faderX = SUM_PANEL.x + 26;

  // Własny prostokąt focusa - bez getSumFaderFocusRect()
  Rect r;
  r.x = faderX - 6;
  r.y = faderTop - 6;
  r.w = 30 + 12;
  r.h = faderH + 12;

  // Czyścimy tylko obszar suwaka
  fillRect(r.x - 6, r.y - 6, r.x + r.w + 36, faderTop + faderH + 10, Black);

  drawFader(faderX, faderTop, faderH, 30, 18, gLevels.fader[CH_SUM]);
  drawCurrentDbValue(faderX + 6, faderTop, faderH, gMasterDb);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM) {

    uint16_t focusColor = gMasterEditMode ? Red : Blue;

    drawFocusBorder(r.x, r.y, r.w, r.h, focusColor);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, focusColor);
  }
}

static Rect getSumFaderFocusRect()
{
  const int faderTop = SUM_PANEL.y + 228;
  const int bottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
  const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
  const int faderX = SUM_PANEL.x + 26;

  Rect r = { faderX - 18, faderTop - 6, 52, faderH + 12 };
  return r;
}

static Rect getSumVuRect()
{
  const int faderTop = SUM_PANEL.y + 228;
  const int bottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
  const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
  const int faderX = SUM_PANEL.x + 26;
  const int vuX = faderX + 102;

  const int baseSegments = 12;
  const int vuSegments   = 14;
  const int vuGap        = 3;
  const int baseSegH = (faderH - (baseSegments - 1) * vuGap) / baseSegments;
  const int vuH = baseSegH * vuSegments + (vuSegments - 1) * vuGap;
  const int vuY = faderTop - (vuH - faderH);

  Rect r = { vuX - 2, vuY - 2, 48, vuH + 4 };
  return r;
}

static void redrawSumVuOnly()
{
  const int faderTop = SUM_PANEL.y + 228;
  const int bottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
  const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
  const int faderX = SUM_PANEL.x + 26;
  const int vuX = faderX + 102;

  const int baseSegments = 12;
  const int vuSegments   = 14;
  const int vuGap        = 3;
  const int baseSegH = (faderH - (baseSegments - 1) * vuGap) / baseSegments;
  const int vuH = baseSegH * vuSegments + (vuSegments - 1) * vuGap;
  const int vuY = faderTop - (vuH - faderH);

  updateVuMeterStereoFillOnly(vuX, vuY, 44, vuH, vuSegments, gLevels.vuL[CH_SUM], gLevels.vuR[CH_SUM]);

  const int limX = vuX + 49;
  const int limW = 8;
  updateSumLimiterVuFillOnly(limX, vuY, limW, vuH, vuSegments, gSumLimiterVu01);
}

static void redrawSumArea()
{
  const int btnW = SUM_PANEL.w - 40;
  const int bx = SUM_PANEL.x + (SUM_PANEL.w - btnW) / 2;

  drawLimiterButton(bx, SUM_BTN_LIMITER_Y,  btnW, 28, sumLimiterLabel(), gSumLimiterOn);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_LIMITER) {
    Rect r = { bx, SUM_BTN_LIMITER_Y, btnW, 28 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
  drawSquareButton(bx, SUM_BTN_EQ20_Y,  btnW, 28, "Equalizer 20", isSumEq20Changed(), Seledyn);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_EQ20) {
    Rect r = { bx, SUM_BTN_EQ20_Y, btnW, 28 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
  drawSquareButton(bx, SUM_BTN_VU_Y,  btnW, 28, "VU",             false);
  drawPrePostEq20Button(bx, SUM_BTN_PREPOST_Y, btnW, 28, sumEq20PrePostLabel(), sumEq20PrePostColor());
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_PREPOST) {
    Rect r = { bx, SUM_BTN_PREPOST_Y, btnW, 28 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }

  const int faderTop = SUM_PANEL.y + 228;
  const int bottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
  const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
  const int faderX = SUM_PANEL.x + 26;
  const int vuX = faderX + 102;

  drawFader(faderX, faderTop, faderH, 30, 18, gLevels.fader[CH_SUM]);

  const int baseSegments = 12;
  const int vuSegments   = 14;
  const int vuGap        = 3;

  const int baseSegH = (faderH - (baseSegments - 1) * vuGap) / baseSegments;
  const int vuH = baseSegH * vuSegments + (vuSegments - 1) * vuGap;
  const int vuY = faderTop - (vuH - faderH);

  drawVuMeterStereo(vuX, vuY, 44, vuH, vuSegments, gLevels.vuL[CH_SUM], gLevels.vuR[CH_SUM]);

  const int limX = vuX + 49;
  const int limW = 8;
  updateSumLimiterVuFillOnly(limX, vuY, limW, vuH, vuSegments, gSumLimiterVu01);

  drawCurrentDbValue(faderX + 6, faderTop, faderH, gMasterDb);
  drawSquareButton(SUM_PANEL.x + 20, bottomBtnY, SUM_PANEL.w - 40, 34, sumSwitchLabel(), gSumSwitchOn, Ecru);
}

static void paintMicLimiterButton()
{
  const int colX = LEFT_PANEL.x + CH_MIC * LEFT_COL_W;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int y = knobY + knobR + 30;
  fillRect(btnX - 6, y - 6, btnX + btnW + 6, y + 38, Black);
  drawLimiterButton(btnX, y, btnW, 32, micLimiterLabel(), gMicLimiterOn);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_LIMITER) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintBluetoothLimiterButton()
{
  const int colX = LEFT_COL2_X;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int y = knobY + knobR + 30;
  fillRect(btnX - 6, y - 6, btnX + btnW + 6, y + 38, Black);
  drawLimiterButton(btnX, y, btnW, 32, btLimiterLabel(), gBluetoothLimiterOn);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_BT_LIMITER) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintLineLimiterButton()
{
  const int colX = LEFT_PANEL.x + CH_LINE * LEFT_COL_W;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int y = knobY + knobR + 30;
  fillRect(btnX - 6, y - 6, btnX + btnW + 6, y + 38, Black);
  drawLimiterButton(btnX, y, btnW, 32, lineLimiterLabel(), gLineLimiterOn);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_LINE_LIMITER) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintMicDoublerButton()
{
  const int colX = LEFT_PANEL.x + CH_MIC * LEFT_COL_W;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int y = knobY + knobR + 30 + 40 + 40;

  fillRect(btnX - 6, y - 6, btnX + btnW + 6, y + 38, Black);
  drawSquareButton(btnX, y, btnW, 32, micDoublerLabel(), gMicDoublerOn, Ecru);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_DOUBLER) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintMicEqButton()
{
  const int colX = LEFT_PANEL.x + CH_MIC * LEFT_COL_W;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int y = knobY + knobR + 30 + 40;

  fillRect(btnX - 6, y - 6, btnX + btnW + 6, y + 38, Black);
  drawSquareButton(btnX, y, btnW, 32, "Equalizer 6", isMicEqChanged(), Seledyn);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_EQ) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintBluetoothEqButton()
{
  const int colX = LEFT_COL2_X;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int y = knobY + knobR + 30 + 40;

  fillRect(btnX - 6, y - 6, btnX + btnW + 6, y + 38, Black);
  drawSquareButton(btnX, y, btnW, 32, "Equalizer 4", isBluetoothEqChanged(), Seledyn);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_BT_EQ) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintLineEqButton()
{
  const int colX = LEFT_PANEL.x + CH_LINE * LEFT_COL_W;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int y = knobY + knobR + 30 + 40;

  fillRect(btnX - 6, y - 6, btnX + btnW + 6, y + 38, Black);
  drawSquareButton(btnX, y, btnW, 32, "Equalizer 4", isLineEqChanged(), Seledyn);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_LINE_EQ) {
    Rect r = { btnX, y, btnW, 32 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintSumLimiterButton()
{
  const int btnW = SUM_PANEL.w - 40;
  const int bx = SUM_PANEL.x + (SUM_PANEL.w - btnW) / 2;
  const int by = SUM_BTN_LIMITER_Y;
  fillRect(bx - 6, by - 6, bx + btnW + 6, by + 34, Black);
  drawLimiterButton(bx, by, btnW, 28, sumLimiterLabel(), gSumLimiterOn);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_LIMITER) {
    Rect r = { bx, by, btnW, 28 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

// Natychmiastowe potwierdzenie nacisniecia VU, bez odswiezania innych pol.
static void animateSumVuButtonPress()
{
  const int btnW = SUM_PANEL.w - 40;
  const int bx = SUM_PANEL.x + (SUM_PANEL.w - btnW) / 2;
  drawSquareButton(bx, SUM_BTN_VU_Y, btnW, 28, "VU", true, White);
  delay(120); // jak SETING/TUNING; ekran VU zastapi obecny obraz
}

static void paintSumVuButton()
{
  const int btnW = SUM_PANEL.w - 40;
  const int bx = SUM_PANEL.x + (SUM_PANEL.w - btnW) / 2;
  const int by = SUM_BTN_VU_Y;

  fillRect(bx - 6, by - 6, bx + btnW + 6, by + 34, Black);
  drawSquareButton(bx, by, btnW, 28, "VU", false);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_VU) {
    Rect r = { bx, by, btnW, 28 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}


static void paintAuxPrePostEq20Button()
{
  const int x = AUX_PANEL.x + 22;
  const int y = AUX_PANEL.y + 12;
  const int w = AUX_PANEL.w - 44;
  const int h = 28;

  fillRect(x - 6, y - 6, x + w + 6, y + h + 6, Black);
  drawPrePostEq20Button(x, y, w, h, auxEq20PrePostLabel(), auxEq20PrePostColor());

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_AUX_PREPOST) {
    Rect r = { x, y, w, h };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintSumPrePostEq20Button()
{
  const int btnW = SUM_PANEL.w - 40;
  const int bx = SUM_PANEL.x + (SUM_PANEL.w - btnW) / 2;
  const int by = SUM_BTN_PREPOST_Y;

  fillRect(bx - 6, by - 6, bx + btnW + 6, by + 34, Black);
  drawPrePostEq20Button(bx, by, btnW, 28, sumEq20PrePostLabel(), sumEq20PrePostColor());

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_PREPOST) {
    Rect r = { bx, by, btnW, 28 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintSumEq20Button()
{
  const int btnW = SUM_PANEL.w - 40;
  const int bx = SUM_PANEL.x + (SUM_PANEL.w - btnW) / 2;
  const int by = SUM_BTN_EQ20_Y;

  fillRect(bx - 6, by - 6, bx + btnW + 6, by + 34, Black);
  drawSquareButton(bx, by, btnW, 28, "Equalizer 20", isSumEq20Changed(), Seledyn);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_EQ20) {
    Rect r = { bx, by, btnW, 28 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintMicSwitchButton()
{
  const int colX = LEFT_PANEL.x + CH_MIC * LEFT_COL_W;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int bottomBtnH = 30;
  const int bottomBtnTop = rectBottom(LEFT_PANEL) - 12 - bottomBtnH;
  fillRect(btnX - 6, bottomBtnTop - 6, btnX + btnW + 6, bottomBtnTop + bottomBtnH + 6, Black);
  drawSquareButton(btnX, bottomBtnTop, btnW, bottomBtnH, micSwitchLabel(), gMicSwitchOn, Ecru);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_SWITCH) {
    Rect r = { btnX, bottomBtnTop, btnW, bottomBtnH };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintBluetoothSwitchButton()
{
  const int colX = LEFT_COL2_X;
  const int btnW = LEFT_COL_W - 30;
  const int btnX = colX + (LEFT_COL_W - btnW) / 2;
  const int bottomBtnH = 30;
  const int bottomBtnTop = rectBottom(LEFT_PANEL) - 12 - bottomBtnH;
  fillRect(btnX - 6, bottomBtnTop - 6, btnX + btnW + 6, bottomBtnTop + bottomBtnH + 6, Black);
  drawSquareButton(btnX, bottomBtnTop, btnW, bottomBtnH, btSwitchLabel(), gBluetoothSwitchOn, Ecru);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_BT_SWITCH) {
    Rect r = { btnX, bottomBtnTop, btnW, bottomBtnH };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

// LINE ON/OFF is independent of the source selector. Gray means DI,
// not a disabled control. Never save/restore an older switch value.
static void drawLineRowButton(const Rect& r, const char* label, uint16_t bg, bool active)
{
  // Explicit black fill, even on the green digital channel background.
  ER5517.DrawSquare_Fill(r.x,r.y,rectRight(r)-1,rectBottom(r)-1,bg);
  drawRect(r);
  const int len=(int)strlen(label);
  const int tx=iMax(r.x+4,r.x+(r.w-8*len)/2);
  drawMixerText(tx,r.y+(r.h-16)/2,label,bg==Black?White:Black,bg,
                active?MIXER_FONT_ACTIVE_BUTTON_WEIGHT:MIXER_FONT_DEFAULT_WEIGHT,false);
}
static void paintLineButtonRow()
{
  const Rect sw=lineSwitchRect(),src=lineSourceRect();
  // Clear the entire double focus border (+/-4 px) before drawing either button.
  fillRect(sw.x-4,sw.y-4,rectRight(src)+4,rectBottom(sw)+4,Black);
  const bool digital=gLineSourceKnown && gLineSourceDigital;
  const uint16_t swBg=!gLineSwitchOn?Black:(digital?Gray:Ecru);
  const uint16_t srcBg=gLineSourcePending?Yellow:(!gLineSourceKnown?Gray:(digital?Green:Black));
  drawLineRowButton(sw,lineSwitchLabel(),swBg,gLineSwitchOn);
  drawLineRowButton(src,gLineSourceDigital?"DI":"AN",srcBg,srcBg!=Black);
  const int focused=mixerFocusManager.getFocusIndex();
  if (focused==MIX_FOCUS_LINE_SWITCH || focused==MIX_FOCUS_LINE_SOURCE) {
    const Rect& r=focused==MIX_FOCUS_LINE_SWITCH?sw:src;
    drawFocusBorder(r,Blue);
    drawFocusBorder(r.x-2,r.y-2,r.w+4,r.h+4,Blue);
  }
}
static void redrawLineSwitchButton()
{
  redrawLineButtonRow();
}
// Rebuild only LINE once when its background changes, never on each VU tick.
static bool redrawLineSourceBackground() {
  const uint16_t color=lineBackground();
  if (gLinePaintedBackground==color) return false;
  gLinePaintedBackground=color;
  const int x=LEFT_PANEL.x+CH_LINE*LEFT_COL_W;
  // Repaint this strip only; its VU cache is updated by drawChannelStrip().
  fillRect(x+1,LEFT_PANEL.y+1,x+LEFT_COL_W-1,rectBottom(LEFT_PANEL)-1,color);
  drawChannelStrip(CH_LINE,"Line stereo","Equalizer 4",false,true);
  const uint32_t mask=(1u<<MIX_FOCUS_LINE_GAIN)|(1u<<MIX_FOCUS_LINE_FADER)|
      (1u<<MIX_FOCUS_LINE_LIMITER)|(1u<<MIX_FOCUS_LINE_EQ)|(1u<<MIX_FOCUS_LINE_SWITCH);
  gMixerDirty &= ~mask;
  gMixerClipDirty &= ~(1u<<CH_LINE);
  gMixerVuDirty[CH_LINE]=false;
  gLineGainDirty=false;
  return true;
}
static void redrawLineSourceButton() {
  redrawLineButtonRow();
}
static void requestLineSource(uint32_t now) {
  // Retries must not restart the timeout for an unanswered request.
  if (!gLineSourceChecking) {
    gLineSourceChecking=true;
    gLineSourceCheckSince=now;
  }
  gLineSourcePoll=now;
  dueEsp32LinkGetLineSource();
}
static void serviceLineSource() {
  const uint32_t now=millis();
  if((gLineSourcePending && now-gLineSourceSent>=2500) ||
     (!gLineSourcePending && gLineSourceChecking && now-gLineSourceCheckSince>=3500))
    mixerLineSourceUnavailable();
  if(!gLineSourcePending && now-gLineSourcePoll>=1000) requestLineSource(now);
  if(currentScreen==MIXER && !gMicDoublerEditMode) {
    if(gLineSourceDirty) {
      gLineSourceDirty=false;
      if (!redrawLineSourceBackground()) redrawLineSourceButton();
    }
    if(gLineGainDirty) {gLineGainDirty=false;redrawLineGainArea();}
  }
}
static void toggleLineSource() {
  if(gLineSourcePending)return;
  if(!gLineSourceKnown) {requestLineSource(millis());return;}
  if(gLineGainEditMode) {
    gLineGainEditMode=false;mixerFocusManager.setEditing(false);redrawLineGainArea();
  }
  gLineSourceWanted=!gLineSourceDigital;gLineSourcePending=true;
  gLineSourceSent=millis();gLineSourceDirty=true;gLineSourceChecking=false;
  dueEsp32LinkSendLineSource(gLineSourceWanted);
}

static void paintAuxSwitchButton()
{
  const int bottomBtnY = rectBottom(AUX_PANEL) - 14 - 34;
  fillRect(AUX_PANEL.x + 18, bottomBtnY - 6, rectRight(AUX_PANEL) - 18, bottomBtnY + 40, Black);
  drawSquareButton(AUX_PANEL.x + 24, bottomBtnY, AUX_PANEL.w - 48, 34, auxSwitchLabel(), gAuxSwitchOn, Ecru);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_AUX_SWITCH) {
    Rect r = { AUX_PANEL.x + 24, bottomBtnY, AUX_PANEL.w - 48, 34 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void paintSumSwitchButton()
{
  const int bottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
  fillRect(SUM_PANEL.x + 14, bottomBtnY - 6, rectRight(SUM_PANEL) - 14, bottomBtnY + 40, Black);
  drawSquareButton(SUM_PANEL.x + 20, bottomBtnY, SUM_PANEL.w - 40, 34, sumSwitchLabel(), gSumSwitchOn, Ecru);
  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_SWITCH) {
    Rect r = { SUM_PANEL.x + 20, bottomBtnY, SUM_PANEL.w - 40, 34 };
    drawFocusBorder(r, Blue);
    drawFocusBorder(r.x - 2, r.y - 2, r.w + 4, r.h + 4, Blue);
  }
}

static void drawRightPanels()
{
  drawSubBassPanel();
  drawAuxPanel();
  drawRect(SUM_PANEL);
  redrawSumArea();
}

static void paintMicGainArea()
{
  const int colX = LEFT_PANEL.x + CH_MIC * LEFT_COL_W;
  const int center = colX + LEFT_COL_W / 2;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int clipX = center + 58;
  const int clipY = LEFT_PANEL.y + 18;

  // Czyścimy tylko obszar Gain, ale nie wchodzimy już na przycisk Limiter on/off
  fillRect(colX + 4, LEFT_PANEL.y + 4, colX + LEFT_COL_W - 4, knobY + knobR + 24, Black);

  float knob01 = micGainDbTo01(gMicGainDb);

  char knobValue[16];
  snprintf(knobValue, sizeof(knobValue), "%+.0f", gMicGainDb);

  uint16_t knobColor = gMicSignalReadbackIsOne ? White : Green;
  drawRingKnobLabeled(center, knobY, knobR, 12, knob01, knobValue, "Gain", knobColor);
  drawSmallClipDot(clipX, clipY, gMicClipActive);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_GAIN) {
    Rect focusRect = { center - 56, knobY - 56, 112, 112 };
    uint16_t focusColor = gMicGainEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }
}

static void redrawMicClipOnly()
{
  const int center=LEFT_PANEL.x+CH_MIC*LEFT_COL_W+LEFT_COL_W/2;
  const int clipX=center+58, clipY=LEFT_PANEL.y+18;
  // Nie kasuj etykiety, ramki ani sasiedniego kanalu.
  fillCircle(clipX,clipY,8,gMicClipActive?Red:Black);
  for (int i=0;i<8;++i) {
    static const int dx[8]={0,6,8,6,0,-6,-8,-6};
    static const int dy[8]={-8,-6,0,6,8,6,0,-6};
    fillCircle(clipX+dx[i],clipY+dy[i],1,White);
  }
  if (mixerFocusManager.getFocusIndex()==MIX_FOCUS_MIC_GAIN) {
    const Rect r={center-56,LEFT_PANEL.y+68-56,112,112};
    const uint16_t color=gMicGainEditMode?Red:Blue;
    drawFocusBorder(r,color);
    drawFocusBorder(r.x-2,r.y-2,r.w+4,r.h+4,color);
  }
}

static void paintMicFaderArea()
{
  const int colX = LEFT_PANEL.x + CH_MIC * LEFT_COL_W;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;

  int y = knobY + knobR + 30;
  y += 40;  // Limiter on/off
  y += 40;  // Equalizer 6
  y += 46;  // Subtle Doubler  <-- tego brakowało

  const int faderTop = y;
  const int bottomBtnH = 30;
  const int bottomBtnTop = rectBottom(LEFT_PANEL) - 12 - bottomBtnH;
  const int faderH = iMax(60, bottomBtnTop - 12 - faderTop);
  const int faderX = colX + 23;

  fillRect(colX + 1, faderTop - 10, faderX + 56, faderTop + faderH + 10, Black);

  drawFader(faderX, faderTop, faderH, 30, 18, gLevels.fader[CH_MIC]);
  drawCurrentDbValue(faderX, faderTop, faderH, gMicFaderDb);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_FADER) {
    Rect focusRect = { faderX - 18, faderTop - 6, 52, faderH + 12 };
    uint16_t focusColor = gMicFaderEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }
}

static void paintBluetoothGainArea()
{
  const int colX   = LEFT_COL2_X;
  const int center = colX + LEFT_COL_W / 2;
  const int knobY  = LEFT_PANEL.y + 68;
  const int knobR  = 48;
  const int clipX  = center + 58;
  const int clipY  = LEFT_PANEL.y + 18;

  fillRect(colX + 10, LEFT_PANEL.y + 6, colX + LEFT_COL_W - 10, LEFT_PANEL.y + 138, Black);

  float knob01 = bluetoothDbTo01(gBluetoothDb);

  char knobValue[16];
  snprintf(knobValue, sizeof(knobValue), "%+.0f", gBluetoothDb);

  uint16_t knobColor = gBluetoothSignalReadbackIsOne ? White : Green;
  drawRingKnobLabeled(center, knobY, knobR, 12, knob01, knobValue, "Gain", knobColor);
  drawSmallClipDot(clipX, clipY, gBluetoothClipActive);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_BT_GAIN) {
    Rect focusRect = { center - 56, knobY - 56, 112, 112 };
    uint16_t focusColor = gBluetoothEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }
}

static void redrawBluetoothClipOnly()
{
  const int center=LEFT_PANEL.x+CH_BLUETOOTH*LEFT_COL_W+LEFT_COL_W/2;
  const int clipX=center+58, clipY=LEFT_PANEL.y+18;
  // Nie kasuj etykiety, ramki ani sasiedniego kanalu.
  fillCircle(clipX,clipY,8,gBluetoothClipActive?Red:Black);
  for (int i=0;i<8;++i) {
    static const int dx[8]={0,6,8,6,0,-6,-8,-6};
    static const int dy[8]={-8,-6,0,6,8,6,0,-6};
    fillCircle(clipX+dx[i],clipY+dy[i],1,White);
  }
  if (mixerFocusManager.getFocusIndex()==MIX_FOCUS_BT_GAIN) {
    const Rect r={center-56,LEFT_PANEL.y+68-56,112,112};
    const uint16_t color=gBluetoothEditMode?Red:Blue;
    drawFocusBorder(r,color);
    drawFocusBorder(r.x-2,r.y-2,r.w+4,r.h+4,color);
  }
}

static void paintBluetoothFaderArea()
{
  const int colX = LEFT_COL2_X;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;

  int y = knobY + knobR + 30;
  y += 40;
  y += 40;

  int faderTop = y;
  const int bottomBtnH = 30;
  const int bottomBtnTop = rectBottom(LEFT_PANEL) - 12 - bottomBtnH;
  int faderH = iMax(60, bottomBtnTop - 12 - faderTop);

  faderTop += BT_LINE_FADER_TOP_TRIM_PX;
  faderH   -= (BT_LINE_FADER_TOP_TRIM_PX + BT_LINE_FADER_BOTTOM_TRIM_PX);
  if (faderH < 60) faderH = 60;

  const int faderX = colX + 23;

  fillRect(colX + 1, faderTop - 10, faderX + 56, faderTop + faderH + 10, Black);

  drawFader(faderX, faderTop, faderH, 30, 18, gLevels.fader[CH_BLUETOOTH]);
  drawCurrentDbValue(faderX, faderTop, faderH, gBluetoothFaderDb);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_BT_FADER) {
    Rect focusRect = { faderX - 16, faderTop - 6, 44, faderH + 12 };
    uint16_t focusColor = gBluetoothFaderEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }
}

static void redrawLeftVuOnly(int ch) {
  const int colX=LEFT_PANEL.x+ch*LEFT_COL_W;
  int top=LEFT_PANEL.y+68+48+30+40+40;
  if (ch==CH_MIC) top+=46;
  int h=iMax(60,rectBottom(LEFT_PANEL)-12-30-12-top);
  if (ch!=CH_MIC) {
    top+=BT_LINE_FADER_TOP_TRIM_PX;
    h=iMax(60,h-BT_LINE_FADER_TOP_TRIM_PX-BT_LINE_FADER_BOTTOM_TRIM_PX);
  }
  updateVuMeterStereoFillOnly(colX+23+71,top,44,h,14,gLevels.vuL[ch],gLevels.vuR[ch]);
}



static void paintLineGainArea()
{
  const int colX   = LEFT_PANEL.x + CH_LINE * LEFT_COL_W;
  const int center = colX + LEFT_COL_W / 2;
  const int knobY  = LEFT_PANEL.y + 68;
  const int knobR  = 48;
  const int clipX  = center + 58;
  const int clipY  = LEFT_PANEL.y + 18;

  fillRect(colX + 10, LEFT_PANEL.y + 6, colX + LEFT_COL_W - 10, LEFT_PANEL.y + 138, Black);

  float knob01 = lineGainDbTo01(gLineGainDb);

  char knobValue[16];
  snprintf(knobValue, sizeof(knobValue), "%+.0f", gLineGainDb);

  uint16_t knobColor = gLineSignalReadbackIsOne ? White : Green;
  drawRingKnobLabeled(center, knobY, knobR, 12, knob01, knobValue, "Gain", knobColor);
  drawSmallClipDot(clipX, clipY, gLineClipActive);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_LINE_GAIN) {
    Rect focusRect = { center - 56, knobY - 56, 112, 112 };
    uint16_t focusColor = gLineGainEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }
}

static void redrawLineClipOnly()
{
  const int center=LEFT_PANEL.x+CH_LINE*LEFT_COL_W+LEFT_COL_W/2;
  const int clipX=center+58, clipY=LEFT_PANEL.y+18;
  // Nie kasuj etykiety, ramki ani sasiedniego kanalu.
  fillCircle(clipX,clipY,8,gLineClipActive?Red:Black);
  for (int i=0;i<8;++i) {
    static const int dx[8]={0,6,8,6,0,-6,-8,-6};
    static const int dy[8]={-8,-6,0,6,8,6,0,-6};
    fillCircle(clipX+dx[i],clipY+dy[i],1,White);
  }
  if (mixerFocusManager.getFocusIndex()==MIX_FOCUS_LINE_GAIN) {
    const Rect r={center-56,LEFT_PANEL.y+68-56,112,112};
    const uint16_t color=gLineGainEditMode?Red:Blue;
    drawFocusBorder(r,color);
    drawFocusBorder(r.x-2,r.y-2,r.w+4,r.h+4,color);
  }
}

static void paintLineFaderArea()
{
  const int colX = LEFT_PANEL.x + CH_LINE * LEFT_COL_W;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;

  int y = knobY + knobR + 30;
  y += 40;
  y += 40;

  int faderTop = y;
  const int bottomBtnH = 30;
  const int bottomBtnTop = rectBottom(LEFT_PANEL) - 12 - bottomBtnH;
  int faderH = iMax(60, bottomBtnTop - 12 - faderTop);

  faderTop += BT_LINE_FADER_TOP_TRIM_PX;
  faderH   -= (BT_LINE_FADER_TOP_TRIM_PX + BT_LINE_FADER_BOTTOM_TRIM_PX);
  if (faderH < 60) faderH = 60;

  const int faderX = colX + 23;

  fillRect(colX + 1, faderTop - 10, faderX + 56, faderTop + faderH + 10, Black);

  drawFader(faderX, faderTop, faderH, 30, 18, gLevels.fader[CH_LINE]);
  drawCurrentDbValue(faderX, faderTop, faderH, gLineFaderDb);

  if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_LINE_FADER) {
    Rect focusRect = { faderX - 18, faderTop - 6, 52, faderH + 12 };
    uint16_t focusColor = gLineFaderEditMode ? Red : Blue;
    drawFocusBorder(focusRect, focusColor);
    drawFocusBorder(focusRect.x - 2, focusRect.y - 2, focusRect.w + 4, focusRect.h + 4, focusColor);
  }
}

static void redrawMixerButtonElement(int idx)
{
  const Rect* buttonRect = &BTN_SETTING;
  const char* label = "SETING";

  if (idx == MIX_FOCUS_TUNING) {
    buttonRect = &BTN_TUNING;
    label = "TUNING";
  }

  fillRect(buttonRect->x - 6,
           buttonRect->y - 6,
           rectRight(*buttonRect) + 6,
           rectBottom(*buttonRect) + 6,
           Black);

  drawVerticalButton(*buttonRect, label, false);

  if (mixerFocusManager.getFocusIndex() == idx) {
    uint16_t focusColor = Blue;
    drawFocusBorder(*buttonRect, focusColor);
    drawFocusBorder(buttonRect->x - 2, buttonRect->y - 2, buttonRect->w + 4, buttonRect->h + 4, focusColor);
  }
}

static void paintMixerFocusElement(int idx)
{
  if (idx < 0 || idx >= mixerElementCount) return;

  if (idx == MIX_FOCUS_SETTING || idx == MIX_FOCUS_TUNING) {
    redrawMixerButtonElement(idx);
    return;
  }

  if (idx == MIX_FOCUS_MIC_GAIN) {
    paintMicGainArea();
    return;
  }

  if (idx == MIX_FOCUS_MIC_FADER) {
    paintMicFaderArea();
    return;
  }

  if (idx == MIX_FOCUS_BT_GAIN) {
    paintBluetoothGainArea();
    return;
  }

  if (idx == MIX_FOCUS_BT_FADER) {
    paintBluetoothFaderArea();
    return;
  }

  if (idx == MIX_FOCUS_LINE_GAIN) {
    paintLineGainArea();
    return;
  }

  if (idx == MIX_FOCUS_LINE_FADER) {
    paintLineFaderArea();
    return;
  }

  if (idx == MIX_FOCUS_SUM) {
    // Poprawka: suwak SUMA ma wlasny lokalny redraw i wlasna ramke focusa.
    // Nie przerysowujemy calego panelu SUMA, bo powodowalo to efekt "podwojnego" focusa.
    paintSumFaderArea();
    return;
  }

 if (idx == MIX_FOCUS_SUB_BASS_HZ) {
  paintSubBassHzOnly();
  return;
}

if (idx == MIX_FOCUS_SUB_BASS_DB) {
  paintSubBassDbOnly();
  return;
}

  if (idx == MIX_FOCUS_AUX_PREPOST) { paintAuxPrePostEq20Button(); return; }

  if (idx == MIX_FOCUS_AUX_FADER) {
    paintAuxFaderArea();
    return;
  }
  if (idx == MIX_FOCUS_MIC_LIMITER) { paintMicLimiterButton(); return; }
  if (idx == MIX_FOCUS_BT_LIMITER) { paintBluetoothLimiterButton(); return; }
  if (idx == MIX_FOCUS_LINE_LIMITER) { paintLineLimiterButton(); return; }
  if (idx == MIX_FOCUS_SUM_LIMITER) { paintSumLimiterButton(); return; }
  if (idx == MIX_FOCUS_SUM_EQ20) { paintSumEq20Button(); return; }
  if (idx == MIX_FOCUS_SUM_PREPOST) { paintSumPrePostEq20Button(); return; }
  if (idx == MIX_FOCUS_SUM_VU) { paintSumVuButton(); return; }
  if (idx == MIX_FOCUS_MIC_EQ) { paintMicEqButton(); return; }
  if (idx == MIX_FOCUS_BT_EQ) { paintBluetoothEqButton(); return; }
  if (idx == MIX_FOCUS_LINE_EQ) { paintLineEqButton(); return; }
  if (idx == MIX_FOCUS_MIC_DOUBLER) { paintMicDoublerButton(); return; }
  if (idx == MIX_FOCUS_MIC_SWITCH) { paintMicSwitchButton(); return; }
  if (idx == MIX_FOCUS_BT_SWITCH) { paintBluetoothSwitchButton(); return; }
  if (idx == MIX_FOCUS_LINE_SWITCH) { paintLineButtonRow(); return; }
  if (idx == MIX_FOCUS_LINE_SOURCE) { paintLineButtonRow(); return; }
  if (idx == MIX_FOCUS_AUX_SWITCH) { paintAuxSwitchButton(); return; }
  if (idx == MIX_FOCUS_SUM_SWITCH) { paintSumSwitchButton(); return; }
}

// Moving the focus does not change the contents of the new element.
// Only the previously focused element needs restoration; the new one gets its frame.
static void redrawMixerFocusElement(int idx) {
  if (currentScreen==MIXER && idx>=0 && idx<mixerElementCount) gMixerFocusDirty=true;
}
static int mixerFocusGroup(int idx) {
  switch(idx) {
    case MIX_FOCUS_MIC_GAIN: case MIX_FOCUS_MIC_FADER: case MIX_FOCUS_MIC_LIMITER:
    case MIX_FOCUS_MIC_EQ: case MIX_FOCUS_MIC_DOUBLER: case MIX_FOCUS_MIC_SWITCH: return CH_MIC;
    case MIX_FOCUS_BT_GAIN: case MIX_FOCUS_BT_FADER: case MIX_FOCUS_BT_LIMITER:
    case MIX_FOCUS_BT_EQ: case MIX_FOCUS_BT_SWITCH: return CH_BLUETOOTH;
    case MIX_FOCUS_LINE_GAIN: case MIX_FOCUS_LINE_FADER: case MIX_FOCUS_LINE_LIMITER:
    case MIX_FOCUS_LINE_EQ: case MIX_FOCUS_LINE_SWITCH: case MIX_FOCUS_LINE_SOURCE: return CH_LINE;
    case MIX_FOCUS_AUX_FADER: case MIX_FOCUS_AUX_SWITCH: case MIX_FOCUS_AUX_PREPOST: return CH_AUX;
    case MIX_FOCUS_SUM: case MIX_FOCUS_SUM_LIMITER: case MIX_FOCUS_SUM_SWITCH: case MIX_FOCUS_SUM_VU:
    case MIX_FOCUS_SUM_PREPOST: case MIX_FOCUS_SUM_EQ20: return CH_SUM;
    case MIX_FOCUS_SUB_BASS_HZ: case MIX_FOCUS_SUB_BASS_DB: return 5;
    default: return 6;
  }
}
static void paintFocusFrameOnly(int idx) {
  if (idx<0 || idx>=mixerElementCount) return;
  const MixerFocusElement& e=mixerElements[idx];
  Rect r={e.x,e.y,e.w,e.h};
  bool editing=false;
  switch(idx) {
    case MIX_FOCUS_MIC_GAIN: editing=gMicGainEditMode; break;
    case MIX_FOCUS_BT_GAIN: editing=gBluetoothEditMode; break;
    case MIX_FOCUS_LINE_GAIN: editing=gLineGainEditMode; break;
    case MIX_FOCUS_SUB_BASS_HZ: editing=gSubBassFreqEditMode; break;
    case MIX_FOCUS_SUB_BASS_DB: editing=gSubBassDbEditMode; break;
    case MIX_FOCUS_MIC_FADER: r={e.x-10,e.y-6,52,e.h+12}; editing=gMicFaderEditMode; break;
    case MIX_FOCUS_BT_FADER: r={e.x-8,e.y-6,44,e.h+12}; editing=gBluetoothFaderEditMode; break;
    case MIX_FOCUS_LINE_FADER: r={e.x-10,e.y-6,52,e.h+12}; editing=gLineFaderEditMode; break;
    case MIX_FOCUS_AUX_FADER: r={e.x+2,e.y-6,42,e.h+12}; editing=gAuxFaderEditMode; break;
    case MIX_FOCUS_SUM: r={e.x+12,e.y,42,e.h}; editing=gMasterEditMode; break;
  }
  const uint16_t color=editing?Red:Blue;
  drawFocusBorder(r,color);
  drawFocusBorder(r.x-2,r.y-2,r.w+4,r.h+4,color);
}

static void initMixerFocusElements()
{
  mixerElements[MIX_FOCUS_SETTING] = { BTN_SETTING.x, BTN_SETTING.y, BTN_SETTING.w, BTN_SETTING.h, MIXER_FOCUS_BUTTON };
  mixerElements[MIX_FOCUS_TUNING]  = { BTN_TUNING.x, BTN_TUNING.y, BTN_TUNING.w, BTN_TUNING.h, MIXER_FOCUS_BUTTON };

  const int btnW = LEFT_COL_W - 30;
  const int knobY = LEFT_PANEL.y + 68;
  const int knobR = 48;
  const int limiterBtnY = knobY + knobR + 30;
  const int limiterBtnH = 32;
  const int eqBtnY = limiterBtnY + 40;
  const int doublerBtnY = eqBtnY + 40;
  const int bottomBtnH = 30;
  const int bottomBtnTop = rectBottom(LEFT_PANEL) - 12 - bottomBtnH;

  // MIC column
  {
    const int colX = LEFT_PANEL.x + CH_MIC * LEFT_COL_W;
    const int center = colX + LEFT_COL_W / 2;
    const int btnX = colX + (LEFT_COL_W - btnW) / 2;

    mixerElements[MIX_FOCUS_MIC_GAIN]    = { center - 56, knobY - 56, 112, 112, MIXER_FOCUS_KNOB };
    mixerElements[MIX_FOCUS_MIC_LIMITER] = { btnX, limiterBtnY, btnW, limiterBtnH, MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_MIC_EQ]      = { btnX, eqBtnY, btnW, limiterBtnH, MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_MIC_DOUBLER] = { btnX, doublerBtnY, btnW, limiterBtnH, MIXER_FOCUS_BUTTON };

    int faderTop = doublerBtnY + 46;
    int faderH = iMax(60, bottomBtnTop - 12 - faderTop);
    const int faderX = colX + 23;
    mixerElements[MIX_FOCUS_MIC_FADER] = { faderX - 8, faderTop, 36, faderH, MIXER_FOCUS_FADER };
    mixerElements[MIX_FOCUS_MIC_SWITCH] = { btnX, bottomBtnTop, btnW, bottomBtnH, MIXER_FOCUS_BUTTON };
  }

  // BLUETOOTH column
  {
    const int colX = LEFT_COL2_X;
    const int center = colX + LEFT_COL_W / 2;
    const int btnX = colX + (LEFT_COL_W - btnW) / 2;

    mixerElements[MIX_FOCUS_BT_GAIN]    = { center - 56, knobY - 56, 112, 112, MIXER_FOCUS_KNOB };
    mixerElements[MIX_FOCUS_BT_LIMITER] = { btnX, limiterBtnY, btnW, limiterBtnH, MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_BT_EQ]      = { btnX, eqBtnY, btnW, limiterBtnH, MIXER_FOCUS_BUTTON };

    int faderTop = eqBtnY + 40;
    int faderH = iMax(60, bottomBtnTop - 12 - faderTop);
    faderTop += BT_LINE_FADER_TOP_TRIM_PX;
    faderH   -= (BT_LINE_FADER_TOP_TRIM_PX + BT_LINE_FADER_BOTTOM_TRIM_PX);
    if (faderH < 60) faderH = 60;
    const int faderX = colX + 23;
    mixerElements[MIX_FOCUS_BT_FADER] = { faderX - 8, faderTop, 36, faderH, MIXER_FOCUS_FADER };
    mixerElements[MIX_FOCUS_BT_SWITCH] = { btnX, bottomBtnTop, btnW, bottomBtnH, MIXER_FOCUS_BUTTON };
  }

  // LINE column
  {
    const int colX = LEFT_PANEL.x + CH_LINE * LEFT_COL_W;
    const int center = colX + LEFT_COL_W / 2;
    const int btnX = colX + (LEFT_COL_W - btnW) / 2;

    mixerElements[MIX_FOCUS_LINE_GAIN]    = { center - 56, knobY - 56, 112, 112, MIXER_FOCUS_KNOB };
    mixerElements[MIX_FOCUS_LINE_LIMITER] = { btnX, limiterBtnY, btnW, limiterBtnH, MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_LINE_EQ]      = { btnX, eqBtnY, btnW, limiterBtnH, MIXER_FOCUS_BUTTON };

    int faderTop = eqBtnY + 40;
    int faderH = iMax(60, bottomBtnTop - 12 - faderTop);
    faderTop += BT_LINE_FADER_TOP_TRIM_PX;
    faderH   -= (BT_LINE_FADER_TOP_TRIM_PX + BT_LINE_FADER_BOTTOM_TRIM_PX);
    if (faderH < 60) faderH = 60;
    const int faderX = colX + 23;
    mixerElements[MIX_FOCUS_LINE_FADER] = { faderX - 8, faderTop, 36, faderH, MIXER_FOCUS_FADER };
    const Rect sw=lineSwitchRect(),ad=lineSourceRect();
    mixerElements[MIX_FOCUS_LINE_SWITCH] = { sw.x,sw.y,sw.w,sw.h,MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_LINE_SOURCE] = { ad.x,ad.y,ad.w,ad.h,MIXER_FOCUS_BUTTON };
  }

  // SUB BASS
  {
    const int kCY = SUB_BASS_PANEL.y + 56;
    const int subW = SUB_BASS_PANEL.w;
    const int hzCX = SUB_BASS_PANEL.x + subW / 4;
    const int dbCX = SUB_BASS_PANEL.x + 3 * subW / 4;

    // Te prostokaty musza odpowiadac ramkom rysowanym w drawSubBassPanel().
    // Dzieki temu focus manager ma prawdziwa geometrie elementow Hz i dB.
    mixerElements[MIX_FOCUS_SUB_BASS_HZ] = { hzCX - 50, kCY - 50, 100, 100, MIXER_FOCUS_KNOB };
    mixerElements[MIX_FOCUS_SUB_BASS_DB] = { dbCX - 50, kCY - 50, 100, 100, MIXER_FOCUS_KNOB };
  }

  // AUX
  {
    const int faderTop = AUX_PANEL.y + 84;
    const int bottomBtnY = rectBottom(AUX_PANEL) - 14 - 34;
    const int faderH = iMax(60, bottomBtnY - 12 - faderTop);
    const int faderX = AUX_PANEL.x + 30;
    mixerElements[MIX_FOCUS_AUX_PREPOST] = { AUX_PANEL.x + 22, AUX_PANEL.y + 12, AUX_PANEL.w - 44, 28, MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_AUX_FADER] = { faderX - 8, faderTop, 36, faderH, MIXER_FOCUS_FADER };
    mixerElements[MIX_FOCUS_AUX_SWITCH] = { AUX_PANEL.x + 24, bottomBtnY, AUX_PANEL.w - 48, 34, MIXER_FOCUS_BUTTON };
  }

  // SUMA
  {
    const Rect r = getSumFaderFocusRect();
    mixerElements[MIX_FOCUS_SUM] = { r.x, r.y, r.w, r.h, MIXER_FOCUS_FADER };

    const int sumBtnW = SUM_PANEL.w - 40;
    const int sumBtnX = SUM_PANEL.x + (SUM_PANEL.w - sumBtnW) / 2;
    mixerElements[MIX_FOCUS_SUM_LIMITER] = { sumBtnX, SUM_BTN_LIMITER_Y, sumBtnW, 28, MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_SUM_EQ20]    = { sumBtnX, SUM_BTN_EQ20_Y, sumBtnW, 28, MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_SUM_VU]      = { sumBtnX, SUM_BTN_VU_Y, sumBtnW, 28, MIXER_FOCUS_BUTTON };
    mixerElements[MIX_FOCUS_SUM_PREPOST] = { sumBtnX, SUM_BTN_PREPOST_Y, sumBtnW, 28, MIXER_FOCUS_BUTTON };

    const int bottomBtnY = rectBottom(SUM_PANEL) - 14 - 34;
    mixerElements[MIX_FOCUS_SUM_SWITCH] = { SUM_PANEL.x + 20, bottomBtnY, SUM_PANEL.w - 40, 34, MIXER_FOCUS_BUTTON };
  }
}

static int mixerNextFocusIntuitive(int idx, Direction dir)
{
  // Przejscia przy srodkowych przyciskach prowadza do sasiednich
  // elementow. Pionowe lancuchy kanalow pozostaja bez zmian.
  switch (idx) {
    case MIX_FOCUS_SETTING:
      if (dir == DOWN) return MIX_FOCUS_TUNING;
      if (dir == LEFT) return MIX_FOCUS_LINE_GAIN;
      if (dir == RIGHT) return MIX_FOCUS_SUB_BASS_HZ;
      return idx;

    case MIX_FOCUS_TUNING:
      if (dir == UP) return MIX_FOCUS_SETTING;
      if (dir == LEFT) return MIX_FOCUS_LINE_FADER;
      if (dir == RIGHT) return MIX_FOCUS_AUX_FADER;
      return idx;

    case MIX_FOCUS_SUB_BASS_HZ:
      if (dir == RIGHT) return MIX_FOCUS_SUB_BASS_DB;
      if (dir == DOWN) return MIX_FOCUS_AUX_PREPOST;
      if (dir == LEFT) return MIX_FOCUS_SETTING;
      return idx;
    case MIX_FOCUS_SUB_BASS_DB:
      if (dir == LEFT) return MIX_FOCUS_SUB_BASS_HZ;
      if (dir == DOWN) return MIX_FOCUS_AUX_PREPOST;
      if (dir == RIGHT) return MIX_FOCUS_SUM_LIMITER;
      return idx;

    case MIX_FOCUS_MIC_GAIN:
      if (dir == DOWN) return MIX_FOCUS_MIC_LIMITER;
      if (dir == RIGHT) return MIX_FOCUS_BT_GAIN;
      return idx;
    case MIX_FOCUS_MIC_LIMITER:
      if (dir == UP) return MIX_FOCUS_MIC_GAIN;
      if (dir == DOWN) return MIX_FOCUS_MIC_EQ;
      if (dir == RIGHT) return MIX_FOCUS_BT_LIMITER;
      return idx;
    case MIX_FOCUS_MIC_EQ:
      if (dir == UP) return MIX_FOCUS_MIC_LIMITER;
      if (dir == DOWN) return MIX_FOCUS_MIC_DOUBLER;
      if (dir == RIGHT) return MIX_FOCUS_BT_EQ;
      return idx;
    case MIX_FOCUS_MIC_DOUBLER:
      if (dir == UP) return MIX_FOCUS_MIC_EQ;
      if (dir == DOWN) return MIX_FOCUS_MIC_FADER;
      if (dir == RIGHT) return MIX_FOCUS_BT_FADER;
      return idx;
    case MIX_FOCUS_MIC_FADER:
      if (dir == UP) return MIX_FOCUS_MIC_DOUBLER;
      if (dir == DOWN) return MIX_FOCUS_MIC_SWITCH;
      if (dir == RIGHT) return MIX_FOCUS_BT_FADER;
      return idx;
    case MIX_FOCUS_MIC_SWITCH:
      if (dir == UP) return MIX_FOCUS_MIC_FADER;
      if (dir == RIGHT) return MIX_FOCUS_BT_SWITCH;
      return idx;

    case MIX_FOCUS_BT_GAIN:
      if (dir == DOWN) return MIX_FOCUS_BT_LIMITER;
      if (dir == LEFT) return MIX_FOCUS_MIC_GAIN;
      if (dir == RIGHT) return MIX_FOCUS_LINE_GAIN;
      return idx;
    case MIX_FOCUS_BT_LIMITER:
      if (dir == UP) return MIX_FOCUS_BT_GAIN;
      if (dir == DOWN) return MIX_FOCUS_BT_EQ;
      if (dir == LEFT) return MIX_FOCUS_MIC_LIMITER;
      if (dir == RIGHT) return MIX_FOCUS_LINE_LIMITER;
      return idx;
    case MIX_FOCUS_BT_EQ:
      if (dir == UP) return MIX_FOCUS_BT_LIMITER;
      if (dir == DOWN) return MIX_FOCUS_BT_FADER;
      if (dir == LEFT) return MIX_FOCUS_MIC_EQ;
      if (dir == RIGHT) return MIX_FOCUS_LINE_EQ;
      return idx;
    case MIX_FOCUS_BT_FADER:
      if (dir == UP) return MIX_FOCUS_BT_EQ;
      if (dir == DOWN) return MIX_FOCUS_BT_SWITCH;
      if (dir == LEFT) return MIX_FOCUS_MIC_FADER;
      if (dir == RIGHT) return MIX_FOCUS_LINE_FADER;
      return idx;
    case MIX_FOCUS_BT_SWITCH:
      if (dir == UP) return MIX_FOCUS_BT_FADER;
      if (dir == LEFT) return MIX_FOCUS_MIC_SWITCH;
      if (dir == RIGHT) return MIX_FOCUS_LINE_SWITCH;
      return idx;

    case MIX_FOCUS_LINE_GAIN:
      if (dir == DOWN) return MIX_FOCUS_LINE_LIMITER;
      if (dir == LEFT) return MIX_FOCUS_BT_GAIN;
      if (dir == RIGHT) return MIX_FOCUS_SETTING;
      return idx;
    case MIX_FOCUS_LINE_LIMITER:
      if (dir == UP) return MIX_FOCUS_LINE_GAIN;
      if (dir == DOWN) return MIX_FOCUS_LINE_EQ;
      if (dir == LEFT) return MIX_FOCUS_BT_LIMITER;
      if (dir == RIGHT) return MIX_FOCUS_SETTING;
      return idx;
    case MIX_FOCUS_LINE_EQ:
      if (dir == UP) return MIX_FOCUS_LINE_LIMITER;
      if (dir == DOWN) return MIX_FOCUS_LINE_FADER;
      if (dir == LEFT) return MIX_FOCUS_BT_EQ;
      if (dir == RIGHT) return MIX_FOCUS_SETTING;
      return idx;
    case MIX_FOCUS_LINE_FADER:
      if (dir == UP) return MIX_FOCUS_LINE_EQ;
      if (dir == DOWN) return MIX_FOCUS_LINE_SWITCH;
      if (dir == LEFT) return MIX_FOCUS_BT_FADER;
      if (dir == RIGHT) return MIX_FOCUS_TUNING;
      return idx;
    case MIX_FOCUS_LINE_SWITCH:
      if (dir == UP) return MIX_FOCUS_LINE_FADER;
      if (dir == LEFT) return MIX_FOCUS_BT_SWITCH;
      if (dir == RIGHT) return MIX_FOCUS_LINE_SOURCE;
      return idx;
    case MIX_FOCUS_LINE_SOURCE:
      if (dir == UP) return MIX_FOCUS_LINE_FADER;
      if (dir == LEFT) return MIX_FOCUS_LINE_SWITCH;
      if (dir == RIGHT) return MIX_FOCUS_AUX_SWITCH;
      return idx;

    case MIX_FOCUS_AUX_PREPOST:
      if (dir == UP) return MIX_FOCUS_SUB_BASS_HZ;
      if (dir == DOWN) return MIX_FOCUS_AUX_FADER;
      if (dir == LEFT) return MIX_FOCUS_SETTING;
      if (dir == RIGHT) return MIX_FOCUS_SUM_PREPOST;
      return idx;
    case MIX_FOCUS_AUX_FADER:
      if (dir == UP) return MIX_FOCUS_AUX_PREPOST;
      if (dir == LEFT) return MIX_FOCUS_TUNING;
      if (dir == RIGHT) return MIX_FOCUS_SUM;
      if (dir == DOWN) return MIX_FOCUS_AUX_SWITCH;
      return idx;
    case MIX_FOCUS_AUX_SWITCH:
      if (dir == UP) return MIX_FOCUS_AUX_FADER;
      if (dir == LEFT) return MIX_FOCUS_LINE_SOURCE;
      if (dir == RIGHT) return MIX_FOCUS_SUM_SWITCH;
      return idx;

    case MIX_FOCUS_SUM_LIMITER:
      if (dir == DOWN) return MIX_FOCUS_SUM_EQ20;
      if (dir == LEFT) return MIX_FOCUS_SUB_BASS_DB;
      return idx;
    case MIX_FOCUS_SUM_EQ20:
      if (dir == UP) return MIX_FOCUS_SUM_LIMITER;
      if (dir == DOWN) return MIX_FOCUS_SUM_VU;
      if (dir == LEFT) return MIX_FOCUS_SUB_BASS_DB;
      return idx;
    case MIX_FOCUS_SUM_VU:
      if (dir == UP) return MIX_FOCUS_SUM_EQ20;
      if (dir == DOWN) return MIX_FOCUS_SUM_PREPOST;
      if (dir == LEFT) return MIX_FOCUS_AUX_PREPOST;
      return idx;
    case MIX_FOCUS_SUM_PREPOST:
      if (dir == UP) return MIX_FOCUS_SUM_VU;
      if (dir == DOWN) return MIX_FOCUS_SUM;
      if (dir == LEFT) return MIX_FOCUS_AUX_PREPOST;
      return idx;
    case MIX_FOCUS_SUM:
      if (dir == UP) return MIX_FOCUS_SUM_PREPOST;
      if (dir == DOWN) return MIX_FOCUS_SUM_SWITCH;
      if (dir == LEFT) return MIX_FOCUS_AUX_FADER;
      return idx;
    case MIX_FOCUS_SUM_SWITCH:
      if (dir == UP) return MIX_FOCUS_SUM;
      if (dir == LEFT) return MIX_FOCUS_AUX_SWITCH;
      return idx;
  }

  return mixerFocusManager.move(dir);
}


static float clampMicDoublerStrengthDb(float db)
{
  // Gain_6 w SigmaStudio/ESP32: -40...+12 dB, start -36 dB.
  if (db < -40.0f) db = -40.0f;
  if (db >  12.0f) db =  12.0f;
  return db;
}

static void drawMicDoublerPopup()
{
  const Rect r = { 332, 190, 360, 190 };
  fillRect(r.x, r.y, rectRight(r), rectBottom(r), Black);
  drawRect(r);
  drawFocusBorder(r, Red);

  drawTextCentered(r.x, r.y + 18, r.w, "Doubler MIC", Yellow, Black);
  drawTextCentered(r.x, r.y + 48, r.w, "Sila efektu", White, Black);

  char buf[24];
  snprintf(buf, sizeof(buf), "%.1f dB", gMicDoublerStrengthDb);
  drawTextCentered(r.x, r.y + 76, r.w, buf, Blue, Black);

  const int barX = r.x + 44;
  const int barY = r.y + 112;
  const int barW = r.w - 88;
  const int barH = 22;
  fillRect(barX, barY, barX + barW, barY + barH, Black);
  drawRect(barX, barY, barX + barW, barY + barH);

  float pos01 = (gMicDoublerStrengthDb + 40.0f) / 52.0f;
  if (pos01 < 0.0f) pos01 = 0.0f;
  if (pos01 > 1.0f) pos01 = 1.0f;

  int fillW = (int)(pos01 * (float)(barW - 2));
  if (fillW > 0) {
    fillRect(barX + 1, barY + 1, barX + 1 + fillW, barY + barH - 1, Blue);
  }

  drawTextCentered(r.x, r.y + 144, r.w, "Dotyk: przesun palcem po pasku", White, Black);

  const Rect okBtn = { r.x + 130, r.y + 160, 100, 24 };
  fillRect(okBtn.x, okBtn.y, rectRight(okBtn), rectBottom(okBtn), Black);
  drawRect(okBtn);
  drawTextCentered(okBtn.x, okBtn.y + 4, okBtn.w, "OK / SW", White, Black);
}


static void paintMicDoublerValue() {
  const Rect r={332,190,360,190};
  char buf[24]; snprintf(buf,sizeof(buf),"%.1f dB",gMicDoublerStrengthDb);
  fillRect(r.x+80,r.y+76,r.x+r.w-80,r.y+91,Black);
  drawTextCentered(r.x,r.y+76,r.w,buf,Blue,Black);
  const int barX=r.x+44, barY=r.y+112, barW=r.w-88, barH=22;
  const int fillW=(int)(clamp01((gMicDoublerStrengthDb+40.0f)/52.0f)*(barW-2));
  fillRect(barX+1,barY+1,barX+barW-1,barY+barH-1,Black);
  if (fillW>0) fillRect(barX+1,barY+1,barX+1+fillW,barY+barH-1,Blue);
}

static void enterSubBassFreqEditMode()
{
  gSubBassFreqEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_SUB_BASS_HZ);
}

static void leaveSubBassFreqEditMode()
{
  gSubBassFreqEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_SUB_BASS_HZ);
}

static void enterSubBassDbEditMode()
{
  gSubBassDbEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_SUB_BASS_DB);
}

static void leaveSubBassDbEditMode()
{
  gSubBassDbEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_SUB_BASS_DB);
}

static void enterMicDoublerEditMode()
{
  updateMixerScreen(); // paint the changed ON button before opening the modal
  gMicDoublerEditMode = true;
  mixerFocusManager.setEditing(true);
  gPopupValueDirty=false;
  drawMicDoublerPopup();
}

static void leaveMicDoublerEditMode()
{
  gMicDoublerEditMode = false;
  mixerFocusManager.setEditing(false);
  drawMixerScreen();
}

static bool mixerMicDoublerEditActiveImpl()
{
  return gMicDoublerEditMode;
}

static bool mixerTouchIsMicDoublerBarImpl(uint16_t x, uint16_t y)
{
  if (!gMicDoublerEditMode) return false;

  const Rect r = { 332, 190, 360, 190 };
  const int barX = r.x + 44;
  const int barY = r.y + 112;
  const int barW = r.w - 88;
  const int barH = 22;

  // Powiekszamy pionowo obszar trafienia, zeby regulacja palcem byla wygodna.
  return (x >= barX) && (x <= barX + barW) &&
         (y >= barY - 14) && (y <= barY + barH + 14);
}

static bool mixerTouchIsMicDoublerOk(uint16_t x, uint16_t y)
{
  if (!gMicDoublerEditMode) return false;

  const Rect r = { 332, 190, 360, 190 };
  const Rect okBtn = { r.x + 130, r.y + 160, 100, 24 };

  return pointInRect(okBtn, x, y);
}

static void handleMixerMicDoublerTouchDragImpl(uint16_t x, uint16_t y)
{
  (void)y;
  if (currentScreen != MIXER || !gMicDoublerEditMode) return;

  const Rect r = { 332, 190, 360, 190 };
  const int barX = r.x + 44;
  const int barW = r.w - 88;

  float pos01 = ((float)x - (float)barX) / (float)barW;
  if (pos01 < 0.0f) pos01 = 0.0f;
  if (pos01 > 1.0f) pos01 = 1.0f;

  // Zakres Gain_6: -40...+12 dB. Dotyk zachowuje krok 1 dB,
  // taki sam jak joystick.
  float newDb = -40.0f + pos01 * 52.0f;
  newDb = roundf(newDb);
  newDb = clampMicDoublerStrengthDb(newDb);

  if (fabs(newDb - gMicDoublerStrengthDb) > 0.01f) {
    gMicDoublerStrengthDb = newDb;
    gPopupValueDirty=true;
    dueEsp32LinkSendMicDoublerStrengthDb(gMicDoublerStrengthDb);

    Serial.print("[TOUCH DRAG] MIC DOUBLER GAIN dB = ");
    Serial.println(gMicDoublerStrengthDb, 1);
  }
}

static void handleMixerMicDoublerTouchDownImpl(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER || !gMicDoublerEditMode) return;

  // Popup jest modalny: gdy jest otwarty, dotyk nie moze przejsc
  // do elementow miksera znajdujacych sie pod nim.
  if (mixerTouchIsMicDoublerBarImpl(x, y)) {
    handleMixerMicDoublerTouchDragImpl(x, y);
    return;
  }

  if (mixerTouchIsMicDoublerOk(x, y)) {
    Serial.println("[TOUCH] MIC DOUBLER OK");
    leaveMicDoublerEditMode();
    return;
  }
}

static void enterMicGainEditMode()
{
  gMicGainEditMode = true;
  redrawMixerFocusElement(MIX_FOCUS_MIC_GAIN);
}

static void leaveMicGainEditMode()
{
  gMicGainEditMode = false;
  redrawMixerFocusElement(MIX_FOCUS_MIC_GAIN);
}

static void enterMicFaderEditMode()
{
  gMicFaderEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_MIC_FADER);
}

static void leaveMicFaderEditMode()
{
  gMicFaderEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_MIC_FADER);
}

static void enterBluetoothEditMode()
{
  gBluetoothEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_BT_GAIN);
}

static void leaveBluetoothEditMode()
{
  gBluetoothEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_BT_GAIN);
}

static void enterBluetoothFaderEditMode()
{
  gBluetoothFaderEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_BT_FADER);
}

static void leaveBluetoothFaderEditMode()
{
  gBluetoothFaderEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_BT_FADER);
}

static void enterLineGainEditMode()
{
  bool digital=false;
  if(!mixerGetLineGainSource(digital))return;
  gLineGainEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_LINE_GAIN);
}

static void leaveLineGainEditMode()
{
  gLineGainEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_LINE_GAIN);
}

static void enterAuxFaderEditMode()
{
  gAuxFaderEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_AUX_FADER);
}

static void leaveAuxFaderEditMode()
{
  gAuxFaderEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_AUX_FADER);
}

static void enterLineFaderEditMode()
{
  gLineFaderEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_LINE_FADER);
}

static void leaveLineFaderEditMode()
{
  gLineFaderEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_LINE_FADER);
}

static void enterMasterEditMode()
{
  gMasterEditMode = true;
  mixerFocusManager.setEditing(true);
  redrawMixerFocusElement(MIX_FOCUS_SUM);
}

static void leaveMasterEditMode()
{
  gMasterEditMode = false;
  mixerFocusManager.setEditing(false);
  redrawMixerFocusElement(MIX_FOCUS_SUM);
}

static void animateVerticalButtonPress(const Rect& r, const char* label)
{
  drawVerticalButton(r, label, true);
  delay(120);
  drawVerticalButton(r, label, false);
}

} // namespace

void mixerReceiveLineSource(bool digital,bool ack,float db) {
  // A poll queued before a write must not replace the pending selection.
  if(gLineSourcePending && (!ack || digital!=gLineSourceWanted))return;
  const bool changed=!gLineSourceKnown || digital!=gLineSourceDigital || gLineSourcePending;
  gLineSourceDigital=digital;gLineSourceKnown=true;gLineSourcePending=false;
  gLineSourceChecking=false;if(changed)gLineSourceDirty=true;
  mixerReceiveLineGain(digital,db);
}
void mixerReceiveLineGain(bool digital,float db) {
  if(!gLineSourceKnown || gLineSourcePending || digital!=gLineSourceDigital)return;
  db=clampLineGainDb(db);
  if(fabsf(db-gLineGainDb)>0.001f) {gLineGainDb=db;gLineGainDirty=true;}
}
bool mixerGetLineGainSource(bool &digital) {
  if(!gLineSourceKnown || gLineSourcePending)return false;
  digital=gLineSourceDigital;return true;
}
bool mixerGetLineSourceConfirmed(bool &digital) {
  digital=gLineSourceDigital;
  return gLineSourceKnown;
}
void mixerToggleLineSource() { toggleLineSource(); }
void mixerServiceLineSource() { serviceLineSource(); }
void mixerLineSourceUnavailable() {
  if(gLineSourceKnown || gLineSourcePending) {
    gLineSourceDirty=true;
    gLineSourcePoll=millis()-1000; // one immediate recovery poll, then normal interval
  }
  gLineSourceKnown=false;gLineSourcePending=false;gLineSourceChecking=false;
}


void mixerSetSubBassFromEsp32(float freqHz, float db, bool redraw)
{
  freqHz=clampSubBassFreqHz(freqHz); db=clampSubBassDb(db);
  const bool hzChanged=(gSubBassFreqHz!=freqHz), dbChanged=(gSubBassDb!=db);
  gSubBassFreqHz=freqHz; gSubBassDb=db;
  if (redraw && currentScreen==MIXER) {
    if (hzChanged) redrawSubBassHzOnly();
    if (dbChanged) redrawSubBassDbOnly();
  }
}




// ===== Publiczne wrappery dotyku popupu MIC Doubler =====
// Implementacja pozostaje w anonimowym namespace, ale te funkcje musza
// miec linkage globalne, bo sa wywolywane z glownego pliku .ino.
bool mixerMicDoublerEditActive()
{
  return mixerMicDoublerEditActiveImpl();
}

bool mixerTouchIsMicDoublerBar(uint16_t x, uint16_t y)
{
  return mixerTouchIsMicDoublerBarImpl(x, y);
}

void handleMixerMicDoublerTouchDown(uint16_t x, uint16_t y)
{
  handleMixerMicDoublerTouchDownImpl(x, y);
}

void handleMixerMicDoublerTouchDrag(uint16_t x, uint16_t y)
{
  handleMixerMicDoublerTouchDragImpl(x, y);
}

void mixerSetLevels(int ch, float fader01, float vuL01, float vuR01)
{
  if (ch < 0 || ch >= CH_STRIP_COUNT) return;
  gLevels.fader[ch] = clamp01(fader01);
  gLevels.vuL[ch]   = clamp01(vuL01);
  gLevels.vuR[ch]   = clamp01(vuR01);
}


void mixerResetToStartupDefaults(bool redraw)
{
  // Ten stan musi odpowiadac startowym ustawieniom wymuszanym po stronie ESP32
  // w applyMixerState(makeFixedStartState(), ...).
  gMasterDb = -40.0f;

  gMicGainDb = 12.0f;
  gMicFaderDb = -40.0f;
  gBluetoothDb = 12.0f;
  gBluetoothFaderDb = -40.0f;
  gLineGainDb = 12.0f;
  gLineFaderDb = -40.0f;
  gAuxFaderDb = -40.0f;

  gMicSwitchOn = false;
  gBluetoothSwitchOn = false;
  gLineSwitchOn = false;
  gLineSourceDigital=false;gLineSourceKnown=false;gLineSourcePending=false;
  gLineSourceChecking=false;gLineSourcePoll=millis()-1000;
  gLineSourceDirty=true;
  gAuxSwitchOn = false;
  gSumSwitchOn = false;

  gMicLimiterOn = true;
  gBluetoothLimiterOn = true;
  gLineLimiterOn = true;
  gSumLimiterOn = true;

  gMicDoublerOn = false;
  gMicDoublerStrengthDb = -36.0f;

  // false = Equalizer 20 ON, true = Equalizer 20 OFF
  gAuxEq20Off = false;
  gSumEq20Off = false;

  gSubBassFreqHz = 80.0f;
  gSubBassDb = 0.0f;

  gMasterEditMode = false;
  gMicGainEditMode = false;
  gMicFaderEditMode = false;
  gBluetoothEditMode = false;
  gBluetoothFaderEditMode = false;
  gLineGainEditMode = false;
  gLineFaderEditMode = false;
  gAuxFaderEditMode = false;
  gMicDoublerEditMode = false;
  gSubBassFreqEditMode = false;
  gSubBassDbEditMode = false;

  gLevels.fader[CH_MIC]       = micFaderDbTo01(gMicFaderDb);
  gLevels.fader[CH_BLUETOOTH] = bluetoothFaderDbTo01(gBluetoothFaderDb);
  gLevels.fader[CH_SUM]       = masterDbTo01(gMasterDb);
  gLevels.fader[CH_LINE]      = lineFaderDbTo01(gLineFaderDb);
  gLevels.fader[CH_AUX]       = auxFaderDbTo01(gAuxFaderDb);

  if (redraw && currentScreen == MIXER) {
    drawMixerScreen();
  }
}


void drawMixerScreen()
{
  gLinePaintedBackground=lineBackground();
  gMixerDirty=0; gMixerClipDirty=0; gPopupValueDirty=false; gMixerFocusDirty=false;
  for (int i=0;i<CH_STRIP_COUNT;++i) gMixerVuDirty[i]=false;
  invalidateVuFillCache();
  initMixerFocusElements();
  mixerFocusManager.begin();
  mixerFocusManager.setElements(mixerElements,mixerElementCount);
  if (gLastMixerFocusIndex<0 || gLastMixerFocusIndex>=mixerElementCount) gLastMixerFocusIndex=MIX_FOCUS_SETTING;
  mixerFocusManager.setFocusIndex(gLastMixerFocusIndex);
  gMasterEditMode=false; gMicGainEditMode=false; gMicFaderEditMode=false;
  gBluetoothEditMode=false; gBluetoothFaderEditMode=false;
  gLineGainEditMode=false; gLineFaderEditMode=false; gAuxFaderEditMode=false;
  gMicDoublerEditMode=false; gSubBassFreqEditMode=false; gSubBassDbEditMode=false;
  gLevels.fader[CH_MIC]=micFaderDbTo01(gMicFaderDb);
  gLevels.fader[CH_BLUETOOTH]=bluetoothFaderDbTo01(gBluetoothFaderDb);
  gLevels.fader[CH_SUM]=masterDbTo01(gMasterDb);
  gLevels.fader[CH_LINE]=lineFaderDbTo01(gLineFaderDb);
  gLevels.fader[CH_AUX]=auxFaderDbTo01(gAuxFaderDb);
  ER5517.Font_Select_8x16_16x16();
  fillRect(0,0,SCREEN_W-1,SCREEN_H-1,Black);
  drawRect(OUTER); drawRect(LEFT_PANEL); drawLeftPanelSeparators();
  drawChannelStrip(CH_MIC,"Mic","Equalizer 6",true,true);
  drawChannelStrip(CH_BLUETOOTH,"Bluetooth","Equalizer 4",false,true);
  drawChannelStrip(CH_LINE,"Line stereo","Equalizer 4",false,true);
  drawRightPanels();
  drawVerticalButton(BTN_SETTING,"SETING",false);
  drawVerticalButton(BTN_TUNING,"TUNING",false);
  // The full strip/panel painters already draw all other focus frames.
  const int idx=mixerFocusManager.getFocusIndex();
  gPaintedFocus=idx;
  if (idx==MIX_FOCUS_SETTING || idx==MIX_FOCUS_TUNING || idx==MIX_FOCUS_MIC_SWITCH ||
      idx==MIX_FOCUS_BT_SWITCH || idx==MIX_FOCUS_AUX_SWITCH || idx==MIX_FOCUS_SUM_SWITCH || idx==MIX_FOCUS_SUM_VU) {
    const MixerFocusElement& e=mixerElements[idx];
    drawFocusBorder(e.x,e.y,e.w,e.h,Blue);
    drawFocusBorder(e.x-2,e.y-2,e.w+4,e.h+4,Blue);
  }
  if (idx==MIX_FOCUS_SUM) {
    const int x=SUM_PANEL.x+26-6, y=SUM_PANEL.y+228-6;
    const int h=iMax(60,rectBottom(SUM_PANEL)-14-34-12-(SUM_PANEL.y+228))+12;
    drawFocusBorder(x,y,42,h,Blue); drawFocusBorder(x-2,y-2,46,h+4,Blue);
  }
  gLineSourceDirty=false; gLineGainDirty=false;
  // Returning from another MIXER page uses the already confirmed source.
  // Only request a fresh state when needed; never invalidate the painted strip
  // just because the user spent time on another screen.
  const uint32_t now=millis();
  if (!gLineSourcePending && ((!gLineSourceChecking && !gLineSourceKnown) || now-gLineSourcePoll>=1000))
    requestLineSource(now);
}

void updateMixerScreen()
{
  if (currentScreen != MIXER) return;
  // Queue old focus before a possible complete LINE repaint, which can
  // satisfy the pending redraw of that same region.
  const int focused=mixerFocusManager.getFocusIndex();
  if (!gMicDoublerEditMode && focused!=gPaintedFocus && gPaintedFocus>=0)
    requestMixerElement(gPaintedFocus);
  serviceLineSource();
  if (gMicDoublerEditMode) {
    if (gPopupValueDirty) { gPopupValueDirty=false; paintMicDoublerValue(); }
    // LINE and AUX intersect the modal. Their latest values are retained,
    // but MIC, BT and SUM meters remain live outside its rectangle.
    if (gMixerVuDirty[CH_MIC]) {gMixerVuDirty[CH_MIC]=false; redrawLeftVuOnly(CH_MIC);}
    if (gMixerVuDirty[CH_BLUETOOTH]) {gMixerVuDirty[CH_BLUETOOTH]=false; redrawLeftVuOnly(CH_BLUETOOTH);}
    if (gMixerVuDirty[CH_SUM]) {gMixerVuDirty[CH_SUM]=false; redrawSumVuOnly();}
    // CLIP indicators are above the overlay; continue showing overloads.
    if (gMixerClipDirty&(1u<<CH_MIC)) {gMixerClipDirty&=~(1u<<CH_MIC); redrawMicClipOnly();}
    if (gMixerClipDirty&(1u<<CH_BLUETOOTH)) {gMixerClipDirty&=~(1u<<CH_BLUETOOTH); redrawBluetoothClipOnly();}
    if ((gMixerClipDirty&(1u<<CH_LINE)) && gLinePaintedBackground==lineBackground()) {
      gMixerClipDirty&=~(1u<<CH_LINE); redrawLineClipOnly();
    }
    return;
  }
  const int last=(focused==MIX_FOCUS_LINE_SOURCE)?MIX_FOCUS_LINE_SWITCH:focused;
  const bool focusChanged=gMixerFocusDirty || focused!=gPaintedFocus;
  const uint32_t dirty=gMixerDirty; gMixerDirty=0;
  gMixerFocusDirty=false;
  gPaintedFocus=focused;
  // Old focus is erased before painting the final focus, including two-finger drags.
  for (int i=0;i<mixerElementCount;++i)
    if (i!=last && (dirty&(1u<<i))) paintMixerFocusElement(i);
  if (last>=0 && last<mixerElementCount) {
    if (dirty&(1u<<last)) paintMixerFocusElement(last);
    else {
      bool frameNeedsPaint=focusChanged;
      for (int i=0;i<mixerElementCount && !frameNeedsPaint;++i)
        if ((dirty&(1u<<i)) && mixerFocusGroup(i)==mixerFocusGroup(focused)) frameNeedsPaint=true;
      if (frameNeedsPaint) paintFocusFrameOnly(focused);
    }
  }
  const uint8_t clips=gMixerClipDirty; gMixerClipDirty=0;
  if ((clips&(1u<<CH_MIC)) && !(dirty&(1u<<MIX_FOCUS_MIC_GAIN))) redrawMicClipOnly();
  if ((clips&(1u<<CH_BLUETOOTH)) && !(dirty&(1u<<MIX_FOCUS_BT_GAIN))) redrawBluetoothClipOnly();
  if ((clips&(1u<<CH_LINE)) && !(dirty&(1u<<MIX_FOCUS_LINE_GAIN))) redrawLineClipOnly();
  for (int ch=0;ch<CH_STRIP_COUNT;++ch) {
    if (!gMixerVuDirty[ch]) continue;
    gMixerVuDirty[ch]=false;
    if (ch==CH_SUM) redrawSumVuOnly();
    else if (ch==CH_AUX) redrawAuxVuOnly();
    else redrawLeftVuOnly(ch);
  }
}

void mixerSetMasterDb(float db, bool redraw)
{
  db = clampMasterDb(db);
  const bool changed = (gMasterDb != db);
  gMasterDb = db;
  redraw = redraw && changed;
  gLevels.fader[CH_SUM] = masterDbTo01(gMasterDb);

  if (redraw && currentScreen == MIXER) {
    redrawSumFaderArea();
  }
}

float mixerGetMasterDb()
{
  return gMasterDb;
}

void mixerSetMicGainDb(float db, bool redraw)
{
  db = clampMicGainDb(db);
  const bool changed = (gMicGainDb != db);
  gMicGainDb = db;
  redraw = redraw && changed;
  if (redraw && currentScreen == MIXER) redrawMicGainArea();
}

void mixerSetMicClipFromEsp32(bool active)
{
  if (gMicClipActive == active) return;
  gMicClipActive = active;
  requestMixerClip(CH_MIC);
}

void mixerSetBluetoothClipFromEsp32(bool active)
{
  if (gBluetoothClipActive == active) return;
  gBluetoothClipActive = active;
  requestMixerClip(CH_BLUETOOTH);
}

void mixerSetLineClipFromEsp32(bool active)
{
  if (gLineClipActive == active) return;
  gLineClipActive = active;
  requestMixerClip(CH_LINE);
}

void mixerSetMicSignalState(bool readbackIsOne, bool redraw)
{
  if (gMicSignalReadbackIsOne == readbackIsOne) {
    return;
  }

  gMicSignalReadbackIsOne = readbackIsOne;

  if (redraw && currentScreen == MIXER) {
    redrawMicGainArea();
  }
}

void mixerSetMicFaderDb(float db, bool redraw)
{
  db = clampMicFaderDb(db);
  const bool changed = (gMicFaderDb != db);
  gMicFaderDb = db;
  redraw = redraw && changed;
  gLevels.fader[CH_MIC] = micFaderDbTo01(gMicFaderDb);
  if (redraw && currentScreen == MIXER) redrawMicFaderArea();
}

void mixerSetBluetoothDb(float db, bool redraw)
{
  db = clampBluetoothDb(db);
  const bool changed = (gBluetoothDb != db);
  gBluetoothDb = db;
  redraw = redraw && changed;
  if (redraw && currentScreen == MIXER) redrawBluetoothGainArea();
}

float mixerGetBluetoothDb()
{
  return gBluetoothDb;
}

void mixerSetBluetoothFaderDb(float db, bool redraw)
{
  db = clampBluetoothFaderDb(db);
  const bool changed = (gBluetoothFaderDb != db);
  gBluetoothFaderDb = db;
  redraw = redraw && changed;
  gLevels.fader[CH_BLUETOOTH] = bluetoothFaderDbTo01(gBluetoothFaderDb);
  if (redraw && currentScreen == MIXER) redrawBluetoothFaderArea();
}

void mixerSetBluetoothSignalState(bool readbackIsOne, bool redraw)
{
  if (gBluetoothSignalReadbackIsOne == readbackIsOne) {
    return;
  }

  gBluetoothSignalReadbackIsOne = readbackIsOne;

  if (redraw && currentScreen == MIXER) {
    redrawBluetoothGainArea();
  }
}

void mixerSetLineGainDb(float db, bool redraw)
{
  db = clampLineGainDb(db);
  const bool changed = (gLineGainDb != db);
  gLineGainDb = db;
  redraw = redraw && changed;
  if (redraw && currentScreen == MIXER) redrawLineGainArea();
}

void mixerSetLineSignalState(bool readbackIsOne, bool redraw)
{
  if (gLineSignalReadbackIsOne == readbackIsOne) {
    return;
  }

  gLineSignalReadbackIsOne = readbackIsOne;

  if (redraw && currentScreen == MIXER) {
    redrawLineGainArea();
  }
}

void mixerSetLineFaderDb(float db, bool redraw)
{
  db = clampLineFaderDb(db);
  const bool changed = (gLineFaderDb != db);
  gLineFaderDb = db;
  redraw = redraw && changed;
  gLevels.fader[CH_LINE] = lineFaderDbTo01(gLineFaderDb);
  if (redraw && currentScreen == MIXER) redrawLineFaderArea();
}

float mixerGetAuxFaderDb() { return gAuxFaderDb; }
bool mixerGetSumSwitchOn() { return gSumSwitchOn; }

void mixerSetAuxFaderDb(float db, bool redraw)
{
  db = clampAuxFaderDb(db);
  const bool changed = (gAuxFaderDb != db);
  gAuxFaderDb = db;
  redraw = redraw && changed;
  gLevels.fader[CH_AUX] = auxFaderDbTo01(gAuxFaderDb);
  if (redraw && currentScreen == MIXER) redrawAuxFaderArea();
}

void mixerSetMicSwitchState(bool on, bool redraw)
{
  const bool changed = (gMicSwitchOn != on);
  gMicSwitchOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawMicSwitchButton();
}

void mixerSetBluetoothSwitchState(bool on, bool redraw)
{
  const bool changed = (gBluetoothSwitchOn != on);
  gBluetoothSwitchOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawBluetoothSwitchButton();
}

void mixerSetLineSwitchState(bool on, bool redraw)
{
  const bool changed = (gLineSwitchOn != on);
  gLineSwitchOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawLineSwitchButton();
}

void mixerSetAuxSwitchState(bool on, bool redraw)
{
  const bool changed = (gAuxSwitchOn != on);
  gAuxSwitchOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawAuxSwitchButton();
}

void mixerSetSumSwitchState(bool on, bool redraw)
{
  const bool changed = (gSumSwitchOn != on);
  gSumSwitchOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawSumSwitchButton();
}

void mixerSetMicLimiterState(bool on, bool redraw)
{
  const bool changed = (gMicLimiterOn != on);
  gMicLimiterOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawMicLimiterButton();
}

void mixerSetBluetoothLimiterState(bool on, bool redraw)
{
  const bool changed = (gBluetoothLimiterOn != on);
  gBluetoothLimiterOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawBluetoothLimiterButton();
}

void mixerSetLineLimiterState(bool on, bool redraw)
{
  const bool changed = (gLineLimiterOn != on);
  gLineLimiterOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawLineLimiterButton();
}

void mixerSetSumLimiterState(bool on, bool redraw)
{
  const bool changed = (gSumLimiterOn != on);
  gSumLimiterOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawSumLimiterButton();
}

void mixerSetMicDoublerState(bool on, bool redraw)
{
  const bool changed = (gMicDoublerOn != on);
  gMicDoublerOn = on;
  if (changed && redraw && currentScreen == MIXER) redrawMicDoublerButton();
}

void mixerSetMicDoublerStrengthDb(float db, bool redraw)
{
  db = clampMicDoublerStrengthDb(db);
  const bool changed=(gMicDoublerStrengthDb!=db);
  gMicDoublerStrengthDb=db;

  // Nie otwieramy popupu samą synchronizacją stanu. Jeśli użytkownik
  // właśnie edytuje Doubler MIC, odświeżamy widoczną wartość.
  if (changed && redraw && currentScreen == MIXER && gMicDoublerEditMode) {
    gPopupValueDirty=true;
  }
}

void mixerSetAuxEq20PrePostState(bool off, bool redraw)
{
  // Nazwa funkcji zostaje stara dla zgodności z due_esp32_link.
  // Parametr off: false = Equalizer 20 ON, true = Equalizer 20 OFF.
  const bool changed = (gAuxEq20Off != off);
  gAuxEq20Off = off;
  if (changed && redraw) redrawAuxPrePostEq20Button();
}

void mixerSetSumEq20PrePostState(bool off, bool redraw)
{
  // Nazwa funkcji zostaje stara dla zgodności z due_esp32_link.
  // Parametr off: false = Equalizer 20 ON, true = Equalizer 20 OFF.
  const bool changed = (gSumEq20Off != off);
  gSumEq20Off = off;
  if (changed && redraw) redrawSumPrePostEq20Button();
}

namespace {
LimiterHold btJoystickHold;
LimiterHold lineJoystickHold;
LimiterHold sumJoystickHold;
LimiterHold micJoystickHold;
bool btJoystickWaitForRelease = false;
static void applyBtLimiterHold(LimiterHold::Result result) {
  if (result == LimiterHold::CLICK) {
    mixerSetBluetoothLimiterState(!gBluetoothLimiterOn, true);
    dueEsp32LinkSendBluetoothLimiter(gBluetoothLimiterOn);
  } else if (result == LimiterHold::HOLD) {
    gLastMixerFocusIndex = MIX_FOCUS_BT_LIMITER;
    setScreen(SCREEN_LIMITER_BT);
  }
}
static void applyLineLimiterHold(LimiterHold::Result result) {
  if (result == LimiterHold::CLICK) {
    mixerSetLineLimiterState(!gLineLimiterOn, true);
    dueEsp32LinkSendLineLimiter(gLineLimiterOn);
  } else if (result == LimiterHold::HOLD) {
    gLastMixerFocusIndex = MIX_FOCUS_LINE_LIMITER;
    setScreen(SCREEN_LIMITER_LINE);
  }
}
static void applySumLimiterHold(LimiterHold::Result result) {
  if (result == LimiterHold::CLICK) {
    mixerSetSumLimiterState(!gSumLimiterOn, true);
    dueEsp32LinkSendSumLimiter(gSumLimiterOn);
  } else if (result == LimiterHold::HOLD) {
    gLastMixerFocusIndex = MIX_FOCUS_SUM_LIMITER;
    setScreen(SCREEN_LIMITER_SUM);
  }
}
static void applyMicLimiterHold(LimiterHold::Result result) {
  if (result == LimiterHold::CLICK) {
    mixerSetMicLimiterState(!gMicLimiterOn, true);
    dueEsp32LinkSendMicLimiter(gMicLimiterOn);
  } else if (result == LimiterHold::HOLD) {
    gLastMixerFocusIndex = MIX_FOCUS_MIC_LIMITER;
    setScreen(SCREEN_LIMITER_MIC);
  }
}
}

void handleMixerScreen()
{
  Direction dir = readJoystick();
  if (btJoystickWaitForRelease) {
    if (digitalRead(JOY_SW) != LOW) btJoystickWaitForRelease = false;
    return;
  }
  const bool btHoldWasActive = btJoystickHold.active;
  const bool btFocused = mixerFocusManager.getFocusIndex() == MIX_FOCUS_BT_LIMITER;
  applyBtLimiterHold(btJoystickHold.update(digitalRead(JOY_SW) == LOW,
                                          btFocused, millis()));
  if (currentScreen != MIXER) return;
  const bool lineHoldWasActive = lineJoystickHold.active;
  const bool lineFocused = mixerFocusManager.getFocusIndex() == MIX_FOCUS_LINE_LIMITER;
  applyLineLimiterHold(lineJoystickHold.update(digitalRead(JOY_SW) == LOW, lineFocused, millis()));
  if (currentScreen != MIXER) return;
  const bool micHoldWasActive = micJoystickHold.active;
  const bool micFocused = mixerFocusManager.getFocusIndex() == MIX_FOCUS_MIC_LIMITER;
  applyMicLimiterHold(micJoystickHold.update(digitalRead(JOY_SW) == LOW, micFocused, millis()));
  if (currentScreen != MIXER) return;
  const bool sumHoldWasActive = sumJoystickHold.active;
  const bool sumFocused = mixerFocusManager.getFocusIndex() == MIX_FOCUS_SUM_LIMITER;
  applySumLimiterHold(sumJoystickHold.update(digitalRead(JOY_SW) == LOW, sumFocused, millis()));
  if (currentScreen != MIXER || btHoldWasActive || lineHoldWasActive || micHoldWasActive || sumHoldWasActive ||
      ((btFocused || lineFocused || micFocused || sumFocused) && digitalRead(JOY_SW) == LOW)) return;

  if (dir == NONE) {
    gNavJoystickReleased = true;
    return;
  }

  int fIdx = mixerFocusManager.getFocusIndex();

  if (gSubBassFreqEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveSubBassFreqEditMode();
      return;
    }

    float newHz = gSubBassFreqHz;
    if (dir == LEFT || dir == DOWN) newHz -= 5.0f;
    if (dir == RIGHT || dir == UP)  newHz += 5.0f;

    newHz = clampSubBassFreqHz(newHz);
    if (fabs(newHz - gSubBassFreqHz) > 0.01f) {
      gSubBassFreqHz = newHz;
      redrawSubBassHzOnly();
      dueEsp32LinkSendSubBass(gSubBassFreqHz, gSubBassDb);

      Serial.print("[MIXER] SUB BASS Hz = ");
      Serial.println(gSubBassFreqHz, 0);
    }
    return;
  }

  if (gSubBassDbEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveSubBassDbEditMode();
      return;
    }

    float newDb = gSubBassDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampSubBassDb(newDb);
    if (fabs(newDb - gSubBassDb) > 0.01f) {
      gSubBassDb = newDb;
      redrawSubBassDbOnly();
      dueEsp32LinkSendSubBass(gSubBassFreqHz, gSubBassDb);

      Serial.print("[MIXER] SUB BASS dB = ");
      Serial.println(gSubBassDb, 1);
    }
    return;
  }

  if (gMicDoublerEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveMicDoublerEditMode();
      return;
    }

    float newDb = gMicDoublerStrengthDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampMicDoublerStrengthDb(newDb);
    if (fabs(newDb - gMicDoublerStrengthDb) > 0.01f) {
      gMicDoublerStrengthDb = newDb;
      gPopupValueDirty=true;
      dueEsp32LinkSendMicDoublerStrengthDb(gMicDoublerStrengthDb);

      Serial.print("[MIXER] MIC DOUBLER GAIN dB = ");
      Serial.println(gMicDoublerStrengthDb, 1);
    }
    return;
  }

  if (gMicGainEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveMicGainEditMode();
      return;
    }

    float newDb = gMicGainDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampMicGainDb(newDb);
    if (fabs(newDb - gMicGainDb) > 0.01f) {
      gMicGainDb = newDb;
      redrawMicGainArea();
      dueEsp32LinkSendMicGainDb(gMicGainDb);

      Serial.print("[MIXER] MIC GAIN dB = ");
      Serial.println(gMicGainDb, 1);
    }
    return;
  }

  if (gMicFaderEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveMicFaderEditMode();
      return;
    }

    float newDb = gMicFaderDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampMicFaderDb(newDb);
    if (fabs(newDb - gMicFaderDb) > 0.01f) {
      gMicFaderDb = newDb;
      gLevels.fader[CH_MIC] = micFaderDbTo01(gMicFaderDb);
      redrawMicFaderArea();

      float linear = micFaderDbToLinear(gMicFaderDb);
      dueEsp32LinkSendMicFader(linear);

      Serial.print("[MIXER] MIC FADER dB = ");
      Serial.print(gMicFaderDb, 1);
      Serial.print(" | linear = ");
      Serial.println(linear, 6);
    }
    return;
  }

  if (gBluetoothEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveBluetoothEditMode();
      return;
    }

    float newDb = gBluetoothDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampBluetoothDb(newDb);
    if (fabs(newDb - gBluetoothDb) > 0.01f) {
      gBluetoothDb = newDb;
      redrawBluetoothGainArea();
      dueEsp32LinkSendBluetoothDb(gBluetoothDb);

      Serial.print("[MIXER] BLUETOOTH GAIN dB = ");
      Serial.println(gBluetoothDb, 1);
    }
    return;
  }

  if (gBluetoothFaderEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveBluetoothFaderEditMode();
      return;
    }

    float newDb = gBluetoothFaderDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampBluetoothFaderDb(newDb);
    if (fabs(newDb - gBluetoothFaderDb) > 0.01f) {
      gBluetoothFaderDb = newDb;
      gLevels.fader[CH_BLUETOOTH] = bluetoothFaderDbTo01(gBluetoothFaderDb);
      redrawBluetoothFaderArea();

      float linear = bluetoothFaderDbToLinear(gBluetoothFaderDb);
      dueEsp32LinkSendBluetoothFader(linear);

      Serial.print("[MIXER] BLUETOOTH FADER dB = ");
      Serial.print(gBluetoothFaderDb, 1);
      Serial.print(" | linear = ");
      Serial.println(linear, 6);
    }
    return;
  }

  if (gLineGainEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveLineGainEditMode();
      return;
    }

    bool digital=false;
    if(!mixerGetLineGainSource(digital))return;
    float newDb = gLineGainDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampLineGainDb(newDb);
    if (fabs(newDb - gLineGainDb) > 0.01f) {
      gLineGainDb = newDb;
      redrawLineGainArea();

      float linear = lineGainDbToLinear(gLineGainDb);
      dueEsp32LinkSendLineGain(linear);

      Serial.print("[MIXER] LINE gain dB = ");
      Serial.print(gLineGainDb, 1);
      Serial.print(" | linear = ");
      Serial.println(linear, 6);
    }
    return;
  }

  if (gLineFaderEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveLineFaderEditMode();
      return;
    }

    float newDb = gLineFaderDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampLineFaderDb(newDb);
    if (fabs(newDb - gLineFaderDb) > 0.01f) {
      gLineFaderDb = newDb;
      gLevels.fader[CH_LINE] = lineFaderDbTo01(gLineFaderDb);
      redrawLineFaderArea();

      float linear = lineFaderDbToLinear(gLineFaderDb);
      dueEsp32LinkSendLineFader(linear);

      Serial.print("[MIXER] LINE FADER dB = ");
      Serial.print(gLineFaderDb, 1);
      Serial.print(" | linear = ");
      Serial.println(linear, 6);
    }
    return;
  }

  if (gAuxFaderEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveAuxFaderEditMode();
      return;
    }

    float newDb = gAuxFaderDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampAuxFaderDb(newDb);
    if (fabs(newDb - gAuxFaderDb) > 0.01f) {
      gAuxFaderDb = newDb;
      gLevels.fader[CH_AUX] = auxFaderDbTo01(gAuxFaderDb);
      redrawAuxFaderArea();

      float linear = auxFaderDbToLinear(gAuxFaderDb);
      dueEsp32LinkSendAuxFader(linear);

      Serial.print("[MIXER] AUX FADER dB = ");
      Serial.print(gAuxFaderDb, 1);
      Serial.print(" | linear = ");
      Serial.println(linear, 6);
    }
    return;
  }

  if (gMasterEditMode) {
    if (dir != PRESS) {
      if (!gNavJoystickReleased) return;

      unsigned long nowMs = millis();
      if (nowMs - gLastNavMoveMs < 120) return;

      gNavJoystickReleased = false;
      gLastNavMoveMs = nowMs;
    }

    if (dir == PRESS) {
      leaveMasterEditMode();
      return;
    }

    float newDb = gMasterDb;
    if (dir == LEFT || dir == DOWN) newDb -= 1.0f;
    if (dir == RIGHT || dir == UP)  newDb += 1.0f;

    newDb = clampMasterDb(newDb);
    if (fabs(newDb - gMasterDb) > 0.01f) {
      mixerSetMasterDb(newDb, true);
      dueEsp32LinkSendMasterDb(gMasterDb);
    }
    return;
  }

  if (dir != PRESS) {
    if (!gNavJoystickReleased) return;

    unsigned long nowMs = millis();
    if (nowMs - gLastNavMoveMs < 120) return;

    gNavJoystickReleased = false;
    gLastNavMoveMs = nowMs;
  }

  if (dir == PRESS) {
    if (fIdx == MIX_FOCUS_SUB_BASS_HZ) {
      enterSubBassFreqEditMode();
      return;
    }
    else if (fIdx == MIX_FOCUS_SUB_BASS_DB) {
      enterSubBassDbEditMode();
      return;
    }
    else if (fIdx == MIX_FOCUS_SETTING) {
      gLastMixerFocusIndex = fIdx;
      animateVerticalButtonPress(BTN_SETTING, "SETING");
      setScreen(SETING);
      return;
    }
    else if (fIdx == MIX_FOCUS_TUNING) {
      gLastMixerFocusIndex = fIdx;
      animateVerticalButtonPress(BTN_TUNING, "TUNING");
      setScreen(TUNING);
      return;
    }
    else if (fIdx == MIX_FOCUS_MIC_GAIN) {
      enterMicGainEditMode();
    }
    else if (fIdx == MIX_FOCUS_MIC_FADER) {
      enterMicFaderEditMode();
    }
    else if (fIdx == MIX_FOCUS_BT_GAIN) {
      enterBluetoothEditMode();
    }
    else if (fIdx == MIX_FOCUS_BT_FADER) {
      enterBluetoothFaderEditMode();
    }
    else if (fIdx == MIX_FOCUS_LINE_GAIN) {
      enterLineGainEditMode();
    }
    else if (fIdx == MIX_FOCUS_LINE_FADER) {
      enterLineFaderEditMode();
    }
    else if (fIdx == MIX_FOCUS_AUX_PREPOST) {
      gAuxEq20Off = !gAuxEq20Off;
      redrawAuxPrePostEq20Button();
      dueEsp32LinkSendAuxEq20PrePost(gAuxEq20Off);
    }
    else if (fIdx == MIX_FOCUS_AUX_FADER) {
      enterAuxFaderEditMode();
    }
    else if (fIdx == MIX_FOCUS_SUM) {
      enterMasterEditMode();
    }
    else if (fIdx == MIX_FOCUS_MIC_LIMITER) {
      mixerSetMicLimiterState(!gMicLimiterOn, true);
      dueEsp32LinkSendMicLimiter(gMicLimiterOn);
    }
    else if (fIdx == MIX_FOCUS_BT_LIMITER) {
      mixerSetBluetoothLimiterState(!gBluetoothLimiterOn, true);
      dueEsp32LinkSendBluetoothLimiter(gBluetoothLimiterOn);
    }
    else if (fIdx == MIX_FOCUS_LINE_LIMITER) {
      mixerSetLineLimiterState(!gLineLimiterOn, true);
      dueEsp32LinkSendLineLimiter(gLineLimiterOn);
    }
    else if (fIdx == MIX_FOCUS_SUM_LIMITER) {
      mixerSetSumLimiterState(!gSumLimiterOn, true);
      dueEsp32LinkSendSumLimiter(gSumLimiterOn);
    }
    else if (fIdx == MIX_FOCUS_SUM_EQ20) {
      gLastMixerFocusIndex = fIdx;
      setScreen(EQ20);
      return;
    }
    else if (fIdx == MIX_FOCUS_SUM_PREPOST) {
      gSumEq20Off = !gSumEq20Off;
      redrawSumPrePostEq20Button();
      dueEsp32LinkSendSumEq20PrePost(gSumEq20Off);
    }
    else if (fIdx == MIX_FOCUS_SUM_VU) {
      gLastMixerFocusIndex = fIdx;
      animateSumVuButtonPress();
      setScreen(VU_METER);
      return;
    }
    else if (fIdx == MIX_FOCUS_MIC_EQ) {
      gLastMixerFocusIndex = fIdx;
      setScreen(SCREEN_EQ6_MIC);
      return;
    }
    else if (fIdx == MIX_FOCUS_MIC_DOUBLER) {
      mixerSetMicDoublerState(!gMicDoublerOn, true);
      dueEsp32LinkSendMicDoubler(gMicDoublerOn);

      // Po wlaczeniu Doublera pokazujemy okno regulacji sily efektu.
      if (gMicDoublerOn) {
        enterMicDoublerEditMode();
      }
    }
    else if (fIdx == MIX_FOCUS_BT_EQ) {
      gLastMixerFocusIndex = fIdx;
      setScreen(SCREEN_EQ5_BT);
      return;
    }
    else if (fIdx == MIX_FOCUS_LINE_EQ) {
      gLastMixerFocusIndex = fIdx;
      setScreen(SCREEN_EQ5_LINE);
      return;
    }
    else if (fIdx == MIX_FOCUS_MIC_SWITCH) {
      mixerSetMicSwitchState(!gMicSwitchOn, true);
      dueEsp32LinkSendMicSwitch(gMicSwitchOn);
    }
    else if (fIdx == MIX_FOCUS_BT_SWITCH) {
      mixerSetBluetoothSwitchState(!gBluetoothSwitchOn, true);
      dueEsp32LinkSendBluetoothSwitch(gBluetoothSwitchOn);
    }
    else if (fIdx == MIX_FOCUS_LINE_SOURCE) {
      toggleLineSource();
    }
    else if (fIdx == MIX_FOCUS_LINE_SWITCH) {
      mixerSetLineSwitchState(!gLineSwitchOn, true);
      dueEsp32LinkSendLineSwitch(gLineSwitchOn);
    }
    else if (fIdx == MIX_FOCUS_AUX_SWITCH) {
      mixerSetAuxSwitchState(!gAuxSwitchOn, true);
      dueEsp32LinkSendAuxSwitch(gAuxSwitchOn);
    }
    else if (fIdx == MIX_FOCUS_SUM_SWITCH) {
      mixerSetSumSwitchState(!gSumSwitchOn, true);
      dueEsp32LinkSendSumSwitch(gSumSwitchOn);
    }

    redrawMixerFocusElement(fIdx);
    return;
  }

  int prevIdx = fIdx;
  int newIdx = mixerNextFocusIntuitive(fIdx, dir);

  if (newIdx < 0 || newIdx >= mixerElementCount) {
    newIdx = prevIdx;
  }

  if (newIdx != prevIdx) {
    mixerFocusManager.setFocusIndex(newIdx);
    gLastMixerFocusIndex = newIdx;
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(newIdx);
  }
}


static bool touchHitElement(int idx, uint16_t x, uint16_t y, int margin)
{
  const MixerFocusElement &e = mixerElements[idx];

  return (x >= (e.x - margin)) &&
         (x <= (e.x + e.w + margin)) &&
         (y >= (e.y - margin)) &&
         (y <= (e.y + e.h + margin));
}

static void touchSetFocus(int idx)
{
  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(idx);
  gLastMixerFocusIndex = idx;

  if (prevIdx != idx) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(idx);
  }
}

void handleMixerTouchDown(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  // =========================================================
  // SUB BASS -> Hz
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SUB_BASS_HZ, x, y, 0)) {
    Serial.println("[TOUCH] SUB BASS Hz");
    touchSetFocus(MIX_FOCUS_SUB_BASS_HZ);
    handleMixerSubBassHzTouchDrag(x, y);
    return;
  }

  // =========================================================
  // SUB BASS -> dB
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SUB_BASS_DB, x, y, 0)) {
    Serial.println("[TOUCH] SUB BASS dB");
    touchSetFocus(MIX_FOCUS_SUB_BASS_DB);
    handleMixerSubBassDbTouchDrag(x, y);
    return;
  }

  // =========================================================
  // MIC -> Gain
  // =========================================================
  if (touchHitElement(MIX_FOCUS_MIC_GAIN, x, y, 0)) {
    Serial.println("[TOUCH] MIC GAIN");
    touchSetFocus(MIX_FOCUS_MIC_GAIN);
    enterMicGainEditMode();
    return;
  }

  // =========================================================
  // MIC -> Limiter ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_MIC_LIMITER, x, y, 0)) {
    Serial.println("[TOUCH] MIC Limiter ON/OFF");
    touchSetFocus(MIX_FOCUS_MIC_LIMITER);
    mixerSetMicLimiterState(!gMicLimiterOn, true);
    dueEsp32LinkSendMicLimiter(gMicLimiterOn);
    return;
  }

  // =========================================================
  // MIC -> Equalizer 6
  // =========================================================
  if (touchHitElement(MIX_FOCUS_MIC_EQ, x, y, 0)) {
    Serial.println("[TOUCH] MIC Equalizer 6");
    touchSetFocus(MIX_FOCUS_MIC_EQ);
    setScreen(SCREEN_EQ6_MIC);
    return;
  }

  // =========================================================
  // MIC -> Doubler ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_MIC_DOUBLER, x, y, 0)) {
    Serial.println("[TOUCH] MIC Doubler ON/OFF");
    touchSetFocus(MIX_FOCUS_MIC_DOUBLER);
    mixerSetMicDoublerState(!gMicDoublerOn, true);
    dueEsp32LinkSendMicDoubler(gMicDoublerOn);
    if (gMicDoublerOn) {
      enterMicDoublerEditMode();
    }
    return;
  }

  // =========================================================
  // MIC -> suwak glosnosci
  // =========================================================
  if (touchHitElement(MIX_FOCUS_MIC_FADER, x, y, 0)) {
    Serial.println("[TOUCH] MIC FADER");
    handleMixerMicFaderTouchDrag(x, y);
    return;
  }

  // =========================================================
  // MIC -> MIC ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_MIC_SWITCH, x, y, 0)) {
    Serial.println("[TOUCH] MIC ON/OFF");
    touchSetFocus(MIX_FOCUS_MIC_SWITCH);
    mixerSetMicSwitchState(!gMicSwitchOn, true);
    dueEsp32LinkSendMicSwitch(gMicSwitchOn);
    return;
  }

  // =========================================================
  // BT -> Gain
  // =========================================================
  if (touchHitElement(MIX_FOCUS_BT_GAIN, x, y, 0)) {
    Serial.println("[TOUCH] BT GAIN");
    touchSetFocus(MIX_FOCUS_BT_GAIN);
    enterBluetoothEditMode();
    return;
  }

  // =========================================================
  // BT -> Limiter ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_BT_LIMITER, x, y, 0)) {
    Serial.println("[TOUCH] BT Limiter ON/OFF");
    touchSetFocus(MIX_FOCUS_BT_LIMITER);
    mixerSetBluetoothLimiterState(!gBluetoothLimiterOn, true);
    dueEsp32LinkSendBluetoothLimiter(gBluetoothLimiterOn);
    return;
  }

  // =========================================================
  // BT -> Equalizer 4
  // =========================================================
  if (touchHitElement(MIX_FOCUS_BT_EQ, x, y, 0)) {
    Serial.println("[TOUCH] BT Equalizer 4");
    touchSetFocus(MIX_FOCUS_BT_EQ);
    setScreen(SCREEN_EQ5_BT);
    return;
  }

  // =========================================================
  // BT -> suwak glosnosci
  // =========================================================
  if (touchHitElement(MIX_FOCUS_BT_FADER, x, y, 0)) {
    Serial.println("[TOUCH] BT FADER");
    handleMixerBluetoothFaderTouchDrag(x, y);
    return;
  }

  // =========================================================
  // BT -> BT ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_BT_SWITCH, x, y, 0)) {
    Serial.println("[TOUCH] BT ON/OFF");
    touchSetFocus(MIX_FOCUS_BT_SWITCH);
    mixerSetBluetoothSwitchState(!gBluetoothSwitchOn, true);
    dueEsp32LinkSendBluetoothSwitch(gBluetoothSwitchOn);
    return;
  }

  // =========================================================
  // LINE -> Gain
  // =========================================================
  if (touchHitElement(MIX_FOCUS_LINE_GAIN, x, y, 0)) {
    Serial.println("[TOUCH] LINE GAIN");
    touchSetFocus(MIX_FOCUS_LINE_GAIN);
    enterLineGainEditMode();
    return;
  }

  // =========================================================
  // LINE -> Limiter ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_LINE_LIMITER, x, y, 0)) {
    Serial.println("[TOUCH] LINE Limiter ON/OFF");
    touchSetFocus(MIX_FOCUS_LINE_LIMITER);
    mixerSetLineLimiterState(!gLineLimiterOn, true);
    dueEsp32LinkSendLineLimiter(gLineLimiterOn);
    return;
  }

  // =========================================================
  // LINE -> Equalizer 4
  // =========================================================
  if (touchHitElement(MIX_FOCUS_LINE_EQ, x, y, 0)) {
    Serial.println("[TOUCH] LINE Equalizer 4");
    touchSetFocus(MIX_FOCUS_LINE_EQ);
    setScreen(SCREEN_EQ5_LINE);
    return;
  }

  // =========================================================
  // LINE -> suwak glosnosci
  // =========================================================
  if (touchHitElement(MIX_FOCUS_LINE_FADER, x, y, 0)) {
    Serial.println("[TOUCH] LINE FADER");
    handleMixerLineFaderTouchDrag(x, y);
    return;
  }

  // =========================================================
  // LINE -> LINE ON/OFF
  // =========================================================
  if(touchHitElement(MIX_FOCUS_LINE_SOURCE,x,y,0)) {
    touchSetFocus(MIX_FOCUS_LINE_SOURCE);toggleLineSource();return;
  }
  if (touchHitElement(MIX_FOCUS_LINE_SWITCH, x, y, 0)) {
    Serial.println("[TOUCH] LINE ON/OFF");
    touchSetFocus(MIX_FOCUS_LINE_SWITCH);
    mixerSetLineSwitchState(!gLineSwitchOn, true);
    dueEsp32LinkSendLineSwitch(gLineSwitchOn);
    return;
  }
  // =========================================================
  // AUX -> Equalizer 20 ON/OFF / PRE-POST
  // =========================================================
  if (touchHitElement(MIX_FOCUS_AUX_PREPOST, x, y, 0)) {
    Serial.println("[TOUCH] AUX Equalizer 20 ON/OFF");

    touchSetFocus(MIX_FOCUS_AUX_PREPOST);

    gAuxEq20Off = !gAuxEq20Off;
    redrawAuxPrePostEq20Button();
    dueEsp32LinkSendAuxEq20PrePost(gAuxEq20Off);
    return;
  }

  // =========================================================
  // AUX -> AUX ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_AUX_SWITCH, x, y, 0)) {
    Serial.println("[TOUCH] AUX ON/OFF");

    touchSetFocus(MIX_FOCUS_AUX_SWITCH);

    mixerSetAuxSwitchState(!gAuxSwitchOn, true);
    dueEsp32LinkSendAuxSwitch(gAuxSwitchOn);
    return;
  }

  // =========================================================
  // AUX -> suwak glosnosci
  // =========================================================
  if (touchHitElement(MIX_FOCUS_AUX_FADER, x, y, 0)) {
    Serial.println("[TOUCH] AUX FADER");
    handleMixerAuxFaderTouchDrag(x, y);
    return;
  }

  // =========================================================
  // SUMA -> Equalizer 20
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SUM_EQ20, x, y, 0)) {
    Serial.println("[TOUCH] SUMA Equalizer 20");

    touchSetFocus(MIX_FOCUS_SUM_EQ20);
    setScreen(EQ20);
    return;
  }

  // =========================================================
  // SUMA -> Limiter ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SUM_LIMITER, x, y, 0)) {
    Serial.println("[TOUCH] SUMA Limiter ON/OFF");

    touchSetFocus(MIX_FOCUS_SUM_LIMITER);

    mixerSetSumLimiterState(!gSumLimiterOn, true);
    dueEsp32LinkSendSumLimiter(gSumLimiterOn);
    return;
  }

  // =========================================================
  // SUMA -> Equalizer 20 ON/OFF / PRE-POST
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SUM_PREPOST, x, y, 0)) {
    Serial.println("[TOUCH] SUMA Equalizer 20 ON/OFF");

    touchSetFocus(MIX_FOCUS_SUM_PREPOST);

    gSumEq20Off = !gSumEq20Off;
    redrawSumPrePostEq20Button();
    dueEsp32LinkSendSumEq20PrePost(gSumEq20Off);
    return;
  }

  // =========================================================
  // SUMA -> VU
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SUM_VU, x, y, 0)) {
    Serial.println("[TOUCH] SUMA VU");

    touchSetFocus(MIX_FOCUS_SUM_VU);
    animateSumVuButtonPress();
    setScreen(VU_METER);
    return;
  }

  // =========================================================
  // SUMA -> SUMA ON/OFF
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SUM_SWITCH, x, y, 0)) {
    Serial.println("[TOUCH] SUMA ON/OFF");

    touchSetFocus(MIX_FOCUS_SUM_SWITCH);

    mixerSetSumSwitchState(!gSumSwitchOn, true);
    dueEsp32LinkSendSumSwitch(gSumSwitchOn);
    return;
  }

  // =========================================================
  // SUMA -> suwak glosnosci
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SUM, x, y, 0)) {
    Serial.println("[TOUCH] SUMA FADER");
    handleMixerSumFaderTouchDrag(x, y);
    return;
  }

  // =========================================================
  // SETING -> pierwsze dotkniecie = focus, drugie = wejscie
  // =========================================================
  if (touchHitElement(MIX_FOCUS_SETTING, x, y, 0)) {
    Serial.println("[TOUCH] SETING");

    if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_SETTING) {
      setScreen(SETING);
    } else {
      touchSetFocus(MIX_FOCUS_SETTING);
    }

    return;
  }

  // =========================================================
  // TUNING -> pierwsze dotkniecie = focus, drugie = wejscie
  // =========================================================
  if (touchHitElement(MIX_FOCUS_TUNING, x, y, 0)) {
    Serial.println("[TOUCH] TUNING");

    if (mixerFocusManager.getFocusIndex() == MIX_FOCUS_TUNING) {
      gLastMixerFocusIndex = MIX_FOCUS_TUNING;
      animateVerticalButtonPress(BTN_TUNING, "TUNING");
      setScreen(TUNING);
    } else {
      touchSetFocus(MIX_FOCUS_TUNING);
    }

    return;
  }
}

bool mixerTouchIsSubBassHz(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  const int margin = 8;
  return touchHitElement(MIX_FOCUS_SUB_BASS_HZ, x, y, margin);
}

bool mixerTouchIsSubBassDb(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  const int margin = 8;
  return touchHitElement(MIX_FOCUS_SUB_BASS_DB, x, y, margin);
}

bool mixerTouchIsMicGain(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  const int margin = 8;
  return touchHitElement(MIX_FOCUS_MIC_GAIN, x, y, margin);
}

bool mixerTouchIsBluetoothGain(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  const int margin = 8;
  return touchHitElement(MIX_FOCUS_BT_GAIN, x, y, margin);
}

bool mixerTouchIsLineGain(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  const int margin = 8;
  return touchHitElement(MIX_FOCUS_LINE_GAIN, x, y, margin);
}

bool mixerTouchIsMicFader(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  const int margin = 10;
  return touchHitElement(MIX_FOCUS_MIC_FADER, x, y, margin);
}

bool mixerTouchIsBluetoothFader(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  const int margin = 10;
  return touchHitElement(MIX_FOCUS_BT_FADER, x, y, margin);
}

bool mixerTouchIsLineFader(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  const int margin = 10;
  return touchHitElement(MIX_FOCUS_LINE_FADER, x, y, margin);
}

bool mixerTouchIsSumFader(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  // Lekko powiekszony obszar trafienia, zeby palcem bylo wygodniej.
  const int margin = 10;
  return touchHitElement(MIX_FOCUS_SUM, x, y, margin);
}

bool mixerTouchIsAuxFader(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return false;

  // Lekko powiekszony obszar trafienia, zeby palcem bylo wygodniej.
  const int margin = 10;
  return touchHitElement(MIX_FOCUS_AUX_FADER, x, y, margin);
}

void handleMixerSubBassHzTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &el =
      mixerElements[MIX_FOCUS_SUB_BASS_HZ];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_SUB_BASS_HZ);
  gLastMixerFocusIndex = MIX_FOCUS_SUB_BASS_HZ;

  if (prevIdx != MIX_FOCUS_SUB_BASS_HZ) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_SUB_BASS_HZ);
  }

  int usableLeft  = el.x + 8;
  int usableRight = el.x + el.w - 8;

  if (x < usableLeft) x = usableLeft;
  if (x > usableRight) x = usableRight;

  float value01 =
      (float)(x - usableLeft) / (float)(usableRight - usableLeft);

  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newHz =
      SUB_BASS_FREQ_MIN_HZ +
      value01 * (SUB_BASS_FREQ_MAX_HZ - SUB_BASS_FREQ_MIN_HZ);

  newHz = clampSubBassFreqHz(newHz);

  if (fabs(newHz - gSubBassFreqHz) >= 1.0f) {
    gSubBassFreqHz = newHz;
    redrawSubBassHzOnly();
    dueEsp32LinkSendSubBass(gSubBassFreqHz, gSubBassDb);

    Serial.print("[TOUCH DRAG] SUB BASS Hz = ");
    Serial.println(gSubBassFreqHz, 0);
  }
}

void handleMixerSubBassDbTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &el =
      mixerElements[MIX_FOCUS_SUB_BASS_DB];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_SUB_BASS_DB);
  gLastMixerFocusIndex = MIX_FOCUS_SUB_BASS_DB;

  if (prevIdx != MIX_FOCUS_SUB_BASS_DB) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_SUB_BASS_DB);
  }

  int usableLeft  = el.x + 8;
  int usableRight = el.x + el.w - 8;

  if (x < usableLeft) x = usableLeft;
  if (x > usableRight) x = usableRight;

  float value01 =
      (float)(x - usableLeft) / (float)(usableRight - usableLeft);

  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb =
      SUB_BASS_DB_MIN +
      value01 * (SUB_BASS_DB_MAX - SUB_BASS_DB_MIN);

  newDb = clampSubBassDb(newDb);

  if (fabs(newDb - gSubBassDb) >= 0.2f) {
    gSubBassDb = newDb;
    redrawSubBassDbOnly();
    dueEsp32LinkSendSubBass(gSubBassFreqHz, gSubBassDb);

    Serial.print("[TOUCH DRAG] SUB BASS dB = ");
    Serial.println(gSubBassDb, 1);
  }
}

void handleMixerMicGainTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &el = mixerElements[MIX_FOCUS_MIC_GAIN];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_MIC_GAIN);
  gLastMixerFocusIndex = MIX_FOCUS_MIC_GAIN;
  if (!gMicGainEditMode) gMixerFocusDirty=true;
  gMicGainEditMode = true;

  if (prevIdx != MIX_FOCUS_MIC_GAIN) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_MIC_GAIN);
  }

  int usableLeft  = el.x + 8;
  int usableRight = el.x + el.w - 8;

  if (x < usableLeft) x = usableLeft;
  if (x > usableRight) x = usableRight;

  float value01 = (float)(x - usableLeft) / (float)(usableRight - usableLeft);
  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb = MIC_GAIN_DB_MIN + value01 * (MIC_GAIN_DB_MAX - MIC_GAIN_DB_MIN);
  newDb = clampMicGainDb(newDb);

  if (fabs(newDb - gMicGainDb) >= 0.2f) {
    gMicGainDb = newDb;
    redrawMicGainArea();
    dueEsp32LinkSendMicGainDb(gMicGainDb);

    Serial.print("[TOUCH DRAG] MIC GAIN dB = ");
    Serial.println(gMicGainDb, 1);
  }
}

void handleMixerBluetoothGainTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &el = mixerElements[MIX_FOCUS_BT_GAIN];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_BT_GAIN);
  gLastMixerFocusIndex = MIX_FOCUS_BT_GAIN;
  if (!gBluetoothEditMode) gMixerFocusDirty=true;
  gBluetoothEditMode = true;

  if (prevIdx != MIX_FOCUS_BT_GAIN) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_BT_GAIN);
  }

  int usableLeft  = el.x + 8;
  int usableRight = el.x + el.w - 8;

  if (x < usableLeft) x = usableLeft;
  if (x > usableRight) x = usableRight;

  float value01 = (float)(x - usableLeft) / (float)(usableRight - usableLeft);
  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb = BT_GAIN_DB_MIN + value01 * (BT_GAIN_DB_MAX - BT_GAIN_DB_MIN);
  newDb = clampBluetoothDb(newDb);

  if (fabs(newDb - gBluetoothDb) >= 0.2f) {
    gBluetoothDb = newDb;
    redrawBluetoothGainArea();
    dueEsp32LinkSendBluetoothDb(gBluetoothDb);

    Serial.print("[TOUCH DRAG] BT GAIN dB = ");
    Serial.println(gBluetoothDb, 1);
  }
}

void handleMixerLineGainTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;
  bool digital=false;
  if(!mixerGetLineGainSource(digital))return;

  const MixerFocusElement &el = mixerElements[MIX_FOCUS_LINE_GAIN];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_LINE_GAIN);
  gLastMixerFocusIndex = MIX_FOCUS_LINE_GAIN;
  if (!gLineGainEditMode) gMixerFocusDirty=true;
  gLineGainEditMode = true;

  if (prevIdx != MIX_FOCUS_LINE_GAIN) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_LINE_GAIN);
  }

  int usableLeft  = el.x + 8;
  int usableRight = el.x + el.w - 8;

  if (x < usableLeft) x = usableLeft;
  if (x > usableRight) x = usableRight;

  float value01 = (float)(x - usableLeft) / (float)(usableRight - usableLeft);
  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb = LINE_GAIN_DB_MIN + value01 * (LINE_GAIN_DB_MAX - LINE_GAIN_DB_MIN);
  newDb = clampLineGainDb(newDb);

  if (fabs(newDb - gLineGainDb) >= 0.2f) {
    gLineGainDb = newDb;
    redrawLineGainArea();

    float linear = lineGainDbToLinear(gLineGainDb);
    dueEsp32LinkSendLineGain(linear);

    Serial.print("[TOUCH DRAG] LINE GAIN dB = ");
    Serial.print(gLineGainDb, 1);
    Serial.print(" | linear = ");
    Serial.println(linear, 6);
  }
}

void handleMixerMicFaderTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &micFader =
      mixerElements[MIX_FOCUS_MIC_FADER];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_MIC_FADER);
  gLastMixerFocusIndex = MIX_FOCUS_MIC_FADER;

  if (prevIdx != MIX_FOCUS_MIC_FADER) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_MIC_FADER);
  }

  const int handleH = 18;

  int usableTop = micFader.y + handleH / 2;
  int usableBottom = micFader.y + micFader.h - handleH / 2;

  if (y < usableTop) y = usableTop;
  if (y > usableBottom) y = usableBottom;

  float value01 =
      1.0f - ((float)(y - usableTop) / (float)(usableBottom - usableTop));

  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb =
      LINE_FADER_DB_MIN + value01 * (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);

  newDb = clampMicFaderDb(newDb);

  if (fabs(newDb - gMicFaderDb) >= 0.2f) {
    mixerSetMicFaderDb(newDb, true);

    float linear = micFaderDbToLinear(gMicFaderDb);
    dueEsp32LinkSendMicFader(linear);

    Serial.print("[TOUCH DRAG] MIC dB = ");
    Serial.println(gMicFaderDb, 1);
  }
}

void handleMixerBluetoothFaderTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &btFader =
      mixerElements[MIX_FOCUS_BT_FADER];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_BT_FADER);
  gLastMixerFocusIndex = MIX_FOCUS_BT_FADER;

  if (prevIdx != MIX_FOCUS_BT_FADER) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_BT_FADER);
  }

  const int handleH = 18;

  int usableTop = btFader.y + handleH / 2;
  int usableBottom = btFader.y + btFader.h - handleH / 2;

  if (y < usableTop) y = usableTop;
  if (y > usableBottom) y = usableBottom;

  float value01 =
      1.0f - ((float)(y - usableTop) / (float)(usableBottom - usableTop));

  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb =
      LINE_FADER_DB_MIN + value01 * (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);

  newDb = clampBluetoothFaderDb(newDb);

  if (fabs(newDb - gBluetoothFaderDb) >= 0.2f) {
    mixerSetBluetoothFaderDb(newDb, true);

    float linear = bluetoothFaderDbToLinear(gBluetoothFaderDb);
    dueEsp32LinkSendBluetoothFader(linear);

    Serial.print("[TOUCH DRAG] BT dB = ");
    Serial.println(gBluetoothFaderDb, 1);
  }
}

void handleMixerLineFaderTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &lineFader =
      mixerElements[MIX_FOCUS_LINE_FADER];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_LINE_FADER);
  gLastMixerFocusIndex = MIX_FOCUS_LINE_FADER;

  if (prevIdx != MIX_FOCUS_LINE_FADER) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_LINE_FADER);
  }

  const int handleH = 18;

  int usableTop = lineFader.y + handleH / 2;
  int usableBottom = lineFader.y + lineFader.h - handleH / 2;

  if (y < usableTop) y = usableTop;
  if (y > usableBottom) y = usableBottom;

  float value01 =
      1.0f - ((float)(y - usableTop) / (float)(usableBottom - usableTop));

  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb =
      LINE_FADER_DB_MIN + value01 * (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);

  newDb = clampLineFaderDb(newDb);

  if (fabs(newDb - gLineFaderDb) >= 0.2f) {
    mixerSetLineFaderDb(newDb, true);

    float linear = lineFaderDbToLinear(gLineFaderDb);
    dueEsp32LinkSendLineFader(linear);

    Serial.print("[TOUCH DRAG] LINE dB = ");
    Serial.println(gLineFaderDb, 1);
  }
}

void handleMixerSumFaderTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &sumFader =
      mixerElements[MIX_FOCUS_SUM];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_SUM);
  gLastMixerFocusIndex = MIX_FOCUS_SUM;

  if (prevIdx != MIX_FOCUS_SUM) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_SUM);
  }

  const int handleH = 18;

  int usableTop = sumFader.y + handleH / 2;
  int usableBottom = sumFader.y + sumFader.h - handleH / 2;

  if (y < usableTop) y = usableTop;
  if (y > usableBottom) y = usableBottom;

  float value01 =
      1.0f - ((float)(y - usableTop) / (float)(usableBottom - usableTop));

  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb =
      MASTER_DB_MIN + value01 * (MASTER_DB_MAX - MASTER_DB_MIN);

  newDb = clampMasterDb(newDb);

  // Nie wysylamy co piksel, tylko gdy zmiana jest realna.
  if (fabs(newDb - gMasterDb) >= 0.2f) {
    mixerSetMasterDb(newDb, true);
    dueEsp32LinkSendMasterDb(gMasterDb);

    Serial.print("[TOUCH DRAG] SUMA dB = ");
    Serial.println(gMasterDb, 1);
  }
}

void handleMixerAuxFaderTouchDrag(uint16_t x, uint16_t y)
{
  if (currentScreen != MIXER) return;

  const MixerFocusElement &auxFader =
      mixerElements[MIX_FOCUS_AUX_FADER];

  int prevIdx = mixerFocusManager.getFocusIndex();

  mixerFocusManager.setFocusIndex(MIX_FOCUS_AUX_FADER);
  gLastMixerFocusIndex = MIX_FOCUS_AUX_FADER;

  if (prevIdx != MIX_FOCUS_AUX_FADER) {
    redrawMixerFocusElement(prevIdx);
    redrawMixerFocusElement(MIX_FOCUS_AUX_FADER);
  }

  const int handleH = 18;

  int usableTop = auxFader.y + handleH / 2;
  int usableBottom = auxFader.y + auxFader.h - handleH / 2;

  if (y < usableTop) y = usableTop;
  if (y > usableBottom) y = usableBottom;

  float value01 =
      1.0f - ((float)(y - usableTop) / (float)(usableBottom - usableTop));

  if (value01 < 0.0f) value01 = 0.0f;
  if (value01 > 1.0f) value01 = 1.0f;

  float newDb =
      LINE_FADER_DB_MIN + value01 * (LINE_FADER_DB_MAX - LINE_FADER_DB_MIN);

  newDb = clampAuxFaderDb(newDb);

  // Nie wysylamy co piksel, tylko gdy zmiana jest realna.
  if (fabs(newDb - gAuxFaderDb) >= 0.2f) {
    mixerSetAuxFaderDb(newDb, true);

    float linear = auxFaderDbToLinear(gAuxFaderDb);
    dueEsp32LinkSendAuxFader(linear);

    Serial.print("[TOUCH DRAG] AUX dB = ");
    Serial.println(gAuxFaderDb, 1);
  }
}

void mixerSetSumVuFromEsp32(float sumL01, float sumR01)
{
  if (sumL01 < 0.0f) sumL01 = 0.0f;
  if (sumL01 > 1.0f) sumL01 = 1.0f;

  if (sumR01 < 0.0f) sumR01 = 0.0f;
  if (sumR01 > 1.0f) sumR01 = 1.0f;

  static float gSumVuDisplayL = 0.0f;
  static float gSumVuDisplayR = 0.0f;

  // Bardzo szybkie narastanie
  if (sumL01 > gSumVuDisplayL) {
    gSumVuDisplayL = gSumVuDisplayL * 0.02f + sumL01 * 0.98f;
  } else {
    // Wyraźnie szybsze opadanie
    gSumVuDisplayL = gSumVuDisplayL * 0.45f + sumL01 * 0.55f;
  }

  if (sumR01 > gSumVuDisplayR) {
    gSumVuDisplayR = gSumVuDisplayR * 0.02f + sumR01 * 0.98f;
  } else {
    gSumVuDisplayR = gSumVuDisplayR * 0.45f + sumR01 * 0.55f;
  }

  if (gSumVuDisplayL < 0.0f) gSumVuDisplayL = 0.0f;
  if (gSumVuDisplayL > 1.0f) gSumVuDisplayL = 1.0f;

  if (gSumVuDisplayR < 0.0f) gSumVuDisplayR = 0.0f;
  if (gSumVuDisplayR > 1.0f) gSumVuDisplayR = 1.0f;

  gLevels.vuL[CH_SUM] = gSumVuDisplayL;
  gLevels.vuR[CH_SUM] = gSumVuDisplayR;

  if (currentScreen == MIXER) gMixerVuDirty[CH_SUM]=true;
}

void mixerSetSumLimiterVuFromEsp32(float value01)
{
  gSumLimiterVu01=clamp01(value01);
  if (currentScreen == MIXER) gMixerVuDirty[CH_SUM]=true;
}

void mixerSetMicVuFromEsp32(float micL01, float micR01)
{
  if (micL01 < 0.0f) micL01 = 0.0f;
  if (micL01 > 1.0f) micL01 = 1.0f;

  if (micR01 < 0.0f) micR01 = 0.0f;
  if (micR01 > 1.0f) micR01 = 1.0f;

  static float gMicVuDisplayL = 0.0f;
  static float gMicVuDisplayR = 0.0f;

  if (micL01 > gMicVuDisplayL) {
    gMicVuDisplayL = gMicVuDisplayL * 0.02f + micL01 * 0.98f;
  } else {
    gMicVuDisplayL = gMicVuDisplayL * 0.45f + micL01 * 0.55f;
  }

  if (micR01 > gMicVuDisplayR) {
    gMicVuDisplayR = gMicVuDisplayR * 0.02f + micR01 * 0.98f;
  } else {
    gMicVuDisplayR = gMicVuDisplayR * 0.45f + micR01 * 0.55f;
  }

  if (gMicVuDisplayL < 0.0f) gMicVuDisplayL = 0.0f;
  if (gMicVuDisplayL > 1.0f) gMicVuDisplayL = 1.0f;

  if (gMicVuDisplayR < 0.0f) gMicVuDisplayR = 0.0f;
  if (gMicVuDisplayR > 1.0f) gMicVuDisplayR = 1.0f;

  gLevels.vuL[CH_MIC] = gMicVuDisplayL;
  gLevels.vuR[CH_MIC] = gMicVuDisplayR;

  if (currentScreen == MIXER) gMixerVuDirty[CH_MIC]=true;
}

void mixerSetAuxVuFromEsp32(float auxL01, float auxR01)
{
  if (auxL01 < 0.0f) auxL01 = 0.0f;
  if (auxL01 > 1.0f) auxL01 = 1.0f;

  if (auxR01 < 0.0f) auxR01 = 0.0f;
  if (auxR01 > 1.0f) auxR01 = 1.0f;

  static float gAuxVuDisplayL = 0.0f;
  static float gAuxVuDisplayR = 0.0f;

  if (auxL01 > gAuxVuDisplayL) {
    gAuxVuDisplayL = gAuxVuDisplayL * 0.02f + auxL01 * 0.98f;
  } else {
    gAuxVuDisplayL = gAuxVuDisplayL * 0.45f + auxL01 * 0.55f;
  }

  if (auxR01 > gAuxVuDisplayR) {
    gAuxVuDisplayR = gAuxVuDisplayR * 0.02f + auxR01 * 0.98f;
  } else {
    gAuxVuDisplayR = gAuxVuDisplayR * 0.45f + auxR01 * 0.55f;
  }

  if (gAuxVuDisplayL < 0.0f) gAuxVuDisplayL = 0.0f;
  if (gAuxVuDisplayL > 1.0f) gAuxVuDisplayL = 1.0f;

  if (gAuxVuDisplayR < 0.0f) gAuxVuDisplayR = 0.0f;
  if (gAuxVuDisplayR > 1.0f) gAuxVuDisplayR = 1.0f;

  gLevels.vuL[CH_AUX] = gAuxVuDisplayL;
  gLevels.vuR[CH_AUX] = gAuxVuDisplayR;

  if (currentScreen == MIXER) gMixerVuDirty[CH_AUX]=true;
}

void mixerSetLineVuFromEsp32(float left01, float right01)
{
  if (left01 < 0.0f) left01 = 0.0f;
  if (left01 > 1.0f) left01 = 1.0f;

  if (right01 < 0.0f) right01 = 0.0f;
  if (right01 > 1.0f) right01 = 1.0f;

  gLevels.vuL[CH_LINE] = left01;
  gLevels.vuR[CH_LINE] = right01;

  if (currentScreen == MIXER) gMixerVuDirty[CH_LINE]=true;
}

void mixerSetBluetoothVuFromEsp32(float btL01, float btR01)
{
  if (btL01 < 0.0f) btL01 = 0.0f;
  if (btL01 > 1.0f) btL01 = 1.0f;

  if (btR01 < 0.0f) btR01 = 0.0f;
  if (btR01 > 1.0f) btR01 = 1.0f;

  static float gBtVuDisplayL = 0.0f;
  static float gBtVuDisplayR = 0.0f;

  if (btL01 > gBtVuDisplayL) {
    gBtVuDisplayL = gBtVuDisplayL * 0.02f + btL01 * 0.98f;
  } else {
    gBtVuDisplayL = gBtVuDisplayL * 0.45f + btL01 * 0.55f;
  }

  if (btR01 > gBtVuDisplayR) {
    gBtVuDisplayR = gBtVuDisplayR * 0.02f + btR01 * 0.98f;
  } else {
    gBtVuDisplayR = gBtVuDisplayR * 0.45f + btR01 * 0.55f;
  }

  if (gBtVuDisplayL < 0.0f) gBtVuDisplayL = 0.0f;
  if (gBtVuDisplayL > 1.0f) gBtVuDisplayL = 1.0f;

  if (gBtVuDisplayR < 0.0f) gBtVuDisplayR = 0.0f;
  if (gBtVuDisplayR > 1.0f) gBtVuDisplayR = 1.0f;

  gLevels.vuL[CH_BLUETOOTH] = gBtVuDisplayL;
  gLevels.vuR[CH_BLUETOOTH] = gBtVuDisplayR;

  if (currentScreen == MIXER) gMixerVuDirty[CH_BLUETOOTH]=true;
}

// Two independent slider owners; all contact IDs are tracked so an ignored
// third finger cannot take over a slider when another finger is lifted.
namespace {
struct MixerTouchBinding {
  bool used, dirty;
  uint8_t id, target;
  uint16_t x, y;
  uint32_t lastSend;
};
static MixerTouchBinding mixerTouches[2] = {};
static uint16_t mixerPreviousIds = 0;
static bool mixerWaitForRelease = false;
static uint32_t mixerLastButtonMs = 0;
static LimiterHold btTouchHold;
static uint8_t btTouchId = 0;
static bool btTouchInside = false;
static LimiterHold lineTouchHold;
static uint8_t lineTouchId = 0;
static bool lineTouchInside = false;
static LimiterHold sumTouchHold;
static uint8_t sumTouchId = 0;
static bool sumTouchInside = false;
static LimiterHold micTouchHold;
static uint8_t micTouchId = 0;
static bool micTouchInside = false;

static uint8_t mixerSliderAt(uint16_t x, uint16_t y) {
  if (mixerMicDoublerEditActive())
    return mixerTouchIsMicDoublerBar(x, y) ? 11 : 0;
  if (mixerTouchIsSubBassHz(x, y)) return 1;
  if (mixerTouchIsSubBassDb(x, y)) return 2;
  if (mixerTouchIsMicGain(x, y)) return 3;
  if (mixerTouchIsBluetoothGain(x, y)) return 4;
  if (mixerTouchIsLineGain(x, y)) return 5;
  if (mixerTouchIsMicFader(x, y)) return 6;
  if (mixerTouchIsBluetoothFader(x, y)) return 7;
  if (mixerTouchIsLineFader(x, y)) return 8;
  if (mixerTouchIsAuxFader(x, y)) return 9;
  if (mixerTouchIsSumFader(x, y)) return 10;
  return 0;
}
static void mixerApplyTouch(MixerTouchBinding &b) {
  switch (b.target) {
    case 1: handleMixerSubBassHzTouchDrag(b.x, b.y); break;
    case 2: handleMixerSubBassDbTouchDrag(b.x, b.y); break;
    case 3: handleMixerMicGainTouchDrag(b.x, b.y); break;
    case 4: handleMixerBluetoothGainTouchDrag(b.x, b.y); break;
    case 5: handleMixerLineGainTouchDrag(b.x, b.y); break;
    case 6: handleMixerMicFaderTouchDrag(b.x, b.y); break;
    case 7: handleMixerBluetoothFaderTouchDrag(b.x, b.y); break;
    case 8: handleMixerLineFaderTouchDrag(b.x, b.y); break;
    case 9: handleMixerAuxFaderTouchDrag(b.x, b.y); break;
    case 10: handleMixerSumFaderTouchDrag(b.x, b.y); break;
    case 11: handleMixerMicDoublerTouchDrag(b.x, b.y); break;
  }
  b.dirty = false; b.lastSend = millis();
}
}

void mixerMultiTouchReset(bool waitForRelease) {
  for (unsigned i = 0; i < 2; ++i) mixerTouches[i] = {};
  mixerPreviousIds = 0;
  btTouchHold.reset();
  btJoystickHold.reset();
  lineJoystickHold.reset();
  lineTouchHold.reset();
  sumTouchHold.reset();
  sumJoystickHold.reset();
  micTouchHold.reset();
  micJoystickHold.reset();
  btJoystickWaitForRelease = digitalRead(JOY_SW) == LOW;
  mixerWaitForRelease = waitForRelease; // do not reuse a held navigation tap
}

bool mixerMultiTouchUpdate() {
  // Stop an incompatible drag when the MIC doubler popup changes state.
  for (unsigned i = 0; i < 2; ++i)
    if (mixerTouches[i].used && ((mixerTouches[i].target == 11) != mixerMicDoublerEditActive()))
      mixerTouches[i] = {};
  GT9271Frame frame;
  GT9271TouchEvent event = readTouchGT9271Frame(frame);
  if (event == GT9271_NO_DATA) {
    if (btTouchHold.active) {
      applyBtLimiterHold(btTouchHold.update(true, btTouchInside, millis()));
      if (currentScreen != MIXER) return true;
    }
    if (lineTouchHold.active) {
      applyLineLimiterHold(lineTouchHold.update(true, lineTouchInside, millis()));
      if (currentScreen != MIXER) return true;
    }
    if (sumTouchHold.active) {
      applySumLimiterHold(sumTouchHold.update(true, sumTouchInside, millis()));
      if (currentScreen != MIXER) return true;
    }
    if (micTouchHold.active) {
      applyMicLimiterHold(micTouchHold.update(true, micTouchInside, millis()));
      if (currentScreen != MIXER) return true;
    }
    for (unsigned i = 0; i < 2; ++i)
      if (mixerTouches[i].used && mixerTouches[i].dirty &&
          (uint32_t)(millis() - mixerTouches[i].lastSend) >= 40)
        mixerApplyTouch(mixerTouches[i]);
    return mixerPreviousIds != 0;
  }
  uint16_t ids = 0;
  for (unsigned i = 0; i < frame.count; ++i) ids |= 1u << frame.contacts[i].id;
  if (mixerWaitForRelease) {
    if (!ids) mixerWaitForRelease = false;
    mixerPreviousIds = ids;
    return ids != 0;
  }
  if (btTouchHold.active) {
    bool down = false;
    btTouchInside = false;
    for (unsigned i = 0; i < frame.count; ++i) {
      const GT9271Contact &c = frame.contacts[i];
      if (c.id == btTouchId) {
        down = true;
        btTouchInside = frame.count == 1 &&
            touchHitElement(MIX_FOCUS_BT_LIMITER, c.x, c.y, 0);
      }
    }
    applyBtLimiterHold(btTouchHold.update(down, btTouchInside, millis()));
    if (currentScreen != MIXER) return ids != 0;
  }
  if (lineTouchHold.active) {
    bool down = false;
    lineTouchInside = false;
    for (unsigned i = 0; i < frame.count; ++i) {
      const GT9271Contact &c = frame.contacts[i];
      if (c.id == lineTouchId) {
        down = true;
        lineTouchInside = frame.count == 1 &&
            touchHitElement(MIX_FOCUS_LINE_LIMITER, c.x, c.y, 0);
      }
    }
    applyLineLimiterHold(lineTouchHold.update(down, lineTouchInside, millis()));
    if (currentScreen != MIXER) return ids != 0;
  }
  if (sumTouchHold.active) {
    bool down = false;
    sumTouchInside = false;
    for (unsigned i = 0; i < frame.count; ++i) {
      const GT9271Contact &c = frame.contacts[i];
      if (c.id == sumTouchId) {
        down = true;
        sumTouchInside = frame.count == 1 &&
            touchHitElement(MIX_FOCUS_SUM_LIMITER, c.x, c.y, 0);
      }
    }
    applySumLimiterHold(sumTouchHold.update(down, sumTouchInside, millis()));
    if (currentScreen != MIXER) return ids != 0;
  }
  if (micTouchHold.active) {
    bool down = false;
    micTouchInside = false;
    for (unsigned i = 0; i < frame.count; ++i) {
      const GT9271Contact &c = frame.contacts[i];
      if (c.id == micTouchId) {
        down = true;
        micTouchInside = frame.count == 1 &&
            touchHitElement(MIX_FOCUS_MIC_LIMITER, c.x, c.y, 0);
      }
    }
    applyMicLimiterHold(micTouchHold.update(down, micTouchInside, millis()));
    if (currentScreen != MIXER) return ids != 0;
  }
  // Finish each released finger separately, without disturbing the other.
  for (unsigned i = 0; i < 2; ++i) {
    MixerTouchBinding &b = mixerTouches[i];
    if (b.used && !(ids & (1u << b.id))) {
      if (b.dirty) mixerApplyTouch(b);
      b = {};
    }
  }
  bool wasEmpty = mixerPreviousIds == 0;
  for (unsigned i = 0; i < frame.count; ++i) {
    const GT9271Contact &c = frame.contacts[i];
    MixerTouchBinding *binding = nullptr;
    for (unsigned j = 0; j < 2; ++j)
      if (mixerTouches[j].used && mixerTouches[j].id == c.id) binding = &mixerTouches[j];
    bool fresh = !(mixerPreviousIds & (1u << c.id));
    if (!binding && fresh) {
      uint8_t target = mixerSliderAt(c.x, c.y);
      bool occupied = false;
      for (unsigned j = 0; j < 2; ++j)
        if (mixerTouches[j].used && mixerTouches[j].target == target) occupied = true;
      if (target && !occupied) {
        for (unsigned j = 0; j < 2; ++j) if (!mixerTouches[j].used) {
          binding = &mixerTouches[j];
          *binding = {true, true, c.id, target, c.x, c.y, (uint32_t)(millis() - 40)};
          break;
        }
      } else if (!target && wasEmpty && frame.count == 1 &&
                 (uint32_t)(millis() - mixerLastButtonMs) >= 300) {
        mixerLastButtonMs = millis();
        if (mixerMicDoublerEditActive()) handleMixerMicDoublerTouchDown(c.x, c.y);
        else if (touchHitElement(MIX_FOCUS_BT_LIMITER, c.x, c.y, 0)) {
          touchSetFocus(MIX_FOCUS_BT_LIMITER);
          btTouchId = c.id;
          btTouchInside = true;
          btTouchHold.update(true, true, millis());
        }
        else if (touchHitElement(MIX_FOCUS_LINE_LIMITER, c.x, c.y, 0)) {
          touchSetFocus(MIX_FOCUS_LINE_LIMITER);
          lineTouchId = c.id;lineTouchInside = true;lineTouchHold.update(true, true, millis());
        }
        else if (touchHitElement(MIX_FOCUS_SUM_LIMITER, c.x, c.y, 0)) {
          touchSetFocus(MIX_FOCUS_SUM_LIMITER);
          sumTouchId = c.id;sumTouchInside = true;sumTouchHold.update(true, true, millis());
        }
        else if (touchHitElement(MIX_FOCUS_MIC_LIMITER, c.x, c.y, 0)) {
          touchSetFocus(MIX_FOCUS_MIC_LIMITER);
          micTouchId = c.id;micTouchInside = true;micTouchHold.update(true, true, millis());
        }
        else handleMixerTouchDown(c.x, c.y);
      }
    }
    if (binding) {
      if (binding->x != c.x || binding->y != c.y) binding->dirty = true;
      binding->x = c.x; binding->y = c.y;
      if (binding->dirty && (uint32_t)(millis() - binding->lastSend) >= 40)
        mixerApplyTouch(*binding);
    }
  }
  mixerPreviousIds = ids;
  return ids != 0;
}

// To samo zrodlo dla pionowego VU SUMA w Mixer i poziomego VU w screen_vu.
void mixerGetSumVuLevels(float &left01, float &right01) {
  left01 = gLevels.vuL[CH_SUM];
  right01 = gLevels.vuR[CH_SUM];
}

float mixerGetBluetoothFaderDb() { return gBluetoothFaderDb; }
bool mixerGetBluetoothLimiterOn() { return gBluetoothLimiterOn; }

float mixerGetLineFaderDb() { return gLineFaderDb; }
bool mixerGetLineLimiterOn() { return gLineLimiterOn; }

float mixerGetMicFaderDb() { return gMicFaderDb; }
bool mixerGetMicLimiterOn() { return gMicLimiterOn; }

bool mixerGetSumLimiterOn() { return gSumLimiterOn; }

// Stan EQ20 SUMY do odczytu przez ekran VU.
bool mixerGetSumEq20On() { return !gSumEq20Off; }

float mixerGetMicGainDb() { return gMicGainDb; }

// Wspolny odczyt LINE dla GUI VU (te same stany co GUI Mixer).
float mixerGetLineGainDb() { return gLineGainDb; }
bool mixerGetMicClipActive() { return gMicClipActive; }
bool mixerGetBluetoothClipActive() { return gBluetoothClipActive; }
bool mixerGetLineClipActive() { return gLineClipActive; }
bool mixerGetLineSwitchOn() { return gLineSwitchOn; }
