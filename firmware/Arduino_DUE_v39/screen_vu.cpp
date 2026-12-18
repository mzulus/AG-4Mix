#include <Arduino.h>
#include <SD.h>
#include <LCD.h>
#include <math.h>
#include "screen_vu.h"
#include "screens.h"
#include "joystick.h"
#include "screen_mikser.h"
#include "screen_eq5_line.h"
#include "screen_eq5_bt.h"
#include "screen_eq6_mic.h"
#include "due_esp32_link.h"

extern ER5517Basic ER5517;

// VU METER - nowy ekran steampunk (SD, BMP 24 bit)
// Niezmienione: wejscie z MIXER, powrot dotykiem i joystickiem,
// odbior VU L/R przez vuSetSumFromEsp32().
// SD: /GRAFIKA/VU_BG.BMP (1024 x 600, nieskompresowany BMP 24-bit).

static const uint16_t W = 1024;
static const uint16_t H = 600;
static const uint32_t FRAME_BYTES = 1024UL * 600UL * 2UL;
static const uint32_t LAYER_VISIBLE = 0UL;
static const uint32_t LAYER_SHADOW  = FRAME_BYTES;
static const char VU_FILE[] = "/GRAFIKA/VU_BG.BMP";

// Punkty osi obrotu zmierzone na tarczach BMP 1024 x 600.
// Zmiany obejmuja wylacznie elementy dynamiczne - BMP bez zmian.
static const int PIVOT_L_X = 250;
static const int PIVOT_L_Y = 383;
static const int PIVOT_R_X = 773;
static const int PIVOT_R_Y = 383;
// Start tuz za mosieznym mechanizmem; koniec przy podzialce.
static const int NEEDLE_INNER = 27;
static const int NEEDLE_OUTER = 151;
static const uint16_t NEEDLE_COLOR = 0x10A2; // ciemna grafitowa stal
static const uint16_t NEEDLE_EDGE  = 0x6A69; // dyskretny metaliczny refleks
// Wychylenie odpowiada skrajnym kreskom nowej tarczy.
static const float ANGLE_MIN = -55.0f;
static const float ANGLE_MAX =  55.0f;
static const float ATTACK = 0.55f;
static const float RELEASE = 0.16f;
static const uint32_t FRAME_INTERVAL = 20;

enum VuGroup { GROUP_MIC, GROUP_BT, GROUP_LINE, GROUP_SUM };
static VuGroup group = GROUP_SUM;
static bool micGainMode = false;
static bool btGainMode = false;
static bool lineGainMode = false;
// Przyciskiem G mozna edytowac GAIN tylko wybranej grupy MIC, BT lub LINE.
static bool gainModeActive() {
  return (group==GROUP_MIC && micGainMode) ||
         (group==GROUP_BT && btGainMode) ||
         (group==GROUP_LINE && lineGainMode);
}
static float gainMaxDb() { return group==GROUP_MIC ? 40.0f : 30.0f; }

static float levels[4][2] = {};
static float vuLeft = 0.0f;
static float vuRight = 0.0f;
static float prevL = ANGLE_MIN;
static float prevR = ANGLE_MIN;
static uint32_t lastFrame = 0;
static bool bgLoaded = false;

// Rozpoznawanie dwukliku po dwoch jawnych raportach RELEASE GT9271.
static const uint32_t LINE_TAP_MAX_MS = 300;
static const uint32_t LINE_DOUBLE_GAP_MS = 500;
static bool lineTouchActive=false, lineTapArmed=false, lineSecondTap=false;
static uint32_t lineTouchStarted=0, lineFirstReleased=0;
void vuCancelLineTap() {
  lineTouchActive=false; lineTapArmed=false; lineSecondTap=false;
}

static uint16_t read16(File &f) {
  uint16_t a = (uint8_t)f.read();
  uint16_t b = (uint8_t)f.read();
  return a | (b << 8);
}
static uint32_t read32(File &f) {
  uint32_t a = (uint8_t)f.read();
  uint32_t b = (uint8_t)f.read();
  uint32_t c = (uint8_t)f.read();
  uint32_t d = (uint8_t)f.read();
  return a | (b << 8) | (c << 16) | (d << 24);
}

static void selectLayer(uint32_t addr) {
  ER5517.Select_Main_Window_16bpp();
  ER5517.Main_Image_Start_Address(addr);
  ER5517.Main_Image_Width(W);
  ER5517.Main_Window_Start_XY(0, 0);
  ER5517.Canvas_Image_Start_address(addr);
  ER5517.Canvas_image_width(W);
  ER5517.Active_Window_XY(0, 0);
  ER5517.Active_Window_WH(W, H);
}

// BTE: kopia obrazu statycznego z drugiej strony SDRAM kontrolera.
static void copyRect(uint32_t source, uint32_t dest,
                     int x, int y, int w, int h) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x >= W || y >= H || w <= 0 || h <= 0) return;
  if (x + w > W) w = W - x;
  if (y + h > H) h = H - y;
  if (w <= 0 || h <= 0) return;

  ER5517.BTE_S0_Color_16bpp();
  ER5517.BTE_S0_Memory_Start_Address(source);
  ER5517.BTE_S0_Image_Width(W);
  ER5517.BTE_S0_Window_Start_XY(x, y);
  ER5517.BTE_S1_Color_16bpp();
  ER5517.BTE_S1_Memory_Start_Address(source);
  ER5517.BTE_S1_Image_Width(W);
  ER5517.BTE_S1_Window_Start_XY(x, y);
  ER5517.BTE_Destination_Color_16bpp();
  ER5517.BTE_Destination_Memory_Start_Address(dest);
  ER5517.BTE_Destination_Image_Width(W);
  ER5517.BTE_Destination_Window_Start_XY(x, y);
  ER5517.BTE_ROP_Code(0x0C); // wynik S0
  ER5517.BTE_Operation_Code(0x02);
  ER5517.BTE_Window_Size(w, h);
  ER5517.BTE_Enable();
  ER5517.Check_BTE_Busy();
  ER5517.BTE_Disable();
}

static bool loadBmpFromSD() {
  File f = SD.open(VU_FILE, FILE_READ);
  if (!f) {
    Serial.println(F("[VU BMP] BLAD: brak /GRAFIKA/VU_BG.BMP na karcie SD"));
    return false;
  }
  uint32_t started = millis();
  if (read16(f) != 0x4D42) { f.close(); Serial.println(F("[VU BMP] BLAD: to nie BMP")); return false; }
  (void)read32(f); // rozmiar pliku
  (void)read32(f); // reserved
  uint32_t dataOffset = read32(f);
  uint32_t dibSize = read32(f);
  int32_t imageWidth = (int32_t)read32(f);
  int32_t imageHeight = (int32_t)read32(f);
  uint16_t planes = read16(f);
  uint16_t bpp = read16(f);
  uint32_t compression = read32(f);
  if (dibSize < 40 || imageWidth != W || imageHeight != -(int32_t)H ||
      planes != 1 || bpp != 24 || compression != 0 || dataOffset < 54) {
    Serial.println(F("[VU BMP] BLAD: potrzebny BMP 1024x600, 24-bit, top-down, bez kompresji"));
    f.close();
    return false;
  }
  if (!f.seek(dataOffset)) { f.close(); Serial.println(F("[VU BMP] BLAD: seek")); return false; }

  selectLayer(LAYER_VISIBLE);
  ER5517.Goto_Pixel_XY(0, 0);
  ER5517.LCD_CmdWrite(0x04);

  // 256 pikseli po 3 bajty; bez dodatkowego bufora obrazu w RAM DUE.
  static uint8_t pixelBuffer[768];
  const uint32_t totalBytes = 1024UL * 600UL * 3UL;
  uint32_t done = 0;
  while (done < totalBytes) {
    int n = f.read(pixelBuffer, sizeof(pixelBuffer));
    if (n != (int)sizeof(pixelBuffer)) {
      f.close();
      Serial.println(F("[VU BMP] BLAD: niepelny odczyt SD"));
      return false;
    }
    // Format BMP: B,G,R. Kolor wysylamy do TFT jako 16-bit RGB565 (MSB,LSB).
    for (int i = 0; i < n; i += 3) {
      uint8_t b = pixelBuffer[i];
      uint8_t g = pixelBuffer[i + 1];
      uint8_t r = pixelBuffer[i + 2];
      uint16_t rgb565 = ((uint16_t)(r & 0xF8) << 8) |
                        ((uint16_t)(g & 0xFC) << 3) | (b >> 3);
      ER5517.Check_Mem_WR_FIFO_not_Full();
      // ER5517 przy zapisie 16 bpp oczekuje LSB, a następnie MSB.
      // Taka kolejność występuje też w oryginalnym DrawPixel() LCD.cpp.
      ER5517.LCD_DataWrite(rgb565 & 0xFF);
      ER5517.Check_Mem_WR_FIFO_not_Full();
      ER5517.LCD_DataWrite(rgb565 >> 8);
    }
    done += n;
  }
  ER5517.Check_Mem_WR_FIFO_Empty();
  f.close();
  // Zachowujemy kopie nienaruszonego tla dla ruchomych wskazowek.
  copyRect(LAYER_VISIBLE, LAYER_SHADOW, 0, 0, W, H);
  selectLayer(LAYER_VISIBLE);
  Serial.print(F("[VU BMP] OK 1024x600, czas="));
  Serial.print(millis() - started);
  Serial.println(F(" ms"));
  return true;
}

static float mapToAngle(float value) {
  if (value < 0.0f) value = 0.0f;
  if (value > 1.0f) value = 1.0f;
  return ANGLE_MIN + value * (ANGLE_MAX - ANGLE_MIN);
}
static float smoothAngle(float current, float target) {
  return current + (target-current) * ((target > current) ? ATTACK : RELEASE);
}
static void needleCoords(int px, int py, float angle,
                         int &x0, int &y0, int &x1, int &y1) {
  float a = angle * 3.14159265f / 180.0f;
  x0 = px + (int)(sinf(a) * NEEDLE_INNER);
  y0 = py - (int)(cosf(a) * NEEDLE_INNER);
  x1 = px + (int)(sinf(a) * NEEDLE_OUTER);
  y1 = py - (int)(cosf(a) * NEEDLE_OUTER);
}
static void drawNeedle(int px, int py, float angle) {
  int x0, y0, x1, y1;
  needleCoords(px, py, angle, x0, y0, x1, y1);
  // Ciemna, smukla wskazowka z delikatnym reflekssem. Podzialka i
  // ozdobne kola pozostaja czescia niezmiennego obrazu w pamieci TFT.
  ER5517.Foreground_color_65k(NEEDLE_COLOR);
  for (int dx = -2; dx <= 2; ++dx) {
    ER5517.Line_Start_XY(x0 + dx, y0);
    ER5517.Line_End_XY(x1 + dx, y1);
    ER5517.Start_Line();
  }
  ER5517.Foreground_color_65k(NEEDLE_EDGE);
  ER5517.Line_Start_XY(x0 - 1, y0);
  ER5517.Line_End_XY(x1 - 1, y1);
  ER5517.Start_Line();
}
static void restoreNeedle(int px, int py, float angle) {
  int x0, y0, x1, y1;
  needleCoords(px, py, angle, x0, y0, x1, y1);
  // Odtwarzamy z drugiej warstwy TFT prostokat po starej wskazowce.
  // Margines obejmuje jej cala grubosc, by nie zostawaly slady.
  int minx = min(x0, x1) - 7, miny = min(y0, y1) - 7;
  int maxx = max(x0, x1) + 7, maxy = max(y0, y1) + 7;
  copyRect(LAYER_SHADOW, LAYER_VISIBLE, minx, miny,
           maxx - minx + 1, maxy - miny + 1);
}

// MIXER jest juz narysowany w VU_BG.BMP; pozostaje tylko dotyk.
static const int MIXER_BTN_X = 956;
static const int MIXER_BTN_Y = 508;
static const int MIXER_BTN_TOUCH_R = 47;

// EQ20 i LIMIT SUMA: przyciski w gornych medalionach tla.
static const int EQ_BTN_X = 259, EQ_BTN_Y = 63;
static const int LIMIT_BTN_X = 767, LIMIT_BTN_Y = 63;
static const int STATUS_TOUCH_R = 43;
static bool gLastEqOn = true, gLastLimitOn = true;
static bool gStatusDrawn = false;
static bool gLastSumSwitchOn = false;
static bool gMuteDrawn = false;
static void guiText5(int x,int y,const char* t,int scale,uint16_t c);
static void guiRect(int x1,int y1,int x2,int y2,uint16_t c);

// Ciemne cienkie linie na oryginalnej grafice (bez usuwania napisu i obreczy).
static void drawStatusCircle(int cx, int cy, bool enabled) {
  const int r=32;
  copyRect(LAYER_SHADOW,LAYER_VISIBLE,cx-r,cy-r,r*2+1,r*2+1);
  selectLayer(LAYER_VISIBLE);
  if (!enabled) {
    // Przywrocony subtelny wyglad OFF bez czerwonego napisu.
    ER5517.Foreground_color_65k(0x4208);
    for (int dy=-r+4;dy<=r-4;dy+=3) {
      int dx=(int)sqrtf((float)((r-4)*(r-4)-dy*dy));
      ER5517.Line_Start_XY(cx-dx,cy+dy);
      ER5517.Line_End_XY(cx+dx,cy+dy);
      ER5517.Start_Line();
    }
    ER5517.Check_2D_Busy();
  }
}
static bool currentLimitOn() {
  switch(group) {
    case GROUP_MIC: return mixerGetMicLimiterOn();
    case GROUP_BT: return mixerGetBluetoothLimiterOn();
    case GROUP_LINE: return mixerGetLineLimiterOn();
    default: return mixerGetSumLimiterOn();
  }
}
// Ten sam CLIP co w GUI Mixer; czerwone kolo w malym zegarze nad G.
// Widok SUMA nie ma tu CLIP - odtwarzamy sam oryginalny BMP.
static void updateGroupClipClock(bool force=false) {
  if (!bgLoaded) return;
  static int last=-1;
  int state=0;
  switch(group) {
    case GROUP_MIC:  state=mixerGetMicClipActive()?2:1; break;
    case GROUP_BT:   state=mixerGetBluetoothClipActive()?2:1; break;
    case GROUP_LINE: state=mixerGetLineClipActive()?2:1; break;
    default: break;
  }
  if(!force && state==last)return;
  // Wymiary i polozenie bez zmian wzgledem dzialajacej wersji 40.
  const int cx=169,cy=516;
  const int diameter=38;
  const int radius=diameter/2;
  copyRect(LAYER_SHADOW,LAYER_VISIBLE,cx-radius-3,cy-radius-4,
           diameter+6,diameter+7);
  if(state==2) {
    selectLayer(LAYER_VISIBLE);
    const float centerX=cx-0.5f;
    const float centerY=cy-0.5f;
    const float r=diameter/2.0f;
    for(int y=cy-radius;y<cy+radius;++y) {
      const float dy=y-centerY;
      const float dx=sqrtf(r*r-dy*dy);
      const int x0=(int)ceilf(centerX-dx);
      const int x1=(int)floorf(centerX+dx);
      if(x0<=x1)guiRect(x0,y,x1,y,0xF800);
    }
  }
  last=state;
}
static void updateMuteState(bool force=false) {
  if (!bgLoaded) return;
  const bool sumOn=mixerGetSumSwitchOn();
  if (!force && gMuteDrawn && sumOn==gLastSumSwitchOn) return;
  // Pole MUTE z tła jest także dotykowym przełącznikiem SUMA ON/OFF.
  copyRect(LAYER_SHADOW,LAYER_VISIBLE,426,76,174,52);
  selectLayer(LAYER_VISIBLE);
  // Napis MUTE z BMP jest zawsze widoczny (takze przy wylaczonej SUMIE).
  // Czerwony pasek sygnalizuje wyciszenie, nie zaslaniajac napisu.
  if (!sumOn) {
    guiRect(461,120,561,124,0xF800);
  }
  gLastSumSwitchOn=sumOn;
  gMuteDrawn=true;
}
static void updateStatusCircles(bool force=false) {
  if (!bgLoaded) return;
  // MIC/EQ6, BT/EQ5 i LINE/EQ5: tylko wskaznik stanu nastaw,
  // identyczny jak kolor EQ w GUI Mixer. Wszystkie 0 dB -> przyciemniony.
  // SUMA: zachowuje dotychczasowy przelacznik EQ20 ON/OFF.
  const bool eqOn = group==GROUP_MIC ? isEQ6MicActive() :
                    group==GROUP_BT ? isEQ5BtActive() :
                    group==GROUP_LINE ? isEQ5LineActive() : mixerGetSumEq20On();
  const bool limOn = currentLimitOn();
  if (force || !gStatusDrawn || eqOn != gLastEqOn)
    drawStatusCircle(EQ_BTN_X, EQ_BTN_Y, eqOn);
  if (force || !gStatusDrawn || limOn != gLastLimitOn)
    drawStatusCircle(LIMIT_BTN_X, LIMIT_BTN_Y, limOn);
  gLastEqOn=eqOn; gLastLimitOn=limOn; gStatusDrawn=true;
}

// =========================================================
// STEAMPUNK: elementy rysowane programowo NA TLE BMP.
// Dwie prowadnice sa nieruchome, uchwyt prawej jest ruchomy.
// Dwa suwaki: AUX po lewej, SUMA po prawej.
// =========================================================
static const uint16_t C_GOLD = 0xDDAA;
static const uint16_t C_LIGHTGOLD = 0xF6D2;
static const uint16_t C_DARKGOLD = 0x8A44;
static const uint16_t C_DARK = 0x0841;
static const uint16_t C_INK = 0x1082;
static const int FADER_LEFT_X = 469;
static const int FADER_RIGHT_X = 555;
static const int FADER_Y_TOP = 243;
static const int FADER_Y_BOTTOM = 416;
static int lastSumHandleY = -1;
static int lastAuxHandleY = -1;
static int gLastLeftDb10 = 99999;
static bool gVuAuxDragging = false;
static bool gVuSumDragging = false;
static const uint16_t C_LINE_DIGITAL_BG = 0x0183; // jak GUI Mixer
static bool gLastRailDigital = false;
static int gLastLineLabel = -1;

static void guiLine(int x1, int y1, int x2, int y2, uint16_t c) {
  ER5517.Foreground_color_65k(c);
  ER5517.Line_Start_XY(x1,y1);
  ER5517.Line_End_XY(x2,y2);
  ER5517.Start_Line();
}
static void guiRect(int x1,int y1,int x2,int y2,uint16_t c) {
  ER5517.DrawSquare_Fill(x1,y1,x2,y2,c);
}

// Czytelny, stale rysowany napis (bez korzystania z pamieci fontow LCD).
static const char *glyph5(char c) {
  switch(c) {
    case 'V': return "10001100011000110001100010101000100";
    case 'U': return "10001100011000110001100011000101110";
    case 'M': return "10001110111010110101100011000110001";
    case 'E': return "11111100001000011110100001000011111";
    case 'T': return "11111001000010000100001000010000100";
    case 'R': return "11110100011000111110101001001010001";
    case 'S': return "01111100001000001110000010000111110";
    case 'A': return "01110100011000111111100011000110001";
    case 'X': return "10001100010101000100010101000110001";
    case 'G': return "01110100011000010111100011000101110";
    case 'I': return "11111001000010000100001000010011111";
    case 'N': return "10001110011010110011100011000110001";
    case 'L': return "10000100001000010000100001000011111";
    case 'C': return "01110100011000010000100001000101110";
    case 'D': return "11110100011000110001100011000111110";
    case '?': return "01110100010000100010001000000000100";
    case '0': return "01110100011001110101110011000101110";
    case '1': return "00100011000010000100001000010001110";
    case '2': return "01110100010000100010001000100011111";
    case '3': return "11110000010000101110000010000111110";
    case '4': return "00010001100101010010111110001000010";
    case '5': return "11111100001111000001000011000101110";
    case '6': return "00110010001000011110100011000101110";
    case '7': return "11111000010001000100010000100001000";
    case '8': return "01110100011000101110100011000101110";
    case '9': return "01110100011000101111000010001001100";
    case '-': return "00000000000000011111000000000000000";
    case '+': return "00000001000010011111001000010000000";
    case '.': return "00000000000000000000000000110001100";
    case 'd': return "00001000010110110011100011000101111";
    case 'B': return "11110100011000111110100011000111110";
    default: return "00000000000000000000000000000000000";
  }
}
static void guiText5(int x,int y,const char* t,int scale,uint16_t c) {
  for (; *t; ++t) {
    if (*t==' ') { x += 4*scale; continue; }
    const char *g=glyph5(*t);
    // Dopuszczamy pelne 35 pikseli fontu 5x7.
    for (int row=0;row<7;++row) for (int col=0;col<5;++col) {
      if (g[row*5+col]=='1')
        guiRect(x+col*scale,y+row*scale,x+(col+1)*scale-1,y+(row+1)*scale-1,c);
    }
    x+=6*scale;
  }
}

// Widok SUMA: identyczna tabliczka VU METER jak przed wersja 39.
static void drawTitlePlate() {
  guiRect(411,21,612,61,C_DARKGOLD);
  guiRect(415,23,608,57,C_GOLD);
  guiLine(419,26,604,26,C_LIGHTGOLD);
  guiLine(419,55,604,55,C_DARKGOLD);
  guiText5(435,31,"VU METER",3,C_INK);
}

// MIC / BT / LINE: dwukanalowy linijkowy VU SUMA w gornej tabliczce.
// Wartosci L i R sa wspolne z 14-segmentowym VU SUMA w GUI Mixer.
static const int SUMVU_SEGMENTS = 14;
static const int SUMVU_START_X = 436;
static const int SUMVU_SEG_W = 10;
static const int SUMVU_SEG_GAP = 2;
static const int SUMVU_L_Y = 29;
static const int SUMVU_R_Y = 47;
static int gLastSumVuBarsL = -1;
static int gLastSumVuBarsR = -1;

static int sumVuLitSegments(float level01) {
  if (level01 < 0.0f) level01 = 0.0f;
  if (level01 > 1.0f) level01 = 1.0f;
  // Jak drawVuMeterStereo() w GUI Mixer: zaokraglenie w gore.
  return (int)(level01 * SUMVU_SEGMENTS + 0.999f);
}
static void drawSumVuBar(int y, int lit) {
  for (int i = 0; i < SUMVU_SEGMENTS; ++i) {
    // Odpowiednik vuSegmentColor(): 9 zielonych, 3 zolte, 2 czerwone.
    const uint16_t color=(i >= 12) ? 0xF800 :
                         (i >= 9) ? 0xFFE0 : 0x07E0;
    const int x=SUMVU_START_X+i*(SUMVU_SEG_W+SUMVU_SEG_GAP);
    guiRect(x,y,x+SUMVU_SEG_W-1,y+9,(i<lit)?color:0x1082);
  }
}
static void updateSumVuHorizontal(bool force=false) {
  if(!bgLoaded) return;
  if(group==GROUP_SUM) {
    // SUMA: nie wyswietlamy linijek, tylko klasyczna tabliczke VU METER.
    if(force) {
      selectLayer(LAYER_VISIBLE);
      drawTitlePlate();
      gLastSumVuBarsL=-1;
      gLastSumVuBarsR=-1;
    }
    return;
  }
  // Dla MIC, BT i LINE stale pokazujemy poziom sygnalu SUMA.
  float l=0.0f,r=0.0f;
  mixerGetSumVuLevels(l,r);
  const int barsL=sumVuLitSegments(l), barsR=sumVuLitSegments(r);
  if(force) {
    // Przy zmianie grupy odtwarzamy oryginalny BMP: bez resztek napisu.
    copyRect(LAYER_SHADOW,LAYER_VISIBLE,411,21,202,43);
    selectLayer(LAYER_VISIBLE);
    guiRect(418,24,607,62,C_DARK);
    guiText5(423,SUMVU_L_Y+1,"L",1,C_LIGHTGOLD);
    guiText5(423,SUMVU_R_Y+1,"R",1,C_LIGHTGOLD);
    gLastSumVuBarsL=-1;gLastSumVuBarsR=-1;
  }
  if(barsL!=gLastSumVuBarsL || barsR!=gLastSumVuBarsR) {
    selectLayer(LAYER_VISIBLE);
    if(barsL!=gLastSumVuBarsL) drawSumVuBar(SUMVU_L_Y,barsL);
    if(barsR!=gLastSumVuBarsR) drawSumVuBar(SUMVU_R_Y,barsR);
    gLastSumVuBarsL=barsL;gLastSumVuBarsR=barsR;
  }
}
// Gorne pole pod STOP pokazuje aktywny poziom master SUMA w dB.
// Przy zmianie odtwarzamy jedynie to male pole z nietknietego BMP.
static int gLastShownDb10 = 99999;
static void drawSumDbReadout(bool force=false) {
  float db = mixerGetMasterDb();
  if (db < -40.0f) db=-40.0f;
  if (db > 12.0f) db=12.0f;
  int db10 = (int)roundf(db * 10.0f);
  if (!force && db10 == gLastShownDb10) return;
  gLastShownDb10=db10;
  copyRect(LAYER_SHADOW,LAYER_VISIBLE,455,151,113,26);
  selectLayer(LAYER_VISIBLE);
  char str[22];
  snprintf(str,sizeof(str),"%.1f dB",(double)db);
  int charCount = (int)strlen(str);
  int x = 511 - (charCount*12 - 2)/2;
  guiText5(x,156,str,2,C_LIGHTGOLD);
}

// Caly wycinek 130x108, 1:1, na wierzchu tla VU.
static const int BTN_CX[4] = {310,445,578,711};
static const int BTN_CY = 526; // Wszystkie nakladki grup: +6 px (~1,2 mm) w dol
static const char* BTN_PATHS[4] = {
  "/GRAFIKA/VU_MIC.BMP", "/GRAFIKA/VU_BT.BMP",
  "/GRAFIKA/VU_LINE.BMP", "/GRAFIKA/VU_SUM.BMP"
};
static const int BTN_W[4] = {125,133,131,130};
static const int BTN_H[4] = {108,111,109,108};
// Pozycja napisu ustawiona i sprawdzona przez operatora na TFT.
static const int LINE_TEXT_X = BTN_CX[GROUP_LINE] + 24;
static const int LINE_TEXT_Y = BTN_CY + 26;
static const int LINE_TEXT_W = 22; // 2 znaki 5x7, skala 2, odstep 2 px
static const int LINE_TEXT_H = 14;
// Zachowujemy tylko piksele POD napisem z podswietlonego VU_LINE.BMP.
// 616 bajtow RAM; bez dodatkowej warstwy SDRAM i bez ponownego odczytu SD.
static uint16_t lineActiveLabelBg[LINE_TEXT_H][LINE_TEXT_W];
static bool lineActiveLabelBgValid=false;
static bool drawGroupButtonBmp() {
  const int g=(int)group, w=BTN_W[g], h=BTN_H[g];
  lineActiveLabelBgValid=false;
  File f=SD.open(BTN_PATHS[g],FILE_READ);
  if(!f) { Serial.println(F("[VU] Brak nakladki grupy na SD")); return false; }
  if(read16(f)!=0x4D42) { f.close(); return false; }
  (void)read32(f); (void)read32(f);
  uint32_t offset=read32(f),header=read32(f);
  int32_t width=(int32_t)read32(f),height=(int32_t)read32(f);
  uint16_t planes=read16(f), depth=read16(f);
  uint32_t compression=read32(f);
  if(header<40||width!=w||height!=-h||planes!=1||depth!=24||compression!=0) {
    f.close(); Serial.println(F("[VU] Zly format nakladki")); return false;
  }
  if(!f.seek(offset)){f.close();return false;}
  // Identyczna skala 1:1; dopasowanie srodka do przycisku w tle.
  const int x0=BTN_CX[g]-w/2, y0=BTN_CY-h/2;
  uint8_t row[402]; // max 133*3 + padding do 4
  const int rowBytes=((w*3+3)/4)*4;
  selectLayer(LAYER_VISIBLE);
  for(int y=0;y<h;y++) {
    if(f.read(row,rowBytes)!=rowBytes){f.close();return false;}
    ER5517.Goto_Pixel_XY(x0,y0+y);
    ER5517.LCD_CmdWrite(0x04);
    for(int x=0;x<w;x++) {
      const int i=x*3;
      uint16_t c=((uint16_t)(row[i+2]&0xF8)<<8)|((uint16_t)(row[i+1]&0xFC)<<3)|(row[i]>>3);
      if(g==GROUP_LINE) {
        const int px=x0+x-LINE_TEXT_X, py=y0+y-LINE_TEXT_Y;
        if(px>=0 && px<LINE_TEXT_W && py>=0 && py<LINE_TEXT_H)
          lineActiveLabelBg[py][px]=c;
      }
      ER5517.Check_Mem_WR_FIFO_not_Full();ER5517.LCD_DataWrite(c&0xFF);
      ER5517.Check_Mem_WR_FIFO_not_Full();ER5517.LCD_DataWrite(c>>8);
    }
  }
  ER5517.Check_Mem_WR_FIFO_Empty();f.close();
  lineActiveLabelBgValid=(g==GROUP_LINE && LINE_TEXT_X>=x0 &&
      LINE_TEXT_Y>=y0 && LINE_TEXT_X+LINE_TEXT_W<=x0+w &&
      LINE_TEXT_Y+LINE_TEXT_H<=y0+h);
  return true;
}
// AN/DI pochodzi z tego samego potwierdzonego stanu co Mixer.
// Podczas oczekiwania na ACK nie zmieniamy napisu ani koloru na zadany.
static int lineSourceDisplay() {
  bool digital=false;
  return mixerGetLineSourceConfirmed(digital) ? (digital ? 1 : 0) : 2;
}
static void restoreLineLabelBackground() {
  if(group!=GROUP_LINE || !lineActiveLabelBgValid) {
    copyRect(LAYER_SHADOW,LAYER_VISIBLE,LINE_TEXT_X,LINE_TEXT_Y,
             LINE_TEXT_W,LINE_TEXT_H);
    return;
  }
  // Podswietlony przycisk: odtwarzamy jego wlasne piksele, a nie VU_BG.BMP.
  selectLayer(LAYER_VISIBLE);
  for(int y=0;y<LINE_TEXT_H;++y) {
    ER5517.Goto_Pixel_XY(LINE_TEXT_X,LINE_TEXT_Y+y);
    ER5517.LCD_CmdWrite(0x04);
    for(int x=0;x<LINE_TEXT_W;++x) {
      const uint16_t c=lineActiveLabelBg[y][x];
      ER5517.Check_Mem_WR_FIFO_not_Full();ER5517.LCD_DataWrite(c&0xFF);
      ER5517.Check_Mem_WR_FIFO_not_Full();ER5517.LCD_DataWrite(c>>8);
    }
  }
  ER5517.Check_Mem_WR_FIFO_Empty();
}
static void updateLineButtonLabel(bool force=false) {
  const int state=lineSourceDisplay();
  if(!force && state==gLastLineLabel) return;
  // force: drawGroupSelection() juz odtworzylo podklad i nakladke.
  if(!force) restoreLineLabelBackground();
  selectLayer(LAYER_VISIBLE);
  const char* text=state==1 ? "DI" : (state==0 ? "AN" : "?");
  guiText5(LINE_TEXT_X,LINE_TEXT_Y,text,2,C_LIGHTGOLD);
  gLastLineLabel=state;
}
bool vuLineButtonHit(int x,int y) {
  return y>=468 && y<=580 && abs(x-BTN_CX[GROUP_LINE])<=51;
}
static void drawGroupSelection() {
  // Usuwamy poprzednia nakladke i nakladamy tylko zaznaczona.
  copyRect(LAYER_SHADOW,LAYER_VISIBLE,225,458,566,141);
  selectLayer(LAYER_VISIBLE);
  drawGroupButtonBmp();
  updateLineButtonLabel(true);
  // Usun stary znacznik G takze przy zmianie grupy lub wylaczeniu GAIN.
  copyRect(LAYER_SHADOW,LAYER_VISIBLE,35,473,48,8);
  if(gainModeActive()) guiRect(35,473,82,480,0xF800);
}
static float leftDb() {
  if(group==GROUP_MIC) return micGainMode?mixerGetMicGainDb():mixerGetMicFaderDb();
  if(group==GROUP_BT) return btGainMode?mixerGetBluetoothDb():mixerGetBluetoothFaderDb();
  if(group==GROUP_LINE) return lineGainMode?mixerGetLineGainDb():mixerGetLineFaderDb();
  return mixerGetAuxFaderDb();
}
static const char* leftLabel() {
  if(group==GROUP_MIC) return micGainMode?"GAIN":"MIC";
  if(group==GROUP_BT) return btGainMode?"GAIN":"BT";
  if(group==GROUP_LINE) return lineGainMode?"GAIN":"LINE";
  return "AUX";
}
static void updateLeftLabel(bool force=false) {
  static int previousGroup=-1, previousGain=-1;
  if(!force && previousGroup==(int)group && previousGain==(int)gainModeActive())return;
  copyRect(LAYER_SHADOW,LAYER_VISIBLE,440,194,61,29);
  selectLayer(LAYER_VISIBLE);
  guiRect(440,196,498,220,C_DARKGOLD);
  guiRect(442,198,496,217,C_GOLD);
  const char* t=leftLabel();
  int len=strlen(t); guiText5(469-len*6,201,t,2,C_INK);
  previousGroup=(int)group;previousGain=(int)gainModeActive();
}
static void updateLeftDb(bool force=false) {
  const float db=leftDb();int db10=(int)roundf(db*10.0f);
  if(!force && db10==gLastLeftDb10)return;
  gLastLeftDb10=db10;
  // Nad lewym suwakiem, niezaleznie od SUMA po prawej.
  copyRect(LAYER_SHADOW,LAYER_VISIBLE,421,174,90,19);
  selectLayer(LAYER_VISIBLE);
  char str[20];snprintf(str,sizeof(str),"%.1f",(double)db);
  guiText5(433,177,str,2,C_LIGHTGOLD);
}
static void drawFaderRails() {
  const int centers[2] = { FADER_LEFT_X, FADER_RIGHT_X };
  for (int lane=0;lane<2;++lane) {
    int cx=centers[lane];
    bool enabled=true;
    uint16_t metal=enabled?C_GOLD:C_DARKGOLD;
    uint16_t fine=enabled?C_LIGHTGOLD:0x5286;
    guiRect(cx-5,227,cx+5,432,C_DARKGOLD);
    guiRect(cx-3,229,cx+3,430,C_DARK);
    guiLine(cx,229,cx,430,metal);
    for(int y=245;y<=418;y+=14) {
      guiLine(cx-19,y,cx-10,y,fine);
      guiLine(cx+10,y,cx+19,y,fine);
    }
    // Zero dB - wyraznie grubsza i dluzsza kreska (ta sama geometria
    // co przeliczenie dB->Y, 0 dB przy ok. Y=283).
    int zeroY=FADER_Y_BOTTOM-(int)((40.0f/52.0f)*(FADER_Y_BOTTOM-FADER_Y_TOP)+0.5f);
    for(int dy=-1;dy<=1;dy++) {
      guiLine(cx-22,zeroY+dy,cx-10,zeroY+dy,C_LIGHTGOLD);
      guiLine(cx+10,zeroY+dy,cx+22,zeroY+dy,C_LIGHTGOLD);
    }
  }
  // Podpisy obu suwakow.
  guiRect(440,196,498,220,C_DARKGOLD);
  guiRect(442,198,496,217,C_GOLD);
  guiText5(449,201,"AUX",2,C_INK);
  guiRect(527,196,584,220,C_DARKGOLD);
  guiRect(529,198,582,217,C_GOLD);
  guiText5(534,201,"SUMA",2,C_INK);
  // Podklad do odtwarzania spod ruchomego uchwytu.
  copyRect(LAYER_VISIBLE,LAYER_SHADOW,444,191,142,245);
  selectLayer(LAYER_VISIBLE);
}
// Czerwono-zlota prowadnica i uchwyt przy GAIN (MIC, BT oraz LINE).
static void redrawLeftGainRail() {
  const int cx=FADER_LEFT_X;
  const bool gain=gainModeActive();
  const uint16_t edge=gain?0xF800:C_DARKGOLD;
  const uint16_t gold=gain?0xFBE0:C_GOLD;
  const uint16_t fine=gain?0xFCA5:C_LIGHTGOLD;
  // Kolor pola pod lewym suwakiem tylko dla aktywnej grupy LINE.
  // Uzywamy tego samego tla dla FADER i GAIN; czerwony tor GAIN zostaje.
  const bool digital=(group==GROUP_LINE && lineSourceDisplay()==1);
  if(group==GROUP_LINE || gLastRailDigital) {
    selectLayer(LAYER_VISIBLE);
    guiRect(cx-26,225,cx+26,435,digital?C_LINE_DIGITAL_BG:0x0000);
  } else {
    copyRect(LAYER_SHADOW,LAYER_VISIBLE,cx-26,225,53,211);
    selectLayer(LAYER_VISIBLE);
  }
  gLastRailDigital=digital;
  guiRect(cx-5,227,cx+5,432,edge);
  guiRect(cx-3,229,cx+3,430,gain?0x7800:C_DARK);
  guiLine(cx,229,cx,430,gold);
  for(int y=245;y<=418;y+=14) {
    guiLine(cx-19,y,cx-10,y,fine);
    guiLine(cx+10,y,cx+19,y,fine);
  }
  guiRect(cx-2,231,cx+2,428,gain?0xD9A0:C_DARK);
  if(!gain) {
    const int zeroY=FADER_Y_BOTTOM-(int)((40.0f/52.0f)*(FADER_Y_BOTTOM-FADER_Y_TOP)+0.5f);
    for(int dy=-1;dy<=1;dy++) {
      guiLine(cx-22,zeroY+dy,cx-10,zeroY+dy,C_LIGHTGOLD);
      guiLine(cx+10,zeroY+dy,cx+22,zeroY+dy,C_LIGHTGOLD);
    }
  }
  // Zapisz wyglad aktywnego toru dla odtwarzania spod uchwytu.
  copyRect(LAYER_VISIBLE,LAYER_SHADOW,cx-26,225,53,211);
  selectLayer(LAYER_VISIBLE);
}
static int sumDbToY(float db) {
  if (db < -40.0f) db=-40.0f;
  if (db > 12.0f) db=12.0f;
  float t=(db+40.0f)/52.0f;
  return FADER_Y_BOTTOM-(int)(t*(FADER_Y_BOTTOM-FADER_Y_TOP)+0.5f);
}
static void drawHandleAt(int x,int y) {
  const bool redGain=(x==FADER_LEFT_X && gainModeActive());
  if(redGain) {
    guiRect(x-23,y-12,x+23,y+12,0x8800);
    guiRect(x-21,y-11,x+21,y+10,0xF800);
    guiRect(x-17,y-10,x+17,y+8,0xB9A0);
    guiRect(x-15,y-8,x+15,y+7,0xFBE0);
    for(int dx=-12;dx<=12;dx+=4)guiLine(x+dx,y-7,x+dx,y+7,0xD920);
    guiLine(x-22,y-9,x+22,y-9,0xFDE0);
    return;
  }
  // Osobny ruchomy uchwyt: metaliczna glowica bez swiecacego wypelnienia.
  guiRect(x-23,y-12,x+23,y+12,C_DARKGOLD);
  guiRect(x-21,y-11,x+21,y+10,C_GOLD);
  guiRect(x-17,y-10,x+17,y+8,0xCD08);
  guiRect(x-15,y-8,x+15,y+7,C_GOLD);
  for(int dx=-12;dx<=12;dx+=4) guiLine(x+dx,y-7,x+dx,y+7,0x9A44);
  guiLine(x-22,y-9,x+22,y-9,C_LIGHTGOLD);
  guiLine(x-22,y+10,x+22,y+10,C_DARKGOLD);
}
static void updateSumHandle(bool force=false) {
  if (!bgLoaded) return;
  int y=sumDbToY(mixerGetMasterDb());
  if (!force && y==lastSumHandleY) return;
  if (lastSumHandleY>=0)
    copyRect(LAYER_SHADOW,LAYER_VISIBLE,FADER_RIGHT_X-26,lastSumHandleY-15,53,31);
  selectLayer(LAYER_VISIBLE);
  drawHandleAt(FADER_RIGHT_X,y);
  lastSumHandleY=y;
}
static void updateAuxHandle(bool force=false) {
  if (!bgLoaded) return;
  float db=leftDb();
  int y=gainModeActive() ?
      FADER_Y_BOTTOM-(int)((constrain(db,-20.0f,gainMaxDb())+20.0f)*
      (FADER_Y_BOTTOM-FADER_Y_TOP)/(gainMaxDb()+20.0f)+0.5f) : sumDbToY(db);
  if (!force && y==lastAuxHandleY) return;
  if (lastAuxHandleY>=0)
    copyRect(LAYER_SHADOW,LAYER_VISIBLE,FADER_LEFT_X-26,lastAuxHandleY-15,53,31);
  selectLayer(LAYER_VISIBLE);
  drawHandleAt(FADER_LEFT_X,y);
  lastAuxHandleY=y;
}
static void refreshLineSourceVisual() {
  updateLineButtonLabel();
  const bool digital=(group==GROUP_LINE && lineSourceDisplay()==1);
  if(digital!=gLastRailDigital) {
    if(lastAuxHandleY>=0)
      copyRect(LAYER_SHADOW,LAYER_VISIBLE,FADER_LEFT_X-26,lastAuxHandleY-15,53,31);
    lastAuxHandleY=-1;
    redrawLeftGainRail();
    // updateAuxHandle() w tej samej petli narysuje uchwyt z aktualna wartoscia.
  }
}
static void drawStaticGuiOverlays() {
  selectLayer(LAYER_VISIBLE);
  updateSumVuHorizontal(true);
  // Odczyt dB wyswietlamy pozniej, po przygotowaniu podkladu.
  drawFaderRails();
  if(group==GROUP_LINE) redrawLeftGainRail();
  drawGroupSelection();
  lastSumHandleY=-1;
  lastAuxHandleY=-1;
  gLastLeftDb10=99999;
  gStatusDrawn=false;gMuteDrawn=false;
  gLastShownDb10=99999;
}

void drawVuMeterScreen() {
  gVuSumDragging = false;
  gVuAuxDragging = false;
  vuCancelLineTap();
  gLastRailDigital=false;gLastLineLabel=-1;
  bgLoaded = loadBmpFromSD();
  lastFrame = millis();
  vuLeft=levels[group][0];vuRight=levels[group][1];
  prevL=mapToAngle(vuLeft);
  prevR=mapToAngle(vuRight);
  if (!bgLoaded) {
    // Nie uruchamiamy starego GUI, aby blad SD byl jednoznaczny.
    selectLayer(LAYER_VISIBLE);
    ER5517.DrawSquare_Fill(0,0,W-1,H-1,0x0000);
    return;
  }
  // Nakladki na WIDOCZNA warstwe TFT, po zaladowaniu BMP.
  // Prowadnice zapisywane rowniez do SHADOW, by uchwyt nie niszczyl tla.
  drawStaticGuiOverlays();
  selectLayer(LAYER_VISIBLE);
  drawNeedle(PIVOT_L_X,PIVOT_L_Y,prevL);
  drawNeedle(PIVOT_R_X,PIVOT_R_Y,prevR);
  updateStatusCircles(true);
  updateLeftLabel(true);
  updateLeftDb(true);
  updateSumHandle(true);
  updateAuxHandle(true);
  updateMuteState(true);
  updateGroupClipClock(true);
  drawSumDbReadout(true);
}

void updateVuMeterScreen() {
  if (!bgLoaded) return;
  mixerServiceLineSource();
  uint32_t now=millis();
  if (now-lastFrame < FRAME_INTERVAL) return;
  float nextL=smoothAngle(prevL,mapToAngle(vuLeft));
  float nextR=smoothAngle(prevR,mapToAngle(vuRight));
  if (fabsf(nextL-prevL) >= 0.18f) {
    restoreNeedle(PIVOT_L_X,PIVOT_L_Y,prevL);
    drawNeedle(PIVOT_L_X,PIVOT_L_Y,nextL);
    prevL=nextL;
  }
  if (fabsf(nextR-prevR) >= 0.18f) {
    restoreNeedle(PIVOT_R_X,PIVOT_R_Y,prevR);
    drawNeedle(PIVOT_R_X,PIVOT_R_Y,nextR);
    prevR=nextR;
  }
  refreshLineSourceVisual();
  updateSumHandle();
  updateAuxHandle();
  updateLeftLabel();
  updateLeftDb();
  updateMuteState();
  updateGroupClipClock();
  updateSumVuHorizontal();
  drawSumDbReadout();
  updateStatusCircles();
  lastFrame=now;
}

void vuSetSumFromEsp32(float left01, float right01) {
  levels[GROUP_SUM][0]=left01; levels[GROUP_SUM][1]=right01;
  if(group==GROUP_SUM) {vuLeft=left01; vuRight=right01;}
}

void vuSetMicFromEsp32(float l,float r){levels[GROUP_MIC][0]=l;levels[GROUP_MIC][1]=r;if(group==GROUP_MIC){vuLeft=l;vuRight=r;}}
void vuSetBtFromEsp32(float l,float r){levels[GROUP_BT][0]=l;levels[GROUP_BT][1]=r;if(group==GROUP_BT){vuLeft=l;vuRight=r;}}
void vuSetLineFromEsp32(float l,float r){levels[GROUP_LINE][0]=l;levels[GROUP_LINE][1]=r;if(group==GROUP_LINE){vuLeft=l;vuRight=r;}}
static void selectVuGroup(VuGroup next) {
  if(group==next)return;
  group=next;micGainMode=false;btGainMode=false;lineGainMode=false;
  vuLeft=levels[group][0];vuRight=levels[group][1];
  if(bgLoaded){
    // Usuniecie wskazowek z poprzedniej grupy.
    restoreNeedle(PIVOT_L_X,PIVOT_L_Y,prevL);
    restoreNeedle(PIVOT_R_X,PIVOT_R_Y,prevR);
    prevL=mapToAngle(vuLeft);prevR=mapToAngle(vuRight);
    drawNeedle(PIVOT_L_X,PIVOT_L_Y,prevL);
    drawNeedle(PIVOT_R_X,PIVOT_R_Y,prevR);
    if(lastAuxHandleY>=0) copyRect(LAYER_SHADOW,LAYER_VISIBLE,FADER_LEFT_X-26,lastAuxHandleY-15,53,31);
    lastAuxHandleY=-1;
    redrawLeftGainRail();
    drawGroupSelection();
    updateSumVuHorizontal(true); // natychmiast SUMA<->MIC/BT/LINE
    updateStatusCircles(true);
    updateGroupClipClock(true);
    updateLeftLabel(true);gLastLeftDb10=99999;
    updateLeftDb(true);updateAuxHandle(true);
  }
}
// Stan drag tylko dla prawego suwaka; inne obszary VU pozostaja bez zmian.
static uint32_t gVuLastTouchSendMs = 0;
static float gVuLastSentDb = 999.0f;
static uint32_t gVuLastAuxTouchSendMs = 0;
static float gVuLastAuxSentDb = 999.0f;
static const uint32_t VU_TOUCH_INTERVAL_MS = 35;

static void vuApplySumTouch(int y, bool force) {
  if (!bgLoaded) return;
  int yy = constrain(y, FADER_Y_TOP, FADER_Y_BOTTOM);
  float db = -40.0f + (float)(FADER_Y_BOTTOM - yy) * 52.0f /
                         (float)(FADER_Y_BOTTOM - FADER_Y_TOP);
  if (!force && millis() - gVuLastTouchSendMs < VU_TOUCH_INTERVAL_MS) return;
  if (fabsf(db - gVuLastSentDb) < 0.14f) return;
  gVuLastTouchSendMs = millis();
  gVuLastSentDb = db;
  mixerSetMasterDb(db, false);
  dueEsp32LinkSendMasterDb(db);
  updateSumHandle(true);
  drawSumDbReadout(true);
}

static void vuApplyAuxTouch(int y, bool force) {
  if(!bgLoaded)return;
  bool digital=false;
  if(group==GROUP_LINE && lineGainMode && !mixerGetLineGainSource(digital))return;
  int yy=constrain(y,FADER_Y_TOP,FADER_Y_BOTTOM);
  const float fraction=(float)(FADER_Y_BOTTOM-yy)/(float)(FADER_Y_BOTTOM-FADER_Y_TOP);
  // GAIN MIC -20..+40 dB; GAIN BT/LINE -20..+30 dB;
  // pozostale fadery -40..+12 dB. Porownuj juz wartosc docelowa.
  float db=gainModeActive() ? -20.0f+fraction*(gainMaxDb()+20.0f)
                            : -40.0f+fraction*52.0f;
  if(!force && millis()-gVuLastAuxTouchSendMs<VU_TOUCH_INTERVAL_MS)return;
  if(fabsf(db-gVuLastAuxSentDb)<0.14f)return;
  gVuLastAuxTouchSendMs=millis();
  gVuLastAuxSentDb=db;
  if(group==GROUP_LINE && lineGainMode) {
    mixerSetLineGainDb(db,false);
    dueEsp32LinkSendLineGain(powf(10.0f,db/20.0f));
  } else if(group==GROUP_MIC && micGainMode) {
    mixerSetMicGainDb(db,false);
    dueEsp32LinkSendMicGainDb(db);
  } else if(group==GROUP_BT && btGainMode) {
    mixerSetBluetoothDb(db,false);
    dueEsp32LinkSendBluetoothDb(db);
  } else {
    const float linear=(db<=-39.99f)?0.0f:powf(10.0f,db/20.0f);
    switch(group) {
      case GROUP_MIC: mixerSetMicFaderDb(db,false);dueEsp32LinkSendMicFader(linear);break;
      case GROUP_BT: mixerSetBluetoothFaderDb(db,false);dueEsp32LinkSendBluetoothFader(linear);break;
      case GROUP_LINE: mixerSetLineFaderDb(db,false);dueEsp32LinkSendLineFader(linear);break;
      default: mixerSetAuxFaderDb(db,false);dueEsp32LinkSendAuxFader(linear);break;
    }
  }
  updateLeftDb(true);
  updateAuxHandle(true);
}

void handleVuMeterTouchDown(int x,int y) {
  if(!bgLoaded) return;
  if(vuLineButtonHit(x,y)) {
    gVuAuxDragging=false;gVuSumDragging=false;
    const uint32_t now=millis();
    lineSecondTap=lineTapArmed && group==GROUP_LINE &&
                  (uint32_t)(now-lineFirstReleased)<=LINE_DOUBLE_GAP_MS;
    lineTapArmed=false;
    lineTouchActive=true;lineTouchStarted=now;
    return; // pojedynczy wybor lub dwuklik po RELEASE
  }
  vuCancelLineTap();
  if(y>=468 && y<=580) {
    for(int i=0;i<4;i++)if(abs(x-BTN_CX[i])<=51) {
      selectVuGroup((VuGroup)i);return;
    }
  }
  if(x>=16 && x<=103 && y>=469 && y<=558 && group!=GROUP_SUM) {
    if(group==GROUP_MIC) micGainMode=!micGainMode;
    else if(group==GROUP_BT) btGainMode=!btGainMode;
    else lineGainMode=!lineGainMode;
    if(lastAuxHandleY>=0) copyRect(LAYER_SHADOW,LAYER_VISIBLE,FADER_LEFT_X-26,lastAuxHandleY-15,53,31);
    lastAuxHandleY=-1;redrawLeftGainRail();drawGroupSelection();
    updateLeftLabel(true);gLastLeftDb10=99999;
    updateLeftDb(true);updateAuxHandle(true);return;
  }

  if (x>=FADER_LEFT_X-36 && x<=FADER_LEFT_X+36 &&
      y>=FADER_Y_TOP-24 && y<=FADER_Y_BOTTOM+24) {
    gVuAuxDragging=true; gVuSumDragging=false;
    gVuLastAuxSentDb=999.0f;
    vuApplyAuxTouch(y,true);
    return;
  }
  // Szeroka strefa chwytania: mozna dotknac uchwytu lub prowadnicy.
  if (x >= FADER_RIGHT_X - 36 && x <= FADER_RIGHT_X + 36 &&
      y >= FADER_Y_TOP - 24 && y <= FADER_Y_BOTTOM + 24) {
    gVuSumDragging = true;
    gVuAuxDragging = false;
    gVuLastSentDb = 999.0f;
    vuApplySumTouch(y, true);
    return;
  }
  gVuSumDragging = false;
  gVuAuxDragging = false;
  if (x>=425 && x<=601 && y>=72 && y<=136) {
    bool newOn=!mixerGetSumSwitchOn();
    mixerSetSumSwitchState(newOn,false);
    dueEsp32LinkSendSumSwitch(newOn);
    updateMuteState(true);
    return;
  }
  int ex=x-EQ_BTN_X, ey=y-EQ_BTN_Y;
  if(ex*ex+ey*ey<=STATUS_TOUCH_R*STATUS_TOUCH_R) {
    // MIC, BT, LINE: EQ jest jedynie graficznym wskaznikiem nastaw.
    // Jak w GUI Mixer: neutralne EQ (0 dB) = ciemne, niezerowe = jasne.
    // Tylko SUMA zachowuje dotykowy przelacznik EQ20 ON/OFF.
    if(group!=GROUP_SUM)return;
    bool newOn=!mixerGetSumEq20On();
    mixerSetSumEq20PrePostState(!newOn,false);
    dueEsp32LinkSendSumEq20PrePost(!newOn);
    updateStatusCircles(true);
    return;
  }
  int lx=x-LIMIT_BTN_X, ly=y-LIMIT_BTN_Y;
  if(lx*lx+ly*ly<=STATUS_TOUCH_R*STATUS_TOUCH_R) {
    bool newOn=!currentLimitOn();
    switch(group){
      case GROUP_MIC:mixerSetMicLimiterState(newOn,false);dueEsp32LinkSendMicLimiter(newOn);break;
      case GROUP_BT:mixerSetBluetoothLimiterState(newOn,false);dueEsp32LinkSendBluetoothLimiter(newOn);break;
      case GROUP_LINE:mixerSetLineLimiterState(newOn,false);dueEsp32LinkSendLineLimiter(newOn);break;
      default:mixerSetSumLimiterState(newOn,false);dueEsp32LinkSendSumLimiter(newOn);break;
    }
    updateStatusCircles(true);return;
  }
  const int dx = x - MIXER_BTN_X;
  const int dy = y - MIXER_BTN_Y;
  if (dx*dx + dy*dy <= MIXER_BTN_TOUCH_R*MIXER_BTN_TOUCH_R) {
    setScreen(MIXER);
  }
}
void handleVuMeterTouchMove(int x,int y) {
  if(lineTouchActive && !vuLineButtonHit(x,y)) vuCancelLineTap();
  if (gVuAuxDragging) vuApplyAuxTouch(y,false);
  // Po uchwyceniu sledzimy Y nawet kiedy palec zejdzie z prowadnicy.
  if (gVuSumDragging) vuApplySumTouch(y, false);
}
void handleVuMeterTouchRelease() {
  gVuAuxDragging = false;
  gVuSumDragging = false;
  if(!lineTouchActive) return;
  const bool shortTap=(uint32_t)(millis()-lineTouchStarted)<=LINE_TAP_MAX_MS;
  const bool second=lineSecondTap;
  vuCancelLineTap();
  selectVuGroup(GROUP_LINE);
  if(!shortTap) return;
  bool digital=false;
  // Nie kolejkujemy kolejnego przelaczenia w trakcie wyciszenia/ACK.
  if(!mixerGetLineGainSource(digital)) return;
  if(second) {
    mixerToggleLineSource();
  } else {
    lineTapArmed=true;
    // Czas od konca wyboru grupy: SD moze opoznic pierwsze odrysowanie.
    lineFirstReleased=millis();
  }
}
void handleVuMeterScreen() {
  if (readJoystick() == PRESS) setScreen(MIXER);
}
