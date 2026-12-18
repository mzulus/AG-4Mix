/* -------------------------------------------------
 *  screen_spectrum.cpp   – 24-pasmowy analizator
 * ------------------------------------------------*/
#include <Arduino.h>
#include <LCD.h>
#include "screen_spectrum.h"
#include "protocol.h"
#include "screens.h"        // enum ScreenID i setScreen()
#include "focus_manager.h"  // zarządzanie focusem
#include "joystick.h"       // joystick

//#define STX 0x02
//#define ETX 0x03
#define NUM_BANDS 24

extern ER5517Basic ER5517;

/*───────────────────────────────────────────────────
 *  Przyciski (Mixer / EQ / Tuning) – ekran SPECTRUM
 *  ● press == true  ➔ niebieskie podświetlenie
 *  ● press == false ➔ brak wypełnienia (tło = ekran)
 *──────────────────────────────────────────────────*/
static void drawButton(int x,int y,int w,int h,
                       const char* lbl,bool press)
{
    /* 1. Tło – tylko gdy przycisk wciśnięty */
    if (press) {
        ER5517.Foreground_color_65k(Blue);                // niebieskie światło
        ER5517.Line_Start_XY(x, y);
        ER5517.Line_End_XY  (x + w, y + h);
        ER5517.Start_Square_Fill();
    } else {
        /* wyczyść prostokąt – zapewni „przezroczystość” */
        ER5517.DrawSquare_Fill(x, y, x + w - 1, y + h - 1, Black);
    }

    /* 2. Cienka biała ramka */
    ER5517.Foreground_color_65k(White);
    ER5517.Line_Start_XY(x,       y);       ER5517.Line_End_XY(x + w,     y);     ER5517.Start_Line();
    ER5517.Line_Start_XY(x + w,   y);       ER5517.Line_End_XY(x + w,     y + h); ER5517.Start_Line();
    ER5517.Line_Start_XY(x + w,   y + h);   ER5517.Line_End_XY(x,         y + h); ER5517.Start_Line();
    ER5517.Line_Start_XY(x,       y + h);   ER5517.Line_End_XY(x,         y);     ER5517.Start_Line();

    /* 3. Napis – rysuj tylko w stanie spoczynku */
    if (!press) {
        ER5517.Foreground_color_65k(White);
        ER5517.Background_color_65k(Black);               // „przezroczysty” tekst
        ER5517.Goto_Text_XY(x + 10, y + 12);
        ER5517.Show_String((char*)lbl);
    }
}


/* ★ konst. ramki – łatwiej uniknąć magicznych liczb */
#define FRAME_LEFT   16
#define FRAME_RIGHT  1008
#define FRAME_TOP    16
#define FRAME_BOTTOM 584
#define FRAME_WIDTH  (FRAME_RIGHT  - FRAME_LEFT)     // 992 px
#define FRAME_HEIGHT (FRAME_BOTTOM - FRAME_TOP)      // 568 px

/* ★ współczynnik odstępu między środkami słupków
 *   0.93 → było za szeroko; 0.85 mieści napisy 0 dB   */
static const float BAR_SPACING_FACTOR = 0.85f;

/* ----------- dane widma i peak-hold --------------*/
static float spectrumValues[NUM_BANDS];
static float spectrumPeak  [NUM_BANDS];
static int   lastHeight    [NUM_BANDS];
static uint16_t lastColor[NUM_BANDS];
static bool barPainted[NUM_BANDS];

/* ----------- konfiguracja animacji --------------*/
static unsigned long lastDecayTime = 0;
static const float  decayStep     = 2.0f;     // dB / klatkę
static const unsigned long decayInterval = 20;
static FocusElement spectrumElements[3];
static int spectrumElementCount = 3;

/* -------------- etykiety osi X ------------------*/
static const char* spectrumLabels[NUM_BANDS] = {
  "40","63","80","100","125","160","200","250",
  "315","400","800","1K","1.2K","2K","2.2K","3.2K",
  "4K","5K","6K","8K","10K","12K","16K","18K5"
};

/* pomocnicza – ujednolica spacing w całym pliku */
static inline int barSpacing() {
  return (int)((FRAME_WIDTH / (float)NUM_BANDS) * BAR_SPACING_FACTOR);
}

/* =================================================
 *          ODBIÓR CSV 24 wartości
 * =================================================*/
void receiveSpectrumLine(const String &line)
{
  int i = 0;
  char *ptr = strtok((char *)line.c_str(), ",");
  while (ptr && i < NUM_BANDS) {
    spectrumValues[i++] = atof(ptr);
    ptr = strtok(NULL, ",");
  }
  lastDecayTime = millis();
}

/* konwersja RGB 5-6-5 */
static uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b)
{ return ((r&0x1F)<<11) | ((g&0x3F)<<5) | (b&0x1F); }

/* =================================================
 *      RYSOWANIE TŁA, SIATKI, OPISÓW
 * =================================================*/
void drawSpectrumScreen()
{
  ER5517.Select_Main_Window_16bpp();
  ER5517.Main_Image_Start_Address(layer1_start_addr);
  ER5517.Main_Image_Width(LCD_XSIZE_TFT);
  ER5517.Main_Window_Start_XY(0, 0);
  ER5517.Canvas_Image_Start_address(layer1_start_addr);
  ER5517.Canvas_image_width(LCD_XSIZE_TFT);
  ER5517.Active_Window_XY(0, 0);
  ER5517.Active_Window_WH(LCD_XSIZE_TFT, LCD_YSIZE_TFT);
  ER5517.Font_Select_12x24_24x24();
  ER5517.Foreground_color_65k(White);
  ER5517.Background_color_65k(Black);

  ER5517.DrawSquare_Fill(0,0,LCD_XSIZE_TFT,LCD_YSIZE_TFT, Black);
  ER5517.Foreground_color_65k(White);

  /* ramka */
  ER5517.Line_Start_XY(FRAME_LEFT,FRAME_TOP);           ER5517.Line_End_XY(FRAME_RIGHT,FRAME_TOP);           ER5517.Start_Line();
  ER5517.Line_Start_XY(FRAME_LEFT,FRAME_BOTTOM);        ER5517.Line_End_XY(FRAME_RIGHT,FRAME_BOTTOM);        ER5517.Start_Line();
  ER5517.Line_Start_XY(FRAME_LEFT,FRAME_TOP);           ER5517.Line_End_XY(FRAME_LEFT,FRAME_BOTTOM);         ER5517.Start_Line();
  ER5517.Line_Start_XY(FRAME_RIGHT,FRAME_TOP);          ER5517.Line_End_XY(FRAME_RIGHT,FRAME_BOTTOM);        ER5517.Start_Line();

  /* parametry wykresu */
  int bSpacing       = barSpacing();                    // ★ węższe słupki
  int spectrumWidth  = bSpacing * NUM_BANDS;
  int plotLeft      = FRAME_LEFT + (FRAME_WIDTH - spectrumWidth) / 2;
  int plotTop        = 100;
  int plotBottom     = 530;
  int plotHeight     = plotBottom - plotTop - 30;
  int sideOffset     = 8;

  /* pionowe linie po bokach */
  ER5517.Line_Start_XY(plotLeft - sideOffset , plotTop);
  ER5517.Line_End_XY  (plotLeft - sideOffset , plotBottom - 30); ER5517.Start_Line();
  ER5517.Line_Start_XY(plotLeft + spectrumWidth + sideOffset , plotTop);
  ER5517.Line_End_XY  (plotLeft + spectrumWidth + sideOffset , plotBottom - 30); ER5517.Start_Line();

  /* siatka pozioma co 6 dB */
  ER5517.Foreground_color_65k(0x7BEF);
  for (int db = -60; db <= 0; db += 6) {
    int y = map(db, -60, 0, plotBottom - 30, plotTop);
    ER5517.Line_Start_XY(plotLeft, y);
    ER5517.Line_End_XY  (plotLeft + spectrumWidth, y);
    ER5517.Start_Line();
  }

  /* etykiety dB */
  ER5517.Foreground_color_65k(White);
  for (int db = -60; db <= 0; db += 6) {
    int y = map(db, -60, 0, plotBottom - 30, plotTop);
    char lab[6]; sprintf(lab, "%ddB", db);
    ER5517.Goto_Text_XY(plotLeft - sideOffset - 36, y - 6);
    ER5517.Show_String(lab);
    ER5517.Goto_Text_XY(plotLeft + spectrumWidth + sideOffset + 8, y - 6);
    ER5517.Show_String(lab);
  }

  /* ★ etykiety częstotliwości – co druga „piętro” niżej */
  int textY0 = plotBottom + 5;
  int textY1 = textY0 + 18;          // druga linia
  for (int i = 0; i < NUM_BANDS; i++) {
    int center = plotLeft + i * bSpacing + bSpacing / 2;
    int ty = (i & 1) ? textY1 : textY0;  // parzyste ↔ nieparzyste
    ER5517.Goto_Text_XY(center - 12, ty);
    ER5517.Show_String((char*)spectrumLabels[i]);
  }

  /* wyzeruj tablice */
  for (int i = 0; i < NUM_BANDS; i++) {
    spectrumValues[i] = spectrumPeak[i] = -60.0f;
    lastHeight[i] = 0;
    lastColor[i] = 0;
    barPainted[i] = false;
  }
      // Przyciski: Mixer, EQ, Tuning
    const char* labels[3] = {"Mixer","EQ","Tuning"};
    int xBtn[3] = {60, 764, 904};

    for (int b = 0; b < 3; ++b) {
        drawButton(xBtn[b], 30, 100, 40, labels[b], false);  // rysuj niewciśnięty
        spectrumElements[b] = {xBtn[b], 30, 100, 40};
    }

    focusManager.setElements(spectrumElements, spectrumElementCount);
}

/* =================================================
 *            AKTUALIZACJA SŁUPKÓW
 * =================================================*/
void updateSpectrumScreen()
{
  unsigned long now = millis();
  bool doDecay = (now - lastDecayTime > decayInterval);
  if (doDecay) lastDecayTime = now;

  int bSpacing      = barSpacing();
  int spectrumWidth = bSpacing * NUM_BANDS;
  int plotLeft      = (LCD_XSIZE_TFT - spectrumWidth) / 2;
  int plotTop       = 100;
  int plotBottom    = 530;
  int plotHeight    = plotBottom - plotTop - 30;
  int barWidth      = max(1, bSpacing / 2);      // ★ trochę węższy

  for (int i = 0; i < NUM_BANDS; i++)
  {
    float input = constrain(spectrumValues[i], -60.0f, 0.0f);

    /* peak-hold */
    if (doDecay) spectrumPeak[i] = max(spectrumPeak[i] - decayStep, -60.0f);
    if (input > spectrumPeak[i]) spectrumPeak[i] = input;

    int height = map((int)spectrumPeak[i], -60, 0, 0, plotHeight);

    int center = plotLeft + i * bSpacing + bSpacing / 2;
    int x0 = center - barWidth / 2;
    int x1 = center + barWidth / 2;
    if (x1 <= x0) x1 = x0 + 1;

    int y0 = plotBottom - 30;
    int y1 = y0 - height;
    if (y1 < plotTop) y1 = plotTop;

    /* kolor RGB565 zależny od poziomu */
    uint8_t r = 0, g = 0;
    if (spectrumPeak[i] < -24) { g = map(spectrumPeak[i], -60, -24, 8, 63); }
    else if (spectrumPeak[i] < -12) {
      g = 63; r = map(spectrumPeak[i], -24, -12, 0, 31);
    } else if (spectrumPeak[i] < -6) {
      r = 31; g = map(spectrumPeak[i], -12, -6, 63, 0);
    } else { r = 31; }

    uint16_t col = rgb565(r, g, 0);
    // Peak-hold i opadanie liczymy zawsze; pomijamy tylko identyczne piksele.
    if (barPainted[i] && height == lastHeight[i] && col == lastColor[i]) continue;
    /* czyść tylko to, co się skróciło */
    int oldY1 = y0 - lastHeight[i];
    if (oldY1 < y1) {
      ER5517.DrawSquare_Fill(x0, oldY1, x1, y1, Black);
    }


    ER5517.Foreground_color_65k(col);
    ER5517.DrawSquare_Fill(x0, y1, x1, y0, col);

    lastHeight[i] = height;
    lastColor[i] = col;
    barPainted[i] = true;
  }
}

void handleSpectrumScreen()
{
    Direction dir = readJoystick();
    if (dir == NONE) return;

    int fIdx = focusManager.getFocusIndex();

    if (dir == PRESS) {
        const char* labels[3] = {"Mixer", "EQ", "Tuning"};
        int xBtn[3] = {60, 764, 904};

        drawButton(xBtn[fIdx], 30, 100, 40, labels[fIdx], true);
        delay(150);
        drawButton(xBtn[fIdx], 30, 100, 40, labels[fIdx], false);

        if (fIdx == 0) {
            setScreen(MIXER);
            return;
        }
        else if (fIdx == 1) {
            setScreen(EQ20);
            return;
        }
        else if (fIdx == 2) {
            setScreen(TUNING);
            return;
        }
        return;
    }

    focusManager.moveFocus(dir);
}
