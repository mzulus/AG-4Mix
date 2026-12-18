
#include <SPI.h>
#include <LCD.h>
#include "screen_boot.h"
#include "BMP_1.h"
#include "protocol.h"

extern ER5517Basic ER5517;   // globalny obiekt wyświetlacza

// Pozycja wyśrodkowana dla obrazu 254x167 na ekranie 1024x600
#define X_START  ((LCD_XSIZE_TFT - BMP_1_WIDTH)  / 2)   // 385
#define Y_START  ((LCD_YSIZE_TFT - BMP_1_HEIGHT) / 2)   // 216

// Szybkie rysowanie tablicy RGB565 bezpośrednio do ekranu
static void drawBMP1(uint16_t x0, uint16_t y0)
{
  uint32_t idx = 0;
  for (uint16_t y = 0; y < BMP_1_HEIGHT; y++) {
      ER5517.Goto_Pixel_XY(x0, y0 + y);   // ustaw początek linii
      ER5517.LCD_CmdWrite(0x04);          // tryb zapisu ciągłego

      for (uint16_t x = 0; x < BMP_1_WIDTH; x++) {
          uint16_t c = pgm_read_word_near(BMP_1 + idx++);
          ER5517.LCD_DataWrite(c);        // LSB
          ER5517.Check_Mem_WR_FIFO_not_Full();
          ER5517.LCD_DataWrite(c >> 8);   // MSB
          ER5517.Check_Mem_WR_FIFO_not_Full();
      }
  }
}


void initBootScreen()
{
  // Inicjalizacja wyświetlacza (bez SD i bez ładowania BMP z pliku)
  ER5517.Parallel_Init();
  ER5517.HW_Reset();
  delay(100);
  ER5517.System_Check_Temp();    // PLL & SDRAM self-test
  while (ER5517.LCD_StatusRead() & 0x02);   // BUSY bit
  ER5517.initial();
  ER5517.Display_ON();

  ER5517.Select_Main_Window_16bpp();
  ER5517.Main_Image_Start_Address(layer1_start_addr);
  ER5517.Main_Image_Width(LCD_XSIZE_TFT);
  ER5517.Main_Window_Start_XY(0, 0);
  ER5517.Canvas_Image_Start_address(layer1_start_addr);
  ER5517.Canvas_image_width(LCD_XSIZE_TFT);
  ER5517.Active_Window_XY(0, 0);
  ER5517.Active_Window_WH(LCD_XSIZE_TFT, LCD_YSIZE_TFT);

  // Wypełnij cały ekran czarnym kolorem
  ER5517.Foreground_color_65k(Black);
  ER5517.Line_Start_XY(0, 0);
  ER5517.Line_End_XY(LCD_XSIZE_TFT - 1, LCD_YSIZE_TFT - 1);
  ER5517.Start_Square_Fill();

  // Wyświetl logo na środku
  drawBMP1(X_START, Y_START);
}

void handleBootScreen() {
  // Tutaj można dodać animację startową, jeśli kiedyś będzie potrzebna
}
