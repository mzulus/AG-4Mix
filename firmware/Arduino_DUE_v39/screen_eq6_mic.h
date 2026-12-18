#ifndef SCREEN_EQ6_MIC_H
#define SCREEN_EQ6_MIC_H

#include <Arduino.h>

void drawEQ6MicScreen();
bool isEQ6MicActive();
void updateEQ6MicScreen();
void handleEQ6MicScreen();

bool eq6MicTouchIsSlider(uint16_t x, uint16_t y);
void handleEQ6MicTouchDown(uint16_t x, uint16_t y);
void handleEQ6MicSliderTouchDrag(uint16_t x, uint16_t y);
void handleEQ6MicTouchRelease();

// VU dla ekranu EQ6 MIC.
// MICVU i SUMVU przychodza z ESP32 w due_esp32_link.cpp.
void eq6MicSetMicVuFromEsp32(float left01, float right01);
void eq6MicSetSumVuFromEsp32(float left01, float right01);

// Punkt I: aktualizacja stanu EQ6 MIC z ESP32 bez odsyłania komendy do DSP.
void eq6MicSetBandDbFromEsp32(uint8_t band, float db);

#endif
