#ifndef SCREEN_EQ5_LINE_H
#define SCREEN_EQ5_LINE_H

#include <Arduino.h>

void drawEQ5LineScreen();
bool isEQ5LineActive();
void updateEQ5LineScreen();
void handleEQ5LineScreen();

// VU dla ekranu EQ5 LINE.
// LINE VU pokazuje sygnal grupy Line,
// SUMVU pokazuje sygnal grupy SUMA.
void eq5LineSetLineVuFromEsp32(float left01, float right01);
void eq5LineSetSumVuFromEsp32(float left01, float right01);

// Dotyk dla ekranu EQ5 LINE.
bool eq5LineTouchIsSlider(uint16_t x, uint16_t y);
void handleEQ5LineTouchDown(uint16_t x, uint16_t y);
void handleEQ5LineSliderTouchDrag(uint16_t x, uint16_t y);
void handleEQ5LineTouchRelease();

// Punkt I: aktualizacja stanu PEQ4 z ESP32 bez odsyłania komendy do DSP.
void eq5LineSetPeq4BandFromEsp32(uint8_t band, float freqHz, float q, float db);

#endif
