#ifndef SCREEN_EQ5_BT_H
#define SCREEN_EQ5_BT_H

#include <Arduino.h>

void drawEQ5BtScreen();
bool isEQ5BtActive();
void updateEQ5BtScreen();
void handleEQ5BtScreen();

// VU dla ekranu EQ5 BT.
// BTVU pokazuje sygnal grupy Bluetooth,
// SUMVU pokazuje sygnal grupy SUMA.
void eq5BtSetBtVuFromEsp32(float left01, float right01);
void eq5BtSetSumVuFromEsp32(float left01, float right01);

// Dotyk dla ekranu EQ5 BT.
bool eq5BtTouchIsSlider(uint16_t x, uint16_t y);
void handleEQ5BtTouchDown(uint16_t x, uint16_t y);
void handleEQ5BtSliderTouchDrag(uint16_t x, uint16_t y);
void handleEQ5BtTouchRelease();

// Punkt I: aktualizacja stanu PEQ4 z ESP32 bez odsyłania komendy do DSP.
void eq5BtSetPeq4BandFromEsp32(uint8_t band, float freqHz, float q, float db);

#endif
