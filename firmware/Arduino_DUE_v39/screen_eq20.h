#ifndef SCREEN_EQ20_H
#define SCREEN_EQ20_H

#include <Arduino.h>
#include "screens.h"

void drawEQ20Screen();
void handleFramePayload(const String& pay);
void handleEQ20();

// VU EQ20 korzysta z tego samego sygnalu co VU SUMA.
void eq20SetSumVuFromEsp32(float left01, float right01);

// Informacja dla ekranu MIKSER:
// true  = przynajmniej jeden suwak EQ20 L/R jest inny niz 0 dB
// false = wszystkie suwaki EQ20 L/R sa ustawione na 0 dB
bool isSumEq20Changed();

// DOTYK EQ20
void handleEQ20TouchDown(int tx, int ty);
void handleEQ20TouchRelease();
bool eq20TouchIsSlider(int tx, int ty);
void handleEQ20SliderTouchDrag(int tx, int ty);


// Punkt I: aktualizacja stanu EQ20 z ESP32 bez odsyłania komendy do DSP.
void eq20SetBandDbFromEsp32(char channel, uint8_t band, float db);

#endif
