#ifndef SCREEN_VU_H
#define SCREEN_VU_H

#include <Arduino.h>

void drawVuMeterScreen();
void updateVuMeterScreen();
void handleVuMeterScreen();
void handleVuMeterTouchDown(int x, int y);
bool vuLineButtonHit(int x, int y);
void vuCancelLineTap();
void handleVuMeterTouchMove(int x, int y);
void handleVuMeterTouchRelease();
void vuSetSumFromEsp32(float left01, float right01);
void vuSetMicFromEsp32(float left01, float right01);
void vuSetBtFromEsp32(float left01, float right01);
void vuSetLineFromEsp32(float left01, float right01);

#endif // SCREEN_VU_H
