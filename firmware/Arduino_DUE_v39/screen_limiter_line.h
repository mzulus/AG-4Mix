#pragma once
#include <Arduino.h>
void drawLimiterLineScreen(bool touchHeld);
void handleLimiterLineScreen();
void handleLimiterLineTouch(bool down, uint16_t x, uint16_t y);
void limiterLineSetVu(bool sum, float left01, float right01);

void limiterLineSetScalars(const float* values);
void limiterLineScalarError(const char* reason);

void limiterLineResetDone(const float* values);

void limiterLineSetCurve(const float* values,float packedGain);
void limiterLineCurveError(const char* reason);

void limiterLineMemoryState(uint8_t mask,int active);
void limiterLineMemoryAck(bool save,int slot,uint8_t mask,int active);
void limiterLineMemoryError(const char* reason);

bool limiterLineFaderDragActive();
