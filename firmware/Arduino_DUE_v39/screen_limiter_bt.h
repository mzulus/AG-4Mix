#pragma once
#include <Arduino.h>
void drawLimiterBtScreen(bool touchHeld);
void handleLimiterBtScreen();
void handleLimiterBtTouch(bool down, uint16_t x, uint16_t y);
void limiterBtSetVu(bool sum, float left01, float right01);

void limiterBtSetScalars(const float* values);
void limiterBtScalarError(const char* reason);

void limiterBtResetDone(const float* values);

void limiterBtSetCurve(const float* values,float packedGain);
void limiterBtCurveError(const char* reason);

void limiterBtMemoryState(uint8_t mask,int active);
void limiterBtMemoryAck(bool save,int slot,uint8_t mask,int active);
void limiterBtMemoryError(const char* reason);

bool limiterBtFaderDragActive();
