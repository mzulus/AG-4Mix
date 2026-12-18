#pragma once
#include <Arduino.h>
void drawLimiterMicScreen(bool touchHeld);
void handleLimiterMicScreen();
void handleLimiterMicTouch(bool down, uint16_t x, uint16_t y);
void limiterMicSetVu(bool sum, float left01, float right01);

void limiterMicSetScalars(const float* values);
void limiterMicScalarError(const char* reason);

void limiterMicResetDone(const float* values);

void limiterMicSetCurve(const float* values,float packedGain);
void limiterMicCurveError(const char* reason);

void limiterMicMemoryState(uint8_t mask,int active);
void limiterMicMemoryAck(bool save,int slot,uint8_t mask,int active);
void limiterMicMemoryError(const char* reason);

bool limiterMicFaderDragActive();
