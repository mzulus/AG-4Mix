#pragma once
#include <Arduino.h>
void drawLimiterSumScreen(bool touchHeld);
void handleLimiterSumScreen();
void handleLimiterSumTouch(bool down, uint16_t x, uint16_t y);
void limiterSumSetVu(bool sum, float left01, float right01);

void limiterSumSetScalars(const float* values);
void limiterSumScalarError(const char* reason);

void limiterSumResetDone(const float* values);

void limiterSumSetCurve(const float* values,float packedGain);
void limiterSumCurveError(const char* reason);

void limiterSumMemoryState(uint8_t mask,int active);
void limiterSumMemoryAck(bool save,int slot,uint8_t mask,int active);
void limiterSumMemoryError(const char* reason);

bool limiterSumFaderDragActive();

void limiterSumSetLimiterVu(float value01);
