#ifndef SCREEN_SETING_H
#define SCREEN_SETING_H

#include <Arduino.h>

void drawSetingScreen();
void updateSetingScreen();
void handleSetingScreen();


bool settingTouchUpdate();
void settingReceiveState(bool inside, bool eqOff, bool limiterOn);
void settingStateUnavailable();

void settingReceiveGenerators(const int values[7]);
void settingGeneratorAck(int id,int value);
void settingGeneratorsUnavailable();

void settingReceiveVu(bool aux,float left,float right);

void settingReceiveSweep(const unsigned long values[4],bool ack);
void settingSweepError();


void settingReceiveSine(const unsigned long v[4],bool ack);
void settingSineError();
void settingSineReadError(const char* reason);
void settingSweepRemoteError();

#endif // SCREEN_SETING_H
