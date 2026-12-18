#ifndef SCREEN_MIKSER_H
#define SCREEN_MIKSER_H

#include <Arduino.h>

void mixerReceiveLineSource(bool digital, bool ack, float db);
void mixerReceiveLineGain(bool digital,float db);
bool mixerGetLineGainSource(bool &digital);
// Ostatnie potwierdzone zrodlo, takze w trakcie oczekiwania na ACK.
bool mixerGetLineSourceConfirmed(bool &digital);
void mixerToggleLineSource();
void mixerServiceLineSource();
void mixerLineSourceUnavailable();
void drawMixerScreen();    // rysuje tło, ramki i pionowe przyciski
void updateMixerScreen();  // odświeżanie dynamicznych elementów
void handleMixerScreen();  // joystick + kliknięcia EQ/SPE/TUN
void mixerResetToStartupDefaults(bool redraw);
void handleMixerTouchDown(uint16_t x, uint16_t y);

void mixerSetMasterDb(float db, bool redraw);
float mixerGetMasterDb();

void mixerSetMicGainDb(float db, bool redraw);
void mixerSetMicFaderDb(float db, bool redraw);

void mixerSetBluetoothDb(float db, bool redraw);
float mixerGetBluetoothDb();
void mixerSetBluetoothFaderDb(float db, bool redraw);

void mixerSetLineGainDb(float db, bool redraw);
void mixerSetLineFaderDb(float db, bool redraw);

void mixerSetAuxFaderDb(float db, bool redraw);
float mixerGetAuxFaderDb();
bool mixerGetSumSwitchOn();

// to już działało wcześniej — przywracamy deklaracje
void mixerSetMicSignalState(bool isOne, bool redraw);
void mixerSetBluetoothSignalState(bool isOne, bool redraw);
void mixerSetLineSignalState(bool isOne, bool redraw);

// nowe — Clip z ESP32
void mixerSetMicClipFromEsp32(bool active);
void mixerSetBluetoothClipFromEsp32(bool active);
void mixerSetLineClipFromEsp32(bool active);

// dane VU SUMY przychodzące z ESP32
void mixerSetSumVuFromEsp32(float left01, float right01);
// Odczyt poziomow L/R wyswietlanych w GUI Mixer (po wygladzeniu).
void mixerGetSumVuLevels(float &left01, float &right01);
void mixerSetSumLimiterVuFromEsp32(float value01);
void mixerSetMicVuFromEsp32(float left01, float right01);
void mixerSetAuxVuFromEsp32(float left01, float right01);
void mixerSetBluetoothVuFromEsp32(float left01, float right01);
void mixerSetLineVuFromEsp32(float left01, float right01);

void mixerSetMicSwitchState(bool on, bool redraw);
void mixerSetBluetoothSwitchState(bool on, bool redraw);
void mixerSetLineSwitchState(bool on, bool redraw);
void mixerSetAuxSwitchState(bool on, bool redraw);
void mixerSetSumSwitchState(bool on, bool redraw);

void mixerSetMicLimiterState(bool on, bool redraw);
void mixerSetBluetoothLimiterState(bool on, bool redraw);
void mixerSetLineLimiterState(bool on, bool redraw);
void mixerSetSumLimiterState(bool on, bool redraw);
void mixerSetMicDoublerState(bool on, bool redraw);
void mixerSetMicDoublerStrengthDb(float db, bool redraw);

bool mixerMicDoublerEditActive();
bool mixerTouchIsMicDoublerBar(uint16_t x, uint16_t y);
void handleMixerMicDoublerTouchDown(uint16_t x, uint16_t y);
void handleMixerMicDoublerTouchDrag(uint16_t x, uint16_t y);
void mixerSetAuxEq20PrePostState(bool post, bool redraw);
void mixerSetSumEq20PrePostState(bool post, bool redraw);

// Dotyk GT9271 - ekran Mikser
void handleMixerTouchDown(uint16_t x, uint16_t y);

bool mixerTouchIsSubBassHz(uint16_t x, uint16_t y);
bool mixerTouchIsSubBassDb(uint16_t x, uint16_t y);
bool mixerTouchIsMicGain(uint16_t x, uint16_t y);
bool mixerTouchIsBluetoothGain(uint16_t x, uint16_t y);
bool mixerTouchIsLineGain(uint16_t x, uint16_t y);
bool mixerTouchIsMicFader(uint16_t x, uint16_t y);
bool mixerTouchIsBluetoothFader(uint16_t x, uint16_t y);
bool mixerTouchIsLineFader(uint16_t x, uint16_t y);
bool mixerTouchIsAuxFader(uint16_t x, uint16_t y);
bool mixerTouchIsSumFader(uint16_t x, uint16_t y);

void handleMixerSubBassHzTouchDrag(uint16_t x, uint16_t y);
void handleMixerSubBassDbTouchDrag(uint16_t x, uint16_t y);
void handleMixerMicGainTouchDrag(uint16_t x, uint16_t y);
void handleMixerBluetoothGainTouchDrag(uint16_t x, uint16_t y);
void handleMixerLineGainTouchDrag(uint16_t x, uint16_t y);
void handleMixerMicFaderTouchDrag(uint16_t x, uint16_t y);
void handleMixerBluetoothFaderTouchDrag(uint16_t x, uint16_t y);
void handleMixerLineFaderTouchDrag(uint16_t x, uint16_t y);
void handleMixerAuxFaderTouchDrag(uint16_t x, uint16_t y);
void handleMixerSumFaderTouchDrag(uint16_t x, uint16_t y);

// Punkt I: synchronizacja Sub Bass z ESP32 bez odsyłania komendy do DSP.
void mixerSetSubBassFromEsp32(float freqHz, float db, bool redraw);

void mixerMultiTouchReset(bool waitForRelease);
bool mixerMultiTouchUpdate(); // returns whether fingers remain on the screen

float mixerGetMicGainDb();
#endif // SCREEN_MIKSER_H
float mixerGetBluetoothFaderDb();
bool mixerGetBluetoothLimiterOn();

float mixerGetLineFaderDb();
bool mixerGetLineLimiterOn();
float mixerGetLineGainDb();
bool mixerGetMicClipActive();
bool mixerGetBluetoothClipActive();
bool mixerGetLineClipActive();
bool mixerGetLineSwitchOn();

float mixerGetMicFaderDb();
bool mixerGetMicLimiterOn();

bool mixerGetSumLimiterOn();
bool mixerGetSumEq20On();
