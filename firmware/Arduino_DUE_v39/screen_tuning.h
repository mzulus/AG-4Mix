#ifndef SCREEN_TUNING_H
#define SCREEN_TUNING_H

#include <Arduino.h>

void initTuningScreen();
void handleTuningJoystick();
void handleTuningTouchDown(int x, int y);
void handleTuningLine(const String &line);

// Wywolaj, gdy ESP32 potwierdzi, ze nowy program Tune zostal zaladowany do ADAU1452.
void tuningSetLoadedFromESP32();

// Wywolaj, gdy ESP32 potwierdzi, ze program Mikser zostal ponownie zaladowany do ADAU1452.
void tuningSetMixerLoadedFromESP32();

// Status 3-stopniowej procedury ladowania DSP.
void tuningSetLoadAttemptFromESP32(const char* which, uint8_t attempt, uint8_t maxAttempts);
void tuningSetLoadRetryFromESP32(const char* which, uint8_t nextAttempt, uint8_t maxAttempts);
void tuningSetLoadFatalFromESP32(const char* which);

// Stany ReadBack z programu Tuning:
// ReadBack4_2 -> Mic Inside
// ReadBack4   -> Mic Outside
// readbackIsOne = true  oznacza stan 1, czyli brak sygnalu >= -40 dB.
// readbackIsOne = false oznacza stan 0, czyli wykryto sygnal >= -40 dB.
void tuningSetMicInsideReadbackFromESP32(bool readbackIsOne);
void tuningSetMicOutsideReadbackFromESP32(bool readbackIsOne);

// Krotkie komunikaty AutoEQ z ESP32 wyswietlane w lewym panelu ekranu Tuning.
// Funkcja tylko aktualizuje GUI; nie wysyla zadnych komend i nie zmienia logiki strojenia.
void tuningAddAutoEqStatusLine(const char* line);

#endif
