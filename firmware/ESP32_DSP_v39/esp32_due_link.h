#pragma once
#include <Arduino.h>

void esp32DueLinkBegin();
void esp32DueLinkUpdate();
void esp32DueLinkSendReady();
void esp32DueLinkSendSignalMic(bool active);
void esp32DueLinkSendSignalBt(bool active);
void esp32DueLinkSendSignalLine(bool active);
void esp32DueLinkSendTuningMicInsideReadback(bool readbackIsOne);
void esp32DueLinkSendTuningMicOutsideReadback(bool readbackIsOne);
void esp32DueLinkSendTuneLoaded();
void esp32DueLinkSendMixerLoaded();
void esp32DueLinkSendLoadAttempt(const char* which, uint8_t attempt, uint8_t maxAttempts);
void esp32DueLinkSendLoadRetry(const char* which, uint8_t nextAttempt, uint8_t maxAttempts);
void esp32DueLinkSendLoadError(const char* which);
void esp32DueLinkSendAutoEqStatus(const char* payload);

// Punkt F audytu: test ochrony mapy z Serial Monitora (komenda FTEST).
void esp32DueLinkRunModeGuardSelfTest();

// Punkt K audytu: test scislej walidacji parsera PEQ4 (komenda KTEST).
void esp32DueLinkRunPeqParserSelfTest();

void esp32DueLinkCaptureBtLimiterDefaults();

void esp32DueLinkCaptureLineLimiterDefaults();

void esp32DueLinkCaptureMicLimiterDefaults();

void esp32DueLinkCaptureSumLimiterDefaults();
