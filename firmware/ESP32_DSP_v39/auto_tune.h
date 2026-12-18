#ifndef AUTO_TUNE_H
#define AUTO_TUNE_H

#include <Arduino.h>

enum AutoTuneState
{
  AUTOTUNE_IDLE = 0,
  AUTOTUNE_WAIT_MIC,
  AUTOTUNE_WAIT_OPERATOR_CONFIRM,
  AUTOTUNE_BACKGROUND_MEASURE,
  AUTOTUNE_NOISE_RAMP_SETTLE,
  AUTOTUNE_NOISE_RAMP_MEASURE,
  AUTOTUNE_BAND_MEASURE,
  AUTOTUNE_BACKGROUND_DONE
};

void autoTuneInit();
void autoTuneStart();
void autoTuneUpdate();

void autoTuneSetTargetCurveFromDue(const char* curveName);
const char* autoTuneGetTargetCurveName();

// Punkt C: wybor niezaleznego trybu strojenia.
// SEPARATE = L -> R -> koniec, LR = oba kanaly razem -> koniec.
void autoTuneSetRunModeFromDue(const char* modeName);
const char* autoTuneGetRunModeName();

// Tryb dokladnosci strojenia z GUI:
// PRECISE = cel FINE 0.80/1.50, COARSE = koniec po 1.30/2.50.
void autoTuneSetAccuracyModeFromDue(const char* modeName);
const char* autoTuneGetAccuracyModeName();

bool autoTuneIsRunning();
bool autoTuneStopForProgramSwitch();

// Punkt B audytu: deterministyczny test Reference Level dla krzywych celu.
bool autoTuneRunReferenceSelfTest();
// Punkt N audytu: test polityki minimalnej liczby probek i limitu 120 s.
bool autoTuneRunPointNSelfTest();
// Punkt O audytu: test warunkow sukcesu i licznika kolejnych pogorszen.
bool autoTuneRunPointOSelfTest();
// Punkt C audytu: test rozdzielenia trybow L->R oraz LR_ONLY.
bool autoTuneRunPointCSelfTest();

void autoTuneAbortNoMic();
void autoTuneRequestStopFromDue();
void autoTuneMicReady(const char* micName);

#endif
