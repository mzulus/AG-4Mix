#pragma once

void default_download_TUNING_IC_1();

#include <stdint.h>

// Adresy z eksportu Tuning; oddzielone od makr eksportu Mixer.
extern const uint16_t PARAM_TUNING_MUTE_L;
extern const uint16_t PARAM_TUNING_MUTE_R;
extern const uint16_t PARAM_TUNING_MIC_MUX_VOL0;
extern const uint16_t PARAM_TUNING_MIC_MUX_SLEW;
extern const uint16_t PARAM_TUNING_GATE_MUX_VOL0;
extern const uint16_t PARAM_TUNING_GATE_MUX_SLEW;
extern const uint16_t RB_TUNING_MIC_OUTSIDE_ADDR;
extern const uint16_t RB_TUNING_MIC_INSIDE_ADDR;
extern const uint16_t PARAM_TUNING_START_MUX_VOL0;
extern const uint16_t PARAM_TUNING_START_MUX_SLEW;
