#pragma once
#include <Arduino.h>
#include "driver/i2s.h"  // Arduino-ESP32 2.0.17 / ESP-IDF 4.4
#include "driver/gpio.h"

namespace TransWroomMaster {
static constexpr int PIN_MCLK = 3;
static constexpr int PIN_BCLK = 26;
static constexpr int PIN_LRCK = 25;
static constexpr int PIN_DOUT = 22;
static constexpr uint32_t SAMPLE_RATE = 44100;
bool init();
bool write(const void* data, size_t bytes);
}
