#pragma once
#include <Arduino.h>
#include <BluetoothA2DPSink.h>
#include "freertos/stream_buffer.h"

extern "C" {
  #include "esp_bt.h"
  #include "esp_bt_main.h"
  #include "esp_bt_device.h"
  #include "esp_gap_bt_api.h"
}

namespace TransBlue {

bool begin(const char* bt_name);
void end();
void enable_logs(bool on);

uint16_t sample_rate();
bool is_connected();
bool is_playing();
uint32_t dropped_bytes();

size_t available_bytes();
size_t read(uint8_t* dst, size_t dst_size, uint32_t timeout_ms);

}
