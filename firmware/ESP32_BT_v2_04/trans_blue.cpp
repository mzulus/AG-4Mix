#include "trans_blue.h"

namespace {

  BluetoothA2DPSink s_a2dp;

  static constexpr size_t STREAM_BUF_BYTES = 64 * 1024;
  static constexpr size_t TRIG_BYTES       = 1024;

  StreamBufferHandle_t s_stream = nullptr;

  static volatile bool     s_logs       = true;
  static volatile uint16_t s_sr         = 0;
  static volatile uint8_t  s_conn       = 0;
  static volatile uint8_t  s_playing    = 0;
  static volatile uint32_t s_drop_bytes = 0;

  void gap_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
  {
    switch (event) {
      case ESP_BT_GAP_PIN_REQ_EVT: {
        esp_bt_pin_code_t pin_code = {'0','0','0','0'};
        esp_bt_gap_pin_reply(param->pin_req.bda, true, 4, pin_code);
      } break;

      case ESP_BT_GAP_CFM_REQ_EVT:
        esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
        break;

      default:
        break;
    }
  }

  inline void set_scan_mode()
  {
    esp_bt_gap_set_scan_mode(
      ESP_BT_CONNECTABLE,
      ESP_BT_GENERAL_DISCOVERABLE
    );
  }

  void on_conn(esp_a2d_connection_state_t s, void*)
  {
    s_conn = (s == ESP_A2D_CONNECTION_STATE_CONNECTED) ? 1 : 0;
    if (!s_conn) s_playing = 0;
  }

  void on_audio(esp_a2d_audio_state_t st, void*)
  {
    s_playing = (st == ESP_A2D_AUDIO_STATE_STARTED) ? 1 : 0;
  }

  void on_audio_data(const uint8_t* data, uint32_t len)
  {
    if (!data || !len) return;
    if (!s_stream) { s_drop_bytes += len; return; }
    // PCM stereo 16-bit: 4 bajty na ramke. Nie wpuszczamy
    // niepelnej ramki ani czesci pakietu przy przepelnieniu.
    if ((len & 3U) != 0U ||
        xStreamBufferSpacesAvailable(s_stream) < len) {
      s_drop_bytes += len;
      return;
    }
    const size_t written = xStreamBufferSend(s_stream, data, len, 0);
    if (written < len) s_drop_bytes += (len - written);
  }

}

namespace TransBlue {

bool begin(const char* bt_name)
{
  if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_IDLE ||
      esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED)
  {
    esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
  }

  if (!btStarted())
  {
    if (!btStart())
      return false;
  }

  if (!s_stream)
  {
    s_stream = xStreamBufferCreate(STREAM_BUF_BYTES, TRIG_BYTES);
    if (!s_stream)
      return false;
  }

  esp_bt_gap_register_callback(gap_cb);
  esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_VARIABLE, 0, NULL);

  uint8_t iocap = ESP_BT_IO_CAP_NONE;
  esp_bt_gap_set_security_param(
    ESP_BT_SP_IOCAP_MODE,
    &iocap,
    sizeof(uint8_t)
  );

  set_scan_mode();

  s_a2dp.set_stream_reader(on_audio_data, false);
  s_a2dp.set_on_connection_state_changed(on_conn);
  s_a2dp.set_on_audio_state_changed(on_audio);
  s_a2dp.set_auto_reconnect(true);
  s_a2dp.set_volume(100);
  s_a2dp.start(bt_name ? bt_name : "WROOM-A2DP");

  s_sr = s_a2dp.sample_rate();
  return true;
}

void end()
{
  s_a2dp.end(true);

  if (s_stream)
  {
    uint8_t tmp[512];
    while (xStreamBufferReceive(s_stream, tmp, sizeof(tmp), 0) > 0) {}
    vStreamBufferDelete(s_stream);
    s_stream = nullptr;
  }
}

void enable_logs(bool on) { s_logs = on; }

uint16_t sample_rate()  { return s_sr ? s_sr : s_a2dp.sample_rate(); }
bool     is_connected() { return s_conn != 0; }
bool     is_playing()   { return s_playing != 0; }
uint32_t dropped_bytes(){ return s_drop_bytes; }

size_t available_bytes()
{
  if (!s_stream) return 0;
  return xStreamBufferBytesAvailable(s_stream);
}

size_t read(uint8_t* dst, size_t dst_size, uint32_t timeout_ms)
{
  if (!s_stream || !dst || dst_size == 0) return 0;
  return xStreamBufferReceive(
    s_stream,
    dst,
    dst_size,
    pdMS_TO_TICKS(timeout_ms)
  );
}

}
