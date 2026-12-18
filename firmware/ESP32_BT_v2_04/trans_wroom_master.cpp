#include "trans_wroom_master.h"

namespace TransWroomMaster {
static bool ready = false;

bool init() {
  i2s_config_t cfg = {};
  cfg.mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX);
  cfg.sample_rate = SAMPLE_RATE;
  cfg.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;
  cfg.channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT;
  cfg.communication_format = I2S_COMM_FORMAT_STAND_I2S;
  cfg.intr_alloc_flags = ESP_INTR_FLAG_LEVEL1;
  cfg.dma_buf_count = 8;
  cfg.dma_buf_len = 256;
  cfg.use_apll = true;
  cfg.tx_desc_auto_clear = true;
  cfg.fixed_mclk = 0;

  if (i2s_driver_install(I2S_NUM_0, &cfg, 0, nullptr) != ESP_OK) return false;
  i2s_pin_config_t pins = {};
  pins.mck_io_num = PIN_MCLK;
  pins.bck_io_num = PIN_BCLK;
  pins.ws_io_num = PIN_LRCK;
  pins.data_out_num = PIN_DOUT;
  pins.data_in_num = I2S_PIN_NO_CHANGE;
  if (i2s_set_pin(I2S_NUM_0, &pins) != ESP_OK) {
    i2s_driver_uninstall(I2S_NUM_0);
    return false;
  }
  if (i2s_zero_dma_buffer(I2S_NUM_0) != ESP_OK) {
    i2s_driver_uninstall(I2S_NUM_0);
    return false;
  }
  gpio_set_drive_capability((gpio_num_t)PIN_MCLK, GPIO_DRIVE_CAP_3);
  gpio_set_drive_capability((gpio_num_t)PIN_BCLK, GPIO_DRIVE_CAP_3);
  gpio_set_drive_capability((gpio_num_t)PIN_LRCK, GPIO_DRIVE_CAP_3);
  gpio_set_drive_capability((gpio_num_t)PIN_DOUT, GPIO_DRIVE_CAP_3);
  ready = true;
  return true;
}

bool write(const void* data, size_t bytes) {
  if (!ready || !data || (bytes % 4) != 0) return false;
  size_t written = 0;
  const esp_err_t err = i2s_write(I2S_NUM_0, data, bytes, &written, portMAX_DELAY);
  return err == ESP_OK && written == bytes;
}
}
