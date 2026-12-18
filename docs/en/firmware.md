# Firmware and build environments

| Board | Folder | Status |
|---|---|---|
| Arduino DUE | [`firmware/Arduino_DUE_v39/`](../../firmware/Arduino_DUE_v39/) | v39 sources; no independent full compile here |
| ESP32 #1 DSP | [`firmware/ESP32_DSP_v39/`](../../firmware/ESP32_DSP_v39/) | v39 sources; missing six excluded SigmaStudio exports; not buildable as distributed |
| ESP32 #2 Bluetooth | [`firmware/ESP32_BT_v2_04/`](../../firmware/ESP32_BT_v2_04/) | Compiled and playback-tested by the builder |

**Tested Bluetooth environment:** Arduino IDE **2.3.5**, **esp32 by Espressif Systems 2.0.17**, **ESP32 Dev Module**, 4 MB flash, PSRAM disabled. The code uses legacy `driver/i2s.h`; do not upgrade the ESP32 core merely to use the newer `driver/i2s_std.h`.

**BT pins:** GPIO3 MCLK, GPIO26 BCLK, GPIO25 LRCK, GPIO22 DOUT. DSP headroom −15 dB. The author's compilation reported **1,113,977 B flash (84% of app partition)** and **44,336 B static RAM (13%)**; on-device Bluetooth playback worked properly on 17 Dec 2026. Other board/library builds and a measured audio validation were not performed for this release.

Dependencies include Arduino SAM core, `SPI`, `SD`, `Wire`, vendor BuyDisplay `LCD.h`, Arduino ESP32 core, and [Phil Schatzmann’s ESP32-A2DP](https://github.com/pschatzmann/ESP32-A2DP) (`BluetoothA2DPSink`; exact installed library version not captured). The public ESP32 #1 sketch also needs version-matched SigmaStudio exports not distributed here.

## SigmaStudio source projects

The public repository includes:

- `sigmastudio/projects/ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`
- `sigmastudio/projects/ADAU1452_Tuning.dspproj`

These files allow an interested user to inspect the DSP design and regenerate the required exports locally.


## Generating the `.h` files

[**Beginner step-by-step guide to generating the `.h` files**](sigmastudio_export_step_by_step.md)
