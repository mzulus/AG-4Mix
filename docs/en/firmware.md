# Firmware and build environments

| Board | Folder | Status |
|---|---|---|
| Arduino DUE | [`firmware/Arduino_DUE_v39/`](../../firmware/Arduino_DUE_v39/) | v39 sources; no independent full compile here |
| ESP32 #1 / ADAU1452 | [ESP32 V40 M2](../../firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/) | Arduino-ESP32 2.0.17. Building the sketch requires six matching SigmaStudio headers. |
| ESP32 #2 Bluetooth | [`firmware/ESP32_BT_v2_04/`](../../firmware/ESP32_BT_v2_04/) | Compiled and playback-tested by the builder |

## ESP32 #1 · V40 M2

Add the six headers and open the [ADAU1452 controller sketch](../../firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/ADAU1452_ESP32_40_poprawki_02.ino). Switching the BT, LINE or SUM limiter or the SUM EQ20 keeps the pre-gain constant. With EQ20 flat, switching it in and out should maintain the same output level. EQ boosts and active gain reduction still affect the signal.

The controller sets `Gain1_14` to 1 and verifies it each time the mixer program loads. The builder confirmed matching SUM levels on the prototype with a 1 kHz tone, flat EQ20 and all limiters off.

### ESP32 #1 serial monitor

Use 115200 baud and press Enter after each command.

| Command | Action |
|---|---|
| `MONITOR 0` | Default after reset. Stops extra measurements and routine logging. Error reporting, controls, VU and CLIP indicators stay active. |
| `MONITOR 1` | Enables diagnostics. Switching a BT, LINE or SUM limiter starts a 30-second trace of BT, LINE, SUM and AUX levels. |
| `MONITOR` | Shows the current mode and trace status. |
| `H` | Lists available commands. |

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
