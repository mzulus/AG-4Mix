# Initial power-on and tests

This is prototype guidance, not a fully validated wiring instruction.

1. Power off. Verify PSU 12 V polarity and DC/DC input wiring.
2. With loads disconnected, adjust and measure each of three DC/DC outputs to 5.0 V.
3. Verify common star ground at the main PSU and polarity of 47 µF capacitors.
4. Connect modules only to documented, rated power inputs.
5. Install Arduino DUE v39 firmware and check TFT, touch and joystick.
6. Install [ESP32 #1 DSP firmware V40 M2](../../firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/) **only with matching, legally obtained SigmaStudio exports**.
7. Check 115200-baud UART and I²C 7-bit address 0x3B.
8. Install ESP32 #2 Bluetooth firmware using Arduino IDE 2.3.5 / Espressif Arduino-ESP32 **2.0.17**.
9. Copy exact VU BMP assets to `/GRAFIKA/` on microSD before testing VU.
10. At low volume, test Bluetooth playback, line/microphone channels, mixers, EQ, limiters and presets.

The author confirmed BT 2.04 compiled and played back successfully on 17 December 2026. No independent full-system electrical measurements are claimed.
