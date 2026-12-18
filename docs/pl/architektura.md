# Architektura i tor sygnału

## Panel DUE

Arduino DUE pracuje z shieldem BuyDisplay, TFT 9″ / LT7683 i dotykiem GT9271. Obsługuje joystick, ekrany miksera, EQ, limitery, VU, generatory i AutoEQ. Sterowanie z DUE trafia do ESP32 #1 przez `Serial2` 115200.

## ESP32 #1 i DSP

ESP32-WROOM #1 steruje ADAU1452 przez I²C (`GPIO21 SDA`, `GPIO22 SCL`, adres `0x3B`), ładuje obrazy programu MIXER/TUNING i obsługuje parametry, stan GUI, ReadBack i AutoEQ. GPIO26 steruje układem wyciszania z BS170.

## ESP32 #2 i Bluetooth

Program Bluetooth v2.04 jest odbiornikiem A2DP i wysyła stereo 16 bit / 44,1 kHz przez I²S do DAC: `GPIO3 MCLK`, `GPIO26 BCLK`, `GPIO25 LRCK`, `GPIO22 DOUT`. Z DAC analogowe L/R prowadzone są przewodem ekranowanym do wejścia CS42448, dalej do toru ADAU1452.

## Tor liniowy / MIC

Tor audio obejmuje wejście mikrofonowe, Bluetooth i LINE analogowe/cyfrowe, korekcję i limitery oraz wyjścia SUMA/AUX/SUB zgodnie z koncepcją DSP. Pełne mapowanie fizycznych pinów CS42448 ↔ ADAU1452 wymaga dokumentacji użytej płytki.

![Schemat sygnału](../../hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png)
