# System architecture

**Arduino DUE** with BuyDisplay shield and 9″ LT7683 TFT / GT9271 touch manages the GUI, VU meters, presets, EQ, limiters and joystick. It communicates with **ESP32 #1** over `Serial2` at 115200 baud.

**ESP32 #1** controls and loads the ADAU1452 over I²C (`GPIO21 SDA`, `GPIO22 SCL`, 7-bit address `0x3B`), manages AutoEQ and controls amplifier MUTE via GPIO26 and BS170.

**ESP32 #2** provides Bluetooth A2DP sink and 44.1 kHz / 16-bit stereo I²S to PCM5102: MCLK GPIO3, BCLK GPIO26, LRCK GPIO25, DOUT GPIO22. Its analog output is routed with shielded wiring to CS42448 analog inputs and onward to ADAU1452 DSP.

The precise codec–DSP TDM pinout and internal shield wiring are not established by the available sources.

![Signal flow](../../hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png)
