# Start here — beginner's guide

AG 4Mix is a DSP audio mixer with three programmable control boards: Arduino DUE (UI), ESP32 #1 (ADAU1452 DSP control / AutoEQ), and ESP32 #2 (Bluetooth A2DP to audio DAC).

See the [power diagram](../../hardware/diagrams/01_ZASILANIE_OBRAZKOWE.png), [control/audio diagram](../../hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png) and [build photographs](../../hardware/photos/construction/).

These are **prototype documents**, not yet a complete pin-by-pin assembly guide. Original VU BMP files and redistribution clearance for SigmaStudio-generated headers are outstanding. Before powering a device, measure each 5 V rail and verify polarity. Never apply 12 V directly to a 5 V input or 5 V to 3.3 V GPIO.

- See also: `sigmastudio.md` — SigmaStudio projects and DSP block screenshots.


## Generating the `.h` files

[**Beginner step-by-step guide to generating the `.h` files**](sigmastudio_export_step_by_step.md)
