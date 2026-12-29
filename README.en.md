# AG 4Mix — Digital Audio Mixer with AutoTuning

**DIY DSP audio mixer with automatic acoustic tuning (AutoEQ).**

**[🇬🇧 English](README.en.md) | [🇵🇱 Polski](README.md)**

**Mix, shape, measure and tune audio — all from one touchscreen.**

AG 4Mix is a working, independently developed **ADAU1452 / CS42448** audio-mixer prototype. It combines microphone input, **Bluetooth** playback, **analog/digital LINE** input, equalization, dynamic processing and an expressive VU interface. Its standout experimental feature is **AutoTuning (AutoEQ)**: a guided process that measures the response, calculates corrections and verifies EQ against a selected target, reducing the need to manually adjust each band.

![AG 4Mix — upright photograph of the working prototype](hardware/photos/AG4Mix_prototyp_rotated.png)

## Explore its capabilities

| Feature | What makes it interesting |
|---|---|
| 🎚️ **9-inch touchscreen mixer** | Touch and joystick control over sources and audio settings. |
| 🎵 **EQ20 and channel EQ** | 20-band SUM equalization, separate MIC / BT / LINE EQ and response plots. |
| 🎯 **AutoTuning / AutoEQ** | Guided tuning of **16 core bands from 100 Hz to 10 kHz**, plus optional 75 Hz / 13.5 kHz edges; six curves, L/R or L+R, and BEST verification. |
| 🛡️ **MIC / BT / LINE / SUM limiters** | Individual dynamic-processing controls and curve visualization. |
| 📊 **VU meters and test generators** | Channel monitoring, sine waves, frequency sweeps and acoustic experiments. |
| 🔊 **AUX, SUB and MIC Doubler** | Further DSP shaping and routing capabilities. |
| 🔧 **Source projects** | DUE + dual ESP32 firmware, schematics, photos, SigmaStudio projects and original microSD VU artwork. |

**[➡ Discover all AG 4Mix features — illustrated and explained](docs/en/features.md)**

**[🎯 See AutoTuning in detail — how AG 4Mix measures and adjusts EQ](docs/en/autotuning.md)**

### AutoTuning — measure, correct, verify

The user configures a measurement path, selects a target curve and runs tuning. The implementation uses **16 core correction bands (100 Hz–10 kHz)**, optionally adds 75 Hz and 13.5 kHz for FLAT with an external mic, and supports independent L/R and combined L+R operation, and presents progress on the TFT. **Coarse** and **Precise** modes control the algorithm’s tuning process; a **BEST** mechanism keeps track of the best settings found.

AutoEQ **uses test signals**; it is not an inaudible, always-on adaptive correction system during live music. Targets configured in firmware are algorithmic goals, not universal accuracy guarantees.

![AutoEQ SigmaStudio tuning diagram](docs/assets/sigmastudio/tuning_block_diagram_enhanced.png)

### See the interface

![VU screen — enhanced illustration](docs/assets/gui/vu_meter.webp)

![“Seting” signal-generator screen](docs/assets/gui/setting_screen.png)

**[Detailed features](docs/en/features.md)** · **[Inputs, XLR outputs and controls](docs/en/inputs_outputs.md)** · **[AutoTuning explained](docs/en/autotuning.md)** · **[Video showcase — reserved](docs/en/video.md)**

## Who built AG 4Mix?

The human designer developed the concept, built the hardware and performed tests. **ChatGPT (OpenAI)** assisted with software analysis and changes, debugging, wiring documentation and technical writing. [Full contributions and credits](CREDITS.en.md). This is not an officially OpenAI-sponsored project.

> **Project status:** a functioning experimental prototype. ESP32 Bluetooth v2.04 playback has been tested by the builder. This is not a certified commercial product or an independently validated turnkey assembly kit.


---

## Important before compiling ESP32 #1 — six missing `.h` files

**[ADAU1452 controller source · ESP32 V40 M2](firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/)**

**The ADAU1452 control firmware will not compile immediately after downloading the public repository.** Six SigmaStudio-generated headers are deliberately omitted, while both `.dspproj` source projects are included. Generate the `.h` files locally and place them **without renaming, in the same folder as the ESP32 DSP `.ino` file**.

**[➡ Beginner step-by-step guide: SigmaStudio 4.7 → `.h` exports → Arduino IDE](docs/en/sigmastudio_export_step_by_step.md)**

[Polska instrukcja](docs/pl/sigmastudio_export_krok_po_kroku.md) · [Exact six filenames](firmware/ESP32_DSP_v40/READ_ME_FIRST.md)


## Read more

- [Inputs and outputs, XLR connections and channel controls](docs/en/inputs_outputs.md)
- [Demonstration video — reserved space for the recording](docs/en/video.md)

- [AutoTuning / AutoEQ — measurement-driven tuning](docs/en/autotuning.md)

- [Quick start](docs/en/start.md)
- [Architecture and signal paths](docs/en/architecture.md)
- [Power and grounding](docs/en/power.md)
- [Pin map (bilingual)](hardware/wiring/PIN_MAP.md) · [CSV](hardware/wiring/PIN_MAP.csv)
- [Firmware versions](docs/en/firmware.md)
- [SigmaStudio projects and screenshots](docs/en/sigmastudio.md)
- [microSD and VU graphics](docs/en/sd-card.md)
- [Getting started and testing](docs/en/commissioning.md)
- [Build photographs](hardware/photos/construction/)
- [Limitations](docs/en/limitations.md)

## Technology acknowledgments

- **BuyDisplay / EastRising** — [9-inch LT7683 1024×600 TFT module](https://www.buydisplay.com/low-cost-ips-9-inch-lcd-dislay-1024x600-capacitive-touch-lt7683-w-arduino-library).
- **Analog Devices** — [SigmaStudio](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html) and ADAU1452.
- **Arduino** — [Arduino IDE](https://www.arduino.cc/en/software), [Arduino Due](https://docs.arduino.cc/hardware/due/).
- **Espressif Systems** — [ESP32 Arduino core](https://github.com/espressif/arduino-esp32).
- **Phil Schatzmann** — [ESP32-A2DP library](https://github.com/pschatzmann/ESP32-A2DP), used through `BluetoothA2DPSink`.
- **Cirrus Logic** — [CS42448](https://www.cirrus.com/products/cs42448).
- **Texas Instruments** — [PCM5102A](https://www.ti.com/product/PCM5102A) (exact PCB revision to be confirmed).

[Contributors and third-party credits](CREDITS.en.md) · [Licensing and reuse](LICENSING.md)
