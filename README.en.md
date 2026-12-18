# AG 4Mix — DSP Audio Mixer

**[🇵🇱 Polski](README.md) | [🇬🇧 English](README.en.md)**

![AG 4Mix prototype](hardware/photos/AG4Mix_prototyp.png)

AG 4Mix is an independently developed modular audio mixer based on the **ADAU1452 DSP** and **CS42448 audio codec**. It combines an **Arduino DUE**, a **9-inch BuyDisplay touchscreen**, a joystick, Bluetooth audio, analog/digital line input, and digital audio processing features including EQ, limiters, VU meters, signal generators and **AutoEQ**.

The project was developed collaboratively by its **human hardware designer and builder** and **ChatGPT (OpenAI)**. The human project author designed, assembled and tested the hardware. ChatGPT provided assistance with software analysis and changes, troubleshooting, diagrams and documentation. Read the [detailed contributions](CREDITS.en.md). The reference to ChatGPT does not imply official involvement or endorsement by OpenAI.

> **Status, 18 December 2026:** prototype documentation. ESP32 Bluetooth v2.04 has compiled and passed basic playback tests on the author's hardware. The repository is not a complete pin-by-pin build kit: all five original VU BMP assets from microSD are included and format-verified. The SigmaStudio `.dspproj` source projects are included, while the six generated `.h` export files are intentionally left out of the public package. [Known limitations](docs/en/limitations.md).


## Important before compiling ESP32 #1 — six missing `.h` files

**The ADAU1452 control firmware will not compile immediately after downloading the public repository.** Six SigmaStudio-generated headers are deliberately omitted, while both `.dspproj` source projects are included. Generate the `.h` files locally and place them **without renaming, in the same folder as the ESP32 DSP `.ino` file**.

**[➡ Beginner step-by-step guide: SigmaStudio 4.7 → `.h` exports → Arduino IDE](docs/en/sigmastudio_export_step_by_step.md)**

[Polska instrukcja](docs/pl/sigmastudio_export_krok_po_kroku.md) · [Exact six filenames](firmware/ESP32_DSP_v39/READ_ME_FIRST.md)

## Diagrams

![AG 4Mix power system](hardware/diagrams/01_ZASILANIE_OBRAZKOWE.png)

![Control and audio paths](hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png)

## Hardware overview

| Module | Role |
|---|---|
| **Arduino DUE + BuyDisplay 9″ TFT + shield + joystick** | User interface and control |
| **ESP32-WROOM #1** | ADAU1452 DSP loader, communication with DUE, AutoEQ and parameter control |
| **ESP32-WROOM #2** | Bluetooth A2DP sink, I²S audio to PCM5102 DAC |
| **PCM5102 + CS42448** | Bluetooth I²S-to-analog conversion and codec input |
| **ADAU1452** | Mixing, routing, equalization, limiting and AutoEQ |

A single **12 V DC supply** feeds **three independent 12→5 V DC/DC converters**. All grounds return to a single PSU ground point (star ground). This revision has no Raspberry Pi or cartridge fuses. Modules have ferrite beads and 47 µF / 100 nF supply capacitors.

### Original SD card VU artwork

![AG 4Mix VU background](docs/assets/gui/vu_bg_from_sd_preview.png)

The five unmodified VU BMP files are in [`sdcard/GRAFIKA/`](sdcard/GRAFIKA/).

## Read more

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
