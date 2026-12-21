# AG 4Mix — features and capabilities
**[🇬🇧 English](features.md) · [🇵🇱 Polski](../pl/funkcje.md) · [← Home](../../README.en.md)**

> **Mix, shape, measure, and tune audio from one touchscreen.** AG 4Mix is an independently developed DSP audio-mixer prototype combining conventional source control with acoustic measurements and programmable signal processing.

![AG 4Mix prototype](../../hardware/photos/AG4Mix_prototyp.png)

## From idea to practical use

Imagine connecting a microphone, playing music from a phone via Bluetooth, and adding a line-level source. Adjust levels and watch the VU meters on the TFT panel. Tailor the sound of individual channels, control peaks with limiters, and — when preparing the system for a room — run **AutoEQ** to measure, calculate, and verify equalization against a chosen target curve.

This describes implemented design functions, **not an independently verified performance specification**. AutoEQ uses audible test signals; it is **not** an inaudible, continuously adaptive correction system operating during a live show.

## 1. Sources and mixing

| Feature | What it offers |
|---|---|
| **MIC** | One microphone path with gain and level controls. |
| **Bluetooth A2DP** | Stereo playback from compatible sources using a dedicated ESP32-WROOM and DAC. |
| **LINE AN / DI** | Selection between analog and digital line sources, with separate remembered gain settings. |
| **MAIN / SUM** | Main mix with level, equalization and limiting controls. |
| **AUX and SUB** | Auxiliary output and sub-bass functions included in the DSP design. |

The author's on-device Bluetooth playback test succeeded. The receiver uses **Bluetooth Classic A2DP**, not Bluetooth LE Audio.

## 2. Sound shaping

- **EQ20:** 20-band equalization used in the SUM and AUX sections.
- **MIC EQ6:** a dedicated six-band microphone equalizer.
- **Separate BT and LINE EQ screens:** five-band EQ sections, including PEQ4 parametric processing.
- **Visual response curves:** see the calculated response as controls are adjusted.
- **Sub Bass:** frequency adjustment **40–160 Hz** and level **±12 dB**.
- **MIC Doubler:** an adjustable effect in the microphone signal path.

The GUI is not a mock-up: commands are sent to the ESP32 that controls the ADAU1452 DSP.

## 3. AutoTuning / AutoEQ — automatic tuning in practice

**AutoTuning** describes the operator-guided measurement and tuning workflow; **AutoEQ** is the algorithm's name in the ESP32 firmware. Both refer to the same feature. Instead of relying entirely on manual frequency adjustments, the system can run a measurement-and-correction procedure implemented in ESP32 #1 firmware and a dedicated SigmaStudio **TUNING** project.

**[➡ AutoTuning explained: 100 Hz–10 kHz, L/R and L+R, BEFORE/AFTER, BEST and EQ20 results](autotuning.md)**

**[➡ Input/output interfaces, XLR wiring and detailed controls](inputs_outputs.md)**

**[Demonstration video — reserved showcase](video.md)**

**Six selectable target curves:**

| Target | Intended character |
|---|---|
| **Flat** | An even response reference. |
| **House / Home** | Home-listening-oriented response. |
| **Harman** | An alternative target profile. |
| **Speech** | A profile tailored toward speech applications. |
| **Live PA** | A profile for public-address-style use. |
| **Live PA Deep** | A low-frequency variation of Live PA. |

The implementation contains:

- **16 core correction bands across 100 Hz–10 kHz** with conditional **75 Hz / 13.5 kHz** edge adjustment;
- separate **L/R** tuning and an **L+R** mode;
- distinct measurement, calculation and verification stages;
- progress, status messages and correction-result visualization on the TFT;
- **Coarse** and **Precise** accuracy modes;
- safeguards that track and can restore the best correction state (**BEST**).

Algorithmic error targets are **control goals, not guaranteed measured results**. Accurate use requires a correctly configured measurement path, and the tuning process involves test signals.

![SigmaStudio TUNING project](../assets/sigmastudio/tuning_block_diagram_enhanced.png)

## 4. Dynamic control and meters

Dedicated limiter screens for **MIC, Bluetooth, LINE and SUM** allow dynamic processing parameters to be adjusted while viewing the relevant levels and response display.

The VU interface uses original artwork stored on the Arduino DUE shield's microSD card. Channel and mix-level information can be monitored on screen; the meters are not presented as calibrated laboratory instruments.

![Original VU screen artwork from microSD](../assets/gui/vu_bg_from_sd_preview.png)

## 5. Test generators and the “Seting” screen

The settings GUI provides control over a **sine generator**, a **frequency sweep**, and selected test-signal generators. Available parameters include frequency, level, and phase (depending on generator), alongside a displayed plot.

![AG 4Mix “Seting” GUI](../assets/gui/setting_screen.png)

## 6. Designed to be explored

- **9-inch 1024 × 600 touchscreen** and **joystick** for GUI navigation.
- **microSD** used for VU artwork, presets and selected AutoEQ data.
- **Three cooperating controllers:** Arduino DUE for UI; ESP32 #1 for DSP control and AutoEQ; ESP32 #2 for A2DP audio.
- **Two SigmaStudio source projects** so readers can study the DSP signal graphs.

## AG 4Mix screens

The images below have been graphically enhanced for readability; details and values are illustrative.

![VU screen – LINE view](../assets/gui/vu_line.webp)

![LINE limiter – view 1](../assets/gui/limiter_1.webp)

![LINE parametric EQ](../assets/gui/eq_line.webp)

![Mixer screen](../assets/gui/mixer.webp)

![Microphone EQ](../assets/gui/eq_mic.webp)

![EQ20](../assets/gui/eq20.webp)

![AutoEQ response](../assets/gui/autoeq_response.webp)

![AutoEQ error](../assets/gui/autoeq_error.webp)

![LINE limiter – view 2](../assets/gui/limiter_2.webp)

![VU screen](../assets/gui/vu_meter.webp)

## Where to go next

- [Signal-path diagram](../../hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png)
- [Build photos](../../hardware/photos/construction/)
- [Architecture](architecture.md) and [pin map](../../hardware/wiring/PIN_MAP.md)
- [SigmaStudio projects](../../sigmastudio/projects/)
- [Step-by-step guide to the six required `.h` exports](sigmastudio_export_step_by_step.md)

### Current status

AG 4Mix is a **working prototype, not a finished commercial product**. Bluetooth v2.04 was successfully compiled and playback-tested by its builder. Independent end-to-end DSP measurements and a complete third-party reproducible build have not been published. [Known limitations](limitations.md).

**[Credits and contributions](../../CREDITS.en.md)** · **[Licensing](../../LICENSING.md)**
