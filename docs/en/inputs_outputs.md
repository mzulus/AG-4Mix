# AG 4Mix — inputs, outputs and adjustable parameters

**[🇬🇧 English](inputs_outputs.md) · [🇵🇱 Polski](../pl/wejscia_wyjscia.md) · [Features](features.md) · [Home](../../README.en.md)**

AG 4Mix has **three main source strips**: microphone, Bluetooth and LINE. LINE offers **analog (AN)** and **digital (DI)** source selection; these are **alternative sources feeding one LINE strip**, not two independently mixed strips. The ADAU1452 handles the resulting mix and DSP processing.

## Inputs — three main source strips

| Strip | Channels | Interface | User controls |
|---|---|---|---|
| **MIC** | 1 mono | **XLR microphone input**, with balanced/unbalanced configuration options in the GUI. | Gain **−20 to +40 dB**, fader, ON/OFF, **EQ6**, limiter and adjustable **MIC Doubler**. |
| **Bluetooth** | 1 stereo (L/R) | Wireless **A2DP**, dedicated ESP32 → I²S → PCM5102 DAC → CS42448 analog inputs. **Not XLR.** | Gain **−20 to +30 dB**, fader, ON/OFF, **PEQ4**, limiter and metering. |
| **LINE** | 1 stereo (L/R) | Switchable **AN** analog line / **DI** digital source; the analog signal connections in the build are **XLR**. | AN/DI source choice, separately remembered input gain **−20 to +30 dB**, fader **−40 to +12 dB**, ON/OFF, **PEQ4**, limiter. |

These are **three logical mixing strips**, not a count of physical connectors. MIC is mono; BT and LINE carry stereo audio.

![Mixer controls for MIC, BT and LINE](../../hardware/photos/construction/02_montaz_AG4Mix.jpg)

## Outputs and output-processing sections

| Section | Purpose | Adjustable parameters |
|---|---|---|
| **MAIN / SUM** | Main stereo **L and R** outputs, marked as **XLR** in the DSP diagram. | Master level, ON/OFF / MUTE, separate **20-band L/R EQ**, PRE/POST, SUM limiter, VU monitoring. |
| **AUX** | Additional output path, described as **AUX XLR** in the build notes. | Fader **−40 to +12 dB**, ON/OFF, PRE/POST and AUX EQ settings. |
| **SUB BASS** | Low-frequency signal processing and SUB output path marked XLR in the SigmaStudio diagram. | Adjustable crossover frequency **40–160 Hz** and level **−12 to +12 dB**. |

The firmware and diagrams establish **three input strips** and **three output sections**. They do **not** independently establish a final physical XLR socket count across all left/right connectors; a dedicated rear-panel connector photograph is still needed. The XLR designation concerns **analog audio wiring**, not Bluetooth or internal I²S.

## Equalizers

- **MIC EQ6:** six microphone EQ bands, reset and M1/M2 memories.
- **BT/LINE PEQ4:** four parametric EQ points; adjustable **frequency, ±12 dB gain and Q**, SD-based presets.
- **SUM EQ20:** **20 bands on the left and 20 on the right** across **50 Hz to 18.5 kHz**, **±12 dB**, L/R link, reset and M1–M4 memories.
- **AutoTuning results in EQ20:** after tuning, load **M0 L/R** for independent channel results or **M0 LR** for the combined L+R result, and inspect/edit the settings on the mixer equalizer.

**Firmware naming note:** published v39 sources call this screen **EQ20** (`screen_eq20.cpp`); the name **EQ27** is absent from that source tree. We use the verified firmware label while documenting the requested AutoTuning-to-EQ workflow.

![SUM EQ20 L/R screen](../../hardware/photos/construction/04_montaz_AG4Mix.jpg)

![Parametric EQ curve](../../hardware/photos/construction/01_montaz_AG4Mix.jpg)

## Four dedicated limiter sections

**MIC, BT, LINE and SUM** each have a separate limiter configuration screen. Eight editable parameters are exposed:

**Threshold, Ratio, Expander, Knee, Input Gain, Attack, Hold and Release.**

The GUI includes dynamic-response graphics, status indicators and preset handling.

![Limiter GUI](../../hardware/photos/construction/07_montaz_AG4Mix.jpg)

## VU and test tools

The 9-inch TFT provides source metering, SUM VU, EQ and limiter screens, along with **touch and joystick** navigation. The Setting screen includes **sine, sweep and noise** test generators.

![VU screen](../../hardware/photos/construction/10_montaz_AG4Mix.jpg)

![Correctly oriented view of the complete mixer](../../hardware/photos/AG4Mix_prototyp_rotated.png)

![Layered hardware construction](../../hardware/photos/modules/AG4MIX_DEVICE_SIDE.png)

**[AutoTuning explained](autotuning.md)** · **[Audio architecture](../../hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png)** · **[Pin map](../../hardware/wiring/PIN_MAP.md)**
