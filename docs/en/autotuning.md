# AutoTuning in AG 4Mix — automatic audio-system tuning

**[🇬🇧 English](autotuning.md) · [🇵🇱 Polski](../pl/autotuning.md) · [Mixer features](features.md) · [Home](../../README.en.md)**

## Tune toward a target curve instead of adjusting every EQ band manually

**AutoTuning** is AG 4Mix's guided measurement and equalization procedure. Within the firmware, the algorithm is called **AutoEQ**; the name **AutoTuning** refers to the overall process initiated from the touchscreen. These are two descriptions of **one feature**, not separate subsystems.

The user selects a target and operating mode. An ESP32 controlling the ADAU1452 measures, calculates corrections, verifies results, and records the session. This is an experimental prototype feature — not a promise that any room can be perfected automatically.

## What happens when you press “Tune”?

1. **Prepare:** load the DSP TUNING program, establish a microphone measurement path and confirm readiness.
2. **Choose a target:** Flat, House / Home, Harman, Speech, Live PA, or Live PA Deep.
3. **Choose accuracy:** **Coarse** or **Precise**.
4. **Choose channels:** separate **L → R** operation or combined **L+R**.
5. **Measure:** assess background conditions and test-signal levels, then analyze frequency bands.
6. **Correct:** calculate and apply EQ adjustments, iterating and comparing results.
7. **Verify and save:** display **BEFORE / AFTER / TARGET**, AVG and MAX error statistics, protect the best result (**BEST**), and save selected results to microSD.

The user can interrupt the routine using **STOP**.

## Technical highlights

| Feature | Purpose |
|---|---|
| **18 AutoEQ correction bands** | Multi-band tuning based on measured response. |
| **6 target curves** | Different listening or sound-reinforcement objectives. |
| **Coarse / Precise** | Basic correction or additional refinement. |
| **L / R / L+R** | Separate-channel or combined-path operation. |
| **BEST / rollback** | Retain and restore the best candidate instead of leaving a worsened result. |
| **TFT graphs and statistics** | BEFORE / AFTER / TARGET curves, error view, AVG and MAX. |
| **microSD results** | Files such as `AE_L.TXT`, `AE_R.TXT`, `AE_LR.TXT`, plus final `AE_LF.TXT` and `AE_RF.TXT`. |

### About accuracy

The **Coarse** firmware criterion is AVG ≤ 1.30 dB and MAX ≤ 2.50 dB. **Precise** additionally aims for AVG ≤ 0.80 dB and MAX ≤ 1.50 dB. These are **algorithmic thresholds, not guaranteed measured results** for every room and system.

## Operator feedback

The 9-inch TFT displays test-signal activity, analysis and EQ calculation states, a running event log, and response graphs. The **RESPONSE** graph compares BEFORE / AFTER / TARGET, while the **ERROR** view shows deviation from target. Available result data are tracked per channel.

![TUNING DSP graph in SigmaStudio](../assets/sigmastudio/tuning_block_diagram_enhanced.png)

## What AutoTuning is not

- It is **not** a continuous, inaudible, adaptive EQ running while live music plays.
- It does **not** eliminate the need for an appropriate measurement microphone, proper calibration or suitable loudspeaker placement.
- It does **not** guarantee the stated error targets in every acoustic space.

## Explore the implementation

- [AutoTuning algorithm: `auto_tune.cpp`](../../firmware/ESP32_DSP_v39/auto_tune.cpp).
- [Touchscreen controls: `screen_tuning.cpp`](../../firmware/Arduino_DUE_v39/screen_tuning.cpp).
- [SigmaStudio TUNING source project](../../sigmastudio/projects/ADAU1452_Tuning.dspproj).
- [Project limitations](limitations.md).

**AG 4Mix remains an experimental DIY prototype.** Its source code documents the tuning logic, but independent acoustic validation is still required to establish performance.
