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
| **16 core bands + 2 conditional edge bands** | Normal optimization over **100 Hz–10 kHz**, with optional **75 Hz and 13.5 kHz** correction. |
| **6 target curves** | Different listening or sound-reinforcement objectives. |
| **Coarse / Precise** | Basic correction or additional refinement. |
| **L / R / L+R** | Separate-channel or combined-path operation. |
| **BEST / rollback** | Retain and restore the best candidate instead of leaving a worsened result. |
| **TFT graphs and statistics** | BEFORE / AFTER / TARGET curves, error view, AVG and MAX. |
| **microSD results** | Files such as `AE_L.TXT`, `AE_R.TXT`, `AE_LR.TXT`, plus final `AE_LF.TXT` and `AE_RF.TXT`. |

### About accuracy

The **Coarse** firmware criterion is AVG ≤ 1.30 dB and MAX ≤ 2.50 dB. **Precise** additionally aims for AVG ≤ 0.80 dB and MAX ≤ 1.50 dB. These are **algorithmic thresholds, not guaranteed measured results** for every room and system.

## Frequency range: where AutoTuning really operates

The **16 core bands** used for correction and quality scoring are:

**100, 135, 185, 250, 340, 450, 630, 860 Hz, 1.2, 1.6, 2.2, 3, 4, 5.5, 7.4 and 10 kHz.**

Two **edge bands, 75 Hz and 13.5 kHz**, are also measured. They are **actively adjusted only when the external microphone (`MIC_OUTSIDE`) is selected together with the `FLAT` target**. In that case the edges are constrained to **0.5 dB per iteration** and **±3 dB total**. The normal filter-gain bounds are **±12 dB**.

**Reference, AVG, MAX, BEST and final-verification metrics still use the 16 core bands from 100 Hz to 10 kHz**, regardless of edge-band activity.

## How the control logic protects the result

1. **Measured background and gentle start:** the system can try a level **6 dB below** the nominal test-noise target before increasing it. Test-noise levels are bounded, with separate physical gain ceilings.
2. **Signal quality checks:** the algorithm requires a suitable signal-to-noise ratio (minimum **10 dB** in the published code) and enough valid samples before accepting a band measurement.
3. **Outlier rejection:** multiple samples are collected, sorted and trimmed so short excursions do not dominate results.
4. **Spectrum normalization:** **WNORM / ENBW** compensates for differing effective bandwidths when measuring white noise.
5. **Limited correction steps and safe mute:** coefficients are changed in stages, with a controlled mute/unmute sequence around DSP updates.
6. **BEST and rollback:** the best candidate is preserved; after **two meaningful degradations**, the system may restore it and resume with a smaller step. Tiny measurement variation does not trigger a rollback.
7. **Targeted fine tuning:** **Precise** may focus on the **1–3 worst remaining core bands** after the primary target is achieved.
8. **Time and operator control:** limits include **30 correction iterations** and **180 s of active optimization per channel** (excluding initial level setup). The STOP command takes priority; final verification remeasures the result.

### Use the AutoTuning results after returning to the mixer

**The adjustments are not lost when leaving the tuning screen.** DUE stores the correction data on microSD. Open the mixer's **EQ20** screen to retrieve them:

- **M0 L/R** — separately measured left and right correction (`AE_L.TXT` and `AE_R.TXT`);
- **M0 LR** — combined L+R result (`AE_LR.TXT`) applied to both channels.

The resulting EQ can be viewed, adjusted manually and saved to user presets. **The Arduino DUE v39 firmware calls this screen `EQ20` (20 bands per channel); there is no `EQ27` screen in the supplied source.**

![EQ20 panel — enhanced illustration](../assets/gui/eq20.webp)

## Operator feedback

The 9-inch TFT displays test-signal activity, analysis and EQ calculation states, a running event log, and response graphs. The **RESPONSE** graph compares BEFORE / AFTER / TARGET, while the **ERROR** view shows deviation from target. Available result data are tracked per channel.

![TUNING DSP graph in SigmaStudio](../assets/sigmastudio/tuning_block_diagram_enhanced.png)

## What AutoTuning is not

- It is **not** a continuous, inaudible, adaptive EQ running while live music plays.
- It does **not** eliminate the need for an appropriate measurement microphone, proper calibration or suitable loudspeaker placement.
- It does **not** guarantee the stated error targets in every acoustic space.

## Explore the implementation

- [AutoTuning algorithm: `auto_tune.cpp`](../../firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/auto_tune.cpp).
- [Touchscreen controls: `screen_tuning.cpp`](../../firmware/Arduino_DUE_v39/screen_tuning.cpp).
- [SigmaStudio TUNING source project](../../sigmastudio/projects/ADAU1452_Tuning.dspproj).
- [Project limitations](limitations.md).

**AG 4Mix remains an experimental DIY prototype.** Its source code documents the tuning logic, but independent acoustic validation is still required to establish performance.
