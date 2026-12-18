# SigmaStudio — projects and exports

The `sigmastudio/projects/` folder contains the two SigmaStudio projects provided by the author:

- `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`
- `ADAU1452_Tuning.dspproj`

## Purpose

- **Mixer** — the main AG 4Mix DSP project.
- **Tuning** — the measurement / tuning project used for AutoEQ and related tests.

## Reference screenshots

### GUI “Seting” screen
![Seting screen](../assets/gui/setting_screen.png)

### SigmaStudio — Tuning
![Tuning block diagram](../assets/sigmastudio/tuning_block_diagram_enhanced.png)

### SigmaStudio — Mixer
![Mixer block diagram](../assets/sigmastudio/mixer_block_diagram_enhanced.png)

## Why the generated `.h` exports are not included

This public repository **does not include the six SigmaStudio-generated exported header files**, because those generated files contain redistribution restrictions.

Instead, the `.dspproj` project files are included so that a user can:

1. open the project in SigmaStudio,
2. inspect the full DSP block diagram,
3. generate the required exported `.h` files locally.

## VU artwork from microSD

The original VU BMP files are now in [`sdcard/GRAFIKA/`](../../sdcard/GRAFIKA/). See [`sd-card.md`](sd-card.md).
