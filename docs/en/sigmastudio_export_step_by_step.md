# AG 4Mix — regenerating the missing SigmaStudio `.h` files (Windows)

**Read this before compiling the ADAU1452 control firmware.** This guide applies to **ESP32 #1 (DSP control)**, not **ESP32 #2 (Bluetooth audio)**.

## Why is this necessary?

The public AG 4Mix repository deliberately omits **six SigmaStudio-generated `.h` headers**, as the original exports contain redistribution restrictions. These files include the DSP program download data, register definitions and parameter addresses.

**Without the six headers, `ADAU1452_ESP32_40_poprawki_02.ino` cannot be compiled.** The repository is not corrupted.

The original **`.dspproj` project files are included**, allowing users to generate the headers locally. No C++ source editing or manual header renaming is required.

> **Important:** correct filenames do not guarantee that the parameter map produced by a new SigmaStudio compilation matches the DSP addresses expected by firmware V40 M2. Use the included project revisions, do not change DSP blocks or IC names, and verify the build before flashing hardware.

## Step 1 — install the software

| Software | Purpose | Official download / documentation |
|---|---|---|
| **Classic SigmaStudio 4.7** | open `.dspproj` and generate `.h` files | [Analog Devices SigmaStudio](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html) |
| **Arduino IDE 2.x** | compile and verify ESP32 firmware | [Arduino software](https://www.arduino.cc/en/software) |
| **esp32 by Espressif Systems 2.0.17** | ESP32-WROOM board package used by the prototype | [Espressif Arduino core](https://github.com/espressif/arduino-esp32) |

Use **classic SigmaStudio 4.7, not SigmaStudio+**. The project files were saved with SigmaStudio 4.7, whereas SigmaStudio+ has a different workflow.

## Step 2 — prepare folders

1. Extract the `AG-4Mix` repository.
2. Find the two projects in `AG-4Mix/sigmastudio/projects/`:
   - `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`
   - `ADAU1452_Tuning.dspproj`
3. On the Windows Desktop create `AG4Mix_Export` with two subfolders: `MIXER`, `TUNING`.
4. Copy **all files** from `AG-4Mix/firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/` into a working Arduino sketch folder named `Documents\Arduino\ADAU1452_ESP32_40_poprawki_02\`.
5. Keep the `.ino` and all associated `.cpp` and `.h` files together in this folder.

## Step 3 — export the MIXER headers

1. Open **SigmaStudio 4.7**.
2. Select **File → Open** and open `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`.
3. **Do not edit** any blocks or connections.
4. Compile the project using the available **Link Compile** command (or **Link Compile Download** if the correct hardware is connected and you explicitly intend to program it). Export only after a successful compile.
5. Select **Action → Export System Files** (or the matching toolbar icon).
6. Choose `Desktop\AG4Mix_Export\MIXER` as the output folder.
7. In **File name**, enter the **base name only**:

   `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR`

   Do not add `.dspproj` or `_IC_1` or any extra suffix.
8. Confirm the export. You must see these **exact three filenames**:

| Exact filename | Purpose |
|---|---|
| `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h` | DSP program/download data |
| `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h` | DSP parameter addresses |
| `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_REG.h` | DSP register definitions |

Additional `.hex`, `.params` and similar export files are not needed for this Arduino sketch.

## Step 4 — export the TUNING/AutoEQ headers

Repeat Step 3, but:

1. Open `ADAU1452_Tuning.dspproj`.
2. Compile **without modifying the project**.
3. Select **Action → Export System Files**.
4. Export to `Desktop\AG4Mix_Export\TUNING`.
5. Enter this exact **File name** base: `ADAU1452_Tuning`.
6. Confirm these three exported filenames:

| Exact filename | Purpose |
|---|---|
| `ADAU1452_Tuning_IC_1.h` | Tuning DSP program |
| `ADAU1452_Tuning_IC_1_PARAM.h` | Tuning/AutoEQ parameter data |
| `ADAU1452_Tuning_IC_1_REG.h` | Tuning DSP register definitions |

Use two separate temporary output folders to prevent accidental file mixing or overwriting.

## Step 5 — place six files in the ESP32 #1 sketch folder

1. Copy the three `.h` files listed in Step 3 from the MIXER export folder.
2. Paste them into `Documents\Arduino\ADAU1452_ESP32_40_poprawki_02\`.
3. Copy the three `.h` files listed in Step 4 from TUNING into the **same** sketch folder.
4. The `.ino`, `.cpp`, `SigmaStudioFW.h`, and all six new headers must be **in one folder**, not nested inside `MIXER` or `TUNING`.
5. **Keep the project-supplied `SigmaStudioFW.h`. Do not overwrite it** with a generated copy.
6. **Do not rename the six exported headers.** If the names differ, repeat the export with the correct base name rather than renaming the files.

Expected folder excerpt:

```text
ADAU1452_ESP32_40_poprawki_02/
  ADAU1452_ESP32_40_poprawki_02.ino
  ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h
  ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h
  ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_REG.h
  ADAU1452_Tuning_IC_1.h
  ADAU1452_Tuning_IC_1_PARAM.h
  ADAU1452_Tuning_IC_1_REG.h
  SigmaStudioFW.h
  esp32_due_link.cpp
  auto_tune.cpp
  ... other sketch files
```

## Step 6 — run the included file checker

1. Double-click `SPRAWDZ_6_PLIKOW_SIGMASTUDIO.bat` located next to the `.ino` file in the sketch folder.
2. The checker should display **six OK messages and a 6/6 summary**.
3. The script **does not modify files and does not upload anything**. It only checks that all exact filenames exist.

**6/6 proves file presence only**, not code compatibility or parameter-address matching.

## Step 7 — compile (do not upload yet)

1. Open Arduino IDE.
2. Open `ADAU1452_ESP32_40_poprawki_02.ino` from the prepared sketch folder.
3. Select **ESP32 Dev Module** from **Tools → Board**, using **esp32 by Espressif Systems**, not **Arduino ESP32 Boards**.
4. Use board package **2.0.17** as the first tested-environment baseline; do not casually upgrade.
5. Click **Verify** (checkmark), not **Upload**.
6. If it compiles, the header files are at least syntactically and symbolically consistent with this sketch. On-device DSP validation is still required.

## Troubleshooting

| Error / situation | What it means / what to do |
|---|---|
| `No such file or directory: ..._IC_1.h` | one of the files is missing from the sketch folder — run the BAT checker |
| missing `_REG.h` or `_PARAM.h` | copy the complete three-file group from the corresponding export |
| undefined `MOD_...` macro or DSP symbol | likely wrong project version or different DSP parameter map; do not guess address replacements |
| **Export System Files** disabled | check that the SigmaStudio project compiled and that DSP configuration is complete |
| unexpected filename suffix | re-export using the exact base name, without manually renaming files |
| compile succeeds but DSP does not operate | compilation alone cannot validate runtime DSP mapping, power, I²C or loader behavior |

Do not flash an unverified firmware build over your known-working device without retaining a backup.

## Official sources

- [Analog Devices SigmaStudio 4.7](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html)
- [Analog Devices Export Program and Parameters](https://wiki.analog.com/resources/tools-software/sigmastudio/usingsigmastudio/exportprogramandparameterdata)
- [Analog Devices SigmaDSP and microcontroller integration](https://wiki.analog.com/resources/tools-software/sigmastudio/tutorials/microcontroller)
- [Arduino IDE](https://www.arduino.cc/en/software)
- [Espressif Arduino ESP32 core](https://github.com/espressif/arduino-esp32)
