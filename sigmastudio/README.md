# SigmaStudio source files for AG 4Mix

This folder contains the two SigmaStudio project files used in AG 4Mix:

- `projects/ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`
- `projects/ADAU1452_Tuning.dspproj`

The public repository intentionally omits six generated `.h` exports, but the included `.dspproj` files allow a user to open the projects in SigmaStudio and regenerate the exports locally.

## Important: exporting headers / Uwaga: generowanie naglowkow

- [Polski: generowanie 6 plikow `.h` krok po kroku](../docs/pl/sigmastudio_export_krok_po_kroku.md)
- [English: generating the 6 missing `.h` files](../docs/en/sigmastudio_export_step_by_step.md)

Both SigmaStudio project names are already aligned with the firmware-required export prefixes. Use the exact base name in the **Export System Files** save dialog and the generated file names will match the firmware source includes.
