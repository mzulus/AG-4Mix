# microSD card — original VU assets included

The microSD card is installed in the **TFT shield connected to Arduino DUE**. The DUE sketch uses **D5 as SD chip select** (`SD_CS = 5`) and SPI for data transfer.

## VU artwork — five verified original files

The authentic BMP files recovered from the working mixer's SD card are available in [`sdcard/GRAFIKA/`](../../sdcard/GRAFIKA/). All five have been compared against the requirements of `screen_vu.cpp`:

| On-card path | Dimensions | Format |
|---|---:|---|
| `/GRAFIKA/VU_BG.BMP` | 1024 × 600 | Uncompressed 24-bit top-down BMP |
| `/GRAFIKA/VU_MIC.BMP` | 125 × 108 | Uncompressed 24-bit top-down BMP |
| `/GRAFIKA/VU_BT.BMP` | 133 × 111 | Uncompressed 24-bit top-down BMP |
| `/GRAFIKA/VU_LINE.BMP` | 131 × 109 | Uncompressed 24-bit top-down BMP |
| `/GRAFIKA/VU_SUM.BMP` | 130 × 108 | Uncompressed 24-bit top-down BMP |

![Original VU background from SD](../assets/gui/vu_bg_from_sd_preview.png)

### Preparing your microSD card

1. Power off the mixer and Arduino DUE.
2. Insert the microSD card in your computer's card reader.
3. At the card root, create a folder named **`GRAFIKA`**, unless it exists already.
4. Copy the five BMP files from `sdcard/GRAFIKA/` into this folder.
5. Keep the file names exactly as provided; do not re-save the BMP files in a graphics editor.
6. Safely eject the card and insert it into the Arduino DUE TFT shield.
7. Boot the system and inspect the VU background plus the highlighted MIC / BT / LINE / SUM buttons.

## Other files in the original SD snapshot

The supplied `AE_RF.zip` also included prior background revisions (`VU_BG_old.BMP`, `VU_BG_old1.BMP`) plus AutoEQ measurements (`AE_L.TXT`, `AE_R.TXT`, `AE_LR.TXT`), final AutoEQ settings (`AE_LF.TXT`, `AE_RF.TXT`), EQ20 presets (`M1.TXT`–`M4.TXT`), MIC/BT/LINE presets, `.BAK` backups and logs (`TUNE_LOG.TXT`, `EQ_LOG.TXT`).

These **author-specific session data are not included in the public repository**, because they do not represent universal settings for a new audio system. The original SD ZIP is retained privately. The five active VU BMP files are sufficient for the graphical VU assets; additional SD files are generated or saved by the firmware as needed.

## Validation performed

Verified filenames, relative paths, BMP headers, dimensions, 24-bit depth, uncompressed encoding and top-down orientation. No independent physical TFT rendering test was run here.
