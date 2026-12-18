# SigmaStudio — projekty i eksporty

W katalogu `sigmastudio/projects/` znajdują się dwa projekty SigmaStudio przekazane przez autora:

- `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`
- `ADAU1452_Tuning.dspproj`

## Do czego służą

- **Mixer** — główny projekt DSP miksera AG 4Mix.
- **Tuning** — projekt pomiarowo-strojący używany przy AutoEQ i testach.

## Zrzuty poglądowe

### Ekran GUI „Seting”
![Seting screen](../assets/gui/setting_screen.png)

### SigmaStudio — Tuning
![Tuning block diagram](../assets/sigmastudio/tuning_block_diagram_enhanced.png)

### SigmaStudio — Mixer
![Mixer block diagram](../assets/sigmastudio/mixer_block_diagram_enhanced.png)

## Dlaczego nie ma wszystkich plików eksportu `.h`

Publiczne repozytorium **nie zawiera sześciu nagłówków eksportowanych z SigmaStudio**, ponieważ w tych wygenerowanych plikach znajdują się zastrzeżenia dotyczące dalszego rozpowszechniania.

Zamiast tego dołączone są projekty `.dspproj`, aby użytkownik mógł:

1. otworzyć projekt w SigmaStudio,
2. obejrzeć pełny schemat blokowy,
3. samodzielnie wygenerować wymagane pliki eksportu `.h` na swoim komputerze.

## Grafika VU z karty SD

Oryginalne pliki VU są dostępne w [`sdcard/GRAFIKA/`](../../sdcard/GRAFIKA/). Opis: [`karta_sd.md`](karta_sd.md).
