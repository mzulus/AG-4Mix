# AG 4Mix — mikser audio DSP / DSP Audio Mixer

**[🇵🇱 Polski](README.md) | [🇬🇧 English](README.en.md)**

![Zmontowany prototyp AG 4Mix](hardware/photos/AG4Mix_prototyp.png)

AG 4Mix to autorski, modułowy mikser audio oparty na **ADAU1452** i **CS42448**. Łączy sterowanie z **Arduino DUE**, dotykowym ekranem **TFT 9 cali**, mikrofonem, Bluetooth, wejściem liniowym analogowym/cyfrowym i funkcjami DSP: korekcją, limiterami, VU, generatorami testowymi oraz **AutoEQ**.

Projekt powstał w wyniku współpracy **autora konstrukcji** z **ChatGPT (OpenAI)**. Autor opracował koncepcję, wykonał i testował urządzenie; ChatGPT pomagał w analizie, tworzeniu i poprawianiu fragmentów kodu, w dokumentacji, diagnostyce i rysunkach. Szczegóły w [Podziale pracy i podziękowaniach](CREDITS.md). Wskazanie ChatGPT nie oznacza oficjalnego udziału ani rekomendacji firmy OpenAI.

> **Status 18.12.2026:** dokumentacja prototypu. Źródła ESP32 Bluetooth 2.04 kompilują się w środowisku użytkownika i przeszły próbę odtwarzania. Nie jest to kompletna instrukcja budowy pin-do-pinu. Pięć oryginalnych plików BMP VU z karty SD jest dołączonych i zweryfikowanych. Projekty SigmaStudio `.dspproj` są dołączone, natomiast sześć wygenerowanych eksportów `.h` pozostaje poza wydaniem publicznym. [Szczegóły](docs/pl/ograniczenia.md).


## Ważne przed kompilacją ESP32 #1 — sześć brakujących plików `.h`

**Kod sterujący ADAU1452 nie jest od razu gotowy do kompilacji.** W publicznym repozytorium nie ma sześciu nagłówków generowanych przez SigmaStudio. Udostępniliśmy natomiast oba projekty `.dspproj`. Każdy może wygenerować pliki `.h` lokalnie i umieścić je **bez zmiany nazw w tym samym katalogu co `.ino` ESP32 sterującego DSP**.

**[➡ Instrukcja krok po kroku dla początkujących: SigmaStudio 4.7 → pliki `.h` → Arduino IDE](docs/pl/sigmastudio_export_krok_po_kroku.md)**

[English step-by-step guide](docs/en/sigmastudio_export_step_by_step.md) · [Lista sześciu wymaganych plików](firmware/ESP32_DSP_v39/READ_ME_FIRST.md)

## Schematy

![Zasilanie AG 4Mix](hardware/diagrams/01_ZASILANIE_OBRAZKOWE.png)

![Tor sterowania i dźwięku](hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png)

## Jak działa mikser?

| Blok | Funkcja |
|---|---|
| **Arduino DUE + BuyDisplay TFT 9″ + shield + joystick** | Interfejs użytkownika, sterowanie, odczyt VU i obsługa menu |
| **ESP32-WROOM #1** | Ładowanie programu ADAU1452, komunikacja z DUE, parametry DSP i AutoEQ |
| **ESP32-WROOM #2** | Bluetooth A2DP, audio I²S → DAC PCM5102 |
| **PCM5102 + CS42448** | Konwersja Bluetooth I²S → analog L/R → wejścia kodeka audio |
| **ADAU1452** | Przetwarzanie dźwięku, miksowanie, EQ, limitery, routing i AutoEQ |

**Zasilanie:** jeden zasilacz 12 V DC i **trzy osobne przetwornice 12→5 V**. Wszystkie masy prowadzone do wspólnego punktu GND zasilacza. Nie ma Raspberry Pi i nie stosowano bezpieczników topikowych w przedstawionym prototypie. Każda płytka ma ferryt i kondensatory 47 µF / 100 nF przy zasilaniu. [Opis](docs/pl/zasilanie.md).

### Oryginalny ekran VU z karty SD

![Grafika ekranu VU AG 4Mix](docs/assets/gui/vu_bg_from_sd_preview.png)

Pięć niezmodyfikowanych grafik BMP VU znajdziesz w [`sdcard/GRAFIKA/`](sdcard/GRAFIKA/).

## Dokumentacja i źródła

- [Start — dla początkujących](docs/pl/start.md)
- [Architektura i ścieżka sygnału](docs/pl/architektura.md)
- [Zasilanie i masa](docs/pl/zasilanie.md)
- [Tabela pinów i połączeń](hardware/wiring/PIN_MAP.md) · [CSV](hardware/wiring/PIN_MAP.csv)
- [Firmware: wersje i wymagania](docs/pl/firmware.md)
- [SigmaStudio: projekty i zrzuty](docs/pl/sigmastudio.md)
- [Karta microSD i grafiki VU](docs/pl/karta_sd.md)
- [Uruchomienie i testy](docs/pl/uruchomienie.md)
- [Fotografie konstrukcji](hardware/photos/construction/)
- [Status i ograniczenia publicznej wersji](docs/pl/ograniczenia.md)

## Podziękowania i technologie

- **BuyDisplay / EastRising** — ekran 9″ LT7683 i dokumentacja biblioteki: [model TFT 1024×600](https://www.buydisplay.com/low-cost-ips-9-inch-lcd-dislay-1024x600-capacitive-touch-lt7683-w-arduino-library).
- **Analog Devices** — układ ADAU1452 i narzędzie [SigmaStudio](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html).
- **Arduino** — [Arduino IDE](https://www.arduino.cc/en/software) i [Arduino Due](https://docs.arduino.cc/hardware/due/).
- **Espressif Systems** — [Arduino core dla ESP32](https://github.com/espressif/arduino-esp32).
- **Phil Schatzmann** — [biblioteka ESP32-A2DP](https://github.com/pschatzmann/ESP32-A2DP), interfejs `BluetoothA2DPSink` w projekcie.
- **Cirrus Logic** — [CS42448](https://www.cirrus.com/products/cs42448).
- **Texas Instruments** — [PCM5102 / PCM5102A](https://www.ti.com/product/PCM5102A) (identyfikacja konkretnej rewizji modułu do weryfikacji).

[Pełne autorstwo, uznanie dostawców i informacje o licencjach](CREDITS.md) · [Zasady udostępniania](LICENSING.md)
