# AG 4Mix — Digital Audio Mixer with AutoTuning

**Cyfrowy mikser audio DSP z automatycznym strojeniem akustycznym (AutoEQ).**

**[🇵🇱 Polski](README.md) | [🇬🇧 English](README.en.md)**

**Miksowanie, korekcja, pomiary i automatyczne strojenie dźwięku — z jednego dotykowego panelu.**

AG 4Mix to zbudowany i rozwijany od podstaw prototyp miksera audio oparty na **ADAU1452 i CS42448**. Łączy mikrofon, odtwarzanie **Bluetooth**, wejście **LINE analogowe/cyfrowe**, korektory barwy, limitery i rozbudowany ekran VU. Jego wyróżnikiem jest **AutoTuning (AutoEQ)**: sterowana z panelu procedura automatycznego pomiaru, obliczania i weryfikacji korekcji do wybranej charakterystyki. Nie trzeba ręcznie dobierać każdego pasma korektora.

![AG 4Mix — działający prototyp, fotografia poprawnie obrócona](hardware/photos/AG4Mix_prototyp_rotated.png)

## Co potrafi AG 4Mix?

| Funkcja | Dlaczego jest ciekawa? |
|---|---|
| 🎚️ **Mikser z ekranem TFT 9″** | Poziomy MIC, Bluetooth i LINE oraz główne funkcje audio obsługiwane dotykowo lub joystickiem. |
| 🎵 **EQ20 + korektory kanałowe** | 20 pasm korekcji sumy, osobne EQ dla mikrofonu, BT i LINE, wykresy charakterystyk. |
| 🎯 **AutoTuning / AutoEQ** | Automatyczny pomiar i korekcja **16 pasm 100 Hz–10 kHz** z dodatkowymi pasmami 75 Hz i 13,5 kHz w wybranym trybie; sześć krzywych, L/R lub L+R, weryfikacja BEST. |
| 🛡️ **Limitery MIC / BT / LINE / SUMA** | Osobne ustawienia dynamiki i wizualizacja charakterystyk. |
| 📊 **VU, testy i generatory** | Monitoring poziomu, sinus, sweep oraz narzędzia do prób akustycznych. |
| 🔊 **AUX, SUB i MIC Doubler** | Dodatkowe funkcje kształtowania oraz kierowania dźwięku. |
| 🔧 **Dokumentacja i kod** | Firmware dla DUE i dwóch ESP32, schematy, fotografie, dwa projekty SigmaStudio i grafiki z microSD. |

**[➡ Zobacz pełną prezentację funkcji AG 4Mix — z ekranami i wyjaśnieniami](docs/pl/funkcje.md)**

**[🎯 AutoTuning krok po kroku — jak AG 4Mix sam mierzy i dobiera EQ](docs/pl/autotuning.md)****

### AutoTuning — zmierz, skoryguj, sprawdź

Podłączasz tor pomiarowy, wybierasz krzywą docelową i uruchamiasz strojenie. Algorytm pracuje na **16 podstawowych pasmach 100 Hz–10 kHz**, a w konfiguracji FLAT z mikrofonem zewnętrznym może korygować także 75 Hz i 13,5 kHz; obsługuje L/R oraz L+R, a na wyświetlaczu prezentuje etapy pomiaru i wynik. Tryby **Coarse** i **Precise** pozwalają wybrać dokładność procedury. Mechanizm **BEST** chroni wypracowane nastawy przed utratą podczas kolejnych prób.

To **strojenie z sygnałami testowymi**, a nie niesłyszalny Adaptive EQ działający w tle koncertu. Cele dokładności zapisane w kodzie nie są gwarancją uzyskiwaną w każdym pomieszczeniu.

![Schemat programu AutoEQ w SigmaStudio](docs/assets/sigmastudio/tuning_block_diagram_enhanced.png)

### Zobacz mikser i jego interfejs

![Ekran VU — ilustracja poprawiona](docs/assets/gui/vu_meter.webp)

![Ekran „Seting” z generatorami sygnałów](docs/assets/gui/setting_screen.png)

**[Funkcje i możliwości](docs/pl/funkcje.md)** · **[Wejścia, wyjścia XLR i regulacje](docs/pl/wejscia_wyjscia.md)** · **[AutoTuning szczegółowo](docs/pl/autotuning.md)** · **[Film prezentacyjny — miejsce na nagranie](docs/pl/wideo.md)**

## Jak powstał projekt?

Konstruktor AG 4Mix opracował koncepcję, wykonał urządzenie i przeprowadzał testy. **ChatGPT (OpenAI)** wspierał projekt w analizie i rozwijaniu oprogramowania, diagnostyce, mapowaniu połączeń oraz przygotowaniu dokumentacji. [Pełny podział pracy](CREDITS.md). Wskazanie ChatGPT nie oznacza oficjalnego patronatu OpenAI.

> **Stan projektu:** działający prototyp rozwijany eksperymentalnie. Odtwarzanie Bluetooth v2.04 zostało potwierdzone na sprzęcie autora. Nie jest to certyfikowane urządzenie komercyjne ani kompletny, niezależnie przetestowany zestaw do samodzielnego montażu.


---

## Ważne przed kompilacją ESP32 #1 — sześć brakujących plików `.h`

**[Kod sterownika ADAU1452 · ESP32 V40 M2](firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/)**

**Kod sterujący ADAU1452 nie jest od razu gotowy do kompilacji.** W publicznym repozytorium nie ma sześciu nagłówków generowanych przez SigmaStudio. Udostępniliśmy natomiast oba projekty `.dspproj`. Każdy może wygenerować pliki `.h` lokalnie i umieścić je **bez zmiany nazw w tym samym katalogu co `.ino` ESP32 sterującego DSP**.

**[➡ Instrukcja krok po kroku dla początkujących: SigmaStudio 4.7 → pliki `.h` → Arduino IDE](docs/pl/sigmastudio_export_krok_po_kroku.md)**

[English step-by-step guide](docs/en/sigmastudio_export_step_by_step.md) · [Lista sześciu wymaganych plików](firmware/ESP32_DSP_v40/READ_ME_FIRST.md)


## Dokumentacja i źródła

- [Dokładnie: MIC, Bluetooth, LINE AN/DI, wyjścia XLR MAIN/AUX/SUB oraz nastawy](docs/pl/wejscia_wyjscia.md)
- [Film demonstracyjny AG 4Mix — miejsce zarezerwowane](docs/pl/wideo.md)

- [AutoTuning / AutoEQ — automatyczne strojenie z pomiarem](docs/pl/autotuning.md)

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
