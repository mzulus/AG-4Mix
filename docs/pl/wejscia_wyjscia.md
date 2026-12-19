# AG 4Mix — wejścia, wyjścia i regulacje

**[🇵🇱 Polski](wejscia_wyjscia.md) · [🇬🇧 English](../en/inputs_outputs.md) · [Funkcje miksera](funkcje.md) · [Strona główna](../../README.md)**

AG 4Mix jest **trzytorowym mikserem źródeł**: mikrofon, Bluetooth oraz LINE. Kanał LINE może pracować w wariancie analogowym (**AN**) lub cyfrowym (**DI**). Nie należy liczyć AN i DI jako dwóch niezależnych suwaków: to **dwa źródła wybierane dla jednego toru LINE**. Za końcowy miks i jego wyjścia odpowiada procesor ADAU1452.

### Wejścia — trzy główne tory miksera

| Tor | Rodzaj i kanały | Złącze / sygnał | Co reguluje operator? |
|---|---|---|---|
| **MIC** | 1 × mono | **Wejście mikrofonowe XLR**; w konfiguracji przewidziano wariant balanced/unbalanced. | Wzmocnienie **−20 do +40 dB**, fader poziomu, ON/OFF, **EQ6**, limiter oraz **MIC Doubler** z regulacją siły efektu. |
| **Bluetooth** | 1 × stereo (L/R) | Odbiornik bezprzewodowy **A2DP** w osobnym ESP32; I²S → PCM5102 → analogowe wejście kodeka CS42448. **Nie jest wejściem XLR.** | Wzmocnienie **−20 do +30 dB**, poziom, ON/OFF, korekcja **PEQ4**, limiter i monitoring poziomu. |
| **LINE** | 1 × stereo (L/R) | Dwa warianty źródła: **AN** — sygnał liniowy analogowy, **DI** — cyfrowy; tor analogowy w konstrukcji zrealizowano z użyciem **XLR**. | Przełączenie AN/DI, osobno pamiętane wzmocnienie dla obu wariantów **−20 do +30 dB**, fader **−40 do +12 dB**, ON/OFF, **PEQ4**, limiter. |

To **trzy kanały/sekcje sterowania**, z których MIC jest monofoniczny, a BT i LINE stereofoniczne. Nie jest to opis trzech fizycznych gniazd — tory stereo mogą wymagać osobnych połączeń L i R.

![Główny ekran miksera — MIC, BT, LINE i poziomy](../../hardware/photos/construction/02_montaz_AG4Mix.jpg)

**Wybór LINE AN/DI:** oba warianty są dostępne w jednej sekcji i zachowują własne nastawy wzmocnienia. W interfejsie widoczny jest aktualnie wybrany wariant. Do odtwarzania muzyki przez BT nie jest potrzebny przewód sygnałowy od telefonu — sygnał analogowy powstaje wewnątrz urządzenia w DAC.

### Wyjścia i sekcje końcowe

| Sekcja | Charakter | Możliwe nastawy |
|---|---|---|
| **SUMA / MAIN** | **Wyjście główne stereofoniczne L i R**, opisane w schemacie DSP jako wyprowadzenia **XLR**. | Poziom master, ON/OFF / MUTE, **EQ20 osobno dla L i R**, włączenie/wyłączenie EQ, przełączanie PRE/POST, limiter sumy, wskaźniki VU L/R. |
| **AUX** | Dodatkowy tor wyjściowy przewidziany w schemacie DSP i interfejsie; w dokumentacji montażowej opisany jako **AUX XLR**. | Fader **−40 do +12 dB**, ON/OFF, ustawienie PRE/POST, oddzielne sterowanie korekcją AUX. |
| **SUB BASS** | Osobna sekcja niskotonowa i wyjście SUB przedstawione na schemacie SigmaStudio (oznaczenie XLR). | Regulacja **częstotliwości 40–160 Hz** i poziomu **−12 do +12 dB**. |

**Ważna różnica:** powyższe zestawienie określa **3 logiczne tory wejściowe** i **3 sekcje wyjściowe MAIN, AUX, SUB**. Liczba fizycznych gniazd XLR w wykonanym urządzeniu, z podziałem na L/R każdej gałęzi, wymaga jeszcze osobnej fotografii panelu złączy — same fotografie płytek nie pozwalają jej rzetelnie policzyć. Typ XLR opisuje **analogowe połączenia sygnałowe**, a nie Bluetooth czy wewnętrzny interfejs I²S.

### Korektory — co naprawdę można zmieniać?

- **EQ6 MIC:** sześć pasm regulacji mikrofonu, reset oraz pamięć presetów M1/M2.
- **PEQ4 BT i LINE:** cztery punkty korekcji parametrycznej — dla każdego **częstotliwość, wzmocnienie ±12 dB i dobroć Q**; presety odczytywane i zapisywane na SD.
- **EQ20 SUMA:** **20 suwaków na kanał L i 20 na kanał R**, przy częstotliwościach od **50 Hz do 18,5 kHz**; regulacja **±12 dB**, reset, łączenie L/R, pamięci M1–M4.
- **AutoTuning → EQ20:** po zakończeniu strojenia można w EQ20 wczytać zapisane korekcje **M0 L/R** (dwa kanały osobno) albo **M0 LR** (wspólna korekcja L+R), a następnie je podejrzeć, poprawić lub zapisać jako własny preset.

> **Nazewnictwo:** w źródłach firmware v39 ekran ten nosi nazwę **EQ20** (`screen_eq20.cpp`). Nazwa „EQ27” nie występuje w opublikowanym kodzie, dlatego w dokumentacji zachowano rzeczywistą nazwę programu. Możliwość przenoszenia wyników AutoTuning do korektora po powrocie do miksera jest jednak uwzględniona i opisana.

![EQ20 — osobne suwaki lewego i prawego kanału](../../hardware/photos/construction/04_montaz_AG4Mix.jpg)

![Korekcja parametryczna LINE — charakterystyka i punkty regulacji](../../hardware/photos/construction/01_montaz_AG4Mix.jpg)

### Limitery i kontrola dynamiki

Osobne limitery dla **MIC, BT, LINE i SUMA** mają ekran ustawień oraz sygnalizację włączenia. Na każdym można regulować **osiem parametrów**:

**Threshold, Ratio, Expander, Knee, Input Gain, Attack, Hold, Release.**

Do tego dochodzi graficzna prezentacja charakterystyki i obwiedni, wskaźniki poziomu oraz przywoływanie presetów.

![Limiter — parametry i wykres dynamiki](../../hardware/photos/construction/07_montaz_AG4Mix.jpg)

### VU, nawigacja i sygnały testowe

Na TFT 9″ można obserwować poziomy torów i sumy oraz przełączać ekrany miksera, korekcji, limiterów, VU i strojenia. Interfejs obsługuje **dotyk i joystick**. Ekran Setting zawiera generatory **sinus, sweep i szum** przydatne podczas pomiarów i testowania toru audio.

![VU — cyfrowy interfejs oparty na oryginalnej grafice z microSD](../../hardware/photos/construction/10_montaz_AG4Mix.jpg)

![Prawidłowo obrócony widok całego miksera](../../hardware/photos/AG4Mix_prototyp_rotated.png)

![Mikser na konstrukcji warstwowej — ujęcie boczne](../../hardware/photos/modules/AG4MIX_DEVICE_SIDE.png)

**[AutoTuning — mechanizm i szczegóły pomiaru](autotuning.md)** · **[Schemat połączeń](../../hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png)** · **[Zestawienie pinów](../../hardware/wiring/PIN_MAP.md)**

