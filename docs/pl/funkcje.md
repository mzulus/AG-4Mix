# AG 4Mix — funkcje i możliwości
**[🇵🇱 Polski](funkcje.md) · [🇬🇧 English](../en/features.md) · [← Strona główna](../../README.md)**

> **Miksuj, koryguj, mierz i strój dźwięk — z jednego dotykowego panelu.** AG 4Mix jest autorskim prototypem cyfrowego miksera audio DSP, który łączy zwykłą obsługę źródeł z pomiarami akustycznymi i programowalną obróbką sygnału.

![Prototyp AG 4Mix](../../hardware/photos/AG4Mix_prototyp.png)

## Od pomysłu do praktycznego użycia

Wyobraź sobie, że podłączasz mikrofon, odtwarzasz muzykę z telefonu przez Bluetooth i doprowadzasz sygnał liniowy z kolejnego urządzenia. Na ekranie ustawiasz poziomy i obserwujesz wskaźniki VU. Dla każdego toru możesz dobrać charakter brzmienia, a ograniczniki dynamiki pomagają kontrolować szczytowe poziomy. Gdy chcesz dopasować zestaw do pomieszczenia, uruchamiasz **AutoEQ**: mikser generuje sygnały testowe, analizuje wyniki i oblicza korekcję względem wybranej charakterystyki.

To scenariusz opisujący możliwości projektu, **nie deklaracja certyfikowanej dokładności pomiarów**. AutoEQ jest funkcją strojenia przy użyciu sygnałów testowych, a nie niezauważalną korekcją działającą podczas koncertu.

## 1. Źródła i miksowanie

| Funkcja | Co daje użytkownikowi |
|---|---|
| **MIC** | Jeden tor mikrofonowy z regulacją wzmocnienia i poziomu; ustawienia związane z konfiguracją mikrofonu. |
| **Bluetooth A2DP** | Odtwarzanie stereo z kompatybilnego telefonu lub odtwarzacza przez osobny ESP32-WROOM i DAC. |
| **LINE AN / DI** | Przełączanie między liniowym źródłem analogowym i cyfrowym, z osobno pamiętanym wzmocnieniem. |
| **MAIN / SUMA** | Główny miks z regulacją poziomu, korekcją i limiterem. |
| **AUX i SUB** | Dodatkowe funkcje wyjściowe i regulacja sekcji sub-bass przewidziane w projekcie DSP. |

Tor Bluetooth został uruchomiony na sprzęcie autora. Kod odbiornika wykorzystuje **Bluetooth Classic A2DP**, a nie Bluetooth LE Audio.

## 2. Korekcja brzmienia

- **20-pasmowy EQ (EQ20)** dla sekcji sumy oraz funkcji AUX — szeroka regulacja charakterystyki końcowej.
- **6-pasmowy EQ mikrofonowy** — dopasowanie brzmienia mowy lub instrumentu.
- **Osobne ekrany korekcji BT i LINE** — pięciopasmowe sekcje EQ, z parametryczną korekcją PEQ4.
- **Krzywe charakterystyki na ekranie** — podczas regulacji można obserwować przewidywany przebieg korekcji.
- **Sub Bass** — regulacja częstotliwości w zakresie **40–160 Hz** i poziomu w zakresie **±12 dB**.
- **MIC Doubler** — dodatkowy, regulowany efekt w torze mikrofonowym.

Nie są to wyłącznie statyczne ekrany: kod GUI komunikuje zmiany do ESP32 sterującego procesorem ADAU1452.

## 3. AutoTuning / AutoEQ — automatyczne strojenie w praktyce

**AutoTuning** to cały proces automatycznego strojenia uruchamiany przez operatora z ekranu TFT; **AutoEQ** jest nazwą algorytmu w kodzie ESP32. To ta sama funkcjonalność. Zamiast ręcznie zgadywać, które częstotliwości wymagają korekcji, można uruchomić procedurę pomiarową. Jej logika znajduje się w firmware ESP32 #1 oraz w osobnym projekcie **TUNING** przygotowanym w SigmaStudio.

**[➡ Jak działa AutoTuning: etapy pomiaru, 100 Hz–10 kHz, L/R i L+R, BEST oraz wczytanie wyniku do EQ20](autotuning.md)**

**[➡ Jakie są wejścia, wyjścia XLR i ich szczegółowe regulacje?](wejscia_wyjscia.md)**

**[Film z działania urządzenia — zaplanowane miejsce](wideo.md)**

**Sześć krzywych docelowych:**

| Krzywa | Charakter |
|---|---|
| **Flat** | Punkt odniesienia o możliwie wyrównanej charakterystyce. |
| **House / Home** | Wariant z charakterem odsłuchu domowego. |
| **Harman** | Alternatywny profil docelowy używany przez algorytm. |
| **Speech** | Profil do zastosowań związanych z mową. |
| **Live PA** | Profil przygotowany z myślą o nagłośnieniu. |
| **Live PA Deep** | Wariant Live PA z innym kształtowaniem niskich tonów. |

W kodzie znajdują się m.in.:

- **16 pasm roboczych od 100 Hz do 10 kHz** oraz skrajne **75 Hz i 13,5 kHz** korygowane w określonym trybie;
- tryb strojenia **lewego i prawego kanału** oraz wariant **L+R**;
- osobne etapy pomiaru, obliczeń i weryfikacji;
- prezentacja stanu, postępu oraz wyników korekcji na TFT;
- tryby dokładności **Coarse** i **Precise**;
- porównywanie bieżącej korekcji z najlepszym uzyskanym stanem (**BEST**) i zabezpieczenia przed pogarszaniem wyniku.

**Ważne:** cele błędu zapisane w algorytmie są jego kryteriami sterowania, a nie niezależnym potwierdzeniem uzyskiwanej jakości w każdym pomieszczeniu. AutoEQ wymaga poprawnie skonfigurowanego toru pomiarowego; podczas działania słyszalne mogą być sygnały testowe.

![Schemat programu TUNING w SigmaStudio](../assets/sigmastudio/tuning_block_diagram_enhanced.png)

## 4. Dynamika i kontrola poziomów

Osobne ekrany **limiterów dla MIC, Bluetooth, LINE i SUMA** pozwalają regulować parametry działania ograniczników. Interfejs pokazuje m.in. wartości oraz charakterystykę przetwarzania. Na ekranach widoczne są także wskaźniki poziomu.

**VU i monitoring:** projekt zawiera ekran VU z oryginalną grafiką zapisaną na karcie SD, odczyty poziomów wybranych torów oraz wskaźniki sygnalizujące aktywność. Nie zastępuje to pomiarów elektrycznych ani kalibrowanego miernika laboratoryjnego.

![Grafika ekranu VU dostarczona z karty microSD](../assets/gui/vu_bg_from_sd_preview.png)

## 5. Narzędzia pomiarowe i ekran „Seting”

Z ekranu ustawień można sterować **generatorem sinusoidalnym**, **sweepem częstotliwości** i wybranymi generatorami sygnałów testowych. Program umożliwia ustawianie takich parametrów jak częstotliwość, poziom i faza (zależnie od generatora), a także obserwację wyświetlanego przebiegu.

![Ekran „Seting” na TFT](../assets/gui/setting_screen.png)

## 6. Obsługa: dotyk, joystick, zapamiętywanie

- **TFT 9″, 1024 × 600** — ekran miksera, EQ, limiterów, pomiarów i konfiguracji;
- **panel dotykowy i joystick** — dwa sposoby sterowania;
- **microSD w shieldzie DUE** — oryginalne grafiki interfejsu oraz zapis/odczyt wybranych presetów i wyników AutoEQ;
- **wymiana danych DUE ↔ ESP32 #1** — aktualizowanie ustawień DSP i stanów widocznych w GUI.

## Ekrany AG 4Mix

Poniższe obrazy zostały poprawione graficznie dla czytelności; szczegóły i wartości mają charakter poglądowy.

![Ekran VU – wariant LINE](../assets/gui/vu_line.webp)

![Limiter LINE – widok 1](../assets/gui/limiter_1.webp)

![Korektor parametryczny LINE](../assets/gui/eq_line.webp)

![Ekran miksera](../assets/gui/mixer.webp)

![Korektor mikrofonu](../assets/gui/eq_mic.webp)

![Korektor EQ20](../assets/gui/eq20.webp)

![AutoEQ – charakterystyka](../assets/gui/autoeq_response.webp)

![AutoEQ – błąd](../assets/gui/autoeq_error.webp)

![Limiter LINE – widok 2](../assets/gui/limiter_2.webp)

![Ekran VU](../assets/gui/vu_meter.webp)

## 7. Dlaczego warto zajrzeć do źródeł?

AG 4Mix jest projektem **otwartym do studiowania i dalszego rozwijania**, a nie zamkniętym produktem konsumenckim. Pokazuje rozdzielenie zadań pomiędzy trzy mikrokontrolery: **DUE jako interfejs**, **ESP32 #1 jako sterownik DSP**, **ESP32 #2 jako odbiornik Bluetooth**. Dwa projekty SigmaStudio pozwalają prześledzić również logikę wewnętrzną ADAU1452.

**Zacznij tutaj:**

- [Obejrzyj schemat toru sygnału](../../hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png).
- [Zobacz zdjęcia konstrukcji](../../hardware/photos/construction/).
- [Poznaj architekturę](architektura.md) i [tabelę połączeń](../../hardware/wiring/PIN_MAP.md).
- [Pobierz projekty SigmaStudio](../../sigmastudio/projects/).
- [Przeczytaj instrukcję tworzenia sześciu plików `.h`](sigmastudio_export_krok_po_kroku.md).

### Status rzeczywisty

To **działający prototyp, nie gotowy wyrób komercyjny**. Odtwarzanie Bluetooth v2.04 zostało potwierdzone przez autora na urządzeniu. Nie opublikowano niezależnego raportu pomiarowego ani pełnej, odtworzonej przez osobę trzecią kompilacji całego systemu. [Ograniczenia i stan projektu](ograniczenia.md).

**[Autorstwo i wkład w projekt](../../CREDITS.md)** · **[Technologie i licencje](../../LICENSING.md)**
