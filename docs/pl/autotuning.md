# AutoTuning w AG 4Mix — automatyczne strojenie toru audio

**[🇵🇱 Polski](autotuning.md) · [🇬🇧 English](../en/autotuning.md) · [Funkcje miksera](funkcje.md) · [Strona główna](../../README.md)**

## Zamiast stroić korektor „na słuch”

**AutoTuning** to procedura automatycznego pomiaru i dostrajania charakterystyki dźwięku do wybranej krzywej docelowej. W kodzie AG 4Mix pracuje jako **AutoEQ**: to nazwa algorytmu, natomiast **AutoTuning** opisuje cały proces wykonywany z panelu. Obie nazwy odnoszą się tutaj do tej samej funkcjonalności, nie do dwóch osobnych systemów.

Użytkownik nie musi kolejno ustawiać każdego pasma korektora. Wybiera profil i tryb, a ESP32 sterujący ADAU1452 prowadzi pomiar, oblicza poprawki, sprawdza ich skutki i rejestruje wyniki. To eksperymentalna funkcja prototypu, nie deklaracja automatycznego usuwania wszystkich problemów akustycznych pomieszczenia.

## Co się dzieje po naciśnięciu „Tune”?

1. **Przygotowanie:** załadowanie programu TUNING do procesora DSP, przygotowanie toru mikrofonowego i potwierdzenie przez operatora.
2. **Wybór charakterystyki:** Flat, House / Home, Harman, Speech, Live PA lub Live PA Deep.
3. **Wybór dokładności:** **Coarse** (strojenie zgrubne) albo **Precise** (dalsze dopracowywanie).
4. **Wybór kanałów:** osobno **L → R** lub tryb łączny **L+R**.
5. **Pomiar:** kontrola tła akustycznego i poziomów sygnałów testowych, następnie analiza wybranych pasm.
6. **Korekcja:** obliczenie i wprowadzenie zmian EQ; procedura może iterować, porównując kolejne wyniki.
7. **Weryfikacja i zapis:** wyświetlenie zestawienia **BEFORE / AFTER / TARGET**, błędów AVG i MAX, zachowanie najlepszego wyniku (**BEST**) oraz zapis danych sesji na microSD.

W każdej chwili operator ma do dyspozycji pole **STOP**.

## Co wyróżnia tę realizację?

| Element | Funkcja |
|---|---|
| **16 pasm podstawowych + 2 skrajne** | Normalna optymalizacja **100 Hz – 10 kHz**; warunkowo korygowane są także **75 Hz i 13,5 kHz**. |
| **6 profili docelowych** | Charakterystyki odpowiadające różnym celom odsłuchowym i zastosowaniom. |
| **Coarse / Precise** | Dwa warianty kryterium zakończenia i dalszej optymalizacji. |
| **Kanały L, R oraz L+R** | Strojenie kanałów osobno lub pomiar połączonego sygnału. |
| **BEST / rollback** | Zapamiętywanie najlepszego rezultatu i możliwość powrotu do niego zamiast pozostawiania pogorszonej korekcji. |
| **Wykresy i statystyki** | Porównanie *przed / po / cel* oraz widok błędu względem celu, wartości AVG i MAX. |
| **microSD** | Pliki wynikowe m.in. `AE_L.TXT`, `AE_R.TXT`, `AE_LR.TXT` i wyniki końcowe `AE_LF.TXT`, `AE_RF.TXT`. |

### Co oznacza dokładność?

W kodzie **Coarse** przyjmuje kryteria algorytmiczne AVG ≤ 1,30 dB i MAX ≤ 2,50 dB; **Precise** próbuje dodatkowo zbliżyć się do AVG ≤ 0,80 dB i MAX ≤ 1,50 dB. **Są to progi algorytmu, nie gwarantowane wyniki pomiarowe każdego zestawu czy pomieszczenia.**

## Dokładny zakres częstotliwości

Główna procedura AutoTuning analizuje i koryguje **16 pasm roboczych**:

**100 · 135 · 185 · 250 · 340 · 450 · 630 · 860 Hz · 1,2 · 1,6 · 2,2 · 3 · 4 · 5,5 · 7,4 · 10 kHz.**

W programie istnieją również dwa pasma brzegowe: **75 Hz i 13,5 kHz**. Są zawsze uwzględniane w pomiarze obserwacyjnym, ale **aktywna korekcja tych pasm jest uruchamiana tylko przy mikrofonie zewnętrznym (`MIC_OUTSIDE`) i profilu `FLAT`**. Skrajne pasma mają ostrożniejszy limit: maksymalna zmiana **0,5 dB na iterację** i ograniczenie **±3 dB łącznie**. Pozostałe pasma podlegają ograniczeniu korekcji **±12 dB**.

Dla wyników **Reference, AVG, MAX, BEST i końcowej weryfikacji** uwzględniane jest **16 pasm od 100 Hz do 10 kHz**, nawet jeśli pasma skrajne są aktywnie korygowane.

## Jak algorytm zapobiega błędom i pogarszaniu brzmienia?

1. **Pomiar tła i dobór bezpiecznego poziomu szumu:** początek od cichszego testu o 6 dB; poziom testowy dobierany z uwzględnieniem tła, z limitami nominalnie od −30 do −20 dB względem przyjętej skali pomiarowej. Generator ma też ograniczenie własnego wzmocnienia.
2. **Wiarygodność pomiaru:** każde pasmo przechodzi kontrolę poziomu i stosunku sygnału do szumu. W kodzie minimalny SNR wynosi **10 dB**; przy zbyt małej liczbie poprawnych próbek pomiar zostaje powtórzony.
3. **Odrzucanie odchyleń:** próbki są zbierane wielokrotnie, porządkowane i przycinane z obu krańców zbioru. Ogranicza to wpływ przypadkowych skoków odczytu.
4. **Normalizacja widma:** współczynniki **WNORM / ENBW** korygują różnice szerokości pasm pomiarowych dla białego szumu, zamiast uznawać je za rzeczywistą nierównomierność systemu.
5. **Korekcja etapowa:** zamiast od razu zastosować całą obliczoną poprawkę, kod ogranicza pojedyncze zmiany filtrów. Podczas aktualizacji współczynników stosowana jest bezpieczna sekwencja wyciszenia i ponownego otwarcia toru, ograniczająca trzaski.
6. **BEST i rollback:** po kolejnych pomiarach zapamiętywany jest najlepszy wynik. Po **dwóch wyraźnych pogorszeniach** algorytm może wrócić do najlepszego zestawu filtrów i ponowić próbę z mniejszym krokiem. Drobne odchylenia mieszczące się w tolerancji nie są traktowane jak realne pogorszenie.
7. **Fine tuning:** tryb **Precise** po uzyskaniu podstawowej jakości może zająć się **1–3 najgorszymi pasmami**, bez zmieniania tych, które już są blisko celu. Nie traci się przy tym najlepszego zapisanego stanu.
8. **Limity i STOP:** zaprogramowano maksymalnie **30 iteracji** i limit **180 s aktywnej optymalizacji pojedynczego kanału** (faza doboru poziomu przed strojenie nie jest do niego wliczana). STOP operatora ma pierwszeństwo, a końcowa weryfikacja sprawdza poprawę pomiarowo.

### Wyniki AutoTuning dostępne po powrocie do miksera

**To ważne: po zakończeniu AutoTuning nie tracisz wypracowanej korekcji.** DUE zapisuje dane na microSD. Po powrocie do funkcji miksera otwierasz **EQ20** i wybierasz:

- **M0 L/R** — korekcje zapisane oddzielnie dla lewego i prawego kanału (`AE_L.TXT` i `AE_R.TXT`);
- **M0 LR** — korekcja z pomiaru L+R, wczytywana dla obu kanałów z `AE_LR.TXT`.

W ten sposób można zobaczyć, zastosować, ręcznie poprawić i zapisać ustawienia AutoTuning jako preset. **W programie Arduino DUE v39 ekran ten nazywa się `EQ20` (20 pasm na kanał); nazwa `EQ27` nie występuje w kodzie.** Informacja o powrocie do korektora jest zgodna z rzeczywistą implementacją przycisków M0.

![Panel EQ20 z wynikami strojenia i presetami — ilustracja poprawiona](../assets/gui/eq20.webp)

## Co widzi użytkownik?

Panel TFT 9″ wyświetla etap procedury (sygnał testowy, analizę i obliczenie EQ), log zdarzeń oraz dwa obszary wykresów. Widok **RESPONSE** pokazuje charakterystyki BEFORE / AFTER / TARGET; dotknięcie wykresu może przełączyć prezentację na widok **ERROR**. Wyniki są opisywane oddzielnie dla obsługiwanych kanałów.

![Schemat DSP funkcji Tuning w SigmaStudio](../assets/sigmastudio/tuning_block_diagram_enhanced.png)

## Czym AutoTuning NIE jest?

- Nie jest **ciągłą, niesłyszalną adaptacją podczas grania koncertu**.
- Nie zastępuje odpowiedniego mikrofonu pomiarowego, prawidłowej kalibracji, ustawienia głośników i podstawowej wiedzy o akustyce.
- Nie daje certyfikowanej gwarancji osiągnięcia zadanych błędów w dowolnym pomieszczeniu.

## Dla osób chcących sprawdzić implementację

- Algorytm: [`firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/auto_tune.cpp`](../../firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/auto_tune.cpp).
- Interfejs użytkownika: [`firmware/Arduino_DUE_v39/screen_tuning.cpp`](../../firmware/Arduino_DUE_v39/screen_tuning.cpp).
- Projekt DSP: [`ADAU1452_Tuning.dspproj`](../../sigmastudio/projects/ADAU1452_Tuning.dspproj).
- [Opis ograniczeń i status testów](ograniczenia.md).

**AG 4Mix pozostaje prototypem badawczo-konstrukcyjnym.** Publikacja kodu pozwala prześledzić logikę strojenia, lecz nie zastępuje niezależnej weryfikacji akustycznej gotowego urządzenia.
