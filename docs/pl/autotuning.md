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
| **18 pasm korekcyjnych AutoEQ** | Korekcja wybranych fragmentów pasma audio w procesie strojenia. |
| **6 profili docelowych** | Charakterystyki odpowiadające różnym celom odsłuchowym i zastosowaniom. |
| **Coarse / Precise** | Dwa warianty kryterium zakończenia i dalszej optymalizacji. |
| **Kanały L, R oraz L+R** | Strojenie kanałów osobno lub pomiar połączonego sygnału. |
| **BEST / rollback** | Zapamiętywanie najlepszego rezultatu i możliwość powrotu do niego zamiast pozostawiania pogorszonej korekcji. |
| **Wykresy i statystyki** | Porównanie *przed / po / cel* oraz widok błędu względem celu, wartości AVG i MAX. |
| **microSD** | Pliki wynikowe m.in. `AE_L.TXT`, `AE_R.TXT`, `AE_LR.TXT` i wyniki końcowe `AE_LF.TXT`, `AE_RF.TXT`. |

### Co oznacza dokładność?

W kodzie **Coarse** przyjmuje kryteria algorytmiczne AVG ≤ 1,30 dB i MAX ≤ 2,50 dB; **Precise** próbuje dodatkowo zbliżyć się do AVG ≤ 0,80 dB i MAX ≤ 1,50 dB. **Są to progi algorytmu, nie gwarantowane wyniki pomiarowe każdego zestawu czy pomieszczenia.**

## Co widzi użytkownik?

Panel TFT 9″ wyświetla etap procedury (sygnał testowy, analizę i obliczenie EQ), log zdarzeń oraz dwa obszary wykresów. Widok **RESPONSE** pokazuje charakterystyki BEFORE / AFTER / TARGET; dotknięcie wykresu może przełączyć prezentację na widok **ERROR**. Wyniki są opisywane oddzielnie dla obsługiwanych kanałów.

![Schemat DSP funkcji Tuning w SigmaStudio](../assets/sigmastudio/tuning_block_diagram_enhanced.png)

## Czym AutoTuning NIE jest?

- Nie jest **ciągłą, niesłyszalną adaptacją podczas grania koncertu**.
- Nie zastępuje odpowiedniego mikrofonu pomiarowego, prawidłowej kalibracji, ustawienia głośników i podstawowej wiedzy o akustyce.
- Nie daje certyfikowanej gwarancji osiągnięcia zadanych błędów w dowolnym pomieszczeniu.

## Dla osób chcących sprawdzić implementację

- Algorytm: [`firmware/ESP32_DSP_v39/auto_tune.cpp`](../../firmware/ESP32_DSP_v39/auto_tune.cpp).
- Interfejs użytkownika: [`firmware/Arduino_DUE_v39/screen_tuning.cpp`](../../firmware/Arduino_DUE_v39/screen_tuning.cpp).
- Projekt DSP: [`ADAU1452_Tuning.dspproj`](../../sigmastudio/projects/ADAU1452_Tuning.dspproj).
- [Opis ograniczeń i status testów](ograniczenia.md).

**AG 4Mix pozostaje prototypem badawczo-konstrukcyjnym.** Publikacja kodu pozwala prześledzić logikę strojenia, lecz nie zastępuje niezależnej weryfikacji akustycznej gotowego urządzenia.
