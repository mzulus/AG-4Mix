# AG 4Mix — wydanie publiczne do publikacji na GitHub

**Aktualizacja sterownika ESP32 #1 · 29 grudnia 2026 r.** [V40 M2](firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/) skompilowano dla ESP32 Dev Module w Arduino-ESP32 2.0.17 z sześcioma lokalnymi eksportami SigmaStudio. Autor potwierdził na prototypie wyrównanie poziomów po przełączeniu płaskiego EQ20 na SUMIE. Programy Arduino DUE i odbiornika Bluetooth pozostały bez zmian.

**Przegląd całego pakietu z 18 grudnia 2026 r.**

## Potwierdzone
- Oba projekty SigmaStudio `.dspproj` są obecne.
- Zasoby graficzne microSD dla ekranu VU są kompletne: 5 oryginalnych BMP w `sdcard/GRAFIKA/`.
- Oba programy ESP32 i program DUE znajdują się w `firmware/` (z celowo wyłączonymi 6 eksportami `.h` SigmaStudio).
- Dokumentacja w językach polskim i angielskim, schematy, fotografie, podział pracy i linki do dostawców są obecne.
- Bluetooth 2.04 kompilował się w Arduino-ESP32 2.0.17 i odtwarzał dźwięk w teście autora.
- Zweryfikowano nagłówki BMP, wymiary, liczbę kolorów, kompresję i kierunek skanowania.

## Ograniczenia, które są opisane w README
- Do kompilacji ESP32 #1 należy samodzielnie wygenerować sześć eksportów `.h` z dołączonych `.dspproj`.
- Bibliotekę BuyDisplay oraz zależności Arduino/ESP32 trzeba pobrać oddzielnie.
- Pełny schemat elektryczny wszystkich połączeń sprzętowych i niezależna kompilacja systemu nie są potwierdzone.
- Pomiary i logi AutoEQ autora są prywatne (niepotrzebne do używania grafik VU).

**Status:** gotowa do publicznego udostępnienia **dokumentacja prototypu**; nie jest to w pełni zweryfikowany zestaw do powielenia miksera bez doświadczenia.
