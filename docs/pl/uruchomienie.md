# Uruchomienie i testy — kolejność dla montażu modułowego

> Ta instrukcja opisuje prototyp. Nie zastępuje schematu elektrycznego i nie uprawnia do łączenia niezweryfikowanych pinów na ślepo.

1. **Zasilanie odłączone:** sprawdź biegunowość głównego zasilacza 12 V oraz wejścia IN+/IN− każdej przetwornicy.
2. **Bez płytek końcowych:** zmierz wyjścia przetwornic; każda gałąź powinna dawać około 5,0 V.
3. **Sprawdź GND:** wszystkie powroty w układzie gwiazdy do ujemnego punktu GND zasilacza.
4. **Sprawdź filtry:** ferryt, kondensator 47 µF (poprawna polaryzacja) i 100 nF przy zasilaniu płytek.
5. **Podłącz moduły tylko do przeznaczonych wejść zasilania.** Sprawdź instrukcje każdej płytki.
6. **Wgraj firmware DUE** z katalogu `firmware/Arduino_DUE_v39` i zweryfikuj start TFT / joysticka / dotyku.
7. **Wgraj firmware ESP32 #1** z katalogu [ESP32 V40 M2](../../firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/), po umieszczeniu własnych uprawnionych eksportów SigmaStudio dokładnie zgodnych z kodem.
8. **Sprawdź UART i I²C:** DUE–ESP32 na 115200, DSP pod I²C 0x3B.
9. **Wgraj firmware Bluetooth ESP32 #2** w środowisku Arduino IDE 2.3.5, ESP32 by Espressif 2.0.17.
10. **Umieść właściwe grafiki na microSD** w `/GRAFIKA/`, sprawdź VU oraz brak błędów odczytu.
11. **Z małą głośnością i bez odbiorników wrażliwych na trzaski:** sprawdź BT, LINE, MIC, limity, EQ i zapis presetów.

## Stan potwierdzonych prób

BT 2.04: kompilacja zakończona i odtwarzanie działające poprawnie według relacji autora (17.12.2026). Nie deklaruje się niezależnej kontroli pomiarowej reszty urządzenia.
