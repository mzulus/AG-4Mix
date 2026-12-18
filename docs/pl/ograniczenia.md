# Status, otwarte kwestie i ograniczenia

## Sprawdzone

- Architektura 12 V + trzy przetwornice 5 V i wspólna masa — potwierdzona przez autora.
- Schematy funkcjonalne oparte o rzeczywiste zdjęcia i dostępny kod.
- Połączenia GPIO w `PIN_MAP.csv` — zbadane w dostarczonych źródłach; nie znaczy to, że każdy przewód został zmierzony.
- Bluetooth ESP32 #2 v2.04 — użytkownik potwierdził kompilację i działanie na sprzęcie.

## Czego nie ma w publicznym pakiecie

1. **Sześciu nagłówków eksportowanych z SigmaStudio** — dostarczone nagłówki zawierają wyraźne zastrzeżenia licencyjne przeciw redystrybucji; zatrzymano je wyłącznie w prywatnym archiwum.
2. Kopii **biblioteki BuyDisplay LCD.h** — użytkownik odwołuje się do biblioteki dostawcy, którą należy pozyskać legalnie od producenta.
3. Zatwierdzonego pinout TDM kodeka CS42448 i gotowego shielda TFT.
4. W pełni zautomatyzowanej kompilacji i testów elektrycznych wszystkich trzech firmware na tej samej konfiguracji.

## Uwagi dotyczące bezpieczeństwa Bluetooth

Firmware BT automatycznie potwierdza żądania parowania (`ESP_BT_GAP_CFM_REQ_EVT`) i dla starszych metod podaje PIN `0000`. Tak działa wersja sprawdzona przez autora; w otoczeniu z nieznanymi urządzeniami należy pamiętać, że nie jest to silna kontrola dostępu. Zmiana zabezpieczeń wymaga nowej próby na działającym ESP32.

## Wynik

To **gotowe opracowanie dokumentacji publicznej prototypu**, ale z wyraźnie zaznaczonymi brakami do pełnego odtworzenia urządzenia. Nie deklarujemy kompletnego zestawu „build from scratch”. Do tego konieczne są jeszcze: sprawdzenie zależności bibliotek, pełne potwierdzenie schematu sprzętowego i rozstrzygnięcie praw do eksportów SigmaStudio.

## Aktualizacja 18.12.2026 — karta SD

Pięć oryginalnych BMP z `/GRAFIKA/` znajduje się już w publicznym repozytorium. Ich format został zweryfikowany; archiwalne tła, pomiary, presety i logi autora pozostały w prywatnym archiwum.
