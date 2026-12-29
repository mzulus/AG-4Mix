# Firmware — trzy odrębne programy

| Jednostka | Katalog | Stan |
|---|---|---|
| Arduino DUE | [`firmware/Arduino_DUE_v39/`](../../firmware/Arduino_DUE_v39/) | Źródła z rewizji 39; pełnej kompilacji tutaj nie wykonano |
| ESP32 #1 / ADAU1452 | [ESP32 V40 M2](../../firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/) | Arduino-ESP32 2.0.17. Do kompilacji potrzeba sześciu zgodnych nagłówków SigmaStudio. |
| ESP32 #2 / Bluetooth | [`firmware/ESP32_BT_v2_04/`](../../firmware/ESP32_BT_v2_04/) | Użytkownik potwierdził kompilację i poprawne działanie BT na sprzęcie |

## ESP32 #1 · V40 M2

Otwórz [szkic sterownika ADAU1452](../../firmware/ESP32_DSP_v40/ADAU1452_ESP32_40_poprawki_02/ADAU1452_ESP32_40_poprawki_02.ino) po dodaniu sześciu nagłówków. Sterownik zachowuje stałe wzmocnienie przy przełączaniu limiterów BT, LINE i SUMY oraz EQ20 na SUMIE. Przy płaskim EQ20 przełączenie nie powinno zmieniać poziomu sygnału. Podbicie pasm i praca limitera nadal wpływają na poziom.

Po każdym załadowaniu programu miksera sterownik ustawia `Gain1_14` na 1 i sprawdza wynik. Autor potwierdził na prototypie wyrównanie poziomów SUMY przy 1 kHz, płaskim EQ20 i wyłączonych limiterach.

### Monitor portu szeregowego ESP32 #1

Ustaw 115200 bit/s i zakończ każdą komendę klawiszem Enter.

| Komenda | Działanie |
|---|---|
| `MONITOR 0` | Tryb domyślny po restarcie. Zatrzymuje dodatkowe pomiary i rutynowe logi. Błędy, sterowanie i wskaźniki VU oraz CLIP pozostają aktywne. |
| `MONITOR 1` | Włącza diagnostykę. Po przełączeniu limitera BT, LINE lub SUMY przez 30 s rejestruje poziomy BT, LINE, SUMY i AUX. |
| `MONITOR` | Pokazuje bieżący tryb i stan pomiaru. |
| `H` | Wyświetla listę komend. |

## Bluetooth — nie zmieniać działającego środowiska

- Arduino IDE: **2.3.5**.
- Pakiet płytki: **esp32 by Espressif Systems 2.0.17** (a nie `Arduino ESP32 Boards`).
- Płytka: **ESP32 Dev Module**, flash **4 MB**, PSRAM wyłączone.
- Sterownik I²S w kodzie: `driver/i2s.h` zgodny z Arduino-ESP32 2.x.
- Piny bez zmian: MCLK GPIO3, BCLK GPIO26, LRCK GPIO25, DOUT GPIO22.
- Stały headroom `−15 dB` na wyjściu BT; wyjście stereo 44,1 kHz.

### Wynik podany przez autora

- Kompilacja: 1 113 977 B flash (**84% partycji aplikacji**) i 44 336 B RAM (**13% pamięci statycznej**) — na podstawie zrzutu z Arduino IDE.
- Test na fizycznej płytce: „BT działa bez zarzutu” (17.12.2026).

Nie przeprowadzono w tym pakiecie niezależnego pomiaru jakości audio ani pełnego testu kompilacji trzech programów na identycznych zestawach bibliotek.

## Zależności

- DUE: Arduino SAM core, `SPI`, `SD`, `Wire`, biblioteka `LCD.h` dostarczana przez BuyDisplay.
- ESP32 #1: Arduino-ESP32 2.x, `Wire`, `Preferences`; program wymaga wersyjnie zgodnych eksportów SigmaStudio.
- ESP32 #2: Arduino-ESP32 **2.0.17**, [ESP32-A2DP (Phil Schatzmann)](https://github.com/pschatzmann/ESP32-A2DP) dostarczająca `BluetoothA2DPSink`, FreeRTOS i legacy I²S. Dokładna wersja biblioteki A2DP ze środowiska autora nie została wyeksportowana.

Nie dołączamy kopii bibliotek producentów bez odpowiedniej licencji. Podane wersje innych bibliotek wymagają w razie potrzeby odtworzenia ze środowiska autora.

## Projekty SigmaStudio

Do publicznego repozytorium dołączono:

- `sigmastudio/projects/ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`
- `sigmastudio/projects/ADAU1452_Tuning.dspproj`

Pozwala to prześledzić i lokalnie odtworzyć eksporty wymagane przez firmware ESP32 #1.


## Generowanie plików `.h`

[**Polski: instrukcja generowania plików `.h` krok po kroku**](sigmastudio_export_krok_po_kroku.md)
