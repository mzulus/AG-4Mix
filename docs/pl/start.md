# Zacznij tutaj — wersja dla początkujących

## 1. Co oglądasz?

AG 4Mix to mikser audio z procesorem DSP. Program sterujący jest rozdzielony na trzy płytki z własnym oprogramowaniem:

1. **Arduino DUE** — ekran, dotyk, joystick, menu.
2. **ESP32 #1** — sterownik ADAU1452 i AutoEQ.
3. **ESP32 #2** — odbiornik Bluetooth i wyjście audio do DAC.

## 2. Najpierw poznaj schematy

- [Zasilanie](../../hardware/diagrams/01_ZASILANIE_OBRAZKOWE.png)
- [Sterowanie i audio](../../hardware/diagrams/02_SYGNALY_STEROWANIA_I_AUDIO.png)
- [Fotografie prototypu](../../hardware/photos/construction/)

## 3. Co można odtworzyć z dokumentacji?

Znajdziesz kod programu, większość przypisań pinów mikrokontrolerów, opis toru Bluetooth, zasilania i ekranów. Nie da się jeszcze odtworzyć gotowego urządzenia wyłącznie z publicznych źródeł: pięć oryginalnych grafik VU z karty SD jest już dołączonych; sześć eksportów SigmaStudio `.h` nadal trzeba wygenerować lokalnie, a pełne okablowanie wymaga dodatkowego potwierdzenia.

## 4. Bezpieczeństwo

Nie podawaj 12 V bezpośrednio na moduły z wejściem 5 V. Nie podawaj 5 V na piny GPIO 3,3 V. Zanim podłączysz moduły, zmierz napięcia każdej przetwornicy i sprawdź polaryzację.

- Zobacz też: `sigmastudio.md` — projekty SigmaStudio i zrzuty bloków DSP.


## Generowanie plików `.h`

[**Polski: instrukcja generowania plików `.h` krok po kroku**](sigmastudio_export_krok_po_kroku.md)
