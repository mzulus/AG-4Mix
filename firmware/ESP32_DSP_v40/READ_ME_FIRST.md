# ESP32 #1 — sterownik ADAU1452 (V40 M2)

[Otwórz folder szkicu](ADAU1452_ESP32_40_poprawki_02/) · [Plik główny](ADAU1452_ESP32_40_poprawki_02/ADAU1452_ESP32_40_poprawki_02.ino) · [Opis zmian i komend](../../docs/pl/firmware.md)

Skopiuj cały folder `ADAU1452_ESP32_40_poprawki_02` do katalogu szkiców Arduino. Nazwy folderu i pliku `.ino` są już zgodne.

**UWAGA: w publicznym repozytorium brakuje sześciu wygenerowanych nagłówków SigmaStudio `.h`.** Bez nich szkic nie skompiluje się.

Nie są to pliki pominięte przez przypadek. Dołączyliśmy dwa projekty `.dspproj`, które można otworzyć w programie **SigmaStudio 4.7** i z nich wygenerować sześć eksportów.

## Instrukcja dla początkujących (Polski)

[Kliknij tutaj — kompletna instrukcja instalacji, eksportu, skopiowania i sprawdzenia plików `.h`](../../docs/pl/sigmastudio_export_krok_po_kroku.md)

[English guide](../../docs/en/sigmastudio_export_step_by_step.md)

## Co trzeba otrzymać

**MIXER:**

- `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h`
- `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h`
- `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_REG.h`

**TUNING:**

- `ADAU1452_Tuning_IC_1.h`
- `ADAU1452_Tuning_IC_1_PARAM.h`
- `ADAU1452_Tuning_IC_1_REG.h`

Wszystkie sześć umieść **w tym samym katalogu, obok `.ino` i `SigmaStudioFW.h`**. Nie zmieniaj ich nazw.

**Szybkie sprawdzenie:** dwukrotnie kliknij `SPRAWDZ_6_PLIKOW_SIGMASTUDIO.bat` w katalogu szkicu.

**Ostrożność:** zgodność nazw nie potwierdza jeszcze zgodności adresów i wartości parametrów po ponownej kompilacji projektu SigmaStudio. Nie wgrywaj niezbadanych eksportów do działającego miksera bez zachowania kopii sprawdzonego firmware.
