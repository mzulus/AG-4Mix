# ESP32 #1 — sterownik ADAU1452 (firmware v39)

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
