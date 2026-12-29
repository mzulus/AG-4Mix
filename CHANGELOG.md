# Historia zmian

## 2026-12-29 · ESP32 sterujący ADAU1452 · V40 M2

- Wyrównano wzmocnienie przy przełączaniu limiterów BT, LINE i SUMY oraz płaskiego EQ20 na SUMIE. SafeLoad przełącza obie wagi każdego z tych torów w jednej operacji.
- Po załadowaniu programu miksera ESP32 ustawia i sprawdza `Gain1_14 = 1`.
- Domyślny tryb `MONITOR 0` ogranicza logi i dodatkowe odczyty DSP. [Instrukcja diagnostyki](docs/pl/firmware.md).

## Wcześniejsze zmiany

- 2026-12-18 — przygotowanie pakietu publicznego PL/EN; dokładne przypisania pinów; oddzielne ilustracje; kredyty i źródła producentów; dokumentacja karty SD; wydzielenie 6 eksportów SigmaStudio do prywatnej kopii ze względu na treść ich licencji; usunięcie starych, mylących schematów z wydania publicznego.
- 2026-12-17 — próba programu Bluetooth 2.04 na ESP32-WROOM, kompilacja i działający odtwarzacz BT.
- 2026-12-16 — konsolidacja kodu DUE v39, DSP v39 i zdjęć prototypu.
- 2026-12-18 (update 2): added SigmaStudio `.dspproj` source projects, improved block-diagram screenshots, added the “Seting” screen shot, and reserved explicit placeholders for future microSD contents.

- 2026-12-18 (SigmaStudio guide): added exact six-file names, export base names matching both `.dspproj` projects, beginner PL/EN instructions, safe location and file-presence BAT checker. Firmware source and GPIO mappings unchanged.

- 2026-12-18 (SD): added five authentic VU BMP files from the author's SD card, verified bitmap headers, updated PL/EN docs and included screenshot preview. AutoEQ logs/presets kept in private backup.
