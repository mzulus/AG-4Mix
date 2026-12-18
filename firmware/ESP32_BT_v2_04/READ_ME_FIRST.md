# ESP32 #2 Bluetooth A2DP

Źródła po poprawce zgodnej z `esp32 by Espressif Systems 2.0.17` (stary sterownik `driver/i2s.h`).

**Wersja przetestowana przez autora sprzętowo:** skompilowała się i odtwarzała Bluetooth poprawnie (17.12.2026).

**Piny bez zmian:** MCLK GPIO3, BCLK GPIO26, LRCK GPIO25, DOUT GPIO22. Uwaga: GPIO3 jest także RX0; nie zmieniać bez porównania z rzeczywistym okablowaniem. Komentarz `S3` w źródłowym `.ino` ma charakter historyczny — aktualny tor analogowy idzie przez PCM5102 do CS42448.
