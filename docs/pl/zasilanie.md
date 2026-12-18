# Zasilanie i prowadzenie masy

- Jeden główny zasilacz **12 V DC**.
- Trzy niezależne przetwornice **12→5 V** (A / DSP, B / 2 × ESP32 + DAC, C / DUE + TFT + shield + joystick).
- Wszystkie masy łączą się w pojedynczym punkcie GND głównego zasilacza (**gwiazda**).
- Filtracja na zasilaniu każdego modułu: **ferryt + 47 µF + 100 nF**.
- Raspberry Pi usunięte z projektu; **brak bezpieczników topikowych w prototypie**.

> Grafika ma charakter orientacyjny. Poszczególne płytki mogą mieć stabilizatory 3,3 V, a ich wejścia 5 V i VIN nie muszą być zamienne. Nie podawaj 5 V na piny 3V3 ani inne sygnały. Obecność gwiazdy w zasilaniu nie wyklucza dodatkowych połączeń mas przez ekrany i kable sygnałowe.

![Schemat zasilania](../../hardware/diagrams/01_ZASILANIE_OBRAZKOWE.png)
