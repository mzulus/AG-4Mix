# Autorstwo, zakres prac i podziękowania

## Konstruktor i autor urządzenia AG 4Mix

- koncepcja i wymagania funkcjonalne miksera;
- dobór, zakup i połączenie modułów;
- wykonanie urządzenia, zasilania, okablowania i fizycznego prototypu;
- opracowywanie i korygowanie parametrów działania systemu;
- testy praktyczne w rzeczywistym sprzęcie, w tym Bluetooth;
- przekazanie kodu, zdjęć, ustaleń konstrukcyjnych i informacji o działaniu;
- ostateczne decyzje projektowe i odpowiedzialność za sprzęt.

## ChatGPT (OpenAI) — wsparcie twórcze i techniczne

W toku współpracy ChatGPT wspierał projekt m.in. poprzez:

- analizę dostarczonych kodów ESP32 i Arduino DUE;
- proponowanie i opracowywanie poprawek w oprogramowaniu, w tym w obsłudze Bluetooth A2DP i buforów I²S;
- wykrywanie niespójności oraz pomoc w diagnozowaniu błędów kompilacji;
- analizę architektury zasilania i mapowanie połączeń na podstawie programu oraz informacji konstruktora;
- przygotowywanie schematów poglądowych, opisów, instrukcji i dokumentacji PL/EN;
- organizację zawartości repozytorium i opis testów oraz ograniczeń.

**Rozdzielenie odpowiedzialności:** ChatGPT nie zaprojektował ani nie zmontował fizycznego urządzenia, nie wykonał testów pomiarowych i nie odpowiada za bezpieczeństwo elektryczne. Realne próby uruchomienia wykonał autor. Udział ChatGPT oznacza wykorzystanie narzędzia AI, **nie oficjalne partnerstwo ani patronat OpenAI**. Twórcy i inżynierowie OpenAI umożliwili tę współpracę, rozwijając technologię ChatGPT, lecz nie należy im przypisywać bezpośredniego udziału w budowie miksera.

## Źródła i dostawcy

- [BuyDisplay / EastRising — TFT 9″, LT7683 i biblioteka Arduino](https://www.buydisplay.com/low-cost-ips-9-inch-lcd-dislay-1024x600-capacitive-touch-lt7683-w-arduino-library) — na podstawie informacji autora dostawca zgodził się na publikację jego kodu z podaniem nazwy i linku. Nie dołączamy do repozytorium kopii jego bibliotek.
- [Analog Devices — SigmaStudio](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html) — narzędzie używane do przygotowania programu DSP dla ADAU1452.
- [Arduino — IDE](https://www.arduino.cc/en/software), [Due](https://docs.arduino.cc/hardware/due/).
- [Espressif Systems — Arduino-ESP32](https://github.com/espressif/arduino-esp32).
- [Phil Schatzmann — ESP32-A2DP](https://github.com/pschatzmann/ESP32-A2DP) — biblioteka `BluetoothA2DPSink` użyta do odbioru audio BT.
- [Cirrus Logic — CS42448](https://www.cirrus.com/products/cs42448).
- [Texas Instruments — PCM5102A](https://www.ti.com/product/PCM5102A).

Nazwy firm i znaków towarowych są własnością ich właścicieli. Żaden producent nie jest przedstawiany jako sponsor ani oficjalny współtwórca AG 4Mix.
