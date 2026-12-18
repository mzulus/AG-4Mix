# AG 4Mix — jak wygenerować brakujące pliki `.h` w SigmaStudio (Windows)

**Przeczytaj przed kompilacją ESP32 sterującego ADAU1452.** Ta instrukcja dotyczy **ESP32 #1 (sterowanie DSP)**, a nie osobnego **ESP32 #2 (Bluetooth)**.

## Dlaczego muszę to zrobić?

W udostępnionym publicznie projekcie AG 4Mix celowo nie umieszczono **sześciu nagłówków `.h` wygenerowanych przez Analog Devices SigmaStudio** z uwagi na ograniczenia redystrybucji zapisane w oryginalnych eksportach. Są to dane programu DSP i adresy parametrów.

**Bez tych plików program `ADAU1452_ESP32_39_poprawki_GUI_1.ino` nie skompiluje się.** Nie jest to błąd pobierania projektu.

Dołączono jednak **oryginalne projekty `.dspproj`**, z których użytkownik może lokalnie wygenerować pliki `.h`. **Nie trzeba pisać kodu C++ ani zmieniać jego nazw.**

> **Ważne:** poprawne nazwy plików nie gwarantują jeszcze identycznej mapy parametrów DSP po ponownej kompilacji SigmaStudio. Eksporty muszą pochodzić z *dołączonych wersji* projektów. Nie zmieniaj schematów ani nazw bloków w SigmaStudio, jeżeli zamierzasz używać oryginalnego firmware v39. Przed wgraniem zweryfikuj kompilację i w razie błędów mapy parametrów nie wgrywaj programu do urządzenia.

## Krok 1 — pobierz i zainstaluj programy

Potrzebujesz komputera z Windows oraz:

| Program | Do czego służy | Oficjalna strona |
|---|---|---|
| **SigmaStudio 4.7 (klasyczny)** | otwieranie `.dspproj` i eksport do `.h` | [Analog Devices — SigmaStudio](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html) |
| **Arduino IDE 2.x** | weryfikacja/kompilacja programu ESP32 | [Arduino — Download](https://www.arduino.cc/en/software) |
| **Pakiet „esp32 by Espressif Systems” 2.0.17** | środowisko ESP32-WROOM używane w prototypie | [Espressif Arduino core](https://github.com/espressif/arduino-esp32) |

**Użyj SigmaStudio 4.7, nie SigmaStudio+.** Przekazane projekty zostały zapisane w środowisku SigmaStudio 4.7. To nie jest instrukcja eksportu z programu SigmaStudio+ (ma inny interfejs i może inną konwencję plików).

**Do generowania nagłówków nie potrzebujesz Arduino IDE**, lecz jest ono potrzebne później do kompilacji. Dla ESP32 Bluetooth została sprzętowo sprawdzona kombinacja Arduino IDE 2.3.5 i Espressif 2.0.17; zachowujemy tę wersję również jako punkt wyjścia dla ESP32 #1, bez automatycznych aktualizacji.

## Krok 2 — przygotuj foldery

1. Pobierz repozytorium AG 4Mix, rozpakuj je.
2. Otwórz folder `AG-4Mix/sigmastudio/projects`. Są tam dwa pliki:

   - `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`
   - `ADAU1452_Tuning.dspproj`

3. Na pulpicie utwórz folder `AG4Mix_Export`, a w nim dwa podfoldery `MIXER` i `TUNING`.
4. Otwórz folder `AG-4Mix/firmware/ESP32_DSP_v39` i pozostaw go pod ręką. To tutaj później trafi sześć plików `.h`.
5. Do pracy w Arduino IDE skopiuj **całą zawartość** tego folderu do nowego folderu szkicu, np.:

   `Dokumenty\Arduino\ADAU1452_ESP32_39_poprawki_GUI_1\`

   Nazwa folderu szkicu powinna odpowiadać nazwie pliku `.ino`, czyli `ADAU1452_ESP32_39_poprawki_GUI_1.ino`.

## Krok 3 — wygeneruj trzy pliki dla MIXER

1. Otwórz **SigmaStudio 4.7**.
2. Wybierz **File → Open** i wskaż `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR.dspproj`.
3. Otwórz schemat DSP; **nie zmieniaj żadnych bloków, połączeń ani parametrów**.
4. Wykonaj kompilację projektu za pomocą dostępnej komendy **Link Compile** (lub **Link Compile Download**, jeżeli środowisko jest podłączone do prawidłowego DSP i świadomie dopuszczasz jego przeprogramowanie). Przed eksportem projekt powinien być poprawnie skompilowany.
5. W menu wybierz **Action → Export System Files** (albo odpowiednią ikonę na pasku).
6. W oknie zapisu **wskaż folder `Pulpit\AG4Mix_Export\MIXER`**.
7. W polu **File name** wpisz dokładnie:

   `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR`

   **Bez `.dspproj`, bez `_IC_1`, bez dodatkowych dopisków.** SigmaStudio samo tworzy odpowiednie końcówki w nazwach eksportów.
8. Zatwierdź eksport. W katalogu MIXER sprawdź obecność tych plików:

| Plik wygenerowany w MIXER | Rola |
|---|---|
| `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h` | dane programu DSP i ładowanie |
| `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h` | adresy parametrów i ustawień |
| `ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_REG.h` | definicje rejestrów DSP |

Program może dodatkowo wygenerować pliki `.hex`, `.params` lub inne. **Nie są potrzebne do wykonania tego kroku w Arduino IDE.**

## Krok 4 — wygeneruj trzy pliki dla TUNING / AutoEQ

Powtórz procedurę z kroku 3, ale tym razem:

1. Otwórz `ADAU1452_Tuning.dspproj`.
2. Skompiluj projekt bez zmieniania bloków.
3. Wybierz **Action → Export System Files**.
4. Wskaż folder `Pulpit\AG4Mix_Export\TUNING`.
5. W polu **File name** wpisz dokładnie: `ADAU1452_Tuning`.
6. W folderze TUNING powinny się pojawić:

| Plik wygenerowany w TUNING | Rola |
|---|---|
| `ADAU1452_Tuning_IC_1.h` | program pomiarowo-strojący DSP |
| `ADAU1452_Tuning_IC_1_PARAM.h` | parametry AutoEQ / TUNING |
| `ADAU1452_Tuning_IC_1_REG.h` | rejestry dla programu TUNING |

**Nie eksportuj obu projektów do tego samego katalogu tymczasowego.** Oddzielne foldery pomagają nie pomylić wersji i nie nadpisać innych plików.

## Krok 5 — skopiuj sześć nagłówków do programu ESP32 #1

1. Otwórz folder `Pulpit\AG4Mix_Export\MIXER`. Zaznacz **tylko trzy** pliki `.h` z tabeli MIXER, skopiuj je (`Ctrl+C`).
2. Przejdź do folderu szkicu:

   `Dokumenty\Arduino\ADAU1452_ESP32_39_poprawki_GUI_1\`

3. Wklej pliki (`Ctrl+V`).
4. Następnie skopiuj **trzy** pliki `.h` z folderu `Pulpit\AG4Mix_Export\TUNING` **do tego samego folderu szkicu**.
5. **Nie twórz podfolderów** typu `MIXER` czy `TUNING` *wewnątrz folderu szkicu*. Wszystkie sześć `.h` ma leżeć **obok** `.ino`, `.cpp`, pozostałych `.h` i pliku `SigmaStudioFW.h`.
6. **Nie zastępuj pliku `SigmaStudioFW.h`** plikiem z nowego eksportu SigmaStudio; w repozytorium znajduje się projektowa wersja używana do komunikacji z DSP.
7. **Nie zmieniaj nazw żadnych plików `.h`**. Jeżeli nazwy eksportowanych plików są inne niż podane, wróć do kroków 3–4 i ponów eksport z poprawną nazwą w polu **File name**.

Prawidłowy fragment katalogu szkicu:

```text
ADAU1452_ESP32_39_poprawki_GUI_1/
  ADAU1452_ESP32_39_poprawki_GUI_1.ino
  ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h
  ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h
  ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_REG.h
  ADAU1452_Tuning_IC_1.h
  ADAU1452_Tuning_IC_1_PARAM.h
  ADAU1452_Tuning_IC_1_REG.h
  SigmaStudioFW.h
  esp32_due_link.cpp
  auto_tune.cpp
  ... pozostałe pliki szkicu
```

## Krok 6 — sprawdź pliki (bez wgrywania programu)

1. W folderze szkicu znajdź plik **`SPRAWDZ_6_PLIKOW_SIGMASTUDIO.bat`** (dostarczony z repozytorium).
2. Kliknij go dwukrotnie. Powinien pokazać sześć komunikatów `OK` i podsumowanie `6/6`.
3. Ten skrypt **niczego nie zmienia i nie wgrywa** — sprawdza jedynie nazwy i obecność plików.
4. Jeżeli widzisz `BRAK`, wróć do kroku 5.

> Test `6/6` oznacza **wyłącznie obecność sześciu plików**. Nie sprawdza poprawności ich zawartości ani zgodności map parametrów z kodem v39.

## Krok 7 — sprawdź kompilację ESP32 #1

1. Otwórz Arduino IDE.
2. Wybierz **Plik → Otwórz** i wskaż plik `ADAU1452_ESP32_39_poprawki_GUI_1.ino` z przygotowanego folderu szkicu.
3. W **Narzędzia → Płytka** wybierz **ESP32 Dev Module** (pakiet **esp32 by Espressif Systems**, nie `Arduino ESP32 Boards`).
4. W Menedżerze płytek sprawdź wersję **2.0.17**. Nie aktualizuj pakietu tylko dlatego, że istnieje nowsza wersja.
5. Kliknij **Weryfikuj** (ikona ✓) — na tym etapie **nie klikaj „Wgraj”**.
6. Jeżeli kompilacja zakończy się poprawnie, nagłówki są przynajmniej syntaktycznie i symbolicznie zgodne z tym szkicem. Późniejsze testy na fizycznym DSP nadal są konieczne.

## Najczęstsze problemy

| Komunikat / sytuacja | Co zrobić |
|---|---|
| `No such file or directory: ..._IC_1.h` | sprawdź folder szkicu, nazwy plików i wynik BAT `6/6` |
| `..._IC_1_REG.h: No such file` | nie skopiowano odpowiedniego trzeciego nagłówka rejestrów |
| `..._IC_1_PARAM.h: No such file` | brakuje pliku parametrów — wygeneruj/exportuj jeszcze raz |
| `... was not declared in this scope` / nieznany `MOD_...` | prawdopodobnie inna wersja schematu lub inne adresy/algorytmy; nie poprawiaj przez zgadywanie nazw i adresów |
| przycisk **Export System Files** nieaktywny | sprawdź, czy kompilacja projektu zakończyła się prawidłowo oraz czy konfiguracja DSP jest kompletna; nie zmieniaj projektu na ślepo |
| plik eksportu ma dodatkowe `_IC_1_IC_1` albo inne przedrostki | wpisz w polu zapisu dokładnie wskazaną nazwę bazową, nie końcową nazwę pliku `.h` |
| kompilacja przechodzi, DSP nie działa | nie jest to dowód prawidłowej mapy; sprawdź zgodność wersji, zasilanie, I²C i ładowanie bezpiecznie przed testem audio |

**Nie podmieniaj plików DSP w działającym mikserze bez zachowania kopii sprawdzonego firmware.** Wygenerowane na nowo dane mogą różnić się od eksportów, z którymi testowano prototyp.

## Dokumentacja producenta

- [Analog Devices — SigmaStudio 4.7, pobieranie](https://www.analog.com/en/resources/evaluation-hardware-and-software/embedded-development-software/ss_sigst_02.html)
- [Analog Devices — Export Program and Parameters](https://wiki.analog.com/resources/tools-software/sigmastudio/usingsigmastudio/exportprogramandparameterdata)
- [Analog Devices — Interfacing SigmaDSP Processors with a Microcontroller](https://wiki.analog.com/resources/tools-software/sigmastudio/tutorials/microcontroller)
- [Arduino — pobieranie IDE](https://www.arduino.cc/en/software)
- [Espressif — Arduino-ESP32](https://github.com/espressif/arduino-esp32)
