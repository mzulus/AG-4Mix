# Karta microSD — oryginalne grafiki VU są dołączone

Karta microSD znajduje się **w shieldzie TFT podłączonym do Arduino DUE**. Sygnał CS karty w programie DUE to **D5** (`SD_CS = 5`), a dostęp do danych odbywa się przez interfejs SPI.

## Grafiki VU — pięć sprawdzonych plików

Oryginalne pliki dostarczone z karty działającego miksera są w [`sdcard/GRAFIKA/`](../../sdcard/GRAFIKA/). Wszystkie pięć plików **zostało porównanych z wymaganiami `screen_vu.cpp`**:

| Ścieżka na karcie | Wymiary | Format |
|---|---|---|
| `/GRAFIKA/VU_BG.BMP` | 1024 × 600 | BMP 24-bit, nieskompresowany, top-down |
| `/GRAFIKA/VU_MIC.BMP` | 125 × 108 | BMP 24-bit, nieskompresowany, top-down |
| `/GRAFIKA/VU_BT.BMP` | 133 × 111 | BMP 24-bit, nieskompresowany, top-down |
| `/GRAFIKA/VU_LINE.BMP` | 131 × 109 | BMP 24-bit, nieskompresowany, top-down |
| `/GRAFIKA/VU_SUM.BMP` | 130 × 108 | BMP 24-bit, nieskompresowany, top-down |

![Oryginalne tło VU z karty SD](../assets/gui/vu_bg_from_sd_preview.png)

### Jak przygotować kartę dla nowego miksera

1. Wyłącz zasilanie DUE i urządzenia.
2. Włóż kartę microSD do komputera i sprawdź, czy działa.
3. W jej katalogu głównym utwórz folder **`GRAFIKA`** (jeżeli go nie ma).
4. Skopiuj do niego pięć plików BMP z folderu `sdcard/GRAFIKA/` repozytorium.
5. Zachowaj dokładną pisownię nazw oraz format BMP. Nie zapisuj ponownie plików z edytora grafiki.
6. Bezpiecznie wysuń kartę i włóż ją do shielda Arduino DUE.
7. Po uruchomieniu miksera przejdź do ekranu VU i sprawdź tło oraz podświetlane przyciski MIC / BT / LINE / SUMA.

## Co jeszcze było na otrzymanej karcie

Archiwum `AE_RF.zip` zawierało również 3 wcześniejsze wersje tła (`VU_BG_old.BMP`, `VU_BG_old1.BMP` i aktualne `VU_BG.BMP`), pomiary AutoEQ i presety:

- `AE_L.TXT`, `AE_R.TXT`, `AE_LR.TXT` — sesje strojenia;
- `AE_LF.TXT`, `AE_RF.TXT` — parametry końcowe AutoEQ;
- `M1.TXT`–`M4.TXT` — presety EQ20;
- `MICM1.TXT`–`MICM2.TXT`, `BTM1.TXT`–`BTM2.TXT`, `LNM1.TXT`–`LNM2.TXT` — presety torów MIC, Bluetooth i LINE;
- pliki `.BAK` — kopie bezpieczeństwa;
- `TUNE_LOG.TXT`, `EQ_LOG.TXT` — logi (w przekazanym zrzucie `EQ_LOG.TXT` był pusty).

**Nie umieszczono tych danych sesyjnych w publicznym repozytorium**: są indywidualne dla urządzenia i warunków pomiaru autora. Oryginalne 30 pozycji (29 plików i folder) pozostają dostępne w jego prywatnej kopii archiwum SD. Nie są wymagane do uruchomienia graficznego panelu VU; działający firmware tworzy odpowiednie pliki wynikowe podczas pracy.

## Zakres kontroli

Sprawdzono nazwy i względne ścieżki, strukturę nagłówków BMP, wymiary, głębię 24 bity, brak kompresji oraz ujemną wysokość (top-down). Nie wykonywano niezależnego testu wyświetlania na rzeczywistym TFT.
