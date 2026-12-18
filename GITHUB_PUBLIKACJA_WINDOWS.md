# Publikacja AG 4Mix na GitHub — Windows, najprostszy sposób

Instrukcja bez terminala, w przeglądarce internetowej.

## Przygotowanie

1. Rozpakuj `AG-4Mix_GITHUB_GOTOWE_2026-12-18.zip` w dowolnym miejscu, np. `Dokumenty`.
2. W archiwum znajduje się folder `AG-4Mix` — to jego **zawartość** ma znaleźć się w katalogu głównym repozytorium GitHub.
3. **Nie wrzucaj** pakietu `AG-4Mix_BACKUP_PRIVATE_2026-12-18.zip` ani żadnego oryginalnego archiwum z wygenerowanymi nagłówkami SigmaStudio.

## Sposób najłatwiejszy przy ponad 100 plikach: GitHub Desktop

1. Zainstaluj [GitHub Desktop](https://desktop.github.com/) i zaloguj się na konto GitHub.
2. Rozpakuj archiwum publiczne, tak aby mieć lokalny folder `AG-4Mix`.
3. W GitHub Desktop wybierz `File → Add local repository`, wskaż folder `AG-4Mix`. Jeśli program zaproponuje utworzenie repozytorium w tym katalogu, wybierz tę opcję.
4. Zatwierdź pierwszy commit obejmujący dokumentację i pliki.
5. Kliknij `Publish repository`; nazwę ustaw na `AG-4Mix`, odznacz `Keep this code private` (chcemy publiczne repozytorium), potwierdź.
6. Otwórz `View on GitHub` i sprawdź, czy u góry wyświetla się `README.md` z odnośnikiem `English`.

Oficjalne informacje GitHub: [dodawanie lokalnego repozytorium](https://docs.github.com/en/desktop/adding-and-cloning-repositories/adding-a-repository-from-your-local-computer-to-github-desktop?platform=windows), [publikowanie projektu](https://docs.github.com/en/desktop/adding-and-cloning-repositories/adding-an-existing-project-to-github-using-github-desktop?platform=windows).

## Alternatywa: przeglądarka, bez GitHub Desktop

1. Zaloguj się na `https://github.com`.
2. Kliknij `+` w prawym górnym rogu → `New repository` (Nowe repozytorium).
3. Wpisz `AG-4Mix` jako nazwę; opis: `Modular ADAU1452 DSP audio mixer with Arduino DUE, dual ESP32, Bluetooth and AutoEQ | PL/EN`.
4. Ustaw `Public` — projekt ma być widoczny dla wszystkich.
5. **Nie wybieraj** dodatkowego README, .gitignore ani licencji (wszystkie pliki przygotowano lokalnie; nie wybrano licencji open-source).
6. Kliknij `Create repository`.
7. W nowym repozytorium wybierz `uploading an existing file` lub `Add file → Upload files`.
8. Otwórz lokalny folder `AG-4Mix`, zaznacz **jego zawartość**, przeciągnij na stronę GitHub. Jeśli przeglądarka nie przyjmie wielu plików na raz, podziel na mniejsze paczki (GitHub dopuszcza do 100 plików naraz).
9. W `Commit message` wpisz: `Initial public documentation and firmware sources`.
10. Kliknij `Commit changes` (albo odpowiednią opcję zatwierdzania zmian).
11. Wróć do strony repozytorium; na górze powinien wyświetlać się polski `README.md`, a przy nim link do English.
12. Skopiuj adres URL repozytorium i udostępnij osobom zainteresowanym.

GitHub: [jak utworzyć repozytorium](https://docs.github.com/en/repositories/creating-and-managing-repositories/creating-a-new-repository), [jak dodać pliki](https://docs.github.com/en/repositories/working-with-files/managing-files/adding-a-file-to-a-repository).

## Uzupełnienie karty SD

Oryginalne pięć plików `/GRAFIKA/VU_*.BMP` jest już dołączonych w katalogu `sdcard/GRAFIKA/` i sprawdzonych. Nie kopiuj dodatkowo prywatnych logów, pomiarów i presetów AutoEQ.

## Przed kompilacją przez użytkownika GitHuba

W README jest wyraźnie wskazane, że brak sześciu eksportów `.h` dla ESP32 #1 jest celowy. Użytkownik może je wygenerować na podstawie dołączonych `.dspproj`. Zobacz [`docs/pl/sigmastudio_export_krok_po_kroku.md`](docs/pl/sigmastudio_export_krok_po_kroku.md). **Nie dodawaj tych sześciu wygenerowanych plików do publicznego repo bez rozstrzygnięcia warunków redystrybucji.**
