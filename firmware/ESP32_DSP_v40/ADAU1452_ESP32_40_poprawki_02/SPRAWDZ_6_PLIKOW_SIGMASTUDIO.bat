@echo off
setlocal EnableExtensions
cd /d "%~dp0"
title AG 4Mix - Sprawdzanie eksportow SigmaStudio
set "COUNT=0"
set "MISSING=0"
echo.
echo AG 4Mix - sprawdzanie 6 plikow SigmaStudio .h
 echo Folder: %CD%
echo.
if exist "ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h" (echo [OK]   ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h & set /a COUNT+=1) else (echo [BRAK] ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1.h & set /a MISSING+=1)
if exist "ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h" (echo [OK]   ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h & set /a COUNT+=1) else (echo [BRAK] ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_PARAM.h & set /a MISSING+=1)
if exist "ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_REG.h" (echo [OK]   ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_REG.h & set /a COUNT+=1) else (echo [BRAK] ADAU1452_Mixer_Analog_Digital_Mic_02_XLR_IC_1_REG.h & set /a MISSING+=1)
if exist "ADAU1452_Tuning_IC_1.h" (echo [OK]   ADAU1452_Tuning_IC_1.h & set /a COUNT+=1) else (echo [BRAK] ADAU1452_Tuning_IC_1.h & set /a MISSING+=1)
if exist "ADAU1452_Tuning_IC_1_PARAM.h" (echo [OK]   ADAU1452_Tuning_IC_1_PARAM.h & set /a COUNT+=1) else (echo [BRAK] ADAU1452_Tuning_IC_1_PARAM.h & set /a MISSING+=1)
if exist "ADAU1452_Tuning_IC_1_REG.h" (echo [OK]   ADAU1452_Tuning_IC_1_REG.h & set /a COUNT+=1) else (echo [BRAK] ADAU1452_Tuning_IC_1_REG.h & set /a MISSING+=1)

echo.
echo Znaleziono: %COUNT% / 6
if "%MISSING%"=="0" (
  echo Wszystkie 6 nazw wystepuje w tym folderze.
  echo UWAGA: sprawdzono tylko obecnosc, nie zgodnosc zawartosci!
) else (
  echo BRAKUJE plikow. Wygeneruj je w SigmaStudio 4.7.
  echo W repozytorium: docs/pl/sigmastudio_export_krok_po_kroku.md
)
echo.
pause
endlocal
