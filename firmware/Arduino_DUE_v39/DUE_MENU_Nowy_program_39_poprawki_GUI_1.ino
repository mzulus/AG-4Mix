/*************************************************
 *  Arduino DUE (Programming Port)
 *  Menu Mikser - budowa 
 *************************************************/

#include <SPI.h>
#include <SD.h>
#include <Arduino.h>
#include "joystick.h"
#include "touch_gt9271.h"
#include "due_esp32_link.h"

// ───── ekrany ──────────────────────────────────
#include "screen_boot.h"
#include "screen_spectrum.h"
#include "screen_tuning.h"
#include "screen_eq20.h"
#include "screens.h"
#include "protocol.h"
#include "screen_mikser.h"
#include "screen_seting.h"
#include "screen_eq6_mic.h"
#include "screen_eq5_bt.h"
#include "screen_eq5_line.h"
#include "screen_vu.h"
#include "screen_limiter_bt.h"
#include "screen_limiter_line.h"
#include "screen_limiter_sum.h"
#include "screen_limiter_mic.h"

ScreenID currentScreen = BOOT;
static bool gGuiTouchDown = false;

// Stan kontaktu dla wypelnienia wykresow EQ5, bez dodatkowego odczytu GT9271.
bool guiTouchIsDown() { return gGuiTouchDown; }

void sendFrame(char type, const char *payload)
{
#if LOG_UART1
  Serial.print(F("[TX] "));
  Serial.print(type);
  Serial.print(',');
  Serial.println(payload);
#endif

  Serial1.write(STX);
  Serial1.write(type);
  Serial1.print(payload);
  Serial1.write(ETX);
}

// ───── stałe ───────────────────────────────────
#define BAUD_USB      115200
#define BAUD_UART1    57600

#define LOG_UART1   1
#define SD_CS       5

// ───── deklaracje ──────────────────────────────
void receiveSpectrumLine(const String &line);
void handleTuningLine(const String &line);
void handleEQ20();
void updateSpectrumScreen();
void drawEQ20Screen();
void drawVuMeterScreen();

// ───── funkcja zmiany ekranu ──────────────────
void setScreen(ScreenID next) {
  if (currentScreen == next) return;
  dueEsp32LinkFlushEqDrag(); // Finish MIXER edit before changing screen/mode.
  currentScreen = next;
  if (next == MIXER) mixerMultiTouchReset(gGuiTouchDown);

  switch (next) {
    case SPECTRUM:
      drawSpectrumScreen();
      break;

    case TUNING:
      initTuningScreen();
      break;

    case EQ20:
      drawEQ20Screen();
      break;

    case MIXER:
      drawMixerScreen();
      break;

    case SETING:
      drawSetingScreen();
      break;

    case SCREEN_EQ6_MIC:
      drawEQ6MicScreen();
      break;

    case SCREEN_EQ5_BT:
      drawEQ5BtScreen();
      break;

    case SCREEN_EQ5_LINE:
      drawEQ5LineScreen();
      break;

    case SCREEN_LIMITER_BT:
      drawLimiterBtScreen(gGuiTouchDown);
      break;

    case SCREEN_LIMITER_LINE:
      drawLimiterLineScreen(gGuiTouchDown);
      break;

    case SCREEN_LIMITER_SUM:
      drawLimiterSumScreen(gGuiTouchDown);
      break;

    case SCREEN_LIMITER_MIC:
      drawLimiterMicScreen(gGuiTouchDown);
      break;

    case VU_METER:
      drawVuMeterScreen();
      break;

    default:
      break;
  }
}

/****************  SETUP  ***********************/
void setup() {
  Serial.begin(BAUD_USB);
  uint32_t _t0 = millis();
  while (!Serial && (millis() - _t0 < 2000)) { }

  Serial.println("[3Mixer DUE] LINE_AD_FIX_02");
  Serial.print("RX buffer size = ");
  Serial.println(SERIAL_RX_BUFFER_SIZE);

  Serial1.begin(57600);
  Serial.println("Serial1 ready");

  dueEsp32LinkBegin();

  initJoystick();
  initTouchGT9271();

  if (!SD.begin(SD_CS))
    Serial.println("⚠️  SD card init ERROR!");
  else
    Serial.println("✅ SD ready");

  initBootScreen();
  delay(1500);

  setScreen(MIXER);

#if LOG_G_TO_SD
  static File gLogFile;
  gLogFile = SD.open("/EQ20_G.LOG", FILE_WRITE);
  if (!gLogFile) Serial.println("[SD] Nie mogę otworzyć EQ20_G.LOG");
#endif
}

/****************  LOOP  ************************/
void loop() {
  dueEsp32LinkUpdate();

  // -------------------------------------------------
  // Dotyk GT9271 - przyciski + przeciaganie elementow MIKSER
  // -------------------------------------------------
  static bool touchWasDown = false;

  static bool draggingEQ6MicSlider = false;
  static bool draggingEQ5BtSlider = false;
  static bool draggingEQ5LineSlider = false;
  static bool draggingEQ20Slider = false;

  static bool draggingSubBassHz = false;
  static bool draggingSubBassDb = false;

  static bool draggingMicGain = false;
  static bool draggingBluetoothGain = false;
  static bool draggingLineGain = false;
  static bool draggingMicDoubler = false;

  static bool draggingMicFader = false;
  static bool draggingBluetoothFader = false;
  static bool draggingLineFader = false;
  static bool draggingAuxFader = false;
  static bool draggingSumFader = false;

  static bool buttonAlreadyHandled = false;

  static uint32_t lastTouchMoveMs = 0;
  static uint32_t lastButtonTouchMs = 0;
  static uint32_t lastTouchSeenMs = 0;

  // GT9271 sygnalizuje kolejne probki impulsem INT. Miedzy probkami INT moze
  // na chwile wrocic do HIGH mimo ze palec nadal lezy na ekranie.
  // Nie traktujemy takiej krotkiej przerwy jako TOUCH RELEASE.
  static const uint32_t TOUCH_RELEASE_GRACE_MS = 90;
  static const uint32_t EQ4_TOUCH_MOVE_MS = 25;

  if (currentScreen == SETING) {
    touchWasDown = settingTouchUpdate();
    gGuiTouchDown = touchWasDown;
  } else if (currentScreen == MIXER) {
    touchWasDown = mixerMultiTouchUpdate();
    gGuiTouchDown = touchWasDown;
  } else {
  GT9271TouchPoint tp;

  // EQ i VU wymagaja jawnego raportu puszczenia palca.
  // VU: szybki dwuklik LINE nie moze zalezec od 90 ms okna zwolnienia.
  // Pozostale ekrany zachowuja dotychczasowa obsluge.
  bool eqTouchScreen = currentScreen == VU_METER || currentScreen == EQ20 || currentScreen == SCREEN_EQ6_MIC ||
                       currentScreen == SCREEN_EQ5_BT || currentScreen == SCREEN_EQ5_LINE ||
                       currentScreen == SCREEN_LIMITER_BT || currentScreen == SCREEN_LIMITER_LINE || currentScreen == SCREEN_LIMITER_MIC;
  GT9271TouchEvent eqTouchEvent = GT9271_NO_DATA;
  bool gotTouchSample;
  if (eqTouchScreen) {
    eqTouchEvent = readTouchGT9271Event(tp);
    gotTouchSample = eqTouchEvent == GT9271_CONTACT;
  } else {
    gotTouchSample = readTouchGT9271(tp);
  }
  if (gotTouchSample) {
    gGuiTouchDown = true;
    lastTouchSeenMs = millis();

    if (!touchWasDown) {
      touchWasDown = true;
      buttonAlreadyHandled = false;

      if (currentScreen == SCREEN_LIMITER_MIC) {
        handleLimiterMicTouch(true, tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_LIMITER_SUM) {
        handleLimiterSumTouch(true, tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_LIMITER_LINE) {
        handleLimiterLineTouch(true, tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_LIMITER_BT) {
        handleLimiterBtTouch(true, tp.x, tp.y);
      }
      else if (currentScreen == VU_METER) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingEQ20Slider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;

        // LINE sam rozpoznaje dwa oddzielne, krotkie kontakty.
        // Pozostale przyciski zachowuja filtr 300 ms.
        const bool lineTap = vuLineButtonHit(tp.x, tp.y);
        if (!lineTap) vuCancelLineTap();
        if (!buttonAlreadyHandled && (lineTap || millis() - lastButtonTouchMs >= 300)) {
          buttonAlreadyHandled = true;
          lastButtonTouchMs = millis();
          handleVuMeterTouchDown(tp.x, tp.y);
        }
      }
      else if (currentScreen == EQ20 && eq20TouchIsSlider(tp.x, tp.y)) {
        draggingEQ20Slider = true;
        handleEQ20SliderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == EQ20) {
        draggingEQ20Slider = false;
        handleEQ20TouchDown(tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_EQ6_MIC && eq6MicTouchIsSlider(tp.x, tp.y)) {
        draggingEQ6MicSlider = true;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleEQ6MicSliderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_EQ6_MIC) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;

        if (!buttonAlreadyHandled && (millis() - lastButtonTouchMs >= 300)) {
          buttonAlreadyHandled = true;
          lastButtonTouchMs = millis();
          handleEQ6MicTouchDown(tp.x, tp.y);
        }
      }
      else if (currentScreen == SCREEN_EQ5_BT && eq5BtTouchIsSlider(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = true;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleEQ5BtSliderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_EQ5_BT) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;

        if (!buttonAlreadyHandled && (millis() - lastButtonTouchMs >= 300)) {
          buttonAlreadyHandled = true;
          lastButtonTouchMs = millis();
          handleEQ5BtTouchDown(tp.x, tp.y);
        }
      }
      else if (currentScreen == SCREEN_EQ5_LINE && eq5LineTouchIsSlider(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = true;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleEQ5LineSliderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_EQ5_LINE) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;

        if (!buttonAlreadyHandled && (millis() - lastButtonTouchMs >= 300)) {
          buttonAlreadyHandled = true;
          lastButtonTouchMs = millis();
          handleEQ5LineTouchDown(tp.x, tp.y);
        }
      }
      else if (currentScreen == MIXER && mixerMicDoublerEditActive()) {
        // Popup Doublera jest modalny: caly dotyk w MIXER przejmuje okno.
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicDoubler = mixerTouchIsMicDoublerBar(tp.x, tp.y);
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;

        handleMixerMicDoublerTouchDown(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsSubBassHz(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = true;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleMixerSubBassHzTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsSubBassDb(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = true;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleMixerSubBassDbTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsMicGain(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = true;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleMixerMicGainTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsBluetoothGain(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = true;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleMixerBluetoothGainTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsLineGain(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = true;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleMixerLineGainTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsMicFader(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = true;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleMixerMicFaderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsBluetoothFader(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = true;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleMixerBluetoothFaderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsLineFader(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = true;
        draggingAuxFader = false;
        draggingSumFader = false;
        handleMixerLineFaderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsAuxFader(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = true;
        draggingSumFader = false;
        handleMixerAuxFaderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == MIXER && mixerTouchIsSumFader(tp.x, tp.y)) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = true;
        handleMixerSumFaderTouchDrag(tp.x, tp.y);
      }
      else if (currentScreen == TUNING) {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;

        if (!buttonAlreadyHandled && (millis() - lastButtonTouchMs >= 300)) {
          buttonAlreadyHandled = true;
          lastButtonTouchMs = millis();
          handleTuningTouchDown(tp.x, tp.y);
        }
      }
      else {
        draggingEQ6MicSlider = false;
        draggingEQ5BtSlider = false;
        draggingEQ5LineSlider = false;
        draggingSubBassHz = false;
        draggingSubBassDb = false;
        draggingMicGain = false;
        draggingBluetoothGain = false;
        draggingLineGain = false;
        draggingMicFader = false;
        draggingBluetoothFader = false;
        draggingLineFader = false;
        draggingAuxFader = false;
        draggingSumFader = false;

        if (!buttonAlreadyHandled && (millis() - lastButtonTouchMs >= 300)) {
          buttonAlreadyHandled = true;
          lastButtonTouchMs = millis();
          handleMixerTouchDown(tp.x, tp.y);
        }
      }

    } else {

      if (currentScreen == VU_METER) {
        handleVuMeterTouchMove(tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_LIMITER_MIC) {
        handleLimiterMicTouch(true, tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_LIMITER_SUM) {
        handleLimiterSumTouch(true, tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_LIMITER_LINE) {
        handleLimiterLineTouch(true, tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_LIMITER_BT) {
        // Forward every CONTACT, including movement while already pressed.
        handleLimiterBtTouch(true, tp.x, tp.y);
      }
      else if (currentScreen == SCREEN_EQ6_MIC) {
        if (millis() - lastTouchMoveMs >= 60) {
          lastTouchMoveMs = millis();

          if (draggingEQ6MicSlider) {
            handleEQ6MicSliderTouchDrag(tp.x, tp.y);
          }
        }
      }
      else if (currentScreen == SCREEN_EQ5_BT) {
        if (millis() - lastTouchMoveMs >= EQ4_TOUCH_MOVE_MS) {
          lastTouchMoveMs = millis();

          if (draggingEQ5BtSlider) {
            handleEQ5BtSliderTouchDrag(tp.x, tp.y);
          }
        }
      }
      else if (currentScreen == EQ20) {
        if (millis() - lastTouchMoveMs >= 60) {
          lastTouchMoveMs = millis();

          if (draggingEQ20Slider) {
            handleEQ20SliderTouchDrag(tp.x, tp.y);
          }
        }
      }
      else if (currentScreen == SCREEN_EQ5_LINE) {
        if (millis() - lastTouchMoveMs >= EQ4_TOUCH_MOVE_MS) {
          lastTouchMoveMs = millis();

          if (draggingEQ5LineSlider) {
            handleEQ5LineSliderTouchDrag(tp.x, tp.y);
          }
        }
      }
      else if (currentScreen == MIXER) {
        if (millis() - lastTouchMoveMs >= 60) {
          lastTouchMoveMs = millis();

          if (draggingMicDoubler) {
            handleMixerMicDoublerTouchDrag(tp.x, tp.y);
          }
          else if (draggingSubBassHz) {
            handleMixerSubBassHzTouchDrag(tp.x, tp.y);
          }
          else if (draggingSubBassDb) {
            handleMixerSubBassDbTouchDrag(tp.x, tp.y);
          }
          else if (draggingMicGain) {
            handleMixerMicGainTouchDrag(tp.x, tp.y);
          }
          else if (draggingBluetoothGain) {
            handleMixerBluetoothGainTouchDrag(tp.x, tp.y);
          }
          else if (draggingLineGain) {
            handleMixerLineGainTouchDrag(tp.x, tp.y);
          }
          else if (draggingMicFader) {
            handleMixerMicFaderTouchDrag(tp.x, tp.y);
          }
          else if (draggingBluetoothFader) {
            handleMixerBluetoothFaderTouchDrag(tp.x, tp.y);
          }
          else if (draggingLineFader) {
            handleMixerLineFaderTouchDrag(tp.x, tp.y);
          }
          else if (draggingAuxFader) {
            handleMixerAuxFaderTouchDrag(tp.x, tp.y);
          }
          else if (draggingSumFader) {
            handleMixerSumFaderTouchDrag(tp.x, tp.y);
          }
        }
      }
    }

  } else if (eqTouchScreen ? (eqTouchEvent == GT9271_RELEASE)
                           : (!touchWasDown || (millis() - lastTouchSeenMs >= TOUCH_RELEASE_GRACE_MS))) {
    gGuiTouchDown = false;
    if (currentScreen == VU_METER) handleVuMeterTouchRelease();
    if (currentScreen == SCREEN_LIMITER_BT) handleLimiterBtTouch(false, 0, 0);
    if (currentScreen == SCREEN_LIMITER_LINE) handleLimiterLineTouch(false, 0, 0);
    if (currentScreen == SCREEN_LIMITER_SUM) handleLimiterSumTouch(false, 0, 0);
    if (currentScreen == SCREEN_LIMITER_MIC) handleLimiterMicTouch(false, 0, 0);
    // EQ: jawny raport puszczenia. Pozostale ekrany: dotychczasowe okno 90 ms.
    if (touchWasDown && currentScreen == EQ20) {
      handleEQ20TouchRelease();
    }

    if (touchWasDown && currentScreen == SCREEN_EQ6_MIC) {
      handleEQ6MicTouchRelease();
    }

    if (touchWasDown && currentScreen == SCREEN_EQ5_BT) {
      handleEQ5BtTouchRelease();
    }

    if (touchWasDown && currentScreen == SCREEN_EQ5_LINE) {
      handleEQ5LineTouchRelease();
    }

    touchWasDown = false;

    draggingEQ6MicSlider = false;
    draggingEQ5BtSlider = false;
    draggingEQ5LineSlider = false;
    draggingEQ20Slider = false;

    draggingSubBassHz = false;
    draggingSubBassDb = false;

    draggingMicGain = false;
    draggingBluetoothGain = false;
    draggingLineGain = false;
    draggingMicDoubler = false;

    draggingMicFader = false;
    draggingBluetoothFader = false;
    draggingLineFader = false;
    draggingAuxFader = false;
    draggingSumFader = false;

    buttonAlreadyHandled = false;
  }

  } // single-touch path for screens other than MIXER

  /*-------------------------------------------------
   * 1) Stary odbiór ramek po Serial1 zostawiamy
   *    na razie bez zmian
   *------------------------------------------------*/
  static String buf = "";
  static bool   inPkt = false;
  static char   pktType = '?';

  while (Serial1.available()) {
    char c = Serial1.read();

    if (c == STX) {
      inPkt = true;
      pktType = '?';
      buf = "";

      while (!Serial1.available()) delay(1);
      pktType = Serial1.read();
      continue;
    }

    if (!inPkt) continue;

    if (c == ETX) {
      inPkt = false;

      switch (pktType) {
        case TYPE_S:
          receiveSpectrumLine(buf);
          break;

        case TYPE_T:
          handleTuningLine(buf);
          break;

        case TYPE_G:
          handleFramePayload(buf);
          break;

        default:
          Serial.print("[WARN] EQ20 – nieznany typ ramki: ");
          Serial.println(pktType);
          break;
      }

      continue;
    }

    buf += c;
  }

  /*-------------------------------------------------
   * 2) Odświeżanie aktywnego ekranu
   *------------------------------------------------*/
  switch (currentScreen) {
    case BOOT:
      break;

    case SPECTRUM:
      updateSpectrumScreen();
      handleSpectrumScreen();
      break;

    case TUNING:
      handleTuningJoystick();
      break;

    case EQ20:
      handleEQ20();
      break;

    case SCREEN_LIMITER_BT:
      handleLimiterBtScreen();
      break;

    case SCREEN_LIMITER_LINE:
      handleLimiterLineScreen();
      break;

    case SCREEN_LIMITER_SUM:
      handleLimiterSumScreen();
      break;

    case SCREEN_LIMITER_MIC:
      handleLimiterMicScreen();
      break;

    case MIXER:
      updateMixerScreen();
      handleMixerScreen();
      break;

    case SETING:
      updateSetingScreen();
      handleSetingScreen();
      break;

    case SCREEN_EQ6_MIC:
      updateEQ6MicScreen();
      handleEQ6MicScreen();
      break;

    case SCREEN_EQ5_BT:
      updateEQ5BtScreen();
      handleEQ5BtScreen();
      break;

    case SCREEN_EQ5_LINE:
      updateEQ5LineScreen();
      handleEQ5LineScreen();
      break;

    case VU_METER:
    {
      static uint32_t lastVU = 0;

      if (millis() - lastVU > 20) {
        updateVuMeterScreen();
        lastVU = millis();
      }

      handleVuMeterScreen();
      break;
    }
  }
}