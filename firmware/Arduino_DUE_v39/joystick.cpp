#include "joystick.h"

/* ─────────  Ustawienia  ───────── */
const int  thresholdLow   = 400;   // martwa strefa ADC
const int  thresholdHigh  = 600;

const unsigned long swDebounceTime = 40;   // ms – stabilny LOW, żeby uznać klik
const unsigned long swIgnoreAfter  = 150;  // ms – minimalny odstęp między klikami

const unsigned long HOLD_DELAY   = 1000;   // auto-repeat osi
const unsigned long REPEAT_EVERY = 300;

/* ─────────  Inicjalizacja  ───────── */
void initJoystick()
{
    pinMode(JOY_SW, INPUT_PULLUP);
}

/* ──────────────────────────────────────────────────────────
 *  readJoystick()
 *  Zwraca:  UP / DOWN / LEFT / RIGHT / PRESS / NONE
 *  PRESS pojawi się tylko raz na fizyczne kliknięcie,
 *  gdy SW utrzyma stan LOW przez ≥ swDebounceTime ms.
 * ──────────────────────────────────────────────────────────*/
Direction readJoystick()
{
    /* ===== 1. Obsługa przycisku SW ===== */
    enum SwState { SW_IDLE, SW_DEBOUNCE, SW_PRESSED };
    static SwState swState       = SW_IDLE;
    static unsigned long tDeb    = 0;
    static unsigned long tLastOk = 0;

    bool swNow = (digitalRead(JOY_SW) == LOW);
    unsigned long now = millis();

    switch (swState)
    {
        case SW_IDLE:
            if (swNow) {
                tDeb = now;
                swState = SW_DEBOUNCE;
            }
            break;

        case SW_DEBOUNCE:
            if (!swNow) {
                swState = SW_IDLE;
            } else if (now - tDeb >= swDebounceTime
                       && now - tLastOk >= swIgnoreAfter) {
                tLastOk = now;
                swState = SW_PRESSED;
                return PRESS;
            }
            break;

        case SW_PRESSED:
            if (!swNow) swState = SW_IDLE;
            break;
    }

    /* ===== 2. Obsługa osi X / Y =====
       Spokojny tryb:
       1 wychylenie = 1 ruch
       następny ruch dopiero po powrocie joysticka do środka
    */
    static bool axisLatched = false;

    int xVal = analogRead(JOY_X);
    int yVal = analogRead(JOY_Y);

    Direction dirNow = NONE;

    if (xVal < thresholdLow)        dirNow = LEFT;
    else if (xVal > thresholdHigh)  dirNow = RIGHT;
    else if (yVal < thresholdLow)   dirNow = UP;
    else if (yVal > thresholdHigh)  dirNow = DOWN;

    if (dirNow == NONE)
    {
        // joystick wrócił do środka -> odblokuj kolejny ruch
        axisLatched = false;
        return NONE;
    }

    // joystick wychylony, ale ruch dla tego wychylenia już był
    if (axisLatched)
    {
        return NONE;
    }

    // pierwszy ruch dla nowego wychylenia
    axisLatched = true;
    return dirNow;
}
