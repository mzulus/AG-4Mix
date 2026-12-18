#pragma once
#include <Arduino.h>

/* ───────── Stałe ramek STX / ETX ───────── */
#define STX 0x02     // Start-of-Text
#define ETX 0x03     // End-of-Text

/* ───────── Kody TYPE ─────────
 * Używamy tych samych liter na obu płytkach.
 */
#define TYPE_S 'S'   // Spektrum (FFT)
#define TYPE_G 'G'   // Stan EQ-20
#define TYPE_T 'T'   // Log strojenia (Tuning)

/* ───────── (Opcjonalnie) prosta wysyłka ramki ─────────
 * Nie musisz z niej korzystać – możesz nadal
 * ręcznie pisać port.write(STX); port.write('T'); ...
 */
inline void sendFrame(HardwareSerial &port,
                      char type,
                      const String &payload)
{
    port.write(STX);
    port.write(type);
    port.print(payload);
    port.write(ETX);
}
