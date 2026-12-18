#ifndef SCREENS_H
#define SCREENS_H

/* Jedyna definicja enuma ScreenID */
enum ScreenID { BOOT, SPECTRUM, TUNING, EQ20, MIXER, SETING, SCREEN_EQ6_MIC, SCREEN_EQ5_BT, SCREEN_EQ5_LINE, VU_METER, SCREEN_LIMITER_BT, SCREEN_LIMITER_LINE, SCREEN_LIMITER_MIC, SCREEN_LIMITER_SUM };


/* Globalna funkcja zmiany ekranu – zdefiniowana w pliku .ino */
extern void setScreen(ScreenID next);

extern ScreenID currentScreen;

#endif
