#ifndef FOCUS_MANAGER_H
#define FOCUS_MANAGER_H

#include <Arduino.h>
#include "joystick.h"

#define MAX_ELEMENTS 30
#define COLOR_FOCUS    0x7D7C  // jasnoniebieski (kolor ramki focus dla elementu)
#define COLOR_SELECTED 0x07E0  // jasnozielony (kolor ramki focus po aktywowaniu suwaka)
#define COLOR_BACKGROUND 0x0000

struct FocusElement {
  int x, y, w, h;
};

class FocusManager {
public:
  void begin();
  void setElements(FocusElement* elements, int count);
  void drawFocus();
  void moveFocus(Direction dir);
  void press();
  int getFocusIndex();

private:
  FocusElement items[MAX_ELEMENTS];
  int itemCount = 0;
  int current = 0;
  void drawRect(const FocusElement& e, bool thick, uint16_t color);
};

extern FocusManager focusManager;
extern int highlightedIndex;

#endif
