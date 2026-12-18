#ifndef MIXER_FOCUS_MANAGER_H
#define MIXER_FOCUS_MANAGER_H

#include <Arduino.h>
#include "joystick.h"

enum MixerFocusElementType {
  MIXER_FOCUS_BUTTON = 0,
  MIXER_FOCUS_KNOB   = 1,
  MIXER_FOCUS_FADER  = 2
};

struct MixerFocusElement {
  int x;
  int y;
  int w;
  int h;
  MixerFocusElementType type;
};

class MixerFocusManager {
public:
  static const int MAX_ELEMENTS = 30;

  void begin();
  void setElements(const MixerFocusElement* elements, int count);
  int getFocusIndex() const;
  MixerFocusElementType getFocusType() const;
  const MixerFocusElement& getElement(int index) const;
  int move(Direction dir);
  void setEditing(bool enabled);
  bool isEditing() const;
  void setFocusIndex(int index);

private:
  MixerFocusElement items[MAX_ELEMENTS];
  int itemCount = 0;
  int current = 0;
  bool editing = false;
};

extern MixerFocusManager mixerFocusManager;

#endif