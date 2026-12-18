#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <Arduino.h>

// piny
#define JOY_X   A8
#define JOY_Y   A9
#define JOY_SW  34     // działa – nie zmieniamy

// kierunki
enum Direction {
  NONE,
  UP,
  DOWN,
  LEFT,
  RIGHT,
  PRESS
};

void initJoystick();
Direction readJoystick();

#endif
