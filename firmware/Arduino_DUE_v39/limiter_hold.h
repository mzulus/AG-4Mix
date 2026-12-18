#pragma once
#include <Arduino.h>

// Krotki klik rozstrzygamy dopiero przy puszczeniu; HOLD nigdy nie daje CLICK.
class LimiterHold {
public:
  enum Result { NONE, CLICK, HOLD };
  bool active = false;
  bool valid = false;
  bool fired = false;
  uint32_t started = 0;
  void reset() { active = valid = fired = false; }
  Result update(bool down, bool inside, uint32_t now) {
    if (!active) {
      if (down && inside) { active = valid = true; fired = false; started = now; }
      return NONE;
    }
    if (down && !inside) valid = false;
    const uint32_t elapsed = now - started;
    if (!down) {
      Result result = valid && !fired && elapsed >= 40
          ? (elapsed >= 2000 ? HOLD : CLICK) : NONE;
      reset();
      return result;
    }
    if (valid && !fired && elapsed >= 2000) { fired = true; return HOLD; }
    return NONE;
  }
};
