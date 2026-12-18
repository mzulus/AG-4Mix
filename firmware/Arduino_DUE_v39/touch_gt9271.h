#ifndef TOUCH_GT9271_H
#define TOUCH_GT9271_H

#include <Arduino.h>

struct GT9271TouchPoint {
  uint16_t x;
  uint16_t y;
};

void initTouchGT9271();
bool readTouchGT9271(GT9271TouchPoint &point);
bool pollTouchGT9271Down(GT9271TouchPoint &point);
void pollTouchGT9271Debug();

// EQ needs an explicit release report; no fresh data is not a release.
enum GT9271TouchEvent { GT9271_NO_DATA, GT9271_CONTACT, GT9271_RELEASE };
GT9271TouchEvent readTouchGT9271Event(GT9271TouchPoint &point);

struct GT9271Contact { uint8_t id; uint16_t x, y; };
struct GT9271Frame { uint8_t count; GT9271Contact contacts[10]; };
GT9271TouchEvent readTouchGT9271Frame(GT9271Frame &frame);

#endif
