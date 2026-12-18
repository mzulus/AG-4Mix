#include "mixer_focus_manager.h"

namespace {
static inline int centerX(const MixerFocusElement& e) { return e.x + e.w / 2; }
static inline int centerY(const MixerFocusElement& e) { return e.y + e.h / 2; }
static inline int iabsInt(int v) { return (v < 0) ? -v : v; }
static inline bool rangesOverlap(int a0, int a1, int b0, int b1) {
  return (a0 <= b1) && (b0 <= a1);
}
}

void MixerFocusManager::begin() {
  itemCount = 0;
  current = 0;
  editing = false;
}

void MixerFocusManager::setElements(const MixerFocusElement* elements, int count) {
  itemCount = (count > MAX_ELEMENTS) ? MAX_ELEMENTS : count;
  for (int i = 0; i < itemCount; ++i) items[i] = elements[i];
  current = 0;
  editing = false;
}

int MixerFocusManager::getFocusIndex() const {
  return current;
}

MixerFocusElementType MixerFocusManager::getFocusType() const {
  return (itemCount > 0) ? items[current].type : MIXER_FOCUS_BUTTON;
}

const MixerFocusElement& MixerFocusManager::getElement(int index) const {
  if (index < 0) index = 0;
  if (index >= itemCount) index = itemCount - 1;
  return items[index];
}

int MixerFocusManager::move(Direction dir) {
  if (itemCount == 0) return current;
  if (dir != RIGHT && dir != DOWN && dir != LEFT && dir != UP) return current;

  editing = false;

  const MixerFocusElement& cur = items[current];
  const int cx = centerX(cur);
  const int cy = centerY(cur);

  int bestOverlapIndex = current;
  long bestOverlapScore = 0x7FFFFFFFL;

  int bestAnyIndex = current;
  long bestAnyScore = 0x7FFFFFFFL;

  for (int i = 0; i < itemCount; ++i) {
    if (i == current) continue;

    const MixerFocusElement& cand = items[i];
    const int tx = centerX(cand);
    const int ty = centerY(cand);
    const int dx = tx - cx;
    const int dy = ty - cy;

    bool valid = false;
    bool overlap = false;
    int primary = 0;
    int secondary = 0;

    switch (dir) {
      case RIGHT:
        valid = (dx > 0);
        primary = dx;
        secondary = iabsInt(dy);
        overlap = rangesOverlap(cur.y, cur.y + cur.h, cand.y, cand.y + cand.h);
        break;

      case LEFT:
        valid = (dx < 0);
        primary = -dx;
        secondary = iabsInt(dy);
        overlap = rangesOverlap(cur.y, cur.y + cur.h, cand.y, cand.y + cand.h);
        break;

      case DOWN:
        valid = (dy > 0);
        primary = dy;
        secondary = iabsInt(dx);
        overlap = rangesOverlap(cur.x, cur.x + cur.w, cand.x, cand.x + cand.w);
        break;

      case UP:
        valid = (dy < 0);
        primary = -dy;
        secondary = iabsInt(dx);
        overlap = rangesOverlap(cur.x, cur.x + cur.w, cand.x, cand.x + cand.w);
        break;

      default:
        break;
    }

    if (!valid) continue;

    const long score = (long)primary * 1000L + (long)secondary;

    if (overlap && score < bestOverlapScore) {
      bestOverlapScore = score;
      bestOverlapIndex = i;
    }

    if (score < bestAnyScore) {
      bestAnyScore = score;
      bestAnyIndex = i;
    }
  }

  current = (bestOverlapIndex != current) ? bestOverlapIndex : bestAnyIndex;
  return current;
}

void MixerFocusManager::setEditing(bool enabled) {
  editing = enabled;
}

bool MixerFocusManager::isEditing() const {
  return editing;
}

MixerFocusManager mixerFocusManager;

void MixerFocusManager::setFocusIndex(int index) {
  if (itemCount <= 0) return;
  if (index < 0) index = 0;
  if (index >= itemCount) index = itemCount - 1;
  current = index;
}
