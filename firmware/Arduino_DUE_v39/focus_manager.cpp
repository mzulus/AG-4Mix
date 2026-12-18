#include "focus_manager.h"
#include "LCD.h"
#include "protocol.h"

extern ER5517Basic ER5517;

// Suwak, który został aktywowany (niebieski focus)
int highlightedIndex = -1;

// ──────────────────────────────────────────
//  Przyciski mają indeksy 0-7, suwaki ≥ 7
// ──────────────────────────────────────────
static inline bool isSlider(int idx) { return idx >= 7; }


void FocusManager::begin() {
  itemCount = 0;
  current = 0;
  highlightedIndex = -1;
}

void FocusManager::setElements(FocusElement* elements, int count) {
  itemCount = (count > MAX_ELEMENTS) ? MAX_ELEMENTS : count;
  for (int i = 0; i < itemCount; ++i) {
    items[i] = elements[i];
  }
  current = 0;
  highlightedIndex = -1;
  drawFocus();
}

void FocusManager::drawRect(const FocusElement& e, bool thick, uint16_t color) {
  for (int i = 0; i < (thick ? 2 : 1); ++i) {
    ER5517.Foreground_color_65k(color);
    ER5517.Line_Start_XY(e.x - i, e.y - i);
    ER5517.Line_End_XY(e.x + e.w + i, e.y - i);
    ER5517.Start_Line();
    ER5517.Line_Start_XY(e.x + e.w + i, e.y - i);
    ER5517.Line_End_XY(e.x + e.w + i, e.y + e.h + i);
    ER5517.Start_Line();
    ER5517.Line_Start_XY(e.x + e.w + i, e.y + e.h + i);
    ER5517.Line_End_XY(e.x - i, e.y + e.h + i);
    ER5517.Start_Line();
    ER5517.Line_Start_XY(e.x - i, e.y + e.h + i);
    ER5517.Line_End_XY(e.x - i, e.y - i);
    ER5517.Start_Line();
  }
}

void FocusManager::drawFocus() {
  for (int i = 0; i < itemCount; ++i) {
    if (i == current) {
      if (i == highlightedIndex)
        drawRect(items[i], true, COLOR_SELECTED);  // zaznaczony suwak (zielona ramka)
      else
        drawRect(items[i], true, COLOR_FOCUS);     // standardowy focus (niebieska ramka)
    } else {
      // Przyciski (0-5) zostawiają białą ramkę, suwaki jak dotąd znikają
        drawRect(items[i], false, isSlider(i) ? COLOR_BACKGROUND : White);

    }
  }
}

void FocusManager::moveFocus(Direction dir) {
  if (itemCount == 0) return;
  if (dir != RIGHT && dir != LEFT && dir != UP && dir != DOWN) return;

  int prevIndex = current;
  // Usuń ramkę z bieżącego elementu (zakryj tłem)
  drawRect(items[current], true, COLOR_BACKGROUND);
  // Jeśli to był przycisk, przywróć cienką białą obwódkę
  if (!isSlider(current)) {
    drawRect(items[current], false, White);
  }


  switch (dir) {
    case RIGHT:
    case DOWN:
      current = (current + 1) % itemCount;
      break;
    case LEFT:
    case UP:
      current = (current - 1 + itemCount) % itemCount;
      break;
    default:
      return;
  }

  // Jeśli poprzedni element był zaznaczonym suwakiem, wyczyść jego zaznaczenie
  if (prevIndex == highlightedIndex) {
    highlightedIndex = -1;
  }

  // Narysuj ramkę dla nowego focusu: zielona, jeśli to zaznaczony suwak; w przeciwnym razie niebieska
  if (current == highlightedIndex)
    drawRect(items[current], true, COLOR_SELECTED);
  else
    drawRect(items[current], true, COLOR_FOCUS);
}

void FocusManager::press() {
  if (itemCount == 0) return;
  const FocusElement& e = items[current];

  if (isSlider(current)) {
    // Suwak – zaznaczony i podświetlony jasnozieloną ramką
    highlightedIndex = current;
    drawRect(e, true, COLOR_SELECTED);
  } else {
    // Przycisk – klasyczne kliknięcie (jasnoniebieskie podświetlenie, potem powrót do klasycznej ramki)
    ER5517.Foreground_color_65k(COLOR_FOCUS);
    ER5517.Line_Start_XY(e.x, e.y);
    ER5517.Line_End_XY(e.x + e.w, e.y + e.h);
    ER5517.Start_Square_Fill();

    ER5517.Foreground_color_65k(White);
    ER5517.Line_Start_XY(e.x, e.y);
    ER5517.Line_End_XY(e.x + e.w, e.y);
    ER5517.Start_Line();
    ER5517.Line_Start_XY(e.x + e.w, e.y);
    ER5517.Line_End_XY(e.x + e.w, e.y + e.h);
    ER5517.Start_Line();
    ER5517.Line_Start_XY(e.x + e.w, e.y + e.h);
    ER5517.Line_End_XY(e.x, e.y + e.h);
    ER5517.Start_Line();
    ER5517.Line_Start_XY(e.x, e.y + e.h);
    ER5517.Line_End_XY(e.x, e.y);
    ER5517.Start_Line();

    /*ER5517.Foreground_color_65k(White);
    ER5517.Goto_Text_XY(e.x + 10, e.y + 10);
    switch (current) {
      case 0: ER5517.Show_String((char*)"Mixer"); break;
      case 1: ER5517.Show_String((char*)"Edit EQ"); break;
      case 2: ER5517.Show_String((char*)"Save EQ"); break;
      case 3: ER5517.Show_String((char*)"Reset"); break;
      case 4: ER5517.Show_String((char*)"Spectrum"); break;
      case 5: ER5517.Show_String((char*)"Tuning"); break;
    }
    */
    //drawRect(e, true, COLOR_FOCUS);  // przywróć klasyczną (niebieską) ramkę
    delay(1000);
    drawRect(e, true, COLOR_FOCUS); // przywróć klasyczną (niebieską) ramkę
  }
}

int FocusManager::getFocusIndex() {
  return current;
}

FocusManager focusManager;
