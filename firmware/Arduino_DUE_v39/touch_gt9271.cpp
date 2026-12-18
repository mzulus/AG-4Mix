#include "touch_gt9271.h"
#include <Wire.h>

// Kod oparty na oryginalnym przykladzie producenta BuyDisplay:
// ER-TFT090-3-5798_Arduino_Tutorial / CTP_test / CTP_test.ino
// Nie uzywamy zadnych innych bibliotek dotyku.

static const uint8_t  GT9271_ADDR = 0x5D;
static const uint8_t  GT9271_RST  = 6;
static const uint8_t  GT9271_INT  = 7;

static unsigned char GTP_CFG_DATA[] = {
  0x5A,0x00,0x04,0x58,0x02,0x0A,0x0D,0x00,
  0x01,0x0A,0x28,0x0F,0x50,0x32,0x03,0x05,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x8E,0x2E,0x88,0x3C,0x3E,
  0xD3,0x07,0x00,0x00,0x01,0x00,0x02,0x2D,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x32,0x7D,0x94,0xC5,0x02,
  0x07,0x00,0x00,0x04,0x80,0x37,0x00,0x75,
  0x42,0x00,0x64,0x4F,0x00,0x56,0x5F,0x00,
  0x4B,0x72,0x00,0x4B,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0x15,0x14,0x11,0x10,0x0F,0x0E,0x0D,0x0C,
  0x09,0x08,0x07,0x06,0x05,0x04,0x01,0x00,
  0xFF,0xFF,0xFF,0xFF,0x00,0x00,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x02,
  0x04,0x06,0x07,0x08,0x0A,0x0C,0x0D,0x0F,
  0x10,0x11,0x12,0x13,0x19,0x1B,0x1C,0x1E,
  0x1F,0x20,0x21,0x22,0x23,0x24,0x25,0x26,
  0x27,0x28,0xFF,0xFF,0xFF,0xFF,0x00,0x00,
  0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
  0xA6,0x01
};

static void writeGT9271TouchRegister(uint16_t regAddr, uint8_t *val, uint16_t cnt) {
  Wire.beginTransmission(GT9271_ADDR);
  Wire.write(regAddr >> 8);
  Wire.write(regAddr);
  for (uint16_t i = 0; i < cnt; i++) {
    Wire.write(val[i]);
  }
  Wire.endTransmission();
}

static uint8_t readGT9271TouchAddr(uint16_t regAddr, uint8_t *pBuf, uint8_t len) {
  Wire.beginTransmission(GT9271_ADDR);
  Wire.write(regAddr >> 8);
  Wire.write(regAddr);
  Wire.endTransmission();

  uint8_t returned = Wire.requestFrom(GT9271_ADDR, len);
  uint8_t i = 0;
  while ((i < len) && Wire.available()) {
    pBuf[i++] = Wire.read();
  }
  return i;
}

static void gt9271SendCfg(uint8_t *buf, uint16_t cfg_len) {
  for (uint8_t retry = 0; retry < 5; retry++) {
    writeGT9271TouchRegister(0x8047, buf, cfg_len);
    delay(10);
  }
}

void initTouchGT9271() {
  Serial.println("[TOUCH] GT9271 init start");

  Wire.begin();

  pinMode(GT9271_RST, OUTPUT);
  pinMode(GT9271_INT, OUTPUT);
  digitalWrite(GT9271_RST, LOW);
  digitalWrite(GT9271_INT, LOW);
  delay(20);
  digitalWrite(GT9271_RST, HIGH);
  delay(50);
  pinMode(GT9271_INT, INPUT);
  delay(100);

  gt9271SendCfg((uint8_t*)GTP_CFG_DATA, sizeof(GTP_CFG_DATA));

  uint8_t ss[5] = {0,0,0,0,0};
  readGT9271TouchAddr(0x8047, ss, 5);

  Serial.print("[TOUCH] CFG read: ");
  for (uint8_t i = 0; i < 5; i++) {
    if (ss[i] < 16) Serial.print('0');
    Serial.print(ss[i], HEX);
    Serial.print(' ');
  }
  Serial.println();

  if ((ss[2] == 0x04) && (ss[3] == 0x58)) {
    Serial.println("[TOUCH] GT9271 CFG OK");
  } else {
    Serial.println("[TOUCH] GT9271 CFG NOK - ponawiam reset i konfiguracje");

    pinMode(GT9271_RST, OUTPUT);
    pinMode(GT9271_INT, OUTPUT);
    digitalWrite(GT9271_RST, LOW);
    digitalWrite(GT9271_INT, LOW);
    delay(20);
    digitalWrite(GT9271_RST, HIGH);
    delay(50);
    pinMode(GT9271_INT, INPUT);
    delay(100);

    gt9271SendCfg((uint8_t*)GTP_CFG_DATA, sizeof(GTP_CFG_DATA));
  }

  Serial.println("[TOUCH] GT9271 init end");
}

bool readTouchGT9271(GT9271TouchPoint &point) {
  pinMode(GT9271_INT, INPUT);

  if (digitalRead(GT9271_INT) != LOW) {
    return false;
  }

  uint8_t ss[1] = {0};
  readGT9271TouchAddr(0x814E, ss, 1);
  uint8_t status = ss[0];
  uint8_t hitPoints = status & 0x0F;

  if (hitPoints == 0) {
    ss[0] = 0;
    writeGT9271TouchRegister(0x814E, ss, 1);
    return false;
  }

  uint8_t tbuf[8] = {0};
  readGT9271TouchAddr(0x8150, tbuf, 8);

  point.x = ((uint16_t)tbuf[1] << 8) | tbuf[0];
  point.y = ((uint16_t)tbuf[3] << 8) | tbuf[2];

  ss[0] = 0;
  writeGT9271TouchRegister(0x814E, ss, 1);

  return true;
}


bool pollTouchGT9271Down(GT9271TouchPoint &point) {
  // Zwraca TRUE tylko raz na jedno dotkniecie.
  // To jest wersja robocza do obslugi przyciskow GUI.

  static bool touchWasDown = false;
  static uint32_t lastTouchMs = 0;

  pinMode(GT9271_INT, INPUT);
  if (digitalRead(GT9271_INT) != LOW) {
    touchWasDown = false;
    return false;
  }

  GT9271TouchPoint p;
  if (!readTouchGT9271(p)) {
    touchWasDown = false;
    return false;
  }

  if (millis() - lastTouchMs < 180) {
    return false;
  }

  if (touchWasDown) {
    return false;
  }

  touchWasDown = true;
  lastTouchMs = millis();
  point = p;
  return true;
}

void pollTouchGT9271Debug() {
  // Ten debug wypisuje wspolrzedne tylko RAZ na jedno dotkniecie.
  // Dzieki temu monitor szeregowy nie jest zasypywany lawina danych,
  // gdy palec jest trzymany na ekranie.

  static bool touchWasDown = false;
  static uint32_t lastTouchMs = 0;

  // Jezeli linia INT nie sygnalizuje dotyku, uznajemy, ze palec zostal zdjety.
  pinMode(GT9271_INT, INPUT);
  if (digitalRead(GT9271_INT) != LOW) {
    touchWasDown = false;
    return;
  }

  GT9271TouchPoint p;
  if (!readTouchGT9271(p)) {
    touchWasDown = false;
    return;
  }

  // Debounce: zabezpieczenie przed podwojnym wydrukiem przy jednym szybkim dotknieciu.
  if (millis() - lastTouchMs < 180) {
    return;
  }

  // Jezeli palec nadal jest na ekranie, nie drukujemy kolejnych wspolrzednych.
  if (touchWasDown) {
    return;
  }

  touchWasDown = true;
  lastTouchMs = millis();

  Serial.print("[TOUCH DOWN] x=");
  Serial.print(p.x);
  Serial.print(" y=");
  Serial.println(p.y);
}

// Used by EQ screens only. Poll the ready flag, including when INT is HIGH:
// an interrupt pulse may have ended while TFT/SD work occupied the CPU.
GT9271TouchEvent readTouchGT9271Event(GT9271TouchPoint &point) {
  static uint32_t lastPollMs = 0;
  static bool polled = false;
  uint32_t now = millis();
  if (polled && (uint32_t)(now - lastPollMs) < 10) return GT9271_NO_DATA;
  polled = true;
  lastPollMs = now;

  uint8_t status = 0;
  if (readGT9271TouchAddr(0x814E, &status, 1) != 1)
    return GT9271_NO_DATA;
  if (!(status & 0x80)) return GT9271_NO_DATA;
  uint8_t count = status & 0x0F;
  if (count > 10) return GT9271_NO_DATA;

  if (count != 0) {
    uint8_t xy[4];
    if (readGT9271TouchAddr(0x8150, xy, sizeof(xy)) != sizeof(xy))
      return GT9271_NO_DATA; // leave report ready for retry
    point.x = ((uint16_t)xy[1] << 8) | xy[0];
    point.y = ((uint16_t)xy[3] << 8) | xy[2];
  }
  uint8_t clear = 0;
  writeGT9271TouchRegister(0x814E, &clear, 1);
  return count ? GT9271_CONTACT : GT9271_RELEASE;
}

// MIXER-only full report. IDs keep finger ownership stable when report order changes.
GT9271TouchEvent readTouchGT9271Frame(GT9271Frame &frame) {
  static bool polled = false;
  static uint32_t lastPoll = 0;
  uint32_t now = millis();
  if (polled && (uint32_t)(now - lastPoll) < 10) return GT9271_NO_DATA;
  polled = true; lastPoll = now;
  uint8_t status;
  if (readGT9271TouchAddr(0x814E, &status, 1) != 1 || !(status & 0x80))
    return GT9271_NO_DATA;
  uint8_t count = status & 15;
  if (count > 10) return GT9271_NO_DATA;
  GT9271Frame next = {};
  next.count = count;
  uint16_t ids = 0;
  for (uint8_t i = 0; i < count; ++i) {
    uint8_t data[8];
    if (readGT9271TouchAddr(0x814F + 8 * i, data, 8) != 8)
      return GT9271_NO_DATA; // Do not publish a partial report or acknowledge it.
    uint8_t id = data[0] & 15;
    if (ids & (1u << id)) return GT9271_NO_DATA;
    ids |= 1u << id;
    next.contacts[i] = {id, (uint16_t)(data[1] | (data[2] << 8)),
                           (uint16_t)(data[3] | (data[4] << 8))};
  }
  uint8_t clear = 0;
  writeGT9271TouchRegister(0x814E, &clear, 1);
  frame = next;
  return count ? GT9271_CONTACT : GT9271_RELEASE;
}
