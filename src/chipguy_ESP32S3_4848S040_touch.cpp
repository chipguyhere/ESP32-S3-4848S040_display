/*
 * chipguy_ESP32S3_4848S040_touch - GT911 capacitive touch driver for the
 * ESP32-4848S040 (480x480).
 *
 * This file is a derivative of the TAMC_GT911 Arduino library:
 *   https://github.com/tamctec/gt911-arduino
 *   Copyright (c) TAMC <tamctec@gmail.com>
 *   Licensed under the Apache License, Version 2.0.
 *
 * Modified by chipguyhere for the ESP32-S3-Touch-LCD-7B, the YC-SM43P and
 * then the ESP32-4848S040 (the board's shared I2C bus, 480x480, no reset or
 * INT line under software control).
 * These modifications are likewise provided under the Apache License,
 * Version 2.0. See LICENSE-Apache-2.0.txt or
 * http://www.apache.org/licenses/LICENSE-2.0
 */

#include "Arduino.h"
#include "chipguy_ESP32S3_4848S040_touch.h"

ESP32S3_4848S040_Touch::ESP32S3_4848S040_Touch(ESP32S3_4848S040_Board& board)
  : _board(board) {
}

void ESP32S3_4848S040_Touch::begin(uint8_t _addr) {
  addr = _addr;
  // Bring up the board's shared I2C bus (idempotent; display.begin() may
  // already have done it), then find the address the GT911 answers at.
  _board.begin();
  width = 480; height = 480;
  reset();
}

void ESP32S3_4848S040_Touch::reset() {
  // The GT911's reset is the panel's power-on RC and its INT reaches no
  // GPIO, so there is nothing to pulse: the board only probes 0x5D / 0x14.
  uint8_t a = _board.touchReset();
  if (a) addr = a;
}

void ESP32S3_4848S040_Touch::setRotation(uint8_t rot) {
  rotation = rot;
}

void ESP32S3_4848S040_Touch::read(void) {
  uint8_t data[7];

  uint8_t pointInfo = readByteData(GT911_POINT_INFO);
  uint8_t bufferStatus = pointInfo >> 7 & 1;
  isLargeDetect = pointInfo >> 6 & 1;
  touches = pointInfo & 0xF;
  // The GT911 reports at most 5 points here.  A larger count is a bad read --
  // a failed I2C transfer reads back 0xFF, i.e. "ready, 15 touches" -- and
  // trusting it would write past points[5] and over the members after it.
  if (touches > 5) {
    badReads++;
    touches = 0;
  }
  isTouched = touches > 0;

  if (bufferStatus == 1 && isTouched) {
    for (uint8_t i = 0; i < touches; i++) {
      readBlockData(data, GT911_POINT_1 + i * 8, 7);
      points[i] = readPoint(data);
    }
  }
  writeByteData(GT911_POINT_INFO, 0);
}

TP_Point ESP32S3_4848S040_Touch::readPoint(uint8_t *data) {
  uint16_t temp;
  uint8_t id = data[0];
  uint16_t x = data[1] + (data[2] << 8);
  uint16_t y = data[3] + (data[4] << 8);
  uint16_t size = data[5] + (data[6] << 8);

  switch (rotation) {
    case ROTATION_NORMAL:
      x = width - x;
      y = height - y;
      break;
    case ROTATION_LEFT:
      temp = x;
      x = width - y;
      y = temp;
      break;
    case ROTATION_INVERTED:
      // x = x; y = y;
      break;
    case ROTATION_RIGHT:
      temp = x;
      x = y;
      y = height - temp;
      break;
    default:
      break;
  }
  return TP_Point(id, x, y, size);
}

// The GT911 uses a 16-bit register address, so these do their own
// beginTransmission/write/endTransmission/requestFrom sequences rather than the
// 8-bit-register convenience helpers.  Each holds the shared bus with a Guard so
// the multi-step transaction can't interleave with another task's bus traffic.

void ESP32S3_4848S040_Touch::writeByteData(uint16_t reg, uint8_t val) {
  ThreadsafeWire::Guard g(_board.Wire);
  _board.Wire.beginTransmission(addr);
  _board.Wire.write(highByte(reg));
  _board.Wire.write(lowByte(reg));
  _board.Wire.write(val);
  _board.Wire.endTransmission();
}

uint8_t ESP32S3_4848S040_Touch::readByteData(uint16_t reg) {
  ThreadsafeWire::Guard g(_board.Wire);
  uint8_t x;
  _board.Wire.beginTransmission(addr);
  _board.Wire.write(highByte(reg));
  _board.Wire.write(lowByte(reg));
  _board.Wire.endTransmission();
  _board.Wire.requestFrom(addr, (size_t)1);
  x = _board.Wire.read();
  return x;
}

void ESP32S3_4848S040_Touch::writeBlockData(uint16_t reg, uint8_t *val, uint8_t size) {
  ThreadsafeWire::Guard g(_board.Wire);
  _board.Wire.beginTransmission(addr);
  _board.Wire.write(highByte(reg));
  _board.Wire.write(lowByte(reg));
  for (uint8_t i = 0; i < size; i++) {
    _board.Wire.write(val[i]);
  }
  _board.Wire.endTransmission();
}

void ESP32S3_4848S040_Touch::readBlockData(uint8_t *buf, uint16_t reg, uint8_t size) {
  ThreadsafeWire::Guard g(_board.Wire);
  _board.Wire.beginTransmission(addr);
  _board.Wire.write(highByte(reg));
  _board.Wire.write(lowByte(reg));
  _board.Wire.endTransmission();
  _board.Wire.requestFrom(addr, (size_t)size);
  for (uint8_t i = 0; i < size; i++) {
    buf[i] = _board.Wire.read();
  }
}

TP_Point::TP_Point(void) {
  id = x = y = size = 0;
}

TP_Point::TP_Point(uint8_t _id, uint16_t _x, uint16_t _y, uint16_t _size) {
  id = _id;
  x = _x;
  y = _y;
  size = _size;
}

bool TP_Point::operator==(TP_Point point) {
  return ((point.x == x) && (point.y == y) && (point.size == size));
}

bool TP_Point::operator!=(TP_Point point) {
  return ((point.x != x) || (point.y != y) || (point.size != size));
}
