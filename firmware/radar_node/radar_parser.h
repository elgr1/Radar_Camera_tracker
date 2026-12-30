// Kept in a header so the Arduino IDE's auto-generated function prototypes
// (inserted at the top of the .ino) can see the RadarParser type.
#pragma once
#include <Arduino.h>

const int FRAME_LEN = 30;

// LD2450 signed format: the top bit is SET for positive values and CLEAR for
// negative values; the low 15 bits are the magnitude. (Not two's complement.)
static inline int16_t ld2450Signed(uint16_t raw) {
  int16_t mag = raw & 0x7FFF;
  return (raw & 0x8000) ? mag : -mag;
}

// Per-radar frame assembler, so a partial frame in the UART buffer never
// blocks the other radar and a bad byte only costs us one byte, not 30.
struct RadarParser {
  HardwareSerial &port;
  const char *id;
  uint8_t buf[FRAME_LEN];
  int len = 0;
  RadarParser(HardwareSerial &p, const char *i) : port(p), id(i) {}
};

