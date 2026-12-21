#pragma once

#include <stdint.h>
#include <string.h>

#ifndef PROGMEM
#define PROGMEM
#endif

#define pgm_read_byte(address) (*(const uint8_t*)(address))
#define memcpy_P(destination, source, size) memcpy((destination), (source), (size))

inline uint32_t& mockMillisValue() {
  static uint32_t value = 0;
  return value;
}

inline uint32_t millis() {
  return mockMillisValue();
}

inline void delay(uint32_t) {}
