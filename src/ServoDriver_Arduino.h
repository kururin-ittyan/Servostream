#pragma once
#include <Arduino.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <ESP32Servo.h>
#else
#include <Servo.h>
#endif

namespace ServoStream {

template <uint8_t NUM_SERVOS>
class ArduinoServoDriver {
public:
  void attach(uint8_t idx, uint8_t pin, uint16_t minUs = 500, uint16_t maxUs = 2500) {
    if (idx >= NUM_SERVOS) return;
    _servos[idx].attach(pin, minUs, maxUs);
  }

  void detach(uint8_t idx) {
    if (idx >= NUM_SERVOS) return;
    _servos[idx].detach();
  }

  bool writeMicroseconds(uint8_t idx, uint16_t us) {
    if (idx >= NUM_SERVOS) return false;
    _servos[idx].writeMicroseconds(us);
    return true;
  }

private:
  Servo _servos[NUM_SERVOS];
};

} // namespace ServoStream
