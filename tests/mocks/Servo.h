#pragma once

#include <stdint.h>

struct ServoMockState {
  uint8_t attachCount;
  uint8_t detachCount;
  uint8_t writeCount;
  uint8_t pin;
  uint16_t minUs;
  uint16_t maxUs;
  uint16_t writtenUs;
};

inline ServoMockState& servoMockState() {
  static ServoMockState state = {};
  return state;
}

class Servo {
public:
  uint8_t attach(uint8_t pin, uint16_t minUs = 544, uint16_t maxUs = 2400) {
    ServoMockState& state = servoMockState();
    ++state.attachCount;
    state.pin = pin;
    state.minUs = minUs;
    state.maxUs = maxUs;
    return 1;
  }
  void detach() { ++servoMockState().detachCount; }
  void writeMicroseconds(uint16_t us) {
    ServoMockState& state = servoMockState();
    ++state.writeCount;
    state.writtenUs = us;
  }
};
