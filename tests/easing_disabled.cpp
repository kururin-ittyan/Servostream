#include "ServoStream.h"

#if SERVOSTREAM_ENABLE_EASE_QUAD
#error "SERVOSTREAM_ENABLE_EASE_QUAD=0 must disable quadratic easing"
#endif

int main() {
  return ServoStream::applyEasingQ16(1234, ServoStream::EasingType::Linear) == 1234
             ? 0
             : 1;
}
