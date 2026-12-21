#include <Servostream.h>
#include <ServoDriver_Arduino.h>

using namespace ServoStream;

ArduinoServoDriver<2> driver;
ServoController<ArduinoServoDriver<2>, 2> servos(driver);

void setup() {
  driver.attach(0, 9);
  driver.attach(1, 10);

  servos.setImmediateUs(0, 1500);
  servos.setImmediateUs(1, 1500);

  // 速度指定で移動（30 deg/s）
  servos.moveToAngleBySpeed(0, 120.0f, 30.0f, EasingType::EaseInOutQuad);
  // 時間指定で移動（2000ms）
  servos.moveToAngle(1, 45.0f, 2000, EasingType::EaseOutQuad);
}

void loop() {
  servos.update();
}
