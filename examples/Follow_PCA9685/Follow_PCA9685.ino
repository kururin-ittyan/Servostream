#include <Servostream.h>
#include <ServoDriver_PCA9685.h>

using namespace ServoStream;

// 配線: PCA9685 VCC はロジック電源、SDA/SCL はボードの I2C 端子へ接続。
// GND は Arduino と共通にし、V+ のサーボ電源は外部から供給する。
// サーボを Arduino の電源端子から給電しないこと。
// ポテンショメータの代わりに IMU (例: MPU9250) の角度を targetDeg に渡せる。
// センサー読み取りと servos.update() は非ブロッキングで行う。
const ServoConfig CONFIGS[] PROGMEM = {
  {0, 500, 2500, 0},
};

PCA9685Driver<0x40> driver;
ServoController<PCA9685Driver<0x40>, 1> servos(driver, CONFIGS);
const uint8_t POT_PIN = A0;

void setup() {
  driver.begin(50);
#if defined(ARDUINO_ARCH_ESP32) || defined(ARDUINO_ARCH_RP2040) || \
    defined(ARDUINO_ARCH_RENESAS)
  analogReadResolution(10);
#endif
  servos.setImmediateUs(0, 1500);
}

void loop() {
  const int reading = analogRead(POT_PIN);
  const float targetDeg = (reading * 180.0f) / 1023.0f;
  servos.followAngle(0, targetDeg, 45.0f); // Limit travel speed to 45 deg/s.
  servos.update();
}
