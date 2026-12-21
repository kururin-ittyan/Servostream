#include <Servostream.h>
#include <ServoDriver_PCA9685.h>

using namespace ServoStream;

// 配線: PCA9685 VCC はロジック電源、SDA/SCL はボードの I2C 端子へ接続。
// GND は Arduino と共通にし、V+ のサーボ電源は外部から供給する。
// サーボを Arduino の電源端子から給電しないこと。
const ServoConfig CONFIGS[] PROGMEM = {
  {0, 500, 2500, 0},
  {1, 500, 2500, 0},
  {2, 500, 2500, 0},
};

PCA9685Driver<0x40> driver;
ServoController<PCA9685Driver<0x40>, 3> servos(driver, CONFIGS);

void setup() {
  driver.begin(50);
  servos.setImmediateUs(0, 1000);
  servos.setImmediateUs(1, 1500);
  servos.setImmediateUs(2, 2000);

  // All axes begin together and arrive after the same duration.
  const uint16_t targets[] = {2000, 1000, 1500};
  servos.moveSyncUs(targets, 1800, EasingType::EaseInOutQuad);
}

void loop() {
  servos.update();
}
