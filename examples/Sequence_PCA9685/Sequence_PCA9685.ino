#include <Servostream.h>
#include <ServoDriver_PCA9685.h>

using namespace ServoStream;

// 配線: PCA9685 VCC はロジック電源、SDA/SCL はボードの I2C 端子へ接続。
// GND は Arduino と共通にし、V+ のサーボ電源は外部から供給する。
// サーボを Arduino の電源端子から給電しないこと。
const ServoConfig CONFIGS[] PROGMEM = {
  {0, 500, 2500, 0},
  {1, 500, 2500, 0},
};

const Keyframe SEQUENCE[] PROGMEM = {
  {0, 1000, 1000, (uint8_t)EasingType::EaseInOutQuad},
  {1 | PARALLEL_FLAG, 2000, 1000, (uint8_t)EasingType::EaseInOutQuad},
  {0, 2000, 1000, (uint8_t)EasingType::EaseInOutQuad},
  {1 | PARALLEL_FLAG, 1000, 1000, (uint8_t)EasingType::EaseInOutQuad},
};

PCA9685Driver<0x40> driver;
ServoController<PCA9685Driver<0x40>, 2> servos(driver, CONFIGS);

uint32_t startedAt;
uint32_t pausedAt;
bool pauseShown;
bool resumeShown;

void onSequenceComplete(uint8_t seqId) {
  Serial.print(F("Completed sequence "));
  Serial.println(seqId);
}

void setup() {
  Serial.begin(115200);
  driver.begin(50);
  servos.setOnComplete(onSequenceComplete);
  servos.setImmediateUs(0, 1500);
  servos.setImmediateUs(1, 1500);
  servos.playProgmem(SEQUENCE, sizeof(SEQUENCE) / sizeof(SEQUENCE[0]), true, 1);
  startedAt = millis();
}

void loop() {
  servos.update();

  if (!pauseShown && millis() - startedAt >= 3000) {
    servos.pauseAll();
    pausedAt = millis();
    pauseShown = true;
  } else if (pauseShown && !resumeShown && millis() - pausedAt >= 1500) {
    servos.resumeAll();
    resumeShown = true;
  }
}
