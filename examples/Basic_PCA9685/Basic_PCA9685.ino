#include <Servostream.h>
#include <ServoDriver_PCA9685.h>

using namespace ServoStream;

// PROGMEM に置く軸ごとの設定（SRAM消費 0B）
const ServoConfig SERVO_CFGS[] PROGMEM = {
  { 0, 500, 2500, 0 },              // 論理0 -> PCA9685 ch0 (正転)
  { 1, 550, 2450, CONFIG_REVERSE }, // 論理1 -> PCA9685 ch1 (反転)
  { 4, 500, 2500, 0 },              // 論理2 -> PCA9685 ch4 (任意ピン配置)
};

PCA9685Driver<0x40> driver;
ServoController<PCA9685Driver<0x40>, 3> servos(driver, SERVO_CFGS, 20); // 20ms周期で出力スロットリング

const Keyframe DEMO_SEQ[] PROGMEM = {
  { 0,                 1000, 1500, (uint8_t)EasingType::EaseInOutQuad },
  { 1 | PARALLEL_FLAG, 2000, 1500, (uint8_t)EasingType::EaseInOutQuad },
  { 2 | PARALLEL_FLAG,  800, 1500, (uint8_t)EasingType::EaseInOutQuad },
  { 0,                 1500, 1000, (uint8_t)EasingType::Linear },
  { 1 | PARALLEL_FLAG, 1500, 1000, (uint8_t)EasingType::Linear },
  { 2 | PARALLEL_FLAG, 1500, 1000, (uint8_t)EasingType::Linear },
};

void onSequenceDone(uint8_t seqId) {
  (void)seqId;
  // シーケンス完了時コールバック（seqId でどの動作リストか識別可能）
}

void setup() {
  driver.begin(50);
  servos.setOnComplete(onSequenceDone);

  servos.setImmediateUs(0, 1500);
  servos.setImmediateUs(1, 1500);
  servos.setImmediateUs(2, 1500);

  servos.playProgmem(DEMO_SEQ, sizeof(DEMO_SEQ) / sizeof(DEMO_SEQ[0]), true, 1);
}

void loop() {
  servos.update();

  // センサー追従（MPU9250等）の例:
  // servos.followAngle(0, targetDegFromSensor, 90.0f);
}
