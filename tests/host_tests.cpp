#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <vector>

#include "ServoStream.h"
#include "ServoDriver_Arduino.h"
#include "ServoDriver_PCA9685.h"

using namespace ServoStream;

struct MockDriver {
  struct Write {
    uint8_t channel;
    uint16_t us;
  };
  std::vector<Write> writes;
  bool failWrites = false;

  bool writeMicroseconds(uint8_t channel, uint16_t us) {
    if (failWrites) return false;
    Write write = {channel, us};
    writes.push_back(write);
    return true;
  }
};

static_assert(sizeof(ServoMotion) == 10, "host ServoMotion size changed");
static_assert(sizeof(Keyframe) == 8, "host Keyframe size changed");
static_assert(sizeof(ServoConfig) == 8, "host ServoConfig size changed");

static uint8_t completedCount;
static uint8_t completedId;
static ServoController<MockDriver, 1>* reentrantController;
static const Keyframe reentrantSequence[] PROGMEM = {
    {0, 1200, 0, (uint8_t)EasingType::Linear},
};

static void onComplete(uint8_t seqId) {
  ++completedCount;
  completedId = seqId;
}

static void onCompleteReentrant(uint8_t seqId) {
  ++completedCount;
  completedId = seqId;
  if (seqId == 1) {
    reentrantController->playProgmem(reentrantSequence, 1, false, 2);
  }
}

static void resetCallback() {
  completedCount = 0;
  completedId = 0;
}

static void testEasingAndInterpolation() {
  assert(applyEasingQ16(0, EasingType::EaseInQuad) == 0);
  assert(applyEasingQ16(65535, EasingType::EaseInQuad) == 65535);
  assert(applyEasingQ16(0, EasingType::EaseOutQuad) == 0);
  assert(applyEasingQ16(65535, EasingType::EaseOutQuad) == 65535);
  assert(applyEasingQ16(0, EasingType::EaseInOutQuad) == 0);
  assert(applyEasingQ16(65535, EasingType::EaseInOutQuad) == 65535);
#if SERVOSTREAM_ENABLE_EASE_CUBIC
  assert(applyEasingQ16(0, EasingType::EaseInOutCubic) == 0);
  assert(applyEasingQ16(65535, EasingType::EaseInOutCubic) == 65535);
#endif
#if SERVOSTREAM_ENABLE_EASE_SINE
  assert(applyEasingQ16(0, EasingType::EaseInOutSine) == 0);
  assert(applyEasingQ16(65535, EasingType::EaseInOutSine) == 65535);
#endif
  assert(applyEasingQ16(12345, EasingType::Linear) == 12345);
  assert(applyEasingQ16(32768, EasingType::EaseInQuad) > 16000);
  assert(applyEasingQ16(32768, EasingType::EaseInQuad) < 16500);
  assert(applyEasingQ16(32768, EasingType::EaseOutQuad) > 49000);
  assert(applyEasingQ16(32768, EasingType::EaseInOutQuad) > 32000);

  ServoMotion up;
  up.setPositionImmediate(0);
  up.moveToUs(65535, 65535, EasingType::Linear, 0);
  assert(up.evalUs(32767) > 32000);
  assert(up.evalUs(32767) < 33000);

  ServoMotion down;
  down.setPositionImmediate(65535);
  down.moveToUs(0, 65535, EasingType::Linear, 0);
  assert(down.evalUs(32767) > 32000);
  assert(down.evalUs(32767) < 33000);

  ServoMotion wraparound;
  wraparound.setPositionImmediate(1000);
  wraparound.moveToUs(2000, 100, EasingType::Linear, 65500);
  assert(wraparound.evalUs(65535) > 1300);
  assert(wraparound.evalUs(65535) < 1400);
  assert(wraparound.evalUs(64) == 2000);
  wraparound.moveToUs(1500, 0, EasingType::Linear, 65);
  assert(wraparound.evalUs(65) == 1500);
}

static void testPauseResumeAndFollow() {
  ServoMotion motion;
  motion.setPositionImmediate(1000);
  motion.moveToUs(2000, 1000, EasingType::Linear, 100);
  motion.pause(350);
  assert(motion.isPaused());
  const uint16_t pausedUs = motion.evalUs(350);
  assert(pausedUs == motion.evalUs(900));
  motion.resume(1000);
  assert(motion.isRunning());
  assert(motion.evalUs(1100) > pausedUs);
  assert(motion.evalUs(1100) < 2000);

  ServoMotion follow;
  follow.setPositionImmediate(1000);
  follow.followUs(2000, 100, 0);
  uint16_t outUs = 0;
  assert(follow.update(100, outUs));
  assert(outUs == 1010);
  follow.followUs(3000, 100, 100);
  assert(follow.update(200, outUs));
  assert(outUs == 1020);

  ServoMotion stoppedFollow;
  stoppedFollow.setPositionImmediate(1000);
  stoppedFollow.followUs(2000, 0, 0);
  assert(!stoppedFollow.update(1000, outUs));
  assert(stoppedFollow.startUs() == 1000);
  stoppedFollow.followUs(2000, 100, 1000);
  assert(!stoppedFollow.update(1001, outUs));
  assert(stoppedFollow.startUs() == 1000);
}

static void testImmediateWriteCleanlinessAndMotionBounds() {
  MockDriver driver;
  ServoController<MockDriver, 1> servos(driver, nullptr, 0);
  servos.setImmediateUs(0, 1400);
  assert(driver.writes.size() == 1);
  servos.update(1);
  assert(driver.writes.size() == 1);

  const ServoMotion& invalid = servos.motion(1);
  assert(invalid.isIdle());
  assert(servos.motion(0).targetUs() == 1400);
}

static void testArduinoServoDriver() {
  servoMockState() = ServoMockState();
  ArduinoServoDriver<1> driver;
  driver.attach(0, 9, 600, 2400);
  assert(servoMockState().attachCount == 1);
  assert(servoMockState().pin == 9);
  assert(servoMockState().minUs == 600);
  assert(servoMockState().maxUs == 2400);
  driver.attach(1, 10);
  assert(servoMockState().attachCount == 1);
  driver.detach(0);
  assert(servoMockState().detachCount == 1);
  assert(driver.writeMicroseconds(0, 1500));
  assert(servoMockState().writtenUs == 1500);
  assert(!driver.writeMicroseconds(1, 1500));
}

static void testReversedRangeOverflow() {
  const ServoConfig wideReversed[] PROGMEM = {{0, 40000, 65535, CONFIG_REVERSE}};
  MockDriver driver;
  ServoController<MockDriver, 1> servos(driver, wideReversed, 0);
  servos.setImmediateUs(0, 40000);
  assert(driver.writes.size() == 1);
  assert(driver.writes[0].us == 65535);
}

static void testDriverFailureRetry() {
  MockDriver driver;
  ServoController<MockDriver, 1> servos(driver, nullptr, 0);
  driver.failWrites = true;
  servos.setImmediateUs(0, 1400);
  assert(servos.hasDriverError());
  assert(servos.motion(0).isDirty());

  driver.failWrites = false;
  servos.update(1);
  assert(driver.writes.size() == 1);
  assert(!servos.motion(0).isDirty());
  assert(servos.hasDriverError());
  servos.clearDriverError();
  assert(!servos.hasDriverError());

  const Keyframe sequence[] PROGMEM = {
      {0, 1800, 0, (uint8_t)EasingType::Linear},
  };
  resetCallback();
  servos.setOnComplete(onComplete);
  driver.failWrites = true;
  servos.playProgmem(sequence, 1, false, 5);
  servos.update(2);
  servos.update(3);
  assert(completedCount == 0);
  assert(servos.motion(0).isDirty());
  driver.failWrites = false;
  servos.update(4);
  assert(completedCount == 1);
  assert(completedId == 5);
}

static void testNegativeAngleSpeedsAndConfigBounds() {
  const ServoConfig reversedBounds[] PROGMEM = {{0, 2500, 500, 0}};
  MockDriver driver;
  ServoController<MockDriver, 1> servos(driver, reversedBounds, 0);
  servos.setImmediateUs(0, 1500);
  servos.moveToAngleBySpeed(0, 90.0f, -30.0f);
  assert(servos.motion(0).isIdle());
  assert(servos.motion(0).targetUs() == 1500);
  servos.moveToAngleBySpeed(0, 90.0f, NAN);
  assert(servos.motion(0).isIdle());
  assert(servos.motion(0).targetUs() == 1500);
  servos.followAngle(0, 90.0f, -30.0f);
  assert(!servos.motion(0).isFollowing());
  servos.followAngle(0, 90.0f, NAN);
  assert(!servos.motion(0).isFollowing());

  servos.moveToAngle(0, 90.0f, 100);
  assert(servos.motion(0).targetUs() == 1500);
}

static void testSequenceParallelCompletionAndEmptyLoop() {
  MockDriver driver;
  ServoController<MockDriver, 2> servos(driver, nullptr, 0);
  const Keyframe sequence[] PROGMEM = {
      {0, 2000, 10, (uint8_t)EasingType::Linear},
      {(uint8_t)(1 | PARALLEL_FLAG), 2200, 10, (uint8_t)EasingType::Linear},
      {0, 1200, 0, (uint8_t)EasingType::Linear},
  };
  resetCallback();
  servos.setOnComplete(onComplete);
  servos.playProgmem(sequence, 3, false, 7);
  servos.update(0);
  assert(servos.motion(0).targetUs() > 1990 && servos.motion(0).targetUs() < 2010);
  assert(servos.motion(1).targetUs() == 2200);
  servos.update(10);
  assert(servos.motion(0).targetUs() == 1200);
  servos.update(11);
  assert(completedCount == 1);
  assert(completedId == 7);
  servos.update(12);
  assert(completedCount == 1);

  resetCallback();
  servos.playProgmem(nullptr, 0, true, 9);
  servos.update(13);
  servos.update(14);
  assert(completedCount == 1);
  assert(completedId == 9);

  resetCallback();
  servos.playProgmem(sequence, 3, false, 10);
  servos.update(15);
  servos.stopAll();
  servos.update(30);
  assert(completedCount == 0);
  assert(!servos.motion(0).isRunning());
}

static void testSequenceCountAndReentrantCompletion() {
  MockDriver driver;
  ServoController<MockDriver, 1> servos(driver, nullptr, 0);
  Keyframe longSequence[257];
  for (uint16_t i = 0; i < 257; ++i) {
    longSequence[i].channel = 0;
    longSequence[i].targetUs = (uint16_t)(1000 + i);
    longSequence[i].durationMs = 0;
    longSequence[i].easing = (uint8_t)EasingType::Linear;
  }
  resetCallback();
  servos.setOnComplete(onComplete);
  servos.playProgmem(longSequence, 257, false, 11);
  for (uint16_t i = 0; i < 257; ++i) servos.update(i);
  assert(servos.motion(0).targetUs() == 1256);
  servos.update(257);
  assert(completedCount == 1);
  assert(completedId == 11);

  const Keyframe first[] PROGMEM = {{0, 2000, 0, (uint8_t)EasingType::Linear}};
  reentrantController = &servos;
  resetCallback();
  servos.setOnComplete(onCompleteReentrant);
  servos.playProgmem(first, 1, false, 1);
  servos.update(258);
  servos.update(259);
  assert(completedCount == 1);
  assert(completedId == 1);
  servos.update(260);
  assert(servos.motion(0).targetUs() == 1200);
  servos.update(261);
  assert(completedCount == 2);
  assert(completedId == 2);
  reentrantController = nullptr;
}

static void testControllerPauseAndThrottle() {
  MockDriver driver;
  ServoController<MockDriver, 1> servos(driver, nullptr, 20);
  const Keyframe sequence[] PROGMEM = {
      {0, 2500, 100, (uint8_t)EasingType::Linear},
      {0, 1000, 0, (uint8_t)EasingType::Linear},
  };
  servos.playProgmem(sequence, 2);
  servos.update(0);
  assert(servos.motion(0).targetUs() == 2500);
  assert(driver.writes.empty());

  servos.update(10);
  assert(driver.writes.empty());
  servos.update(20);
  assert(driver.writes.size() == 1);

  mockMillisValue() = 30;
  servos.pauseAll();
  servos.update(500);
  assert(servos.motion(0).isPaused());
  assert(servos.motion(0).targetUs() == 2500);

  mockMillisValue() = 1000;
  servos.resumeAll();
  servos.update(1069);
  assert(servos.motion(0).targetUs() == 2500);
  servos.update(1070);
  assert(servos.motion(0).targetUs() == 2500);
  servos.update(1089);
  assert(servos.motion(0).targetUs() == 1000);
}

static void testThrottledImmediateSequenceSteps() {
  MockDriver driver;
  ServoController<MockDriver, 1> servos(driver, nullptr, 20);
  const Keyframe sequence[] PROGMEM = {
      {0, 2000, 0, (uint8_t)EasingType::Linear},
      {0, 1000, 0, (uint8_t)EasingType::Linear},
  };
  resetCallback();
  servos.setOnComplete(onComplete);
  servos.playProgmem(sequence, 2, false, 4);
  servos.update(0);
  assert(servos.motion(0).targetUs() > 1990 && servos.motion(0).targetUs() < 2010);
  assert(driver.writes.empty());

  servos.update(1);
  assert(servos.motion(0).targetUs() > 1990 && servos.motion(0).targetUs() < 2010);
  assert(completedCount == 0);
  servos.update(20);
  assert(driver.writes.size() == 1);
  assert(driver.writes[0].us == 2000);
  assert(servos.motion(0).targetUs() == 1000);
  assert(completedCount == 0);

  servos.update(40);
  assert(driver.writes.size() == 2);
  assert(driver.writes[1].us == 1000);
  assert(completedCount == 1);
  assert(completedId == 4);
}

static void testPca9685TransmitSequence() {
  using wirestream::writes;
  writes().clear();
  PCA9685Driver<0x40> driver;
  assert(driver.begin(50));
  assert(driver.periodUs() == 20000);
  assert(writes().size() == 5);
  assert(writes()[0].reg == 0x00 && writes()[0].data[0] == 0x00);
  assert(writes()[1].reg == 0x00 && writes()[1].data[0] == 0x10);
  assert(writes()[2].reg == 0xFE && writes()[2].data[0] == 121);
  assert(writes()[3].reg == 0x00 && writes()[3].data[0] == 0x20);
  assert(writes()[4].reg == 0x00 && writes()[4].data[0] == 0xA0);

  writes().clear();
  assert(driver.writeMicroseconds(3, 1500));
  assert(writes().size() == 1);
  assert(writes()[0].reg == 0x12);
  assert(writes()[0].data.size() == 4);
  assert(writes()[0].data[0] == 0);
  assert(writes()[0].data[1] == 0);
  assert(writes()[0].data[2] == 0x33);
  assert(writes()[0].data[3] == 0x01);
  assert(!driver.writeMicroseconds(16, 1500));
}

static void testSpeedZeroTinyAndDurationCap() {
  assert(strcmp(SERVOSTREAM_VERSION, "1.1.1") == 0);

  // Speed 0 stops at the current position; it is not an immediate move.
  ServoMotion motion;
  motion.setPositionImmediate(1000);
  motion.moveToUs(2000, 1000, EasingType::Linear, 0);
  motion.moveToUsBySpeed(2500, 0, EasingType::Linear, 500);
  assert(motion.isIdle());
  assert(motion.targetUs() > 1490 && motion.targetUs() < 1510);
  uint16_t outUs = 0;
  assert(motion.update(501, outUs));
  assert(outUs == motion.targetUs());

  ServoMotion idle;
  idle.setPositionImmediate(1000);
  idle.moveToUsBySpeed(2000, 0, EasingType::Linear, 0);
  assert(idle.isIdle());
  assert(idle.targetUs() == 1000);

  // Duration derived from a speed is capped at 65535 ms:
  // 2000 us at 1 us/s would take 2000000 ms uncapped (about 1 us in 1000 ms),
  // but capped it advances about 30 us in the first 1000 ms.
  ServoMotion capped;
  capped.setPositionImmediate(500);
  capped.moveToUsBySpeed(2500, 1, EasingType::Linear, 0);
  assert(capped.isRunning());
  assert(capped.evalUs(1000) > 510);
  assert(capped.evalUs(1000) < 600);
  assert(capped.evalUs(65535) == 2500);

  // Controller angle path: speed 0 stops a running motion in place.
  MockDriver driver;
  ServoController<MockDriver, 1> servos(driver, nullptr, 0);
  mockMillisValue() = 0;
  servos.setImmediateUs(0, 1500);
  servos.moveToAngle(0, 180.0f, 1000);
  assert(servos.motion(0).isRunning());
  mockMillisValue() = 500;
  servos.moveToAngleBySpeed(0, 0.0f, 0.0f);
  assert(servos.motion(0).isIdle());
  assert(servos.motion(0).targetUs() > 1990 && servos.motion(0).targetUs() < 2010);

  // Tiny positive angle speed truncates to 0 us/s; it must round up to
  // 1 us/s (running, capped duration), not jump immediately or stop.
  MockDriver tinyDriver;
  ServoController<MockDriver, 1> tinyServos(tinyDriver, nullptr, 0);
  mockMillisValue() = 0;
  tinyServos.setImmediateUs(0, 500);
  tinyServos.moveToAngleBySpeed(0, 180.0f, 0.001f);
  assert(tinyServos.motion(0).isRunning());
  assert(tinyServos.motion(0).targetUs() == 2500);
  assert(tinyServos.motion(0).evalUs(1000) > 510);
  assert(tinyServos.motion(0).evalUs(1000) < 600);

  // followAngle speed 0 still stops (not broken by the tiny-speed rounding),
  // and a tiny positive follow speed moves at 1 us/s.
  MockDriver followDriver;
  ServoController<MockDriver, 1> followServos(followDriver, nullptr, 0);
  mockMillisValue() = 0;
  followServos.setImmediateUs(0, 1500);
  const size_t writesBefore = followDriver.writes.size();
  followServos.followAngle(0, 180.0f, 0.0f);
  assert(followServos.motion(0).isFollowing());
  followServos.update(10000);
  assert(followDriver.writes.size() == writesBefore);
  assert(followServos.motion(0).startUs() == 1500);
  mockMillisValue() = 10000;
  followServos.followAngle(0, 180.0f, 0.001f);
  followServos.update(11000);
  assert(followServos.motion(0).startUs() == 1501);
}

int main() {
  printf("sizeof(ServoMotion)=%u sizeof(Keyframe)=%u sizeof(ServoConfig)=%u "
         "sizeof(ServoController<MockDriver, 1>)=%u\n",
         (unsigned)sizeof(ServoMotion), (unsigned)sizeof(Keyframe),
         (unsigned)sizeof(ServoConfig),
         (unsigned)sizeof(ServoController<MockDriver, 1>));
  testEasingAndInterpolation();
  testPauseResumeAndFollow();
  testImmediateWriteCleanlinessAndMotionBounds();
  testArduinoServoDriver();
  testReversedRangeOverflow();
  testDriverFailureRetry();
  testNegativeAngleSpeedsAndConfigBounds();
  testSequenceParallelCompletionAndEmptyLoop();
  testSequenceCountAndReentrantCompletion();
  testControllerPauseAndThrottle();
  testThrottledImmediateSequenceSteps();
  testPca9685TransmitSequence();
  testSpeedZeroTinyAndDurationCap();
  puts("Host tests: PASS");
  return 0;
}
