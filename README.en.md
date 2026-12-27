# Servostream (v1.1.1)

[日本語](README.md)

Servostream is a small, non-blocking servo motion library for Arduino. It uses either a PCA9685 or the Arduino `Servo` library as its output driver, and can keep axis configuration and motion sequences in `PROGMEM`.

## Three-layer architecture

1. **Driver layer** — `PCA9685Driver` (through Wirestream) or `ArduinoServoDriver` produces servo pulses.
2. **Motion layer** — `ServoMotion` manages angle/pulse interpolation, speed, easing, and following.
3. **Controller layer** — `ServoController` manages multiple axes, synchronized moves, `PROGMEM` sequences, completion callbacks, and the output interval.

Motion and sequence playback are non-blocking: call `update()` repeatedly from `loop()`. A delay is not normally needed in `loop()`. `PCA9685Driver::begin()` does use brief initialization waits.

## Installation

Install Servostream through the Arduino Library Manager or a ZIP archive. [Wirestream](https://github.com/kururin-ittyan/Wirestream) is declared as a dependency and can be installed by the Library Manager. The PCA9685 driver depends on Wirestream. The Arduino `Servo` library supplied by the board core is also needed for `ArduinoServoDriver`.

## Quick start

### PCA9685

```cpp
#include <Servostream.h>
#include <ServoDriver_PCA9685.h>
using namespace ServoStream;

const ServoConfig config[] PROGMEM = {{0, 500, 2500, 0}};
PCA9685Driver<0x40> driver;
ServoController<PCA9685Driver<0x40>, 1> servos(driver, config);

void setup() {
  driver.begin(50);
  servos.setImmediateUs(0, 1500);
  servos.moveToAngle(0, 120.0f, 1000, EasingType::EaseInOutQuad);
}
void loop() { servos.update(); }
```

### Arduino `Servo`

```cpp
#include <Servostream.h>
#include <ServoDriver_Arduino.h>
using namespace ServoStream;

ArduinoServoDriver<1> driver;
ServoController<ArduinoServoDriver<1>, 1> servos(driver);

void setup() {
  driver.attach(0, 9);
  servos.setImmediateUs(0, 1500);
  servos.moveToAngleBySpeed(0, 120.0f, 30.0f);
}
void loop() { servos.update(); }
```

The standard ESP32 core generally does not include the usual `Servo.h`; `ArduinoServoDriver` therefore needs a compatible library such as ESP32Servo. This limitation does not apply when using the PCA9685 path.

For PCA9685 wiring, connect `VCC` to logic power and `SDA` / `SCL` to the board's I2C pins, and share ground with the board. Use an external supply for the servos; do not power them from the Arduino. The default I2C address is `0x40`.

## Usage

### Configuration, motion, and easing

Place a `ServoConfig` array in `PROGMEM` to configure the physical channel, pulse-width limits, and `CONFIG_REVERSE` per axis. Out-of-range pulse widths and angles are clamped to the configured range. Use `moveToAngle()` / `moveToUs()` for duration-based motion or `moveToAngleBySpeed()` for speed-based motion. A speed of 0 in speed-based motion means stop (a running motion also stops at its current position); it never jumps immediately to the target. Tiny positive speeds are rounded up to at least 1 µs/s. The duration derived from a speed is capped at 65535 ms, so for slower requested speeds the actual average speed is faster than requested. The default output interval is 20 ms (50 Hz); change it with `setOutputIntervalMs()`. Set it to 0 to disable throttling.

`EasingType::Linear` and `EaseInQuad` / `EaseOutQuad` / `EaseInOutQuad` (enabled by default) are available. Define `SERVOSTREAM_ENABLE_EASE_QUAD=0` to disable quadratic easing. Cubic and sine easing are available only when `SERVOSTREAM_ENABLE_EASE_CUBIC=1` and `SERVOSTREAM_ENABLE_EASE_SINE=1`, respectively, are defined with a value (the same value-based check as Quad). A value-less `#define SERVOSTREAM_ENABLE_EASE_CUBIC` / `#define SERVOSTREAM_ENABLE_EASE_SINE` is a compile error, so always write `=1` (or `=0` to disable).

### PROGMEM sequences, parallel steps, and completion callback

```cpp
const Keyframe sequence[] PROGMEM = {
  {0, 1000, 1000, (uint8_t)EasingType::EaseInOutQuad},
  {1 | PARALLEL_FLAG, 2000, 1000, (uint8_t)EasingType::EaseInOutQuad},
};
void onDone(uint8_t seqId) { /* seqId is the identifier passed to playProgmem */ }
// In setup():
servos.setOnComplete(onDone);
servos.playProgmem(sequence, sizeof(sequence) / sizeof(sequence[0]), false, 1);
// In loop():
servos.update();
```

Each `Keyframe` specifies a channel, target microseconds, duration in milliseconds, and easing type. A frame with `PARALLEL_FLAG` starts with the preceding frame. Sequences can repeat using the `loop` argument to `playProgmem()`.

### Following, pause/resume, and synchronization

`followAngle(ch, angle, maxDegPerSec)` / `followUs(ch, targetUs, maxSpeedUsPerSec)` are suitable for sensor targets and track changing targets within a speed limit without restarting the motion. For an IMU, pass its measured angle to the same API. `pauseAll()` / `resumeAll()` pause and resume time-based running motions and sequence progression. `moveSyncUs(targets, durationMs, easing)` starts every axis together with the same duration and easing. The output interval means that actual pulse writes across axes are throttled to the configured cadence.

A follow speed of 0 stops movement; negative or NaN angle speeds are ignored. Check driver output failures with `hasDriverError()` and clear the latched error using `clearDriverError()`. Failed writes are retried on the next output interval, and the error remains set until explicitly cleared.

## API summary

| API | Purpose |
| --- | --- |
| `setImmediateUs(ch, us)` | Immediately output a pulse width |
| `moveToUs(ch, us, durationMs, easing)` | Move to a pulse width over a duration |
| `moveToAngle(ch, deg, durationMs, easing)` | Move to an angle over a duration |
| `moveToAngleBySpeed(ch, deg, degPerSec, easing)` | Move to an angle at a specified speed |
| `moveSyncUs(targets, durationMs, easing)` | Synchronized move for all axes |
| `followAngle()` / `followUs()` | Follow changing targets with a speed limit |
| `playProgmem(table, count, loop, seqId)` | Play a PROGMEM sequence |
| `setOnComplete(callback)` | Notify on completion with `seqId` |
| `pauseAll()` / `resumeAll()` / `stopAll()` | Control all axes and sequence progression |
| `setOutputIntervalMs(ms)` / `update()` | Configure output cadence and update motion |
| `hasDriverError()` / `clearDriverError()` | Check and clear driver output errors |

See the [header](src/ServoStream.h), [PCA9685 example](examples/Basic_PCA9685/Basic_PCA9685.ino), and [Arduino Servo example](examples/Basic_ArduinoServo/Basic_ArduinoServo.ino) for details.

## Supported boards

| Board / architecture | PCA9685 SCL limit | CI example compile |
| --- | ---: | --- |
| Arduino Nano (AVR) | 400 kHz | Verified |
| Arduino Nano Every (megaAVR) | 1 MHz* | Verified |
| Raspberry Pi Pico (RP2040) | 1 MHz* | Verified |
| Raspberry Pi Pico 2 (RP2350) | 1 MHz* | Not verified |
| ESP32 | 1 MHz* | Verified† |
| XIAO ESP32-S3 (Sense) | 1 MHz* | Verified† |
| Arduino UNO R4 Minima (Renesas RA) | 400 kHz | Verified |

`*` 1 MHz requires a supported platform and Wirestream 1.3.0 or later. `†` ESP32 / XIAO ESP32-S3 CI compiles all examples including `Basic_ArduinoServo` via ESP32Servo. On XIAO ESP32-S3 Sense, PCA9685 SDA=D4 (GPIO5) and SCL=D5 (GPIO6); do not use camera/microphone pins as servo outputs. Classic AVR and UNO R4 Minima are limited to 400 kHz. CI status here means compile verification only, not hardware testing. Compatible board cores and Wirestream versions are also required.

## SRAM usage estimates

| Structure or controller object | AVR | 64-bit host tests |
| --- | ---: | ---: |
| `ServoMotion` | 9 B / axis | 10 B / axis |
| `Keyframe` (`PROGMEM`) | 6 B / frame | 8 B / frame |
| `ServoConfig` (`PROGMEM`) | 6 B / axis | 8 B / axis |
| `ServoController` (excluding driver object) | 19 B + 9 B / axis | 64 B for one axis |

Host tests verify the host structure sizes (10/8/8 B) with `static_assert` and printed `sizeof` values. AVR values (9/6/6 B) are based on member widths and AVR structure layout. Controller member payload is 19 B plus 9 B per axis on AVR. On a 64-bit host it is 43 B of fixed members plus 10 B per axis, with pointer-alignment padding; the one-axis controller in host tests is 64 B. The driver object, stack, and other globals are excluded. `Keyframe` and `ServoConfig` stored in `PROGMEM` do not consume runtime SRAM, though their tables occupy flash. These are not hardware measurements. CI compile logs report flash/SRAM use for Nano `Basic_PCA9685`; no sketch-total estimate is asserted here.

## Unverified items

Hardware operation (I2C timing/prescale, servo signal and power), Pico 2 compilation, long-run device `millis()` wraparound, multi-instance behavior, and installation through Library Manager remain unverified (実機未確認).

## Verification, license, and changelog

Host regression tests and the CI example compiles listed above are the verification scope. Hardware operation has not been verified (実機未確認). See the repository [LICENSE](LICENSE) and [CHANGELOG](CHANGELOG.md).
