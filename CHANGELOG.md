# Changelog

## 1.1.1

- Fixed speed-based motion at speed 0: `moveToAngleBySpeed()` / `ServoMotion::moveToUsBySpeed()` with speed 0 now stop at the current position (same meaning as `followAngle()` / `followUs()` at speed 0) instead of jumping immediately to the target. Tiny positive angle speeds that would truncate to 0 µs/s are rounded up to 1 µs/s. The duration derived from a speed is capped at 65535 ms; this is now documented in both READMEs.
- Fixed `SERVOSTREAM_VERSION` still reporting `"1.0.0"`; it now matches the library version (1.1.1).
- Unified the Cubic/Sine easing switches with Quad's value-based check: `SERVOSTREAM_ENABLE_EASE_CUBIC` / `SERVOSTREAM_ENABLE_EASE_SINE` now default to 0 and must be defined as `=1` to enable. Compatibility note: a value-less `#define SERVOSTREAM_ENABLE_EASE_CUBIC` / `#define SERVOSTREAM_ENABLE_EASE_SINE` (which worked before) is now a compile error; add `=1`.
- Added host regression tests for speed 0 (stop), tiny speeds, and the 65535 ms cap, plus a `SERVOSTREAM_VERSION` check.
- Unverified: hardware operation (実機未確認).

## 1.1.0

- Added XIAO ESP32-S3 (Sense) support: CI compiles all examples for `esp32:esp32:XIAO_ESP32S3`, and `ArduinoServoDriver` now includes `<ESP32Servo.h>` on ESP32 so the ArduinoServo path works with ESP32Servo (also fixes generic ESP32).
- Documented XIAO ESP32-S3 Sense PCA9685 wiring (SDA=D4/GPIO5, SCL=D5/GPIO6) and camera/microphone pin caution.
- Unverified: hardware operation (実機未確認).

## 1.0.0

- Audited the final implementation, added host size evidence and regression tests, and fixed follow-at-zero speed, exact easing endpoints, reversed-range overflow, and driver-write failure handling/retry.
- CI now logs and extracts available Nano example flash/SRAM compile summaries, including `Basic_PCA9685`.
- Updated current documentation and metadata to 1.0.0. Library Manager metadata fields are present, including the Wirestream dependency.
- Unverified: hardware I2C timing/prescale, servo signal and power; Pico 2 compilation; ESP32 `ArduinoServo`; long-run device `millis()` wraparound; multi-instance behavior; Library Manager installation. Hardware is unverified (実機未確認).

## 0.6.0

- Updated library version and maintainer metadata; added Arduino IDE syntax highlighting keywords and the Servostream license.
- Added PCA9685 examples for PROGMEM sequence playback with parallel keyframes and completion callback, analog sensor following with a speed limit, and synchronized eased movement.
- Expanded Japanese and English documentation with installation, API, board/CI coverage, memory estimates, implementation behavior, and hardware verification status.
- Hardware is unverified (実機未確認).

## 0.5.0

- Fixed empty looping sequence reads, sequence pause/resume gating, and parallel playback. Sequence progression and `onComplete` now wait for pending writes to pass the output throttle, so zero-duration keyframes cannot be silently skipped.
- Made invalid `motion(ch)` access return a shared idle motion without changing the public reference-returning API.
- Negative or NaN angle speeds are ignored; oversized positive speeds are saturated before integer conversion.
- Normalized reversed `ServoConfig` pulse limits, honored `SERVOSTREAM_ENABLE_EASE_QUAD=0`, and prevented duplicate immediate writes.
- Prevented signed overflow during full-range interpolation and guarded non-finite angles.
- Added host regression tests and multi-board example compile CI. Hardware is unverified (実機未確認).

## 0.4.0

- Expanded board support to megaAVR, RP2040/RP2350, ESP32, and Renesas RA.
- Added Wirestream-backed PCA9685 support and compile-time SCL configuration.
- Hardware is unverified (実機未確認).

## 0.3.0

- Replaced the internal MiniTWI implementation with Wirestream for PCA9685 output.
- Added compile-time SCL speed selection and single-burst channel writes.
- Hardware is unverified (実機未確認).
