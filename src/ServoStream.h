#pragma once
#include <Arduino.h>

#define SERVOSTREAM_VERSION "1.1.1"

// PROGMEM access: ESP32 core ships <pgmspace.h> instead of the AVR path.
#if defined(ARDUINO_ARCH_ESP32)
#include <pgmspace.h>
#else
#include <avr/pgmspace.h>
#endif

// ==========================================
// コンパイル時オプション（必要なものだけ有効化）
// ==========================================
#ifndef SERVOSTREAM_ENABLE_EASE_QUAD
#define SERVOSTREAM_ENABLE_EASE_QUAD 1
#endif
#ifndef SERVOSTREAM_ENABLE_EASE_CUBIC
#define SERVOSTREAM_ENABLE_EASE_CUBIC 0
#endif
#ifndef SERVOSTREAM_ENABLE_EASE_SINE
#define SERVOSTREAM_ENABLE_EASE_SINE 0
#endif
// 有効化は値付きで定義すること（例: #define SERVOSTREAM_ENABLE_EASE_CUBIC 1）。
// 値なし #define は #if 判定でコンパイルエラーになる（1.1.1 で Quad と同じ値判定に統一）。

#if SERVOSTREAM_ENABLE_EASE_SINE
#include <math.h>
#endif

#ifndef SERVOSTREAM_DEFAULT_MIN_US
#define SERVOSTREAM_DEFAULT_MIN_US 500
#endif

#ifndef SERVOSTREAM_DEFAULT_MAX_US
#define SERVOSTREAM_DEFAULT_MAX_US 2500
#endif

#ifndef SERVOSTREAM_DEFAULT_INTERVAL_MS
#define SERVOSTREAM_DEFAULT_INTERVAL_MS 20 // 50Hz PWM出力周期（I2Cバス飽和防止）
#endif

namespace ServoStream {

enum class EasingType : uint8_t {
  Linear = 0,
#if SERVOSTREAM_ENABLE_EASE_QUAD
  EaseInQuad,
  EaseOutQuad,
  EaseInOutQuad,
#endif
#if SERVOSTREAM_ENABLE_EASE_CUBIC
  EaseInOutCubic,
#endif
#if SERVOSTREAM_ENABLE_EASE_SINE
  EaseInOutSine,
#endif
};

enum class MotionState : uint8_t {
  Idle    = 0,
  Running = 1,
  Paused  = 2,
  Follow  = 3  // センサー追従モード（イージングリセット無し・速度上限付き）
};

// Keyframe の channel 最上位ビットで「前ステップと同時開始（並列）」を示す
static constexpr uint8_t PARALLEL_FLAG = 0x80;

// ServoConfig の flags
static constexpr uint8_t CONFIG_REVERSE = 0x01;

// PROGMEM に置く軸ごとの設定（SRAM消費 0B）
struct ServoConfig {
  uint8_t  hwChannel; // 物理ピンまたはPCA9685チャンネル (0~15)
  uint16_t minUs;     // 最小パルス幅
  uint16_t maxUs;     // 最大パルス幅
  uint8_t  flags;     // CONFIG_REVERSE など
};

// 固定小数点イージング（t: 0..65535 -> 戻り値: 0..65535）
inline uint16_t applyEasingQ16(uint16_t t, EasingType type) {
  uint32_t u = t;
  (void)u;
  if (t == 0 || t == 65535U) return t;
  switch (type) {
#if SERVOSTREAM_ENABLE_EASE_QUAD
    case EasingType::EaseInQuad:
      return (uint16_t)((u * u) >> 16);
    case EasingType::EaseOutQuad: {
      uint32_t inv = 65535UL - u;
      return (uint16_t)(65535UL - ((inv * inv) >> 16));
    }
    case EasingType::EaseInOutQuad:
      if (u < 32768UL) {
        uint32_t x = u << 1;
        return (uint16_t)(((x * x) >> 16) >> 1);
      } else {
        uint32_t inv = (65535UL - u) << 1;
        return (uint16_t)(65535UL - (((inv * inv) >> 16) >> 1));
      }
#endif
#if SERVOSTREAM_ENABLE_EASE_CUBIC
    case EasingType::EaseInOutCubic:
      if (u < 32768UL) {
        uint32_t x = u << 1;
        uint32_t y = (x * x) >> 16;
        return (uint16_t)(((y * x) >> 16) >> 1);
      } else {
        uint32_t inv = (65535UL - u) << 1;
        uint32_t y = (inv * inv) >> 16;
        return (uint16_t)(65535UL - (((y * inv) >> 16) >> 1));
      }
#endif
#if SERVOSTREAM_ENABLE_EASE_SINE
    case EasingType::EaseInOutSine: {
      float f = 0.5f * (1.0f - cosf(3.14159265f * ((float)u / 65535.0f)));
      return (uint16_t)(f * 65535.0f);
    }
#endif
    case EasingType::Linear:
    default:
      return t;
  }
}

// ==========================================
// 第2層：ServoMotion（AVRでちょうど 9 バイト / 軸）
// ==========================================
class ServoMotion {
public:
  void setPositionImmediate(uint16_t us, bool dirty = true) {
    _startUs    = us;
    _targetUs   = us;
    _durationMs = 0;
    setState(MotionState::Idle);
    setDirty(dirty);
  }

  void moveToUs(uint16_t newTargetUs, uint16_t newDurationMs, EasingType easing, uint16_t nowMs) {
    uint16_t cur = evalUs(nowMs);
    _startUs    = cur;
    _targetUs   = newTargetUs;
    _startMs    = nowMs;
    _durationMs = newDurationMs;
    setEasing(easing);

    if (newDurationMs == 0 || cur == newTargetUs) {
      _startUs = newTargetUs;
      setState(MotionState::Idle);
      setDirty(true);
    } else {
      setState(MotionState::Running);
      setDirty(false);
    }
  }

  // 速度 0 は「停止」（followUs/followAngle の速度 0 と同じ意味論）。
  // 即時移動にはならず、実行中の移動も現在位置で止まる。
  // 所要時間は最大 65535 ms に丸められるため、それより遅い速度指定では
  // 実際の平均速度は指定値より速くなる。
  void moveToUsBySpeed(uint16_t newTargetUs, uint16_t speedUsPerSec, EasingType easing, uint16_t nowMs) {
    if (speedUsPerSec == 0) {
      stop(nowMs);
      return;
    }
    uint16_t cur = evalUs(nowMs);
    uint16_t diff = (newTargetUs > cur) ? (newTargetUs - cur) : (cur - newTargetUs);
    uint16_t durMs = 0;
    if (diff > 0) {
      uint32_t d = ((uint32_t)diff * 1000UL) / speedUsPerSec;
      durMs = (d > 65535UL) ? 65535U : (uint16_t)d;
    }
    moveToUs(newTargetUs, durMs, easing, nowMs);
  }

  // センサー追従モード（MPU9250等から毎フレーム呼んでもイージングが破綻しない）
  // _durationMs に maxSpeedUsPerSec を再利用することで RAM 増加ゼロ
  void followUs(uint16_t newTargetUs, uint16_t maxSpeedUsPerSec, uint16_t nowMs) {
    if (state() != MotionState::Follow) {
      _startUs = evalUs(nowMs);
      _startMs = nowMs;
      setState(MotionState::Follow);
    }
    _targetUs   = newTargetUs;
    _durationMs = maxSpeedUsPerSec;
  }

  void pause(uint16_t nowMs) {
    if (state() == MotionState::Running) {
      _startMs = (uint16_t)(nowMs - _startMs); // 経過時間を _startMs に退避
      setState(MotionState::Paused);
    }
  }

  void resume(uint16_t nowMs) {
    if (state() == MotionState::Paused) {
      _startMs = (uint16_t)(nowMs - _startMs); // 開始時刻を復元
      setState(MotionState::Running);
    }
  }

  void stop(uint16_t nowMs) {
    uint16_t cur = evalUs(nowMs);
    _startUs    = cur;
    _targetUs   = cur;
    _durationMs = 0;
    setState(MotionState::Idle);
    setDirty(true);
  }

  uint16_t evalUs(uint16_t nowMs) const {
    MotionState st = state();
    if (st == MotionState::Follow) {
      return _startUs;
    }
    if (st == MotionState::Idle || _durationMs == 0) {
      return _targetUs;
    }
    uint16_t elapsed = (st == MotionState::Paused)
                         ? _startMs
                         : (uint16_t)(nowMs - _startMs);
    if (elapsed >= _durationMs) {
      return _targetUs;
    }
    uint16_t tQ16 = (uint16_t)(((uint32_t)elapsed * 65535UL) / _durationMs);
    uint16_t eQ16 = applyEasingQ16(tQ16, easing());
    int32_t diff = (int32_t)_targetUs - (int32_t)_startUs;
    // Multiply the unsigned magnitude so the full uint16_t range cannot overflow signed int32_t.
    uint32_t magnitude = (uint32_t)(diff < 0 ? -diff : diff) * eQ16;
    uint16_t step = (uint16_t)(magnitude >> 16);
    return (diff < 0) ? (uint16_t)(_startUs - step)
                      : (uint16_t)(_startUs + step);
  }

  // 出力すべき値があれば outUs に書いて true を返す
  bool update(uint16_t nowMs, uint16_t& outUs) {
    MotionState st = state();
    if (st == MotionState::Running) {
      uint16_t elapsed = (uint16_t)(nowMs - _startMs);
      if (elapsed >= _durationMs) {
        _startUs = _targetUs;
        setState(MotionState::Idle);
        setDirty(false);
        outUs = _targetUs;
        return true;
      }
      outUs = evalUs(nowMs);
      return true;
    }

    if (st == MotionState::Follow) {
      if (_startUs == _targetUs) {
        _startMs = nowMs;
        if (isDirty()) {
          setDirty(false);
          outUs = _startUs;
          return true;
        }
        return false;
      }
      if (_durationMs == 0) {
        _startMs = nowMs;
        return false;
      }
      uint16_t dt = (uint16_t)(nowMs - _startMs);
      uint32_t maxStep = ((uint32_t)_durationMs * dt) / 1000UL;
      if (maxStep == 0) {
        return false; // 時間蓄積を保ち、超低速でも丸め停止させない
      }
      _startMs = nowMs;
      if (_startUs < _targetUs) {
        uint16_t diff = _targetUs - _startUs;
        _startUs += (maxStep >= diff) ? diff : (uint16_t)maxStep;
      } else {
        uint16_t diff = _startUs - _targetUs;
        _startUs -= (maxStep >= diff) ? diff : (uint16_t)maxStep;
      }
      outUs = _startUs;
      return true;
    }

    if (isDirty()) {
      setDirty(false);
      outUs = _targetUs;
      return true;
    }
    return false;
  }

  uint16_t startUs() const    { return _startUs; }
  uint16_t targetUs() const   { return _targetUs; }
  MotionState state() const   { return (MotionState)((_flags >> 2) & 0x03); }
  EasingType  easing() const  { return (EasingType)((_flags >> 4) & 0x0F); }
  bool isRunning() const      { return state() == MotionState::Running; }
  bool isFollowing() const    { return state() == MotionState::Follow; }
  bool isPaused() const       { return state() == MotionState::Paused; }
  bool isIdle() const         { return state() == MotionState::Idle; }
  bool isDirty() const        { return (_flags & 0x02) != 0; }

private:
  template <typename Driver, uint8_t NUM_SERVOS>
  friend class ServoController;

  void markOutputPending() {
    setDirty(true);
  }

  void setState(MotionState s)  { _flags = (_flags & ~0x0C) | (((uint8_t)s & 0x03) << 2); }
  void setEasing(EasingType e)  { _flags = (_flags & ~0xF0) | (((uint8_t)e & 0x0F) << 4); }
  void setDirty(bool d)         { if (d) _flags |= 0x02; else _flags &= ~0x02; }

  uint16_t _startUs    = 1500; // 2B
  uint16_t _targetUs   = 1500; // 2B (Idle時は現在位置を兼ねる)
  uint16_t _startMs    = 0;    // 2B (Pause中は経過時間、Follow中は前回ステップ時刻)
  uint16_t _durationMs = 0;    // 2B (Running時は期間ms、Follow時は速度us/s)
  uint8_t  _flags      = 0;    // 1B: [7:4] easing | [3:2] state | [1] dirty | [0] reserved
};

// ==========================================
// 第3層：PROGMEM 動作リスト定義（6バイト / ステップ）
// ==========================================
struct Keyframe {
  uint8_t  channel;    // bit7=1 で前ステップと並列開始 (PARALLEL_FLAG)
  uint16_t targetUs;   // 目標パルス幅 (us)
  uint16_t durationMs; // 移動時間 (ms)
  uint8_t  easing;     // EasingType
};

using CompleteCallback = void (*)(uint8_t seqId);

// ==========================================
// 第3層：ServoController（複数軸・同期・PROGMEM再生・出力スロットリング）
// ==========================================
template <typename Driver, uint8_t NUM_SERVOS>
class ServoController {
public:
  explicit ServoController(Driver& driver,
                           const ServoConfig* progmemConfigs = nullptr,
                           uint16_t outputIntervalMs = SERVOSTREAM_DEFAULT_INTERVAL_MS)
    : _driver(driver),
      _configs(progmemConfigs),
      _outputIntervalMs(outputIntervalMs) {}

  void setOutputIntervalMs(uint16_t intervalMs) {
    _outputIntervalMs = intervalMs;
  }

  void setImmediateUs(uint8_t ch, uint16_t us) {
    if (ch >= NUM_SERVOS) return;
    uint16_t outUs = applyConfig(ch, us);
    _motions[ch].setPositionImmediate(outUs, false);
    writeAxis(ch, outUs);
  }

  void moveToUs(uint8_t ch, uint16_t targetUs, uint16_t durationMs,
                EasingType easing = EasingType::Linear) {
    if (ch >= NUM_SERVOS) return;
    _motions[ch].moveToUs(applyConfig(ch, targetUs), durationMs, easing, (uint16_t)millis());
  }

  void moveToAngle(uint8_t ch, float deg, uint16_t durationMs,
                   EasingType easing = EasingType::Linear) {
    if (ch >= NUM_SERVOS) return;
    moveToUs(ch, angleToUsForAxis(ch, deg), durationMs, easing);
  }

  void moveToAngleBySpeed(uint8_t ch, float deg, float degPerSec,
                          EasingType easing = EasingType::Linear) {
    if (ch >= NUM_SERVOS) return;
    ServoConfig cfg = loadConfig(ch);
    uint16_t speedUsPerSec;
    // Negative or NaN speeds are invalid and leave the current motion unchanged.
    if (!angleSpeedToUsPerSec(cfg, degPerSec, speedUsPerSec)) return;
    uint16_t us = angleToUsFromCfg(cfg, deg);
    _motions[ch].moveToUsBySpeed(us, speedUsPerSec, easing, (uint16_t)millis());
  }

  // センサー追従モード（MPU9250等から毎周期呼ぶ用）
  void followUs(uint8_t ch, uint16_t targetUs, uint16_t maxSpeedUsPerSec) {
    if (ch >= NUM_SERVOS) return;
    _motions[ch].followUs(applyConfig(ch, targetUs), maxSpeedUsPerSec, (uint16_t)millis());
  }

  void followAngle(uint8_t ch, float deg, float maxDegPerSec) {
    if (ch >= NUM_SERVOS) return;
    ServoConfig cfg = loadConfig(ch);
    uint16_t speedUsPerSec;
    // Negative or NaN speed limits are invalid and leave the current motion unchanged.
    if (!angleSpeedToUsPerSec(cfg, maxDegPerSec, speedUsPerSec)) return;
    uint16_t us = angleToUsFromCfg(cfg, deg);
    _motions[ch].followUs(us, speedUsPerSec, (uint16_t)millis());
  }

  void moveSyncUs(const uint16_t targetUs[NUM_SERVOS], uint16_t durationMs,
                  EasingType easing = EasingType::Linear) {
    uint16_t nowMs = (uint16_t)millis();
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
      _motions[i].moveToUs(applyConfig(i, targetUs[i]), durationMs, easing, nowMs);
    }
  }

  void pauseAll() {
    uint16_t nowMs = (uint16_t)millis();
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) _motions[i].pause(nowMs);
    _seqFlags |= SEQ_PAUSED;
  }

  void resumeAll() {
    uint16_t nowMs = (uint16_t)millis();
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) _motions[i].resume(nowMs);
    _seqFlags &= (uint8_t)~SEQ_PAUSED;
  }

  void stopAll() {
    uint16_t nowMs = (uint16_t)millis();
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) _motions[i].stop(nowMs);
    _seqFlags = 0;
  }

  bool anyRunning() const {
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
      if (_motions[i].isRunning()) return true;
    }
    return false;
  }

  void playProgmem(const Keyframe* table, uint16_t count, bool loop = false, uint8_t seqId = 0) {
    _progmemTable = table;
    _stepCount    = table ? count : 0;
    _stepIndex    = 0;
    _seqId        = seqId;
    _seqFlags     = SEQ_ACTIVE | (loop ? SEQ_LOOP : 0);
  }

  void setOnComplete(CompleteCallback cb) {
    _onComplete = cb;
  }

  bool hasDriverError() const {
    return _driverError;
  }

  void clearDriverError() {
    _driverError = false;
  }

  void update(uint16_t nowMs = (uint16_t)millis()) {
    // 1. 出力周期（デフォルト20ms = 50Hz）でスロットリングしてI2Cバス飽和を防ぐ
    bool doOutput = (_outputIntervalMs == 0) || ((uint16_t)(nowMs - _lastTickMs) >= _outputIntervalMs);
    if (doOutput) {
      _lastTickMs = nowMs;
      for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
        uint16_t outUs = 0;
        if (_motions[i].update(nowMs, outUs)) {
          writeAxis(i, outUs);
        }
      }
    }

    // 2. PROGMEM シーケンス再生
    if ((_seqFlags & SEQ_ACTIVE) && !(_seqFlags & SEQ_PAUSED) &&
        !anyRunning() && !anyPaused() && !anyDirty()) {
      if (_stepIndex >= _stepCount) {
        if (_seqFlags & SEQ_LOOP) {
          if (_stepCount == 0) {
            _seqFlags &= (uint8_t)~SEQ_ACTIVE;
            if (_onComplete) _onComplete(_seqId);
            return;
          }
          _stepIndex = 0;
        } else {
          _seqFlags &= ~SEQ_ACTIVE;
          if (_onComplete) _onComplete(_seqId);
          return;
        }
      }

      launchKeyframe(_stepIndex++, nowMs);
      while (_stepIndex < _stepCount) {
        Keyframe nextKf;
        memcpy_P(&nextKf, &_progmemTable[_stepIndex], sizeof(Keyframe));
        if (!(nextKf.channel & PARALLEL_FLAG)) break;
        launchKeyframe(_stepIndex++, nowMs);
      }
    }
  }

  // Invalid channels return a shared idle motion; the reference remains valid.
  const ServoMotion& motion(uint8_t ch) const {
    static const ServoMotion invalidMotion;
    return (ch < NUM_SERVOS) ? _motions[ch] : invalidMotion;
  }

private:
  static constexpr uint8_t SEQ_ACTIVE = 0x01;
  static constexpr uint8_t SEQ_LOOP   = 0x02;
  static constexpr uint8_t SEQ_PAUSED = 0x04;

  ServoConfig loadConfig(uint8_t ch) const {
    ServoConfig cfg;
    if (_configs) {
      memcpy_P(&cfg, &_configs[ch], sizeof(ServoConfig));
    } else {
      cfg.hwChannel = ch;
      cfg.minUs     = SERVOSTREAM_DEFAULT_MIN_US;
      cfg.maxUs     = SERVOSTREAM_DEFAULT_MAX_US;
      cfg.flags     = 0;
    }
    if (cfg.maxUs < cfg.minUs) {
      // Normalize malformed bounds before range subtraction or angle conversion.
      uint16_t temp = cfg.minUs;
      cfg.minUs = cfg.maxUs;
      cfg.maxUs = temp;
    }
    return cfg;
  }

  uint8_t hwChannel(uint8_t ch) const {
    return _configs ? pgm_read_byte(&_configs[ch].hwChannel) : ch;
  }

  bool writeAxis(uint8_t ch, uint16_t us) {
    if (_driver.writeMicroseconds(hwChannel(ch), us)) return true;
    _driverError = true;
    _motions[ch].markOutputPending();
    return false;
  }

  static uint16_t clampUs(const ServoConfig& cfg, uint16_t us) {
    if (us < cfg.minUs) return cfg.minUs;
    if (us > cfg.maxUs) return cfg.maxUs;
    return us;
  }

  uint16_t applyConfig(uint8_t ch, uint16_t us) const {
    ServoConfig cfg = loadConfig(ch);
    uint16_t clamped = clampUs(cfg, us);
    if (cfg.flags & CONFIG_REVERSE) {
      return (uint16_t)((uint32_t)cfg.minUs + cfg.maxUs - clamped);
    }
    return clamped;
  }

  static uint16_t angleToUsFromCfg(const ServoConfig& cfg, float deg) {
    if (!(deg >= 0.0f)) deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;
    if (cfg.flags & CONFIG_REVERSE) deg = 180.0f - deg;
    return cfg.minUs + (uint16_t)((deg / 180.0f) * (float)(cfg.maxUs - cfg.minUs));
  }

  static bool angleSpeedToUsPerSec(const ServoConfig& cfg, float degPerSec,
                                   uint16_t& speedUsPerSec) {
    if (!(degPerSec >= 0.0f)) return false;
    if (degPerSec == 0.0f) {
      // 速度 0 は停止としてそのまま通す（followAngle の停止を壊さない）。
      speedUsPerSec = 0;
      return true;
    }
    float speed = (degPerSec / 180.0f) * (float)(cfg.maxUs - cfg.minUs);
    if (!(speed < 65535.0f)) {
      speedUsPerSec = 65535;
    } else {
      speedUsPerSec = (uint16_t)speed;
      // 極小速度が整数化で 0 us/s になると即時移動/停止に化けるため最低 1 us/s に丸める。
      if (speedUsPerSec == 0) speedUsPerSec = 1;
    }
    return true;
  }

  uint16_t angleToUsForAxis(uint8_t ch, float deg) const {
    return angleToUsFromCfg(loadConfig(ch), deg);
  }

  bool anyPaused() const {
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
      if (_motions[i].isPaused()) return true;
    }
    return false;
  }

  bool anyDirty() const {
    for (uint8_t i = 0; i < NUM_SERVOS; ++i) {
      if (_motions[i].isDirty()) return true;
    }
    return false;
  }

  void launchKeyframe(uint16_t idx, uint16_t nowMs) {
    Keyframe kf;
    memcpy_P(&kf, &_progmemTable[idx], sizeof(Keyframe));
    uint8_t ch = kf.channel & 0x7F;
    if (ch < NUM_SERVOS) {
      _motions[ch].moveToUs(applyConfig(ch, kf.targetUs), kf.durationMs, (EasingType)kf.easing, nowMs);
    }
  }

  Driver&            _driver;
  const ServoConfig* _configs          = nullptr; // 2B (PROGMEM)
  ServoMotion        _motions[NUM_SERVOS];
  const Keyframe*    _progmemTable     = nullptr; // 2B (PROGMEM)
  uint16_t           _stepIndex        = 0;       // 2B
  uint16_t           _stepCount        = 0;       // 2B
  CompleteCallback   _onComplete       = nullptr; // 2B
  uint16_t           _lastTickMs       = 0;       // 2B
  uint16_t           _outputIntervalMs = SERVOSTREAM_DEFAULT_INTERVAL_MS; // 2B
  uint8_t            _seqFlags         = 0;       // 1B
  uint8_t            _seqId            = 0;       // 1B
  bool               _driverError      = false;
};

} // namespace ServoStream
