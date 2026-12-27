# Servostream (v1.1.1)

[English](README.en.md)

Servostream は、Arduino 向けの小容量・非ブロッキングなサーボ動作ライブラリです。PCA9685 または Arduino `Servo` ライブラリを出力ドライバに使い、軸設定や動作シーケンスを `PROGMEM` に置けます。

## 3層アーキテクチャ

1. **ドライバ層** — `PCA9685Driver`（Wirestream 経由）または `ArduinoServoDriver` がパルスを出力します。
2. **動作層** — `ServoMotion` が角度・パルス幅の補間、速度、イージング、追従を管理します。
3. **コントローラ層** — `ServoController` が複数軸、同期移動、`PROGMEM` シーケンス、完了通知、出力周期を管理します。

移動とシーケンス再生は `loop()` から `update()` を繰り返し呼ぶ非ブロッキング方式です。通常 `loop()` 内で `delay()` は不要です。PCA9685 の `driver.begin()` は初期化時に短い待機を行います。

## インストール

Arduino Library Manager または ZIP インストールで Servostream をインストールしてください。[Wirestream](https://github.com/kururin-ittyan/Wirestream) は `depends` として Library Manager がインストールできます。PCA9685 ドライバは Wirestream に依存します。Arduino `Servo` ドライバを使う場合は、ボードコアの `Servo` ライブラリも必要です。

## クイックスタート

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

ESP32 の標準コアには通常の `Servo.h` が含まれないため、`ArduinoServoDriver` には ESP32Servo 等の互換ライブラリが必要です。PCA9685 を使う場合はこの制約を受けません。

PCA9685 の `VCC` はロジック電源、`SDA` / `SCL` はボードの I2C 端子へ接続します。GND はボードと共通にし、サーボには外部電源を使用してください。サーボ電源を Arduino から供給しないでください。既定 I2C アドレスは `0x40` です。

## 使い方

### 設定、移動、イージング

`ServoConfig` 配列を `PROGMEM` に置くと、物理チャンネル、パルス幅範囲、`CONFIG_REVERSE` を軸ごとに設定できます。範囲外のパルス幅と角度は設定範囲内に制限されます。移動は `moveToAngle()` / `moveToUs()` で時間指定、`moveToAngleBySpeed()` で速度指定します。速度指定の速度 0 は停止を意味し（実行中の移動も現在位置で止まります）、即時移動にはなりません。極小速度は最低 1 µs/s に丸められます。速度指定の所要時間は最大 65535 ms に丸められるため、それより遅い速度では実際の平均速度が指定値より速くなります。既定の周期は 20 ms（50 Hz）で、`setOutputIntervalMs()` から変更できます。0 を指定するとスロットリングを無効にします。

`EasingType::Linear` と、既定で有効な `EaseInQuad` / `EaseOutQuad` / `EaseInOutQuad` が利用できます。`SERVOSTREAM_ENABLE_EASE_QUAD=0` で2次イージングを無効化できます。Cubic と Sine はそれぞれ `SERVOSTREAM_ENABLE_EASE_CUBIC=1`、`SERVOSTREAM_ENABLE_EASE_SINE=1` と値付きで定義した場合のみ利用できます（Quad と同じ値判定です）。値なしの `#define SERVOSTREAM_ENABLE_EASE_CUBIC` / `#define SERVOSTREAM_ENABLE_EASE_SINE` はコンパイルエラーになるため、必ず `=1`（無効化は `=0`）を付けてください。

### PROGMEM シーケンス、並列動作、完了通知

```cpp
const Keyframe sequence[] PROGMEM = {
  {0, 1000, 1000, (uint8_t)EasingType::EaseInOutQuad},
  {1 | PARALLEL_FLAG, 2000, 1000, (uint8_t)EasingType::EaseInOutQuad},
};
void onDone(uint8_t seqId) { /* seqId は playProgmem に指定した識別子 */ }
// setup() 内:
servos.setOnComplete(onDone);
servos.playProgmem(sequence, sizeof(sequence) / sizeof(sequence[0]), false, 1);
// loop() 内:
servos.update();
```

各 `Keyframe` はチャンネル、目標 µs、時間 ms、イージングを指定します。`PARALLEL_FLAG` を付けたフレームは直前フレームと同時に始まり、シーケンスは `playProgmem()` の loop 引数で繰り返せます。

### 追従、pause/resume、同期

`followAngle(ch, angle, maxDegPerSec)` / `followUs(ch, targetUs, maxSpeedUsPerSec)` はセンサー目標の更新に向き、呼び出しごとに動作をリセットせず速度上限内で追従します。IMU を使う場合は読み取った角度を同じ API に渡してください。`pauseAll()` / `resumeAll()` は実行中の時間指定移動とシーケンスを一時停止・再開します。`moveSyncUs(targets, durationMs, easing)` は全軸を同じ開始時刻、時間、イージングで動かします。出力制限により複数軸の実際のパルス更新は周期ごとになります。

追従速度 0 は停止、負数または NaN の角度速度は無視されます。ドライバの出力失敗は `hasDriverError()` で確認でき、`clearDriverError()` でエラー状態を消去できます。失敗した出力は次の出力周期に再試行し、失敗状態は明示的に消去するまで保持されます。

## API 概要

| API | 用途 |
| --- | --- |
| `setImmediateUs(ch, us)` | パルス幅を即時出力 |
| `moveToUs(ch, us, durationMs, easing)` | µs と所要時間による移動 |
| `moveToAngle(ch, deg, durationMs, easing)` | 角度と所要時間による移動 |
| `moveToAngleBySpeed(ch, deg, degPerSec, easing)` | 角度と速度による移動 |
| `moveSyncUs(targets, durationMs, easing)` | 全軸同期移動 |
| `followAngle()` / `followUs()` | 速度上限付き目標追従 |
| `playProgmem(table, count, loop, seqId)` | PROGMEM シーケンス再生 |
| `setOnComplete(callback)` | 完了時に `seqId` を渡して通知 |
| `pauseAll()` / `resumeAll()` / `stopAll()` | 全軸・シーケンスの操作 |
| `setOutputIntervalMs(ms)` / `update()` | 出力周期設定と状態更新 |
| `hasDriverError()` / `clearDriverError()` | ドライバ出力エラーの確認と消去 |

詳細は [ヘッダ](src/ServoStream.h)、[PCA9685 例](examples/Basic_PCA9685/Basic_PCA9685.ino)、[Arduino Servo 例](examples/Basic_ArduinoServo/Basic_ArduinoServo.ino)を参照してください。

## 対応ボード

| ボード / アーキテクチャ | PCA9685 の SCL 上限 | CI example compile |
| --- | ---: | --- |
| Arduino Nano (AVR) | 400 kHz | 確認済み |
| Arduino Nano Every (megaAVR) | 1 MHz* | 確認済み |
| Raspberry Pi Pico (RP2040) | 1 MHz* | 確認済み |
| Raspberry Pi Pico 2 (RP2350) | 1 MHz* | 未確認 |
| ESP32 | 1 MHz* | 確認済み† |
| XIAO ESP32-S3 (Sense) | 1 MHz* | 確認済み† |
| Arduino UNO R4 Minima (Renesas RA) | 400 kHz | 確認済み |

`*` 1 MHz は Wirestream 1.3.0 以降の対応環境で利用できます。`†` ESP32 / XIAO ESP32-S3 の CI は ESP32Servo を使って `Basic_ArduinoServo` を含む全 example をコンパイルします。XIAO ESP32-S3 Sense では PCA9685 の SDA=D4 (GPIO5)、SCL=D5 (GPIO6) です。カメラ/マイクピンはサーボ出力に使わないでください。Classic AVR と UNO R4 Minima の上限は 400 kHz です。表の CI 確認はコンパイルのみで、実機動作を確認したものではありません。ボードコアと Wirestream の対応バージョンも必要です。

## SRAM 使用量の目安

| 構造体・管理領域 | AVR | 64-bit host tests |
| --- | ---: | ---: |
| `ServoMotion` | 9 B / 軸 | 10 B / 軸 |
| `Keyframe`（`PROGMEM`） | 6 B / フレーム | 8 B / フレーム |
| `ServoConfig`（`PROGMEM`） | 6 B / 軸 | 8 B / 軸 |
| `ServoController` object (driver object excluded) | 19 B + 9 B / 軸 | 64 B for one axis |

host tests は `static_assert` と `sizeof` 出力で host 構造体サイズ（10/8/8 B）を確認します。AVR 値（9/6/6 B）はメンバー幅と AVR の構造体配置に基づきます。コントローラの実メンバーのデータ量は AVR で 19 B + 9 B / 軸です。64-bit host では固定メンバー 43 B + 10 B / 軸にポインタ配置用 padding が加わり、host tests の1軸コントローラは64 Bです。ドライバ本体、スタック、その他のグローバル変数は含みません。`Keyframe` と `ServoConfig` を `PROGMEM` に置くと、それらは実行時 SRAM を消費しませんが、テーブルはフラッシュを使用します。これはハードウェア測定値ではありません。Nano `Basic_PCA9685` のフラッシュ/SRAM 実使用量は CI compile ログで確認できます。現時点でスケッチ合計値は記載していません。

## 未確認事項

ハードウェア動作（I2C timing/prescale、サーボ信号・電源）、Pico 2 のコンパイル、実機での長時間 `millis()` 周回、複数インスタンス動作、Library Manager からのインストールは未確認です（実機未確認）。

## 検証、ライセンス、変更履歴

ホスト回帰テストと上表の CI example compile は確認対象です。実機での動作は未確認です（実機未確認）。ライセンスはリポジトリ内の [LICENSE](LICENSE) を参照してください。更新内容は [CHANGELOG](CHANGELOG.md) を参照してください。
