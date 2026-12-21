#pragma once
#include <Arduino.h>
#include <Wirestream.h>

namespace ServoStream {

// PCA9685 driver using Wirestream (0-byte SRAM buffer, no Wire.h required).
//
// Migration notes (from the MiniTWI version):
// - The I2C address stays a template argument and is handed to
//   wirestream::Addr7<I2C_ADDR>, so reserved addresses are compile errors.
// - The SCL speed used to be a runtime argument of begin(). Wirestream
//   fixes speeds at compile time, so it is now the SclHz template
//   argument (default 400kHz, same as before). PCA9685 allows up to
//   1MHz (Fast-mode Plus), which is the traits limit; speeds the AVR
//   TWI cannot actually generate are rejected at compile time.
// - begin() therefore takes only the PWM frequency:
//     PCA9685Driver<0x40> driver;            // 400kHz
//     PCA9685Driver<0x40, 100000> driver;    // 100kHz
//     driver.begin(50);
// - The per-channel register write is one Wirestream burst write
//   (auto-increment), replacing the MiniTWI start/write/stop sequence.
template <uint8_t I2C_ADDR = 0x40, uint32_t SclHz = 400000UL>
class PCA9685Driver {
  struct Traits : wirestream::DefaultTraits {
    static constexpr uint32_t sclHz = SclHz;
    static constexpr uint32_t maxSclHz = 1000000UL; // Fast-mode Plus
  };
  typedef wirestream::Device<wirestream::Addr7<I2C_ADDR>, Traits,
                             wirestream::Bus<SclHz> >
      Device;

public:
  bool begin(uint16_t freqHz = 50) {
    if (freqHz < 24) freqHz = 24;
    if (freqHz > 1526) freqHz = 1526;
    _periodUs = (uint16_t)(1000000UL / freqHz);

    if (wirestream::Bus<SclHz>::begin() != wirestream::Status::Ok)
      return false;
    if (!writeReg(REG_MODE1, 0x00)) return false;
    delay(1);

    // Rounded prescale calculation from datasheet:
    // round(25MHz / (4096 * freq)) - 1
    uint32_t prescaleVal =
        ((25000000UL + (2048UL * freqHz)) / (4096UL * freqHz)) - 1UL;
    if (prescaleVal < 3) prescaleVal = 3;
    if (prescaleVal > 255) prescaleVal = 255;

    // Sleep -> write prescale -> wake with Auto-Increment (AI=0x20)
    if (!writeReg(REG_MODE1, 0x10)) return false;
    if (!writeReg(REG_PRESCALE, (uint8_t)prescaleVal)) return false;
    if (!writeReg(REG_MODE1, 0x20)) return false;
    delay(1);
    return writeReg(REG_MODE1, 0xA0);
  }

  bool writeMicroseconds(uint8_t hwCh, uint16_t us) {
    if (hwCh >= 16 || _periodUs == 0) return false;
    uint16_t ticks =
        (uint16_t)(((uint32_t)us * 4096UL + (_periodUs / 2)) / _periodUs);
    if (ticks > 4095) ticks = 4095;
    uint8_t reg = REG_LED0_ON_L + (hwCh << 2);

    // ON_L, ON_H, OFF_L, OFF_H in one auto-increment burst.
    uint8_t buf[4] = {0x00, 0x00, (uint8_t)(ticks & 0xFF),
                      (uint8_t)(ticks >> 8)};
    return Device::write(reg, buf, 4) == wirestream::Status::Ok;
  }

  uint16_t periodUs() const { return _periodUs; }

private:
  static bool writeReg(uint8_t reg, uint8_t val) {
    return Device::writeReg(reg, val) == wirestream::Status::Ok;
  }

  static constexpr uint8_t REG_MODE1 = 0x00;
  static constexpr uint8_t REG_PRESCALE = 0xFE;
  static constexpr uint8_t REG_LED0_ON_L = 0x06;

  uint16_t _periodUs = 20000; // 2B: supports any PWM frequency
};

} // namespace ServoStream
