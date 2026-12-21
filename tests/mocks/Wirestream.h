#pragma once

#include <stdint.h>
#include <vector>

namespace wirestream {

enum class Status : uint8_t { Ok, Error };

struct DefaultTraits {};

template <uint8_t Address>
struct Addr7 {};

template <uint32_t SclHz>
struct Bus {
  static Status begin() {
    (void)SclHz;
    return Status::Ok;
  }
};

struct MockWrite {
  uint8_t reg;
  std::vector<uint8_t> data;
};

inline std::vector<MockWrite>& writes() {
  static std::vector<MockWrite> value;
  return value;
}

template <typename Address, typename Traits, typename BusType>
struct Device {
  static Status writeReg(uint8_t reg, uint8_t value) {
    (void)sizeof(Address);
    (void)sizeof(Traits);
    (void)sizeof(BusType);
    MockWrite write = {reg, std::vector<uint8_t>(1, value)};
    writes().push_back(write);
    return Status::Ok;
  }

  static Status write(uint8_t reg, const uint8_t* data, uint8_t size) {
    MockWrite write = {reg, std::vector<uint8_t>(data, data + size)};
    writes().push_back(write);
    return Status::Ok;
  }
};

} // namespace wirestream
