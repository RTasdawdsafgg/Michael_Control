#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <span>

namespace rs {

inline constexpr uint8_t kMasterId = 0xFD;
inline constexpr uint8_t kCommRead = 0x11;
inline constexpr uint16_t kDefaultIndex = 0x7019;

struct RequestFrame {
  uint32_t can_id;
  std::array<uint8_t, 8> data;
};

RequestFrame make_read_request(uint8_t motor_id, uint16_t index);

}  // namespace rs
