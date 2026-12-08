#include "protocol.hpp"

#include <bit>

namespace rs {

RequestFrame make_read_request(uint8_t motor_id, uint16_t index) {
  const uint32_t can_id = (uint32_t{kCommRead} << 24) |
                          (uint32_t{kMasterId} << 8) |
                          motor_id;
  return {can_id, {static_cast<uint8_t>(index & 0xFF),
                   static_cast<uint8_t>(index >> 8), 0, 0, 0, 0, 0, 0}};
}

float decode_le_f32(std::span<const uint8_t> bytes) {
  const uint32_t bits = uint32_t{bytes[0]} |
                        (uint32_t{bytes[1]} << 8) |
                        (uint32_t{bytes[2]} << 16) |
                        (uint32_t{bytes[3]} << 24);
  return std::bit_cast<float>(bits);
}

std::optional<ReadResponse> parse_read_response(
    uint32_t can_id, std::span<const uint8_t> data) {
  if (((can_id >> 24) & 0xFF) != kCommRead) {
    return std::nullopt;
  }
  if ((can_id & 0xFF) != kMasterId) {
    return std::nullopt;
  }
  if (data.size() != 8) {
    return std::nullopt;
  }

  const uint8_t motor_id = static_cast<uint8_t>((can_id >> 8) & 0xFF);
  const uint8_t error = static_cast<uint8_t>((can_id >> 16) & 0xFF);
  const uint16_t index = static_cast<uint16_t>(data[0]) |
                         (static_cast<uint16_t>(data[1]) << 8);
  const bool ok = (error == 0);
  const float value = ok ? decode_le_f32(data.subspan(4, 4)) : 0.0f;
  return ReadResponse{motor_id, index, ok, value};
}

}  // namespace rs
