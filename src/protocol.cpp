#include "protocol.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

namespace rs {
namespace {

uint16_t encode_scale(float value, float lo, float hi) {
  value = std::clamp(value, lo, hi);
  const double scaled =
      (static_cast<double>(value) - lo) * 65535.0 / (hi - lo);
  return static_cast<uint16_t>(std::lround(scaled));
}

void put_be16(std::array<uint8_t, 8>& data, std::size_t offset,
              uint16_t value) {
  data[offset] = static_cast<uint8_t>(value >> 8);
  data[offset + 1] = static_cast<uint8_t>(value & 0xFF);
}

}  // namespace

RequestFrame make_read_request(uint8_t motor_id, uint16_t index) {
  const uint32_t can_id = (uint32_t{kCommRead} << 24) |
                          (uint32_t{kMasterId} << 8) |
                          motor_id;
  return {can_id, {static_cast<uint8_t>(index & 0xFF),
                   static_cast<uint8_t>(index >> 8), 0, 0, 0, 0, 0, 0}};
}

RequestFrame make_enable(uint8_t motor_id) {
  return {uint32_t{3} << 24 | uint32_t{kMasterId} << 8 | motor_id, {}};
}

RequestFrame make_disable(uint8_t motor_id) {
  return {uint32_t{4} << 24 | uint32_t{kMasterId} << 8 | motor_id, {}};
}

RequestFrame make_motion(uint8_t motor_id, float position, float velocity,
                         float kp, float kd, float torque) {
  const uint16_t position_u = encode_scale(position, -12.5f, 12.5f);
  const uint16_t velocity_u = encode_scale(velocity, -44.0f, 44.0f);
  const uint16_t kp_u = encode_scale(kp, 0.0f, 500.0f);
  const uint16_t kd_u = encode_scale(kd, 0.0f, 5.0f);
  const uint16_t torque_u = encode_scale(torque, -17.0f, 17.0f);

  std::array<uint8_t, 8> data{};
  put_be16(data, 0, position_u);
  put_be16(data, 2, velocity_u);
  put_be16(data, 4, kp_u);
  put_be16(data, 6, kd_u);

  const uint32_t can_id =
      uint32_t{1} << 24 | (uint32_t{torque_u} << 8) | motor_id;
  return {can_id, data};
}

std::optional<MotionFeedback> parse_motion_feedback(
    uint32_t can_id, std::span<const uint8_t> data) {
  if (((can_id >> 24) & 0xFF) != 0x02) {
    return std::nullopt;
  }
  if ((can_id & 0xFF) != kMasterId) {
    return std::nullopt;
  }
  if (data.size() != 8) {
    return std::nullopt;
  }

  const uint16_t raw = static_cast<uint16_t>(data[0]) << 8 |
                       static_cast<uint16_t>(data[1]);
  const float angle = 25.0f * static_cast<float>(raw) / 65535.0f - 12.5f;
  return MotionFeedback{static_cast<uint8_t>((can_id >> 8) & 0xFF), angle};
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
