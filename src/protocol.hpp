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
RequestFrame make_enable(uint8_t motor_id);
RequestFrame make_disable(uint8_t motor_id);
RequestFrame make_motion(uint8_t motor_id, float position, float velocity,
                         float kp, float kd, float torque);

struct MotionFeedback {
  uint8_t motor_id;
  float angle;
};

std::optional<MotionFeedback> parse_motion_feedback(
    uint32_t can_id, std::span<const uint8_t> data);

struct ReadResponse {
  uint8_t motor_id;
  uint16_t index;
  bool ok;
  float value;
};

std::optional<ReadResponse> parse_read_response(
    uint32_t can_id, std::span<const uint8_t> data);

float decode_le_f32(std::span<const uint8_t> bytes);

}  // namespace rs
