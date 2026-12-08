#pragma once
#include <chrono>
#include <cstdint>
#include <vector>

#include "can_bus.hpp"
#include "cli.hpp"

namespace rs {

inline constexpr float kHomingKp = 5.0f;
inline constexpr float kHomingKd = 0.5f;
inline constexpr float kHomingTolerance = 0.05f;

struct HomingMotorResult {
  uint8_t id;
  float angle;
  bool arrived;
};

struct HomingResult {
  std::vector<HomingMotorResult> motors;
  bool all_arrived;
};

HomingResult run_homing(
    FrameTransport& bus, const Options& options,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(2000),
    std::chrono::milliseconds period = std::chrono::milliseconds(20));

}  // namespace rs
