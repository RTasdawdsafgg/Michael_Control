#include "homing.hpp"

#include <linux/can.h>

#include <cmath>
#include <limits>
#include <span>
#include <unordered_map>

#include "protocol.hpp"

namespace rs {

HomingResult run_homing(FrameTransport& bus, const Options& options,
                        std::chrono::milliseconds timeout,
                        std::chrono::milliseconds period) {
  std::unordered_map<uint8_t, float> latest;

  for (const uint8_t id : options.ids) {
    std::string error;
    bus.send(make_enable(id), error);
  }

  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    for (const uint8_t id : options.ids) {
      std::string error;
      bus.send(make_motion(id, 0.0f, 0.0f, kHomingKp, kHomingKd, 0.0f), error);
    }

    const auto cycle_deadline = std::chrono::steady_clock::now() + period;
    while (std::chrono::steady_clock::now() < cycle_deadline) {
      std::string error;
      auto frame = bus.receive(std::chrono::milliseconds(2), error);
      if (!error.empty()) {
        break;
      }
      if (!frame || (frame->can_id & CAN_EFF_FLAG) == 0) {
        continue;
      }
      const auto feedback = parse_motion_feedback(
          frame->can_id & CAN_EFF_MASK,
          std::span<const uint8_t>(frame->data, frame->can_dlc));
      if (feedback) {
        latest[feedback->motor_id] = feedback->angle;
      }
    }

    bool all = true;
    for (const uint8_t id : options.ids) {
      const auto it = latest.find(id);
      if (it == latest.end() || std::abs(it->second) > kHomingTolerance) {
        all = false;
        break;
      }
    }
    if (all) {
      break;
    }
  }

  for (const uint8_t id : options.ids) {
    std::string error;
    bus.send(make_disable(id), error);
  }

  HomingResult result;
  result.all_arrived = true;
  for (const uint8_t id : options.ids) {
    const auto it = latest.find(id);
    const bool has_angle = it != latest.end();
    const bool arrived =
        has_angle && std::abs(it->second) <= kHomingTolerance;
    result.motors.push_back(
        {id,
         has_angle ? it->second : std::numeric_limits<float>::quiet_NaN(),
         arrived});
    result.all_arrived = result.all_arrived && arrived;
  }
  return result;
}

}  // namespace rs
