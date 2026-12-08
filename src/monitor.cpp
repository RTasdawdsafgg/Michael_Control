#include "monitor.hpp"

#include <algorithm>
#include <cmath>

namespace rs {
namespace {

constexpr double kEmaTimeConstantSeconds = 0.1;
constexpr auto kFilterResetGap = std::chrono::milliseconds(100);

}  // namespace

void MonitorState::on_response(uint8_t id, float angle, Clock::time_point now,
                               double latency_ms) {
  std::lock_guard lock(mutex_);
  auto& state = states_[id];

  if (state.has_value && now - state.last_seen > kFilterResetGap) {
    state.filter_initialized = false;
  }
  if (!state.filter_initialized) {
    state.angle = angle;
    state.filter_initialized = true;
  } else {
    const double dt =
        std::chrono::duration<double>(now - state.last_seen).count();
    const float alpha =
        dt > 0.0
            ? static_cast<float>(
                  1.0 - std::exp(-dt / kEmaTimeConstantSeconds))
            : 1.0f;
    state.angle += alpha * (angle - state.angle);
  }
  state.has_value = true;
  state.last_seen = now;
  state.latency_ms = latency_ms;
  state.read_error = false;
}

void MonitorState::on_read_error(uint8_t id, Clock::time_point now,
                                 double latency_ms) {
  std::lock_guard lock(mutex_);
  auto& state = states_[id];
  state.has_value = false;
  state.last_seen = now;
  state.latency_ms = latency_ms;
  state.read_error = true;
  state.filter_initialized = false;
}

std::optional<MotorState> MonitorState::get(uint8_t id) const {
  std::lock_guard lock(mutex_);
  const auto& state = states_[id];
  if (state.last_seen == Clock::time_point{}) {
    return std::nullopt;
  }
  return state;
}

std::vector<MotorState> MonitorState::snapshot(
    std::span<const uint8_t> ids) const {
  std::lock_guard lock(mutex_);
  std::vector<MotorState> result;
  result.reserve(ids.size());
  for (const uint8_t id : ids) {
    result.push_back(states_[id]);
  }
  return result;
}

bool is_online(const MotorState& state, Clock::time_point now,
               std::chrono::milliseconds timeout) {
  return state.has_value && (now - state.last_seen <= timeout);
}

bool MonitorState::apply_response(const ReadResponse& response,
                                  uint16_t expected_index,
                                  std::span<const uint8_t> expected_ids,
                                  Clock::time_point now, double latency_ms) {
  if (response.index != expected_index) {
    return false;
  }
  if (std::find(expected_ids.begin(), expected_ids.end(), response.motor_id) ==
      expected_ids.end()) {
    return false;
  }

  if (response.ok) {
    on_response(response.motor_id, response.value, now, latency_ms);
  } else {
    on_read_error(response.motor_id, now, latency_ms);
  }
  return true;
}

}  // namespace rs
