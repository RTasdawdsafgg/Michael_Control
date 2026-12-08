#pragma once
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <vector>

#include "protocol.hpp"

namespace rs {

using Clock = std::chrono::steady_clock;

struct MotorState {
  float angle = 0.0f;
  bool has_value = false;
  Clock::time_point last_seen{};
  double latency_ms = 0.0;
  bool read_error = false;
  std::array<float, 3> history{};
  std::size_t history_count = 0;
  std::size_t history_index = 0;
};

class MonitorState {
 public:
  void on_response(uint8_t id, float angle, Clock::time_point now,
                   double latency_ms);
  void on_read_error(uint8_t id, Clock::time_point now, double latency_ms);
  std::optional<MotorState> get(uint8_t id) const;
  std::vector<MotorState> snapshot(std::span<const uint8_t> ids) const;
  bool apply_response(const ReadResponse& response, uint16_t expected_index,
                      std::span<const uint8_t> expected_ids,
                      Clock::time_point now, double latency_ms);

 private:
  mutable std::mutex mutex_;
  std::array<MotorState, 256> states_{};
};

bool is_online(const MotorState& state, Clock::time_point now,
               std::chrono::milliseconds timeout);

}  // namespace rs
