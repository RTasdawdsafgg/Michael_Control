#pragma once
#include <linux/can.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <span>
#include <string>
#include <unordered_map>

#include "can_bus.hpp"
#include "cli.hpp"
#include "monitor.hpp"

namespace rs {

bool process_frame(
    const can_frame& frame, uint16_t expected_index,
    std::span<const uint8_t> expected_ids, MonitorState& state,
    const std::unordered_map<uint8_t, Clock::time_point>& pending,
    Clock::time_point now);

class Poller {
 public:
  Poller(FrameTransport& bus, Options options, MonitorState& state,
         std::function<void()> on_update);
  void run();
  void stop();
  std::string last_error() const;

 private:
  void set_error(std::string message);

  FrameTransport& bus_;
  Options options_;
  MonitorState& state_;
  std::function<void()> on_update_;
  std::atomic_bool stop_{false};
  mutable std::mutex error_mutex_;
  std::string last_error_;
};

}  // namespace rs
