#include "poller.hpp"

#include <thread>
#include <utility>

#include "protocol.hpp"

namespace rs {

bool process_frame(
    const can_frame& frame, uint16_t expected_index,
    std::span<const uint8_t> expected_ids, MonitorState& state,
    const std::unordered_map<uint8_t, Clock::time_point>& pending,
    Clock::time_point now) {
  if ((frame.can_id & CAN_EFF_FLAG) == 0) {
    return false;
  }

  const uint32_t extended_id = frame.can_id & CAN_EFF_MASK;
  const auto response = parse_read_response(
      extended_id, std::span<const uint8_t>(frame.data, frame.can_dlc));
  if (!response) {
    return false;
  }

  double latency_ms = 0.0;
  const auto pending_it = pending.find(response->motor_id);
  if (pending_it != pending.end()) {
    latency_ms =
        std::chrono::duration<double, std::milli>(now - pending_it->second)
            .count();
  }

  return state.apply_response(*response, expected_index, expected_ids, now,
                              latency_ms);
}

Poller::Poller(FrameTransport& bus, Options options, MonitorState& state,
               std::function<void()> on_update)
    : bus_(bus),
      options_(std::move(options)),
      state_(state),
      on_update_(std::move(on_update)) {}

void Poller::stop() { stop_.store(true); }

std::string Poller::last_error() const {
  std::lock_guard lock(error_mutex_);
  return last_error_;
}

void Poller::set_error(std::string message) {
  std::lock_guard lock(error_mutex_);
  last_error_ = std::move(message);
}

void Poller::run() {
  using namespace std::chrono;

  const auto period = microseconds(1'000'000 / options_.rate_hz);
  const auto update_interval = milliseconds(66);
  auto last_update = Clock::now();

  const auto maybe_update = [&](Clock::time_point now) {
    if (on_update_ && now - last_update >= update_interval) {
      last_update = now;
      on_update_();
    }
  };

  while (!stop_.load()) {
    const auto cycle_start = Clock::now();
    std::unordered_map<uint8_t, Clock::time_point> pending;
    pending.reserve(options_.ids.size());

    for (const uint8_t id : options_.ids) {
      std::string error;
      if (bus_.send(make_read_request(id, options_.index), error)) {
        pending[id] = Clock::now();
      } else {
        set_error(std::move(error));
      }
    }

    const auto deadline = cycle_start + period;
    while (!stop_.load()) {
      const auto now = Clock::now();
      if (now >= deadline) {
        break;
      }

      auto wait = duration_cast<milliseconds>(deadline - now);
      if (wait > milliseconds(5)) {
        wait = milliseconds(5);
      }
      if (wait < milliseconds(1)) {
        wait = milliseconds(1);
      }

      std::string error;
      auto frame = bus_.receive(wait, error);
      if (!error.empty()) {
        set_error(std::move(error));
        break;
      }
      if (frame) {
        process_frame(*frame, options_.index, options_.ids, state_, pending,
                      Clock::now());
      }
      maybe_update(Clock::now());
    }

    const auto now = Clock::now();
    maybe_update(now);
    if (now < deadline) {
      std::this_thread::sleep_until(deadline);
    }
    maybe_update(Clock::now());
  }
}

}  // namespace rs
