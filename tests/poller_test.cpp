#include "check.hpp"
#include "monitor.hpp"
#include "poller.hpp"
#include <linux/can.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>
#include <unordered_map>
#include <vector>

namespace {

struct NullTransport : rs::FrameTransport {
  std::atomic<int> sends{0};

  bool send(const rs::RequestFrame&, std::string&) override {
    ++sends;
    return true;
  }

  std::optional<can_frame> receive(std::chrono::milliseconds,
                                   std::string&) override {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return std::nullopt;
  }
};

}  // namespace

int main() {
  const uint8_t good[8] = {0x19, 0x70, 0, 0, 0x00, 0x00, 0xC0, 0x3F};
  can_frame f{};
  f.can_id = 0x110001FD | CAN_EFF_FLAG;
  f.can_dlc = 8;
  std::memcpy(f.data, good, 8);

  rs::MonitorState st;
  std::vector<uint8_t> ids{1, 2};
  auto t0 = rs::Clock::now();
  std::unordered_map<uint8_t, rs::Clock::time_point> pending{{1, t0}};
  CHECK(rs::process_frame(f, 0x7019, ids, st, pending,
                          t0 + std::chrono::milliseconds(10)));
  auto s = st.get(1);
  CHECK(s && s->has_value && s->angle == 1.5f && s->latency_ms == 10.0);

  can_frame other = f;
  other.can_id = 0x110009FD | CAN_EFF_FLAG;
  CHECK(!rs::process_frame(other, 0x7019, ids, st, pending, t0));
  auto after_other = st.get(1);
  CHECK(after_other && after_other->angle == 1.5f && !after_other->read_error);
  CHECK(!st.get(9).has_value());

  can_frame no_eff = f;
  no_eff.can_id = 0x110001FD;
  CHECK(!rs::process_frame(no_eff, 0x7019, ids, st, pending, t0));
  auto after_no_eff = st.get(1);
  CHECK(after_no_eff && after_no_eff->angle == 1.5f &&
        !after_no_eff->read_error);

  can_frame short_frame = f;
  short_frame.can_dlc = 7;
  CHECK(!rs::process_frame(short_frame, 0x7019, ids, st, pending, t0));
  auto after_short = st.get(1);
  CHECK(after_short && after_short->angle == 1.5f &&
        !after_short->read_error);

  // Regression for Important 1: on_update must fire inside a poll cycle even
  // when the cycle is longer than the offline timeout.
  rs::Options options;
  options.ids = {1};
  options.rate_hz = 2;      // 500 ms cycle
  options.timeout_ms = 50;  // shorter than the cycle
  rs::MonitorState poll_state;
  NullTransport transport;
  std::atomic<int> updates{0};
  rs::Poller poller(transport, options, poll_state,
                    [&updates] { ++updates; });

  std::thread poller_thread([&poller] { poller.run(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  const int updates_before_stop = updates.load();
  poller.stop();
  poller_thread.join();

  CHECK(updates_before_stop >= 1);
  CHECK(transport.sends.load() >= 1);
  return g_failures ? 1 : 0;
}
