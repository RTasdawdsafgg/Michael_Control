#include "check.hpp"
#include "monitor.hpp"
#include "poller.hpp"
#include <linux/can.h>

#include <chrono>
#include <cstring>
#include <unordered_map>
#include <vector>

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

  can_frame no_eff = f;
  no_eff.can_id = 0x110001FD;
  CHECK(!rs::process_frame(no_eff, 0x7019, ids, st, pending, t0));

  can_frame short_frame = f;
  short_frame.can_dlc = 7;
  CHECK(!rs::process_frame(short_frame, 0x7019, ids, st, pending, t0));

  return g_failures ? 1 : 0;
}
