#include "check.hpp"
#include "monitor.hpp"
#include "protocol.hpp"
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

int main() {
  rs::MonitorState st;
  auto now = rs::Clock::now();
  CHECK(!st.get(1).has_value());

  CHECK(st.apply_response(rs::ReadResponse{1, 0x7019, true, 0.25f},
                          0x7019, std::vector<uint8_t>{1, 2}, now, 12.0));
  auto s = st.get(1);
  CHECK(s && s->has_value && s->angle == 0.25f && s->latency_ms == 12.0);

  CHECK(!st.apply_response(rs::ReadResponse{1, 0x7014, true, 9.0f},
                           0x7019, std::vector<uint8_t>{1, 2}, now, 1.0));
  CHECK(!st.apply_response(rs::ReadResponse{9, 0x7019, true, 9.0f},
                           0x7019, std::vector<uint8_t>{1, 2}, now, 1.0));

  CHECK(st.apply_response(rs::ReadResponse{2, 0x7019, false, 0.0f},
                          0x7019, std::vector<uint8_t>{1, 2}, now, 3.0));
  auto e = st.get(2);
  CHECK(e && e->read_error && !e->has_value);

  CHECK(rs::is_online(*s, now + std::chrono::milliseconds(500),
                      std::chrono::milliseconds(500)));
  CHECK(!rs::is_online(*s, now + std::chrono::milliseconds(501),
                       std::chrono::milliseconds(500)));

  auto snap = st.snapshot(std::vector<uint8_t>{2, 1});
  CHECK(snap.size() == 2 && snap[1].angle == 0.25f);

  CHECK(st.apply_response(rs::ReadResponse{1, 0x7019, true, 0.75f},
                          0x7019, std::vector<uint8_t>{1, 2},
                          now + std::chrono::milliseconds(600), 5.0));
  auto recovered = st.get(1);
  CHECK(recovered && recovered->angle == 0.75f);
  CHECK(rs::is_online(*recovered, now + std::chrono::milliseconds(600),
                      std::chrono::milliseconds(500)));

  constexpr double kTau = 0.1;
  const double alpha20 = 1.0 - std::exp(-0.020 / kTau);
  const float expected20 = 0.10f + static_cast<float>(alpha20) * 0.20f;
  const float expected40 =
      expected20 + static_cast<float>(alpha20) * (0.10f - expected20);

  rs::MonitorState filtered;
  const std::vector<uint8_t> one{1};
  const auto t = rs::Clock::now();
  filtered.apply_response({1, 0x7019, true, 0.10f}, 0x7019, one, t, 1.0);
  CHECK(std::abs(filtered.get(1)->angle - 0.10f) < 1e-6f);

  filtered.apply_response({1, 0x7019, true, 0.30f}, 0x7019, one,
                          t + std::chrono::milliseconds(20), 1.0);
  CHECK(std::abs(filtered.get(1)->angle - expected20) < 1e-5f);

  filtered.apply_response({1, 0x7019, true, 0.10f}, 0x7019, one,
                          t + std::chrono::milliseconds(40), 1.0);
  CHECK(std::abs(filtered.get(1)->angle - expected40) < 1e-5f);

  filtered.apply_response({1, 0x7019, true, 0.30f}, 0x7019, one,
                          t + std::chrono::milliseconds(300), 1.0);
  CHECK(std::abs(filtered.get(1)->angle - 0.30f) < 1e-6f);

  filtered.on_read_error(1, t + std::chrono::milliseconds(320), 1.0);
  filtered.apply_response({1, 0x7019, true, 0.20f}, 0x7019, one,
                          t + std::chrono::milliseconds(340), 1.0);
  CHECK(std::abs(filtered.get(1)->angle - 0.20f) < 1e-6f);

  rs::MonitorState fast;
  fast.apply_response({1, 0x7019, true, 0.10f}, 0x7019, one, t, 1.0);
  fast.apply_response({1, 0x7019, true, 0.30f}, 0x7019, one,
                      t + std::chrono::milliseconds(5), 1.0);
  const double alpha5 = 1.0 - std::exp(-0.005 / kTau);
  const float expected5 = 0.10f + static_cast<float>(alpha5) * 0.20f;
  CHECK(std::abs(fast.get(1)->angle - expected5) < 1e-5f);

  return g_failures ? 1 : 0;
}
