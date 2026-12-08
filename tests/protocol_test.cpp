#include "check.hpp"
#include "protocol.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <span>

int main() {
  auto r = rs::make_read_request(3, 0x7019);
  CHECK(r.can_id == 0x1100FD03u);
  CHECK(r.data == (std::array<uint8_t, 8>{0x19, 0x70, 0, 0, 0, 0, 0, 0}));

  auto r2 = rs::make_read_request(255, 0x7014);
  CHECK(r2.can_id == 0x1100FDFFu);
  CHECK(r2.data[0] == 0x14 && r2.data[1] == 0x70);

  const uint8_t good[8] = {0x19, 0x70, 0, 0, 0x00, 0x00, 0xC0, 0x3F};
  auto ok = rs::parse_read_response(0x110001FD, good);
  CHECK(ok.has_value());
  CHECK(ok->motor_id == 1 && ok->index == 0x7019 && ok->ok);
  CHECK(ok->value == 1.5f);

  auto err = rs::parse_read_response(0x110101FD, good);
  CHECK(err.has_value() && !err->ok);

  CHECK(!rs::parse_read_response(0x110001FE, good).has_value());  // 主机 ID 不符
  CHECK(!rs::parse_read_response(0x120001FD, good).has_value());  // 通信类型不符
  CHECK(!rs::parse_read_response(0x110001FD,
        std::span<const uint8_t>(good, 7)).has_value());          // 短帧

  const uint8_t neg[4] = {0, 0, 0, 0xC0};
  CHECK(rs::decode_le_f32(neg) == -2.0f);
  const uint8_t nan_bytes[4] = {0, 0, 0xC0, 0x7F};
  CHECK(std::isnan(rs::decode_le_f32(nan_bytes)));

  auto en = rs::make_enable(3);
  CHECK(en.can_id == 0x0300FD03u);
  CHECK(std::all_of(en.data.begin(), en.data.end(),
                    [](uint8_t b) { return b == 0; }));

  auto dis = rs::make_disable(255);
  CHECK(dis.can_id == 0x0400FDFFu);

  auto motion = rs::make_motion(1, 0.0f, 0.0f, 5.0f, 0.5f, 0.0f);
  CHECK(motion.can_id == 0x01800001u);
  CHECK(motion.data == (std::array<uint8_t, 8>{0x80, 0x00, 0x80, 0x00,
                                               0x02, 0x8F, 0x19, 0x9A}));

  auto full = rs::make_motion(1, 12.5f, 44.0f, 500.0f, 5.0f, 17.0f);
  CHECK(full.can_id == 0x01FFFF01u);
  CHECK(full.data == (std::array<uint8_t, 8>{0xFF, 0xFF, 0xFF, 0xFF,
                                             0xFF, 0xFF, 0xFF, 0xFF}));

  const uint8_t fb[8] = {0x80, 0x00, 0, 0, 0, 0, 0, 0};
  auto zero = rs::parse_motion_feedback(0x028001FD, fb);
  CHECK(zero && zero->motor_id == 1 && std::abs(zero->angle) < 0.001f);
  const uint8_t neg8[8] = {0x00, 0x00, 0, 0, 0, 0, 0, 0};
  auto low = rs::parse_motion_feedback(0x028001FD, neg8);
  CHECK(low && std::abs(low->angle + 12.5f) < 1e-5f);
  const uint8_t pos8[8] = {0xFF, 0xFF, 0, 0, 0, 0, 0, 0};
  auto high = rs::parse_motion_feedback(0x028001FD, pos8);
  CHECK(high && std::abs(high->angle - 12.5f) < 1e-5f);
  CHECK(!rs::parse_motion_feedback(0x030001FD, fb).has_value());
  CHECK(!rs::parse_motion_feedback(0x028001FE, fb).has_value());
  CHECK(!rs::parse_motion_feedback(0x028001FD,
        std::span<const uint8_t>(fb, 7)).has_value());
  return g_failures ? 1 : 0;
}
