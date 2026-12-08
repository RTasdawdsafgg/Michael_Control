#include "check.hpp"
#include "protocol.hpp"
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
  return g_failures ? 1 : 0;
}
