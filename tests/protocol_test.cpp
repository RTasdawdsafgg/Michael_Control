#include "check.hpp"
#include "protocol.hpp"
#include <array>
#include <cstdint>

int main() {
  auto r = rs::make_read_request(3, 0x7019);
  CHECK(r.can_id == 0x1100FD03u);
  CHECK(r.data == (std::array<uint8_t, 8>{0x19, 0x70, 0, 0, 0, 0, 0, 0}));

  auto r2 = rs::make_read_request(255, 0x7014);
  CHECK(r2.can_id == 0x1100FDFFu);
  CHECK(r2.data[0] == 0x14 && r2.data[1] == 0x70);
  return g_failures ? 1 : 0;
}
