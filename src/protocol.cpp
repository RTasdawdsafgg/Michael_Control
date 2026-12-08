#include "protocol.hpp"

namespace rs {

RequestFrame make_read_request(uint8_t motor_id, uint16_t index) {
  const uint32_t can_id = (uint32_t{kCommRead} << 24) |
                          (uint32_t{kMasterId} << 8) |
                          motor_id;
  return {can_id, {static_cast<uint8_t>(index & 0xFF),
                   static_cast<uint8_t>(index >> 8), 0, 0, 0, 0, 0, 0}};
}

}  // namespace rs
