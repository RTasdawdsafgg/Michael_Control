#include "self_test.hpp"

#include <cstdint>

#include "protocol.hpp"

namespace rs {

bool run_self_test(std::string& error) {
  const auto request = make_read_request(3, 0x7019);
  if (request.can_id != 0x1100FD03u) {
    error = "request id";
    return false;
  }
  if (request.data[0] != 0x19 || request.data[1] != 0x70) {
    error = "request data";
    return false;
  }

  const uint8_t bytes[4] = {0x00, 0x00, 0xC0, 0x3F};
  if (decode_le_f32(bytes) != 1.5f) {
    error = "float decode";
    return false;
  }

  const uint8_t frame[8] = {0x19, 0x70, 0, 0, 0x00, 0x00, 0xC0, 0x3F};
  const auto response = parse_read_response(0x110001FD, frame);
  if (!response || !response->ok || response->value != 1.5f) {
    error = "response parse";
    return false;
  }
  return true;
}

}  // namespace rs
