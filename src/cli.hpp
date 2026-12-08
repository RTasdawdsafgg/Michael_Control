#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace rs {

struct Options {
  std::string interface = "can0";
  std::vector<uint8_t> ids{1, 2, 3, 4, 5, 6, 7};
  int rate_hz = 50;
  int timeout_ms = 500;
  uint16_t index = 0x7019;
  std::string udp_host = "127.0.0.1";
  uint16_t udp_port = 8888;
  bool self_test = false;
  bool help = false;
};

std::optional<Options> parse_args(int argc, char** argv, std::string& error);

std::optional<std::vector<uint8_t>> parse_ids(std::string_view text,
                                              std::string& error);

}  // namespace rs
