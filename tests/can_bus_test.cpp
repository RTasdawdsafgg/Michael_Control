#include "can_bus.hpp"
#include "check.hpp"
#include <string>

int main() {
  std::string err;
  auto bus = rs::CanBus::open("rsnosuch0", err);
  CHECK(!bus.has_value());
  CHECK(err.find("rsnosuch0") != std::string::npos);
  return g_failures ? 1 : 0;
}
