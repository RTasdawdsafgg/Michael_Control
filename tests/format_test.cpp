#include "check.hpp"
#include "format.hpp"

#include <cmath>
#include <limits>
#include <optional>
#include <string>

int main() {
  CHECK(rs::format_rad(1.5f) == "1.5000");
  CHECK(rs::format_rad(std::nullopt) == "--");
  CHECK(rs::format_rad(std::nanf("")) == "--");
  CHECK(rs::format_rad(std::numeric_limits<float>::infinity()) == "--");
  CHECK(rs::format_deg(1.0f) == "57.30");
  CHECK(rs::format_deg(std::nullopt) == "--");
  CHECK(rs::format_latency(12.4) == "12 ms");
  CHECK(rs::format_latency(std::nullopt) == "--");
  CHECK(rs::format_status(50, 7, "", false).find("poll 50Hz") !=
        std::string::npos);
  CHECK(rs::format_status(50, 7, "", true).find("no motor responding") !=
        std::string::npos);

  CHECK(std::abs(rs::normalize_angle(0.1f) - 0.1f) < 1e-6f);
  const float pi = 3.14159265358979323846f;
  CHECK(std::abs(rs::normalize_angle(1.5f * pi) + 0.5f * pi) < 1e-5f);
  CHECK(std::abs(rs::normalize_angle(-1.5f * pi) - 0.5f * pi) < 1e-5f);
  CHECK(std::isnan(rs::normalize_angle(std::nanf(""))));
  return g_failures ? 1 : 0;
}
