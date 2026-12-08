#include "format.hpp"

#include <cmath>
#include <cstdio>

namespace rs {
namespace {

constexpr double kPi = 3.14159265358979323846;

template <typename T>
bool has_finite_value(const std::optional<T>& value) {
  return value.has_value() && std::isfinite(static_cast<double>(*value));
}

}  // namespace

float normalize_angle(float angle) {
  if (!std::isfinite(angle)) {
    return angle;
  }
  return static_cast<float>(
      std::remainder(static_cast<double>(angle), 2.0 * kPi));
}

std::string format_rad(std::optional<float> value) {
  if (!has_finite_value(value)) {
    return "--";
  }
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.4f", static_cast<double>(*value));
  return buffer;
}

std::string format_deg(std::optional<float> value) {
  if (!has_finite_value(value)) {
    return "--";
  }
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.2f",
                static_cast<double>(*value) * 180.0 / kPi);
  return buffer;
}

std::string format_latency(std::optional<double> value) {
  if (!has_finite_value(value)) {
    return "--";
  }
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%ld ms", std::lround(*value));
  return buffer;
}

std::string format_status(int rate_hz, std::size_t motor_count,
                          std::string_view last_error, bool all_offline_long) {
  std::string status = "poll " + std::to_string(rate_hz) + "Hz · " +
                       std::to_string(motor_count) +
                       " motors · q quit · last error: " +
                       (last_error.empty() ? "none" : std::string(last_error));
  if (all_offline_long) {
    status += " · no motor responding: check wiring/ID/0x7019 support";
  }
  return status;
}

}  // namespace rs
