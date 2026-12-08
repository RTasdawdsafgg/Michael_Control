#pragma once
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace rs {

float normalize_angle(float angle);
std::string format_rad(std::optional<float> value);
std::string format_deg(std::optional<float> value);
std::string format_latency(std::optional<double> value);
std::string format_status(int rate_hz, std::size_t motor_count,
                          std::string_view last_error, bool all_offline_long);

}  // namespace rs
