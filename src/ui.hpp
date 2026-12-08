#pragma once
#include <cstdint>
#include <span>
#include <string_view>

#include <ftxui/dom/elements.hpp>

#include "cli.hpp"
#include "monitor.hpp"

namespace rs {

ftxui::Element render_view(std::span<const uint8_t> ids,
                           std::span<const MotorState> states,
                           const Options& options, Clock::time_point now,
                           Clock::time_point started_at,
                           std::string_view last_error);

}  // namespace rs
