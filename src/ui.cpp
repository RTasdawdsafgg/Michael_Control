#include "ui.hpp"

#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include <ftxui/dom/table.hpp>
#include <ftxui/screen/color.hpp>

#include "format.hpp"

namespace rs {

ftxui::Element render_view(std::span<const uint8_t> ids,
                           std::span<const MotorState> states,
                           const Options& options, Clock::time_point now,
                           Clock::time_point started_at,
                           std::string_view last_error) {
  using namespace ftxui;

  const auto timeout = std::chrono::milliseconds(options.timeout_ms);
  bool any_online = false;

  std::vector<std::vector<Element>> rows;
  rows.push_back({text("ID") | bold, text("ANGLE(rad)") | bold,
                  text("ANGLE(deg)") | bold, text("STATUS") | bold,
                  text("LATENCY") | bold});

  const MotorState empty;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const MotorState& state = i < states.size() ? states[i] : empty;
    const bool online = is_online(state, now, timeout);
    any_online = any_online || online;

    const auto display_angle = online
                                   ? std::optional<float>(normalize_angle(state.angle))
                                   : std::nullopt;
    const auto latency =
        online ? std::optional<double>(state.latency_ms) : std::nullopt;

    Element status =
        text(state.read_error ? "read error" : (online ? "online" : "offline"));
    status = status | color(state.read_error || !online ? Color::Red
                                                       : Color::Green);

    Element latency_element = text(format_latency(latency));
    if (online && state.latency_ms > 100.0) {
      latency_element = latency_element | color(Color::Yellow);
    }

    rows.push_back({text(std::to_string(static_cast<int>(ids[i]))),
                    text(format_rad(display_angle)),
                    text(format_deg(display_angle)), status,
                    latency_element});
  }

  Table table(rows);
  table.SelectAll().Border(LIGHT);
  table.SelectRow(0).Decorate(bold);
  table.SelectRow(0).SeparatorVertical(LIGHT);
  table.SelectAll().SeparatorVertical(LIGHT);

  const bool all_offline_long =
      !any_online && now - started_at > std::chrono::seconds(3);

  return vbox({
             text("RobStride Angle Monitor · " + options.interface +
                  " @ 1Mbps") |
                 bold,
             separator(),
             table.Render(),
             separator(),
             text(format_status(options.rate_hz, ids.size(), last_error,
                                all_offline_long)) |
                 color(Color::GrayDark),
         }) |
         border;
}

}  // namespace rs
