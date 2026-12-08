#include "cli.hpp"

#include <algorithm>
#include <charconv>
#include <system_error>

namespace rs {
namespace {

std::string_view trim(std::string_view text) {
  while (!text.empty() && (text.front() == ' ' || text.front() == '\t')) {
    text.remove_prefix(1);
  }
  while (!text.empty() && (text.back() == ' ' || text.back() == '\t')) {
    text.remove_suffix(1);
  }
  return text;
}

bool parse_int(std::string_view text, int& value) {
  text = trim(text);
  if (text.empty()) {
    return false;
  }
  int parsed = 0;
  const auto [ptr, ec] =
      std::from_chars(text.data(), text.data() + text.size(), parsed);
  if (ec != std::errc{} || ptr != text.data() + text.size()) {
    return false;
  }
  value = parsed;
  return true;
}

bool parse_index(std::string_view text, uint16_t& value) {
  text = trim(text);
  if (text.empty()) {
    return false;
  }
  int base = 10;
  if (text.size() > 2 && text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
    text.remove_prefix(2);
    base = 16;
  }
  unsigned parsed = 0;
  const auto [ptr, ec] = std::from_chars(text.data(),
                                          text.data() + text.size(), parsed, base);
  if (ec != std::errc{} || ptr != text.data() + text.size() || parsed > 0xFFFF) {
    return false;
  }
  value = static_cast<uint16_t>(parsed);
  return true;
}

}  // namespace

std::optional<std::vector<uint8_t>> parse_ids(std::string_view text,
                                              std::string& error) {
  std::vector<uint8_t> ids;
  std::string_view rest = text;

  while (true) {
    const auto comma = rest.find(',');
    std::string_view token = trim(rest.substr(0, comma));
    if (token.empty()) {
      error = "empty motor ID in list";
      return std::nullopt;
    }

    const auto dash = token.find('-');
    if (dash != std::string_view::npos) {
      if (token.find('-', dash + 1) != std::string_view::npos) {
        error = "invalid motor ID range: " + std::string(token);
        return std::nullopt;
      }
      int first = 0;
      int last = 0;
      if (!parse_int(token.substr(0, dash), first) ||
          !parse_int(token.substr(dash + 1), last)) {
        error = "invalid motor ID range: " + std::string(token);
        return std::nullopt;
      }
      if (first < 0 || last < 0 || first > 255 || last > 255) {
        error = "motor ID out of range 0-255: " + std::string(token);
        return std::nullopt;
      }
      if (first > last) {
        error = "reversed motor ID range: " + std::string(token);
        return std::nullopt;
      }
      for (int id = first; id <= last; ++id) {
        ids.push_back(static_cast<uint8_t>(id));
      }
    } else {
      int id = 0;
      if (!parse_int(token, id)) {
        error = "invalid motor ID: " + std::string(token);
        return std::nullopt;
      }
      if (id < 0 || id > 255) {
        error = "motor ID out of range 0-255: " + std::string(token);
        return std::nullopt;
      }
      ids.push_back(static_cast<uint8_t>(id));
    }

    if (comma == std::string_view::npos) {
      break;
    }
    rest.remove_prefix(comma + 1);
  }

  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  return ids;
}

std::optional<Options> parse_args(int argc, char** argv, std::string& error) {
  Options options;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];

    const auto require_value = [&](std::string_view name)
        -> std::optional<std::string_view> {
      if (i + 1 >= argc) {
        error = "missing value for " + std::string(name);
        return std::nullopt;
      }
      return std::string_view(argv[++i]);
    };

    if (arg == "--interface") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      if (value->empty()) {
        error = "empty interface name";
        return std::nullopt;
      }
      options.interface = std::string(*value);
    } else if (arg == "--ids") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      auto ids = parse_ids(*value, error);
      if (!ids) {
        return std::nullopt;
      }
      options.ids = std::move(*ids);
    } else if (arg == "--rate") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      int rate = 0;
      if (!parse_int(*value, rate) || rate < 1 || rate > 1000) {
        error = "invalid --rate (expected 1-1000): " + std::string(*value);
        return std::nullopt;
      }
      options.rate_hz = rate;
    } else if (arg == "--timeout") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      int timeout = 0;
      if (!parse_int(*value, timeout) || timeout < 50 || timeout > 10000) {
        error = "invalid --timeout (expected 50-10000 ms): " +
                std::string(*value);
        return std::nullopt;
      }
      options.timeout_ms = timeout;
    } else if (arg == "--index") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      uint16_t index = 0;
      if (!parse_index(*value, index)) {
        error = "invalid --index: " + std::string(*value);
        return std::nullopt;
      }
      options.index = index;
    } else if (arg == "--udp-host") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      if (value->empty()) {
        error = "empty UDP host";
        return std::nullopt;
      }
      options.udp_host = std::string(*value);
    } else if (arg == "--udp-port") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      int port = 0;
      if (!parse_int(*value, port) || port < 1 || port > 65535) {
        error = "invalid --udp-port (expected 1-65535): " +
                std::string(*value);
        return std::nullopt;
      }
      options.udp_port = static_cast<uint16_t>(port);
    } else if (arg == "--record") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      if (value->empty()) {
        error = "empty record path";
        return std::nullopt;
      }
      options.record_path = std::string(*value);
      options.record_enabled = true;
    } else if (arg == "--no-record") {
      options.record_enabled = false;
    } else if (arg == "--record-capacity") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      int capacity = 0;
      if (!parse_int(*value, capacity) || capacity < 1 ||
          capacity > 1000000) {
        error = "invalid --record-capacity (expected 1-1000000): " +
                std::string(*value);
        return std::nullopt;
      }
      options.record_capacity = capacity;
    } else if (arg == "--record-flush-ms") {
      const auto value = require_value(arg);
      if (!value) {
        return std::nullopt;
      }
      int flush_ms = 0;
      if (!parse_int(*value, flush_ms) || flush_ms < 0 || flush_ms > 60000) {
        error = "invalid --record-flush-ms (expected 0-60000): " +
                std::string(*value);
        return std::nullopt;
      }
      options.record_flush_ms = flush_ms;
    } else if (arg == "--self-test") {
      options.self_test = true;
    } else if (arg == "--help" || arg == "-h") {
      options.help = true;
    } else {
      error = "unknown option: " + std::string(arg);
      return std::nullopt;
    }
  }

  return options;
}

}  // namespace rs
