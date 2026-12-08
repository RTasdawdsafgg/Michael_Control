#include "check.hpp"
#include "homing.hpp"
#include "protocol.hpp"

#include <linux/can.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace {

uint16_t raw_for(float angle) {
  return static_cast<uint16_t>(
      std::lround((angle + 12.5f) / 25.0f * 65535.0f));
}

struct FakeTransport : rs::FrameTransport {
  std::vector<rs::RequestFrame> sent;
  bool feedback = true;
  float feedback_angle = 0.0f;
  bool wrong_host = false;
  bool fail_enable = false;

  bool send(const rs::RequestFrame& frame, std::string&) override {
    if (fail_enable && ((frame.can_id >> 24) == 0x03)) {
      return false;
    }
    sent.push_back(frame);
    return true;
  }

  std::optional<can_frame> receive(std::chrono::milliseconds,
                                   std::string&) override {
    if (!feedback) {
      return std::nullopt;
    }
    can_frame frame{};
    frame.can_id = (wrong_host ? 0x028001FEu : 0x028001FDu) | CAN_EFF_FLAG;
    frame.can_dlc = 8;
    const uint16_t raw = raw_for(feedback_angle);
    frame.data[0] = static_cast<uint8_t>(raw >> 8);
    frame.data[1] = static_cast<uint8_t>(raw & 0xFF);
    return frame;
  }
};

}  // namespace

int main() {
  rs::Options options;
  options.ids = {1};

  {
    FakeTransport bus;
    const auto result = rs::run_homing(bus, options,
                                       std::chrono::milliseconds(100),
                                       std::chrono::milliseconds(5));
    CHECK(!bus.sent.empty());
    CHECK((bus.sent.front().can_id >> 24) == 0x03);
    CHECK((bus.sent.back().can_id >> 24) == 0x04);
    bool saw_motion = false;
    for (const auto& frame : bus.sent) {
      if ((frame.can_id >> 24) == 0x01) {
        saw_motion = true;
        CHECK(frame.data[0] == 0x80 && frame.data[1] == 0x00);
      }
    }
    CHECK(saw_motion);
    CHECK(result.all_arrived);
    CHECK(result.motors.size() == 1 && result.motors[0].arrived);
    CHECK(std::abs(result.motors[0].angle) < 0.01f);
  }

  {
    FakeTransport bus;
    bus.feedback_angle = 1.0f;
    const auto result = rs::run_homing(bus, options,
                                       std::chrono::milliseconds(60),
                                       std::chrono::milliseconds(5));
    CHECK(!result.all_arrived);
    CHECK(!result.motors[0].arrived);
    CHECK((bus.sent.back().can_id >> 24) == 0x04);
  }

  {
    FakeTransport bus;
    bus.feedback = false;
    const auto result = rs::run_homing(bus, options,
                                       std::chrono::milliseconds(40),
                                       std::chrono::milliseconds(5));
    CHECK(!result.all_arrived);
    CHECK(std::isnan(result.motors[0].angle));
    CHECK((bus.sent.back().can_id >> 24) == 0x04);
  }

  {
    FakeTransport bus;
    bus.wrong_host = true;
    const auto result = rs::run_homing(bus, options,
                                       std::chrono::milliseconds(40),
                                       std::chrono::milliseconds(5));
    CHECK(!result.all_arrived);
    CHECK((bus.sent.back().can_id >> 24) == 0x04);
  }

  {
    FakeTransport bus;
    bus.fail_enable = true;
    const auto result = rs::run_homing(bus, options,
                                       std::chrono::milliseconds(40),
                                       std::chrono::milliseconds(5));
    bool saw_motion = false;
    for (const auto& frame : bus.sent) {
      if ((frame.can_id >> 24) == 0x01) {
        saw_motion = true;
      }
    }
    CHECK(saw_motion);
    CHECK((bus.sent.back().can_id >> 24) == 0x04);
    CHECK(result.all_arrived);
  }

  {
    FakeTransport bus;
    bus.feedback_angle = 0.02f;
    const auto result = rs::run_homing(bus, options,
                                       std::chrono::milliseconds(60),
                                       std::chrono::milliseconds(5));
    CHECK(!result.all_arrived);
    CHECK(!result.motors[0].arrived);
    CHECK((bus.sent.back().can_id >> 24) == 0x04);
  }

  {
    FakeTransport bus;
    bus.feedback_angle = 0.005f;
    const auto result = rs::run_homing(bus, options,
                                       std::chrono::milliseconds(60),
                                       std::chrono::milliseconds(5));
    CHECK(result.all_arrived);
    CHECK(result.motors[0].arrived);
  }

  return g_failures ? 1 : 0;
}
