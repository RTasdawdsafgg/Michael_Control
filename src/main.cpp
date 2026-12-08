#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <thread>

#include <ftxui/component/component.hpp>
#include <ftxui/component/event.hpp>
#include <ftxui/component/screen_interactive.hpp>

#include "can_bus.hpp"
#include "cli.hpp"
#include "homing.hpp"
#include "monitor.hpp"
#include "poller.hpp"
#include "self_test.hpp"
#include "udp_servo.hpp"
#include "ui.hpp"

namespace {

void print_usage(std::ostream& out) {
  out << "motor_monitor - read RobStride motor angles over CAN\n\n"
      << "Usage: motor_monitor [options]\n"
      << "  --interface <name>  CAN interface (default: can0)\n"
      << "  --ids <list>        motor IDs, e.g. 1-7 or 1,3,5 (default: 1-7)\n"
      << "  --rate <hz>         poll rate 1-1000 (default: 200)\n"
      << "  --timeout <ms>      offline timeout 50-10000 (default: 500)\n"
      << "  --index <hex>       parameter index (default: 0x7019)\n"
      << "  --udp-host <ipv4>   UDP servo destination (default: 127.0.0.1)\n"
      << "  --udp-port <port>   UDP servo port (default: 8888)\n"
      << "  --record <path>     JSONL ring file (default servo_recording.jsonl)\n"
      << "  --no-record         disable JSONL recording\n"
      << "  --record-capacity <n>  ring size in packets (default 3000)\n"
      << "  --record-flush-ms <n>  rewrite interval (default 1000)\n"
      << "  --self-test         run protocol self-test and exit\n"
      << "  --help              show this help\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string error;
  const auto options = rs::parse_args(argc, argv, error);
  if (!options) {
    std::cerr << "error: " << error << "\n\n";
    print_usage(std::cerr);
    return 2;
  }

  if (options->help) {
    print_usage(std::cout);
    return 0;
  }

  if (options->self_test) {
    std::string self_error;
    if (!rs::run_self_test(self_error)) {
      std::cerr << "self-test failed: " << self_error << "\n";
      return 1;
    }
    std::cout << "self-test OK\n";
    return 0;
  }

  auto bus = rs::CanBus::open(options->interface, error);
  if (!bus) {
    std::cerr << "error: " << error << "\n"
              << "hint: check the interface name, bring it up with "
                 "`sudo ip link set " << options->interface
              << " up type can bitrate 1000000`, and check permissions "
                 "(try sudo).\n";
    return 1;
  }

  const auto homing = rs::run_homing(*bus, *options);
  for (const auto& motor : homing.motors) {
    std::cout << "motor " << static_cast<int>(motor.id) << ": ";
    if (std::isnan(motor.angle)) {
      std::cout << "no feedback";
    } else {
      std::cout << (motor.arrived ? "homed" : "timeout") << " ("
                << motor.angle << " rad)";
    }
    std::cout << "\n";
  }
  std::cout << (homing.all_arrived ? "homing complete" : "homing incomplete")
            << std::endl;

  rs::MonitorState state;
  const auto started_at = rs::Clock::now();

  std::optional<rs::UdpServoPublisher> udp_publisher =
      rs::UdpServoPublisher::open(options->udp_host, options->udp_port, error);
  if (!udp_publisher) {
    std::cerr << "warning: UDP servo disabled: " << error << "\n";
  }

  std::unique_ptr<rs::JsonlRecorder> recorder;
  if (udp_publisher && options->record_enabled) {
    std::string record_error;
    recorder = rs::JsonlRecorder::open(
        options->record_path,
        static_cast<std::size_t>(options->record_capacity),
        std::chrono::milliseconds(options->record_flush_ms), record_error);
    if (!recorder) {
      std::cerr << "warning: JSONL recording disabled: " << record_error
                << "\n";
    }
  }

  rs::ServoKinematics kinematics;
  std::unique_ptr<rs::ServoPublishLoop> udp_loop;
  std::thread udp_thread;
  if (udp_publisher) {
    udp_loop = std::make_unique<rs::ServoPublishLoop>(
        *udp_publisher, [&] {
          std::array<rs::ServoSample, 8> samples{};
          const auto now = rs::Clock::now();
          for (std::size_t i = 0; i < samples.size(); ++i) {
            samples[i].time = now;
            const auto motor = state.get(static_cast<uint8_t>(i + 1));
            if (motor && rs::is_online(
                             *motor, now,
                             std::chrono::milliseconds(options->timeout_ms))) {
              samples[i].online = true;
              samples[i].angle = motor->angle;
            }
          }
          return kinematics.update(samples);
        },
        [&recorder](std::string_view payload) {
          if (recorder) {
            recorder->record(payload);
          }
        });
    udp_thread = std::thread([&udp_loop] { udp_loop->run(); });
  }

  auto screen = ftxui::ScreenInteractive::TerminalOutput();

  rs::Poller poller(*bus, *options, state,
                    [&screen] { screen.PostEvent(ftxui::Event::Custom); });

  auto renderer = ftxui::Renderer([&] {
    const std::span<const uint8_t> ids(options->ids);
    std::string last_error = poller.last_error();
    if (udp_loop) {
      const std::string udp_error = udp_loop->last_error();
      if (!udp_error.empty()) {
        if (!last_error.empty()) {
          last_error += " | ";
        }
        last_error += "udp: " + udp_error;
      }
    }
    return rs::render_view(ids, state.snapshot(ids), *options,
                           rs::Clock::now(), started_at, last_error);
  });

  auto component = renderer | ftxui::CatchEvent([&](ftxui::Event event) {
    if (event == ftxui::Event::Character('q') ||
        event == ftxui::Event::CtrlC) {
      screen.ExitLoopClosure()();
      return true;
    }
    return false;
  });

  std::thread poller_thread([&poller] { poller.run(); });
  screen.Loop(component);
  poller.stop();
  poller_thread.join();
  if (udp_loop) {
    udp_loop->stop();
    udp_thread.join();
  }
  if (recorder) {
    std::string record_error;
    if (!recorder->flush(record_error)) {
      std::cerr << "record flush: " << record_error << "\n";
    }
  }
  return 0;
}
