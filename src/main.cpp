#include <chrono>
#include <cmath>
#include <iostream>
#include <span>
#include <string>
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
#include "ui.hpp"

namespace {

void print_usage(std::ostream& out) {
  out << "motor_monitor - read RobStride motor angles over CAN\n\n"
      << "Usage: motor_monitor [options]\n"
      << "  --interface <name>  CAN interface (default: can0)\n"
      << "  --ids <list>        motor IDs, e.g. 1-7 or 1,3,5 (default: 1-7)\n"
      << "  --rate <hz>         poll rate 1-1000 (default: 50)\n"
      << "  --timeout <ms>      offline timeout 50-10000 (default: 500)\n"
      << "  --index <hex>       parameter index (default: 0x7019)\n"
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
  auto screen = ftxui::ScreenInteractive::TerminalOutput();

  rs::Poller poller(*bus, *options, state,
                    [&screen] { screen.PostEvent(ftxui::Event::Custom); });

  auto renderer = ftxui::Renderer([&] {
    const std::span<const uint8_t> ids(options->ids);
    return rs::render_view(ids, state.snapshot(ids), *options,
                           rs::Clock::now(), started_at, poller.last_error());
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
  return 0;
}
