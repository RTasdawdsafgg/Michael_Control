// 独立验证工具：按 docs/udp_servo_protocol.md 以 50 Hz 发送 8 通道演示报文。
// 不依赖仓库内其他模块，便于在 main/CLI 尚未集成时先验证协议与 mock server。

#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>
#include <string_view>
#include <thread>

#include "udp_servo.hpp"

namespace {

void usage(std::ostream& out) {
  out << "udp_servo_sender - send UDP servo protocol v1.0 demo packets at 50 Hz\n\n"
         "Usage: udp_servo_sender [options]\n"
         "  --host <ipv4>          destination address (default 127.0.0.1)\n"
         "  --port <port>          destination UDP port (default 8888)\n"
         "  --count <n>            send n packets then exit (default: until Ctrl+C)\n"
         "  --print-once           print one packet and exit (no UDP)\n"
         "  --record <path>        JSONL ring file (default servo_recording.jsonl)\n"
         "  --no-record            disable JSONL recording\n"
         "  --record-capacity <n>  ring size in packets (default 3000 = 60 s)\n"
         "  --record-flush-ms <n>  rewrite interval in ms (default 1000)\n"
         "  --help                 show this help\n";
}

bool parse_u64(std::string_view text, uint64_t& value) {
  const auto [ptr, ec] =
      std::from_chars(text.data(), text.data() + text.size(), value);
  return ec == std::errc{} && ptr == text.data() + text.size();
}

// 只生成 8 通道角度采样；Speed / Accel 交由 ServoKinematics 计算。
struct DemoSource {
  std::atomic<uint64_t> produced{0};
  std::chrono::steady_clock::time_point start =
      std::chrono::steady_clock::now();

  std::array<rs::ServoSample, 8> operator()() {
    produced.fetch_add(1, std::memory_order_relaxed);

    const auto now = std::chrono::steady_clock::now();
    const double t = std::chrono::duration<double>(now - start).count();

    constexpr double kAmplitude[8] = {1.20, 1.10, 0.90, 1.20,
                                      0.70, 1.00, 0.80, 1.15};
    constexpr double kOmega[8] = {0.60, 0.85, 1.10, 0.45,
                                  1.40, 0.75, 1.00, 0.55};
    constexpr double kPhase[8] = {0.0, 0.9, 1.8, 2.7,
                                  3.6, 4.5, 5.4, 6.3};

    std::array<rs::ServoSample, 8> samples{};
    for (size_t i = 0; i < samples.size(); ++i) {
      samples[i].angle =
          kAmplitude[i] * std::sin(kOmega[i] * t + kPhase[i]);
      samples[i].online = true;
      samples[i].time = now;
    }
    return samples;
  }
};

std::array<rs::ServoBlock, 8> with_demo_polarity(
    std::array<rs::ServoBlock, 8> blocks) {
  for (size_t i = 0; i < blocks.size(); ++i) {
    blocks[i].reverse = (i % 2) == 1;
  }
  return blocks;
}

}  // namespace

int main(int argc, char** argv) {
  std::string host = "127.0.0.1";
  uint16_t port = 8888;
  uint64_t count = 0;  // 0 = 一直发送
  bool print_once = false;

  std::string record_path = "servo_recording.jsonl";
  bool record_enabled = true;
  uint64_t record_capacity = 3000;    // 50 Hz * 60 s
  uint64_t record_flush_ms = 1000;

  for (int i = 1; i < argc; ++i) {
    const std::string_view arg = argv[i];
    if (arg == "--host" && i + 1 < argc) {
      host = argv[++i];
    } else if (arg == "--port" && i + 1 < argc) {
      uint64_t value = 0;
      if (!parse_u64(argv[++i], value) || value == 0 || value > 65535) {
        std::cerr << "invalid --port\n";
        return 2;
      }
      port = static_cast<uint16_t>(value);
    } else if (arg == "--count" && i + 1 < argc) {
      if (!parse_u64(argv[++i], count)) {
        std::cerr << "invalid --count\n";
        return 2;
      }
    } else if (arg == "--record" && i + 1 < argc) {
      record_path = argv[++i];
      record_enabled = true;
    } else if (arg == "--no-record") {
      record_enabled = false;
    } else if (arg == "--record-capacity" && i + 1 < argc) {
      if (!parse_u64(argv[++i], record_capacity) || record_capacity == 0) {
        std::cerr << "invalid --record-capacity\n";
        return 2;
      }
    } else if (arg == "--record-flush-ms" && i + 1 < argc) {
      if (!parse_u64(argv[++i], record_flush_ms)) {
        std::cerr << "invalid --record-flush-ms\n";
        return 2;
      }
    } else if (arg == "--print-once") {
      print_once = true;
    } else if (arg == "--help" || arg == "-h") {
      usage(std::cout);
      return 0;
    } else {
      std::cerr << "unknown or incomplete option: " << arg << "\n";
      usage(std::cerr);
      return 2;
    }
  }

  DemoSource source;
  rs::ServoKinematics kinematics;

  if (print_once) {
    std::cout << rs::build_servo_packet(
        with_demo_polarity(kinematics.update(source())), rs::unix_time_ms());
    return 0;
  }

  std::string error;
  auto publisher = rs::UdpServoPublisher::open(host, port, error);
  if (!publisher) {
    std::cerr << "error: " << error << "\n";
    return 1;
  }

  std::unique_ptr<rs::JsonlRecorder> recorder;
  if (record_enabled) {
    std::string record_error;
    recorder = rs::JsonlRecorder::open(
        record_path, static_cast<size_t>(record_capacity),
        std::chrono::milliseconds(record_flush_ms), record_error);
    if (!recorder) {
      std::cerr << "error: " << record_error << "\n";
      return 1;
    }
  }

  rs::ServoPublishLoop loop(
      *publisher,
      [&] { return with_demo_polarity(kinematics.update(source())); },
      [&](std::string_view payload) {
        if (recorder) {
          recorder->record(payload);
        }
      });
  std::thread worker([&loop] { loop.run(); });

  if (count > 0) {
    while (source.produced.load(std::memory_order_relaxed) < count) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    loop.stop();
  }
  worker.join();

  if (recorder) {
    std::string record_error;
    if (!recorder->flush(record_error)) {
      std::cerr << "record flush: " << record_error << "\n";
    } else {
      std::cout << "recorded " << recorder->size() << " packets to "
                << record_path << "\n";
    }
  }

  if (const std::string last = loop.last_error(); !last.empty()) {
    std::cerr << "last error: " << last << "\n";
  }
  return 0;
}
