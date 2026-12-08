#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numbers>
#include <set>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "check.hpp"
#include "udp_servo.hpp"

namespace {

constexpr double kPi = std::numbers::pi;
using SteadyClock = std::chrono::steady_clock;

bool near(double a, double b, double eps = 1e-9) {
  return std::fabs(a - b) < eps;
}

std::array<rs::ServoSample, 8> samples_of(double angle, bool online,
                                          SteadyClock::time_point time) {
  std::array<rs::ServoSample, 8> samples{};
  for (auto& sample : samples) {
    sample.angle = angle;
    sample.online = online;
    sample.time = time;
  }
  return samples;
}

std::vector<std::string> read_lines(const std::string& path) {
  std::vector<std::string> lines;
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line)) {
    lines.push_back(line);
  }
  return lines;
}

}  // namespace

int main() {
  // ---- 角度归一化（文档 §4.1）----
  CHECK(near(rs::normalize_angle(0.5), 0.5));
  CHECK(near(rs::normalize_angle(2.0 * kPi + 0.25), 0.25));
  CHECK(near(rs::normalize_angle(-2.0 * kPi - 0.25), -0.25));
  CHECK(rs::normalize_angle(3.0 * kPi) >= -kPi);
  CHECK(rs::normalize_angle(3.0 * kPi) <= kPi);
  CHECK(rs::normalize_angle(std::numeric_limits<double>::quiet_NaN()) == 0.0);
  CHECK(rs::normalize_angle(std::numeric_limits<double>::infinity()) == 0.0);

  // ---- Speed / Accel 差分计算 ----
  {
    rs::ServoKinematics kin;
    const auto t0 =
        SteadyClock::time_point{} + std::chrono::milliseconds(1000);

    auto blocks = kin.update(samples_of(0.0, true, t0));
    CHECK(blocks[0].angle == 0.0);
    CHECK(blocks[0].speed == 0.0);
    CHECK(blocks[0].accel == 0.0);

    // 20 ms 内 +0.2 rad -> 10 rad/s；首次速度没有前一帧，Accel 为 0
    blocks = kin.update(
        samples_of(0.2, true, t0 + std::chrono::milliseconds(20)));
    CHECK(near(blocks[0].angle, 0.2));
    CHECK(near(blocks[0].speed, 10.0));
    CHECK(blocks[0].accel == 0.0);

    // 再 20 ms 内 +0.4 rad -> 20 rad/s；Δv/Δt = (20-10)/0.02 = 500 rad/s²
    blocks = kin.update(
        samples_of(0.6, true, t0 + std::chrono::milliseconds(40)));
    CHECK(near(blocks[0].angle, 0.6));
    CHECK(near(blocks[0].speed, 20.0));
    CHECK(near(blocks[0].accel, 500.0));

    // 同一采样时刻不能重复积分
    blocks = kin.update(
        samples_of(0.9, true, t0 + std::chrono::milliseconds(40)));
    CHECK(near(blocks[0].angle, 0.6));
    CHECK(near(blocks[0].speed, 20.0));

    // 离线：输出全 0，并清空状态
    blocks = kin.update(
        samples_of(0.9, false, t0 + std::chrono::milliseconds(60)));
    CHECK(blocks[0].angle == 0.0);
    CHECK(blocks[0].speed == 0.0);
    CHECK(blocks[0].accel == 0.0);

    // 恢复后的第一帧：速度为 0，不产生假加速度
    blocks = kin.update(
        samples_of(0.9, true, t0 + std::chrono::milliseconds(80)));
    CHECK(near(blocks[0].angle, 0.9));
    CHECK(blocks[0].speed == 0.0);
    CHECK(blocks[0].accel == 0.0);
  }

  // 跨 ±π 走最短路径，不能产生一整圈的假速度
  {
    rs::ServoKinematics kin;
    const auto t0 =
        SteadyClock::time_point{} + std::chrono::milliseconds(1000);
    kin.update(samples_of(3.1, true, t0));
    const auto blocks = kin.update(
        samples_of(-3.1, true, t0 + std::chrono::milliseconds(20)));
    const double expected =
        std::remainder(-3.1 - 3.1, 2.0 * kPi) / 0.020;
    CHECK(near(blocks[0].speed, expected, 1e-9));
    CHECK(std::fabs(blocks[0].speed) < 10.0);  // 不是 ~310 rad/s 的假速度
  }

  // 采样间隔过大：导数复位，避免断线后出现巨大速度
  {
    rs::ServoKinematics kin;
    const auto t0 =
        SteadyClock::time_point{} + std::chrono::milliseconds(1000);
    kin.update(samples_of(0.0, true, t0));
    auto blocks = kin.update(
        samples_of(0.5, true, t0 + std::chrono::milliseconds(600)));
    CHECK(blocks[0].speed == 0.0);
    CHECK(blocks[0].accel == 0.0);
    CHECK(near(blocks[0].angle, 0.5));

    blocks = kin.update(
        samples_of(0.7, true, t0 + std::chrono::milliseconds(620)));
    CHECK(near(blocks[0].speed, 10.0));
    CHECK(blocks[0].accel == 0.0);  // 复位后的第一帧不算加速度
  }

  // ---- JSONL 滚动记录 ----
  {
    const std::string path = "/tmp/michael_udp_recorder_test_" +
                             std::to_string(::getpid()) + ".jsonl";
    std::filesystem::remove(path);

    std::string error;
    auto recorder = rs::JsonlRecorder::open(
        path, 3, std::chrono::milliseconds(0), error);
    CHECK(recorder != nullptr);
    if (recorder) {
      recorder->record("{\"n\":1}");
      recorder->record("{\"n\":2}");
      recorder->record("{\"n\":3}");
      recorder->record("{\"n\":4}");
      CHECK(recorder->size() == 3);
      CHECK(recorder->flush(error));

      const auto lines = read_lines(path);
      CHECK(lines.size() == 3);
      CHECK(lines[0] == "{\"n\":2}");
      CHECK(lines[1] == "{\"n\":3}");
      CHECK(lines[2] == "{\"n\":4}");

      // 重新打开应保留最近 3 条，并继续滚动
      auto reopened = rs::JsonlRecorder::open(
          path, 3, std::chrono::milliseconds(0), error);
      CHECK(reopened != nullptr);
      if (reopened) {
        CHECK(reopened->size() == 3);
        reopened->record("{\"n\":5}");
        CHECK(reopened->flush(error));

        const auto lines2 = read_lines(path);
        CHECK(lines2.size() == 3);
        CHECK(lines2[0] == "{\"n\":3}");
        CHECK(lines2[1] == "{\"n\":4}");
        CHECK(lines2[2] == "{\"n\":5}");
      }
    }

    // 非 JSONL 文件必须拒绝，不能误覆盖
    {
      std::ofstream out(path, std::ios::binary | std::ios::trunc);
      out << "not json\n";
    }
    error.clear();
    auto rejected = rs::JsonlRecorder::open(
        path, 3, std::chrono::milliseconds(0), error);
    CHECK(rejected == nullptr);
    CHECK(!error.empty());

    std::filesystem::remove(path);
  }

  // ---- 报文结构（文档 §2 / §3 / §5）----
  std::array<rs::ServoBlock, 8> blocks{};
  for (size_t i = 0; i < blocks.size(); ++i) {
    blocks[i].angle = 0.1 * static_cast<double>(i);
    blocks[i].speed = 1.0;
    blocks[i].accel = 2.0;
    blocks[i].reverse = (i % 2) == 1;
  }
  blocks[0].angle = 3.0 * kPi;  // 必须归一化
  blocks[1].angle = -0.7854;
  blocks[1].speed = std::numeric_limits<double>::quiet_NaN();
  blocks[1].accel = std::numeric_limits<double>::infinity();
  blocks[2].speed = -0.0;  // 必须规范化为 +0.0

  constexpr int64_t kTimestamp = 1796735465123LL;
  const std::string packet = rs::build_servo_packet(blocks, kTimestamp);

  CHECK(!packet.empty());
  CHECK(packet.size() < 1472);  // 文档 §0 / §9：不得分片
  CHECK(packet.find('\n') == std::string::npos);  // 无结尾换行
  CHECK(packet.find('\r') == std::string::npos);
  CHECK(packet.front() == '{');
  CHECK(packet.back() == '}');
  CHECK(packet.find("null") == std::string::npos);  // NaN/Inf 不得变成 null
  CHECK(packet.find("nan") == std::string::npos);
  CHECK(packet.find("inf") == std::string::npos);

  const auto json = nlohmann::json::parse(packet);
  CHECK(json.is_object());
  CHECK(json.size() == 2);  // additionalProperties: false
  CHECK(json.contains("blocks"));
  CHECK(json.contains("timestamp"));
  CHECK(json["blocks"].is_array());
  CHECK(json["blocks"].size() == 8);
  CHECK(json["timestamp"].is_number_integer() ||
        json["timestamp"].is_number_unsigned());
  CHECK(json["timestamp"].get<int64_t>() == kTimestamp);

  std::set<int64_t> ids;
  for (size_t i = 0; i < 8; ++i) {
    const auto& block = json["blocks"][i];
    CHECK(block.is_object());
    CHECK(block.size() == 5);  // 恰好 5 个字段
    CHECK(block.contains("Id"));
    CHECK(block.contains("Angle"));
    CHECK(block.contains("Speed"));
    CHECK(block.contains("Accel"));
    CHECK(block.contains("Reverse"));

    CHECK(block["Id"].is_number());
    const double id = block["Id"].get<double>();
    CHECK(id == static_cast<double>(i + 1));  // Id 从 1 开始
    CHECK(id == std::floor(id));
    CHECK(id >= 1.0 && id <= 8.0);
    CHECK(ids.insert(static_cast<int64_t>(id)).second);  // 包内唯一

    CHECK(block["Angle"].is_number());
    const double angle = block["Angle"].get<double>();
    CHECK(std::isfinite(angle));
    CHECK(angle >= -kPi && angle <= kPi);

    CHECK(block["Speed"].is_number());
    CHECK(std::isfinite(block["Speed"].get<double>()));
    CHECK(block["Accel"].is_number());
    CHECK(std::isfinite(block["Accel"].get<double>()));
    CHECK(block["Reverse"].is_boolean());
  }
  CHECK(ids.size() == 8);

  // NaN / Inf 被清零
  CHECK(json["blocks"][1]["Speed"].get<double>() == 0.0);
  CHECK(json["blocks"][1]["Accel"].get<double>() == 0.0);
  // -0.0 被规范化为 +0.0
  CHECK(json["blocks"][2]["Speed"].get<double>() == 0.0);
  CHECK(!std::signbit(json["blocks"][2]["Speed"].get<double>()));

  // ---- 最坏长度：数值取较长表示时仍不得超过 1472 B（文档 §9）----
  std::array<rs::ServoBlock, 8> worst{};
  for (auto& block : worst) {
    block.angle = -kPi;
    block.speed = 1234567890.1234567;
    block.accel = -1234567890.1234567;
    block.reverse = true;
  }
  const std::string worst_packet =
      rs::build_servo_packet(worst, 253402300799999LL);
  CHECK(worst_packet.size() < 1472);

  // ---- 时间戳（文档 §6.1）----
  const int64_t now_ms = rs::unix_time_ms();
  CHECK(now_ms > 1'700'000'000'000LL);
  CHECK(now_ms < 2'600'000'000'000LL);

  // ---- UDP 回环发送 ----
  const int recv_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  CHECK(recv_fd >= 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;
  CHECK(::bind(recv_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);

  socklen_t len = sizeof(addr);
  CHECK(::getsockname(recv_fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0);
  const uint16_t port = ntohs(addr.sin_port);

  timeval timeout{};
  timeout.tv_sec = 1;
  timeout.tv_usec = 0;
  ::setsockopt(recv_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

  std::string error;
  auto publisher = rs::UdpServoPublisher::open("127.0.0.1", port, error);
  CHECK(publisher.has_value());
  if (publisher) {
    CHECK(publisher->send(packet, error));

    std::vector<char> buffer(2048);
    const ssize_t got =
        ::recvfrom(recv_fd, buffer.data(), buffer.size(), 0, nullptr, nullptr);
    CHECK(got == static_cast<ssize_t>(packet.size()));
    CHECK(std::string(buffer.data(), static_cast<size_t>(got)) == packet);
  }
  ::close(recv_fd);

  return g_failures ? 1 : 0;
}
