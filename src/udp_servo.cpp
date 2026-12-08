#include "udp_servo.hpp"

#include <netdb.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <thread>
#include <utility>

#include <nlohmann/json.hpp>

namespace rs {
namespace {

using ordered_json = nlohmann::ordered_json;

constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kMaxSampleGapSeconds = 0.5;   // 超过视为断线/重连
constexpr double kMaxPlausibleSpeed = 1000.0;  // rad/s，文档 §4.2 的明显非物理阈值
constexpr double kMaxPlausibleAccel = 10000.0; // rad/s²

double finite_or_zero(double value) {
  return std::isfinite(value) ? value : 0.0;
}

std::string io_error(std::string_view what) {
  return std::string(what) + ": " + std::strerror(errno);
}

double canonical_zero(double value) {
  // -0.0 合法但无意义，统一输出 +0.0（文档 §3.2）。
  return value == 0.0 ? 0.0 : value;
}

ordered_json make_block(size_t index, const ServoBlock& block) {
  ordered_json json;
  // 字段名大小写必须严格匹配文档 §2.3；顺序也按文档给出，便于人工核对。
  // Id 由通道下标决定，保证 1..8 且包内唯一。
  json["Id"] = static_cast<double>(index + 1);
  json["Angle"] = canonical_zero(normalize_angle(block.angle));
  json["Speed"] = canonical_zero(finite_or_zero(block.speed));
  json["Accel"] = canonical_zero(finite_or_zero(block.accel));
  json["Reverse"] = block.reverse;
  return json;
}

}  // namespace

double normalize_angle(double angle) {
  if (!std::isfinite(angle)) {
    return 0.0;
  }
  // remainder 的结果落在 [-π, π]，满足文档 §4.1。
  return std::remainder(angle, 2.0 * std::numbers::pi);
}

int64_t unix_time_ms() {
  using namespace std::chrono;
  return duration_cast<milliseconds>(system_clock::now().time_since_epoch())
      .count();
}

void ServoKinematics::reset() { states_ = {}; }

std::array<ServoBlock, 8> ServoKinematics::update(
    const std::array<ServoSample, 8>& samples) {
  std::array<ServoBlock, 8> blocks{};

  for (size_t i = 0; i < blocks.size(); ++i) {
    ChannelState& state = states_[i];
    const ServoSample& sample = samples[i];

    // 离线或数值异常：清空该通道，按协议只能发 0。
    if (!sample.online || !std::isfinite(sample.angle)) {
      state = ChannelState{};
      continue;
    }

    if (!state.initialized) {
      state.initialized = true;
      state.angle = normalize_angle(sample.angle);
      state.speed = 0.0;
      state.accel = 0.0;
      state.has_speed = false;
      state.time = sample.time;
    } else if (sample.time > state.time) {
      const double dt =
          std::chrono::duration<double>(sample.time - state.time).count();
      const double angle = normalize_angle(sample.angle);

      if (dt <= kMaxSampleGapSeconds) {
        // 最短路径差分：跨 ±π 时差值仍在 [-π, π]。
        const double delta = std::remainder(angle - state.angle, kTwoPi);
        const double speed = delta / dt;

        if (std::isfinite(speed) && std::fabs(speed) <= kMaxPlausibleSpeed) {
          double accel = state.has_speed ? (speed - state.speed) / dt : 0.0;
          if (!std::isfinite(accel) || std::fabs(accel) > kMaxPlausibleAccel) {
            accel = 0.0;
          }
          state.speed = speed;
          state.accel = accel;
          state.has_speed = true;
        } else {
          // 非物理跳变：不要复用旧速度，避免下一帧产生假加速度。
          state.speed = 0.0;
          state.accel = 0.0;
          state.has_speed = false;
        }
      } else {
        // 断线/长时间无采样后恢复：重新起步。
        state.speed = 0.0;
        state.accel = 0.0;
        state.has_speed = false;
      }

      state.angle = angle;
      state.time = sample.time;
    }

    blocks[i].angle = state.angle;
    blocks[i].speed = state.speed;
    blocks[i].accel = state.accel;
  }

  return blocks;
}

std::string build_servo_packet(const std::array<ServoBlock, 8>& blocks,
                               int64_t timestamp_ms) {
  ordered_json root;
  ordered_json::array_t array = ordered_json::array();
  array.reserve(blocks.size());
  for (size_t i = 0; i < blocks.size(); ++i) {
    array.push_back(make_block(i, blocks[i]));
  }
  root["blocks"] = std::move(array);
  root["timestamp"] = timestamp_ms;
  // dump() 输出单行 UTF-8，无 BOM、无结尾换行；NaN/Inf 已在上面清零。
  return root.dump();
}

std::optional<UdpServoPublisher> UdpServoPublisher::open(
    std::string_view host, uint16_t port, std::string& error) {
  addrinfo hints{};
  hints.ai_family = AF_INET;  // 文档 §0：IPv4 单播
  hints.ai_socktype = SOCK_DGRAM;

  addrinfo* result = nullptr;
  const std::string host_str(host);
  const std::string port_str = std::to_string(port);
  const int rc =
      ::getaddrinfo(host_str.c_str(), port_str.c_str(), &hints, &result);
  if (rc != 0) {
    error = "resolve " + host_str + ": " + ::gai_strerror(rc);
    return std::nullopt;
  }

  const int fd =
      ::socket(result->ai_family, result->ai_socktype, result->ai_protocol);
  if (fd < 0) {
    error = std::string("udp socket: ") + std::strerror(errno);
    ::freeaddrinfo(result);
    return std::nullopt;
  }

  // 文档 §7：SO_SNDBUF >= 64 KB，吸收突发。
  int sndbuf = 1 << 16;
  ::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

  if (::connect(fd, result->ai_addr, result->ai_addrlen) < 0) {
    error = std::string("udp connect: ") + std::strerror(errno);
    ::close(fd);
    ::freeaddrinfo(result);
    return std::nullopt;
  }

  ::freeaddrinfo(result);
  return UdpServoPublisher(fd);
}

UdpServoPublisher::~UdpServoPublisher() {
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

UdpServoPublisher::UdpServoPublisher(UdpServoPublisher&& other) noexcept
    : fd_(other.fd_) {
  other.fd_ = -1;
}

UdpServoPublisher& UdpServoPublisher::operator=(
    UdpServoPublisher&& other) noexcept {
  if (this != &other) {
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = other.fd_;
    other.fd_ = -1;
  }
  return *this;
}

bool UdpServoPublisher::send(std::string_view payload, std::string& error) {
  const ssize_t written = ::send(fd_, payload.data(), payload.size(), 0);
  if (written != static_cast<ssize_t>(payload.size())) {
    error = std::string("udp send: ") + std::strerror(errno);
    return false;
  }
  return true;
}

ServoPublishLoop::ServoPublishLoop(UdpServoPublisher& publisher, Source source,
                                   Sink sink)
    : publisher_(publisher),
      source_(std::move(source)),
      sink_(std::move(sink)) {}

void ServoPublishLoop::run() {
  using namespace std::chrono;

  constexpr auto kPeriod = milliseconds(20);  // 文档 §7：50 Hz
  const auto start = steady_clock::now();     // 单调钟做节拍
  uint64_t tick = 0;

  while (!stop_.load()) {
    const auto blocks = source_();
    // 时间戳用实时钟，且在序列化前一刻取（文档 §6.1）。
    const std::string payload = build_servo_packet(blocks, unix_time_ms());

    if (sink_) {
      sink_(payload);
    }

    std::string error;
    if (!publisher_.send(payload, error)) {
      std::lock_guard lock(error_mutex_);
      last_error_ = std::move(error);
    }

    ++tick;
    // 文档 §7：绝对时基 t_next = t0 + n*T，不用 sleep(20ms) 逐次累加。
    auto next = start + tick * kPeriod;
    const auto now = steady_clock::now();
    if (next <= now) {
      // 已经错过周期：直接跳到下一个未来周期，不补发。
      const auto behind = now - next;
      tick += static_cast<uint64_t>(behind / kPeriod) + 1;
      next = start + tick * kPeriod;
    }
    std::this_thread::sleep_until(next);
  }
}

void ServoPublishLoop::stop() { stop_.store(true); }

std::string ServoPublishLoop::last_error() const {
  std::lock_guard lock(error_mutex_);
  return last_error_;
}

JsonlRecorder::JsonlRecorder(std::string path, size_t capacity,
                             std::chrono::milliseconds flush_interval)
    : path_(std::move(path)),
      capacity_(capacity),
      flush_interval_(flush_interval),
      // 首包立即落盘，之后按 flush_interval 周期刷新。
      last_flush_(std::chrono::steady_clock::now() - flush_interval) {}

std::unique_ptr<JsonlRecorder> JsonlRecorder::open(
    std::string path, size_t capacity,
    std::chrono::milliseconds flush_interval, std::string& error) {
  if (path.empty()) {
    error = "empty record path";
    return nullptr;
  }
  if (capacity == 0) {
    error = "record capacity must be > 0";
    return nullptr;
  }
  if (flush_interval < std::chrono::milliseconds(0)) {
    error = "record flush interval must be >= 0";
    return nullptr;
  }

  std::unique_ptr<JsonlRecorder> recorder(
      new JsonlRecorder(std::move(path), capacity, flush_interval));

  // 保留上次运行的最后 capacity 条，避免重启后丢失最近一分钟。
  // 同时校验文件确为 JSONL，防止误覆盖其他文件。
  std::error_code ec;
  if (std::filesystem::exists(recorder->path_, ec)) {
    if (!std::filesystem::is_regular_file(recorder->path_, ec)) {
      error = recorder->path_ + " is not a regular file";
      return nullptr;
    }

    std::ifstream in(recorder->path_);
    if (!in) {
      error = io_error("open " + recorder->path_);
      return nullptr;
    }

    std::string line;
    size_t line_no = 0;
    while (std::getline(in, line)) {
      ++line_no;
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      if (line.empty()) {
        continue;
      }

      const auto json = nlohmann::json::parse(line, nullptr, false);
      if (json.is_discarded() || !json.is_object()) {
        error = "not a JSONL record at " + recorder->path_ + ":" +
                std::to_string(line_no);
        return nullptr;
      }

      recorder->lines_.push_back(std::move(line));
      if (recorder->lines_.size() > recorder->capacity_) {
        recorder->lines_.pop_front();
      }
    }
    if (in.bad()) {
      error = io_error("read " + recorder->path_);
      return nullptr;
    }
  } else if (ec) {
    error = "stat " + recorder->path_ + ": " + ec.message();
    return nullptr;
  }

  return recorder;
}

JsonlRecorder::~JsonlRecorder() {
  std::string error;
  (void)flush(error);
}

void JsonlRecorder::record(std::string_view payload) {
  if (payload.empty()) {
    return;
  }

  std::lock_guard lock(mutex_);
  lines_.emplace_back(payload);
  if (lines_.size() > capacity_) {
    lines_.pop_front();
  }
  dirty_ = true;

  const auto now = std::chrono::steady_clock::now();
  if (now - last_flush_ >= flush_interval_) {
    // 先推进时间，避免持续写失败时每包都重试。
    last_flush_ = now;
    std::string error;
    (void)flush_locked(error);
  }
}

bool JsonlRecorder::flush(std::string& error) {
  std::lock_guard lock(mutex_);
  return flush_locked(error);
}

size_t JsonlRecorder::size() const {
  std::lock_guard lock(mutex_);
  return lines_.size();
}

bool JsonlRecorder::flush_locked(std::string& error) {
  if (!dirty_) {
    return true;
  }

  // 同目录临时文件 + rename，保证读取方永远看到完整文件。
  const std::string temp = path_ + ".tmp";
  {
    std::ofstream out(temp, std::ios::binary | std::ios::trunc);
    if (!out) {
      error = io_error("open " + temp);
      return false;
    }

    for (const auto& line : lines_) {
      out.write(line.data(), static_cast<std::streamsize>(line.size()));
      out.put('\n');
      if (!out) {
        error = "write " + temp + " failed";
        out.close();
        std::remove(temp.c_str());
        return false;
      }
    }

    out.close();
    if (!out) {
      error = "close " + temp + " failed";
      std::remove(temp.c_str());
      return false;
    }
  }

  if (std::rename(temp.c_str(), path_.c_str()) != 0) {
    error = io_error("rename " + temp + " -> " + path_);
    std::remove(temp.c_str());
    return false;
  }

  dirty_ = false;
  last_flush_ = std::chrono::steady_clock::now();
  return true;
}

}  // namespace rs
