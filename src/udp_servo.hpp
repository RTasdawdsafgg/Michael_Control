#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>

namespace rs {

// 协议中的一个通道数据块。Id 由数组下标固定生成：
// blocks[0] -> 1.0, ..., blocks[7] -> 8.0，保证 Id 为 1..8 且包内唯一。
struct ServoBlock {
  double angle = 0.0;    // rad；发送前归一到 [-π, π]
  double speed = 0.0;    // rad/s
  double accel = 0.0;    // rad/s²
  bool reverse = false;  // 极性位
};

// 某个通道的一次角度采样。
struct ServoSample {
  double angle = 0.0;  // rad，原始角度（可以是多圈值）
  bool online = false; // 该通道当前是否可用
  std::chrono::steady_clock::time_point time{};  // 采样时刻（单调钟）
};

// 从角度序列计算 Speed / Accel。
//
// - 同一通道只有 time 前进时才视为新采样，避免 50 Hz 发送节拍重复积分；
// - 相邻角度差按最短路径处理，跨 ±π 不会产生一整圈的假速度；
// - 采样间隔大于 0.5 s（离线/重连）或出现非物理跳变时，导数复位为 0；
// - 通道 offline 时输出全 0，恢复后第一帧 Speed / Accel 从 0 开始。
class ServoKinematics {
 public:
  std::array<ServoBlock, 8> update(
      const std::array<ServoSample, 8>& samples);

  void reset();

 private:
  struct ChannelState {
    bool initialized = false;
    bool has_speed = false;
    double angle = 0.0;  // 归一化后的上一次角度
    double speed = 0.0;  // 上一次计算出的速度
    double accel = 0.0;
    std::chrono::steady_clock::time_point time{};
  };

  std::array<ChannelState, 8> states_{};
};

// 归一到 [-π, π]；非有限值返回 0。
double normalize_angle(double angle);

// 按 docs/udp_servo_protocol.md 生成单行 UTF-8 JSON。
// 固定 8 个 block；timestamp 为 UNIX 毫秒（UTC，13 位）。
std::string build_servo_packet(const std::array<ServoBlock, 8>& blocks,
                               int64_t timestamp_ms);

// 当前 UNIX 毫秒时间戳（实时钟）。
int64_t unix_time_ms();

// IPv4 单播 UDP 发送端。
class UdpServoPublisher {
 public:
  static std::optional<UdpServoPublisher> open(std::string_view host,
                                               uint16_t port,
                                               std::string& error);
  ~UdpServoPublisher();

  UdpServoPublisher(const UdpServoPublisher&) = delete;
  UdpServoPublisher& operator=(const UdpServoPublisher&) = delete;
  UdpServoPublisher(UdpServoPublisher&& other) noexcept;
  UdpServoPublisher& operator=(UdpServoPublisher&& other) noexcept;

  bool send(std::string_view payload, std::string& error);
  int fd() const { return fd_; }

 private:
  explicit UdpServoPublisher(int fd) : fd_(fd) {}
  int fd_ = -1;
};

// 50 Hz 发布循环：每 20 ms 调一次 source，并按协议发送。
class ServoPublishLoop {
 public:
  using Source = std::function<std::array<ServoBlock, 8>()>;
  using Sink = std::function<void(std::string_view)>;

  ServoPublishLoop(UdpServoPublisher& publisher, Source source,
                   Sink sink = {});
  void run();
  void stop();
  std::string last_error() const;

 private:
  UdpServoPublisher& publisher_;
  Source source_;
  Sink sink_;
  std::atomic_bool stop_{false};
  mutable std::mutex error_mutex_;
  std::string last_error_;
};

// 滚动 JSONL 记录器：内存保留最近 capacity 个完整报文，
// 按 flush_interval 原子重写文件；文件内容始终是最近一分钟（默认 3000 包）。
class JsonlRecorder {
 public:
  static std::unique_ptr<JsonlRecorder> open(
      std::string path, size_t capacity,
      std::chrono::milliseconds flush_interval, std::string& error);

  ~JsonlRecorder();
  JsonlRecorder(const JsonlRecorder&) = delete;
  JsonlRecorder& operator=(const JsonlRecorder&) = delete;

  // 记录一条已序列化的协议报文（不含换行）。
  void record(std::string_view payload);

  // 立即把当前滚动窗口写入文件；成功返回 true。
  bool flush(std::string& error);

  size_t size() const;

 private:
  JsonlRecorder(std::string path, size_t capacity,
                std::chrono::milliseconds flush_interval);

  bool flush_locked(std::string& error);

  std::string path_;
  size_t capacity_;
  std::chrono::milliseconds flush_interval_;
  std::chrono::steady_clock::time_point last_flush_;
  std::deque<std::string> lines_;
  bool dirty_ = false;
  mutable std::mutex mutex_;
};

}  // namespace rs
