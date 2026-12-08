#pragma once
#include <linux/can.h>

#include <chrono>
#include <optional>
#include <string>
#include <string_view>

#include "protocol.hpp"

namespace rs {

class FrameTransport {
 public:
  virtual ~FrameTransport() = default;
  virtual bool send(const RequestFrame& frame, std::string& error) = 0;
  virtual std::optional<can_frame> receive(std::chrono::milliseconds timeout,
                                           std::string& error) = 0;
};

class CanBus : public FrameTransport {
 public:
  static std::optional<CanBus> open(std::string_view interface,
                                    std::string& error);
  ~CanBus();

  CanBus(const CanBus&) = delete;
  CanBus& operator=(const CanBus&) = delete;
  CanBus(CanBus&& other) noexcept;
  CanBus& operator=(CanBus&& other) noexcept;

  bool send(const RequestFrame& frame, std::string& error) override;
  std::optional<can_frame> receive(std::chrono::milliseconds timeout,
                                   std::string& error) override;
  int fd() const { return fd_; }

 private:
  explicit CanBus(int fd) : fd_(fd) {}
  int fd_ = -1;
};

}  // namespace rs
