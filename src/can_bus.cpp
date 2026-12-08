#include "can_bus.hpp"

#include <cerrno>
#include <cstring>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace rs {
namespace {

std::string errno_message(std::string_view interface) {
  return std::string(interface) + ": " + std::strerror(errno);
}

}  // namespace

std::optional<CanBus> CanBus::open(std::string_view interface,
                                   std::string& error) {
  const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) {
    error = errno_message(interface);
    return std::nullopt;
  }

  if (interface.size() >= IFNAMSIZ) {
    error = std::string(interface) + ": interface name too long";
    ::close(fd);
    return std::nullopt;
  }

  ifreq ifr{};
  std::memcpy(ifr.ifr_name, interface.data(), interface.size());
  ifr.ifr_name[interface.size()] = '\0';
  if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
    error = errno_message(interface);
    ::close(fd);
    return std::nullopt;
  }

  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
    error = errno_message(interface);
    ::close(fd);
    return std::nullopt;
  }

  return CanBus(fd);
}

CanBus::~CanBus() {
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

CanBus::CanBus(CanBus&& other) noexcept : fd_(other.fd_) { other.fd_ = -1; }

CanBus& CanBus::operator=(CanBus&& other) noexcept {
  if (this != &other) {
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = other.fd_;
    other.fd_ = -1;
  }
  return *this;
}

bool CanBus::send(const RequestFrame& request, std::string& error) {
  can_frame frame{};
  frame.can_id = request.can_id | CAN_EFF_FLAG;
  frame.can_dlc = 8;
  std::memcpy(frame.data, request.data.data(), request.data.size());

  const ssize_t written = ::write(fd_, &frame, sizeof(frame));
  if (written != static_cast<ssize_t>(sizeof(frame))) {
    error = std::string("send: ") + std::strerror(errno);
    return false;
  }
  return true;
}

std::optional<can_frame> CanBus::receive(std::chrono::milliseconds timeout,
                                         std::string& error) {
  pollfd descriptor{};
  descriptor.fd = fd_;
  descriptor.events = POLLIN;

  const int ready = ::poll(&descriptor, 1, static_cast<int>(timeout.count()));
  if (ready < 0) {
    if (errno == EINTR) {
      return std::nullopt;
    }
    error = std::string("poll: ") + std::strerror(errno);
    return std::nullopt;
  }
  if (ready == 0) {
    return std::nullopt;
  }

  can_frame frame{};
  const ssize_t got = ::read(fd_, &frame, sizeof(frame));
  if (got < 0) {
    if (errno == EINTR) {
      return std::nullopt;
    }
    error = std::string("read: ") + std::strerror(errno);
    return std::nullopt;
  }
  if (got != static_cast<ssize_t>(sizeof(frame))) {
    error = "read: short CAN frame";
    return std::nullopt;
  }
  return frame;
}

}  // namespace rs
