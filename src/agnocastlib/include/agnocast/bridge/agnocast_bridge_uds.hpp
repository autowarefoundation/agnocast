#pragma once

#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <system_error>

namespace agnocast
{

inline constexpr int BRIDGE_UDS_SEND_MAX_RETRIES = 100;
inline constexpr useconds_t BRIDGE_UDS_SEND_RETRY_INTERVAL_US = 100000;

inline constexpr int BRIDGE_UDS_BIND_MAX_RETRIES = 50;
inline constexpr useconds_t BRIDGE_UDS_BIND_RETRY_INTERVAL_US = 100000;

namespace detail
{

// Abstract-namespace addresses are length-scoped: leading NUL + name bytes,
// no trailing NUL. Returns the socklen_t bind()/sendto() expect.
inline socklen_t fill_abstract_sockaddr(const std::string & addr, sockaddr_un & out)
{
  out = {};
  out.sun_family = AF_UNIX;
  if (addr.empty() || addr[0] != '\0') {
    throw std::invalid_argument("abstract UDS address must start with NUL");
  }
  if (addr.size() > sizeof(out.sun_path)) {
    throw std::length_error("abstract UDS address too long for sun_path");
  }
  std::memcpy(out.sun_path, addr.data(), addr.size());
  return static_cast<socklen_t>(offsetof(struct sockaddr_un, sun_path) + addr.size());
}

}  // namespace detail

// Retries on EADDRINUSE up to `max_retries` * `retry_interval_us`: a manager that has decided to
// shut down keeps this address bound until it exits, while the kmod already reports that no manager
// exists, so the replacement manager forked in that window must wait rather than give up.
inline int create_bridge_uds_listener(
  const std::string & addr, int max_retries = BRIDGE_UDS_BIND_MAX_RETRIES,
  useconds_t retry_interval_us = BRIDGE_UDS_BIND_RETRY_INTERVAL_US)
{
  int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd == -1) {
    throw std::system_error(errno, std::generic_category(), "bridge UDS socket() failed");
  }

  try {
    sockaddr_un sa{};
    const socklen_t alen = detail::fill_abstract_sockaddr(addr, sa);
    for (int retry = 0;; ++retry) {
      if (bind(fd, reinterpret_cast<sockaddr *>(&sa), alen) == 0) {
        break;
      }
      if (errno != EADDRINUSE || retry >= max_retries) {
        throw std::system_error(errno, std::generic_category(), "bridge UDS bind() failed");
      }
      usleep(retry_interval_us);
    }
  } catch (...) {
    close(fd);
    throw;
  }
  return fd;
}

// Send `data`/`size` as a single datagram to `addr`.
// Retries on ECONNREFUSED/EAGAIN/EWOULDBLOCK/ENOBUFS up to
// BRIDGE_UDS_SEND_MAX_RETRIES * BRIDGE_UDS_SEND_RETRY_INTERVAL_US.
inline bool send_bridge_uds_message(
  const std::string & addr, const void * data, size_t size, const rclcpp::Logger & logger)
{
  int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd == -1) {
    RCLCPP_ERROR(logger, "bridge UDS socket() failed: %s (errno: %d)", strerror(errno), errno);
    return false;
  }

  sockaddr_un sa{};
  socklen_t alen = 0;
  try {
    alen = detail::fill_abstract_sockaddr(addr, sa);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger, "bridge UDS address invalid: %s", e.what());
    close(fd);
    return false;
  }

  const std::string display_name = (!addr.empty() && addr.front() == '\0') ? addr.substr(1) : addr;

  ssize_t send_result = -1;
  int last_errno = 0;
  for (int retry = 0; retry <= BRIDGE_UDS_SEND_MAX_RETRIES; ++retry) {
    send_result = sendto(fd, data, size, MSG_NOSIGNAL, reinterpret_cast<sockaddr *>(&sa), alen);
    if (send_result >= 0) break;
    last_errno = errno;
    if (
      last_errno != ECONNREFUSED && last_errno != EAGAIN && last_errno != EWOULDBLOCK &&
      last_errno != ENOBUFS) {
      break;
    }
    if (retry < BRIDGE_UDS_SEND_MAX_RETRIES) {
      usleep(BRIDGE_UDS_SEND_RETRY_INTERVAL_US);
    }
  }

  if (send_result < 0) {
    RCLCPP_ERROR(
      logger, "bridge UDS sendto() failed for '%s': %s (errno: %d)", display_name.c_str(),
      strerror(last_errno), last_errno);
    close(fd);
    return false;
  }
  if (static_cast<size_t>(send_result) != size) {
    // SOCK_DGRAM is atomic; a short send would indicate a kernel/API bug.
    RCLCPP_ERROR(
      logger, "bridge UDS sendto() short send to '%s': sent %zd of %zu bytes", display_name.c_str(),
      send_result, size);
    close(fd);
    return false;
  }

  close(fd);
  return true;
}

// Sends `data`/`size` as a single datagram to `addr` once, without retrying or logging. For a
// message the receiver can do without, such as a wake-up: the caller is not held up when the
// receiver is not listening yet or its queue is full.
inline bool try_send_bridge_uds_message(const std::string & addr, const void * data, size_t size)
{
  sockaddr_un sa{};
  socklen_t alen = 0;
  try {
    alen = detail::fill_abstract_sockaddr(addr, sa);
  } catch (const std::exception &) {
    return false;
  }
  const int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd == -1) {
    return false;
  }
  const ssize_t sent =
    sendto(fd, data, size, MSG_NOSIGNAL, reinterpret_cast<sockaddr *>(&sa), alen);
  close(fd);
  return sent == static_cast<ssize_t>(size);
}

}  // namespace agnocast
