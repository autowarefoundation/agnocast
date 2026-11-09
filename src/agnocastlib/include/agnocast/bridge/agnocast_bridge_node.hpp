#pragma once

#include "agnocast/agnocast_client.hpp"
#include "agnocast/agnocast_publisher.hpp"
#include "agnocast/agnocast_subscription.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"
#include "agnocast/bridge/agnocast_bridge_uds.hpp"
#include "agnocast/bridge/agnocast_bridge_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <utility>

namespace agnocast

{

static constexpr size_t DEFAULT_QOS_DEPTH = 10;

inline void send_service_bridge_registration_by_type_name(
  const std::string & service_type_name, const std::string & service_name,
  BridgeDirection direction,
  const std::optional<std::pair<std::string, std::string>> & shadow_node_identity);

// Wakes the bridge manager after an Agnocast publisher or subscription was made, so that it reads
// the topic from the kernel module without waiting for its next poll. The name is for the startup
// profile only. Sent once, without retrying or logging a failure (review R5-7): a manager not bound
// yet reads every topic at its first sync, and a full queue already holds a wake.
inline void notify_bridge_of_pubsub(const std::string & topic_name)
{
  if (get_bridge_mode() != BridgeMode::On) {
    return;
  }
  static const auto logger = rclcpp::get_logger("agnocast_bridge_registrar");

  BridgeMsg msg{};
  msg.type = BridgeMsgType::Wake;
  const std::string uds_addr = create_uds_addr_for_bridge();
  const int64_t start_ns = bridge_profile_now_ns();
  int retries = 0;
  const bool ok =
    send_bridge_uds_message(uds_addr, &msg, BRIDGE_WAKE_MSG_SIZE, logger, &retries, 0, false);
  if (bridge_profile_enabled()) {
    bridge_profile_write(
      std::string(R"({"ev":"reg","kind":"pubsub","t_ns":)") + std::to_string(start_ns) +
      R"(,"dur_us":)" + std::to_string((bridge_profile_now_ns() - start_ns) / 1000) +
      R"(,"retries":)" + std::to_string(retries) + R"(,"ok":)" + (ok ? "true" : "false") +
      R"(,"name":")" + topic_name + R"("})");
  }
}

inline void send_service_bridge_registration_by_type_name(
  const std::string & service_type_name, const std::string & service_name,
  BridgeDirection direction,
  const std::optional<std::pair<std::string, std::string>> & shadow_node_identity)
{
  static const auto logger = rclcpp::get_logger("agnocast_service_bridge_registrar");

  auto [msg, reason] = BridgeRegistrationMsgBuilder()
                         .set_direction(direction)
                         .set_service_type(service_type_name.c_str())
                         .set_service_name(service_name.c_str())
                         .set_shadow_node_identity(shadow_node_identity)
                         .build_message();
  if (!reason.empty()) {
    RCLCPP_ERROR(logger, "Failed to build service bridge registration: %s", reason.c_str());
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }

  const std::string uds_addr = create_uds_addr_for_bridge();
  const int64_t start_ns = bridge_profile_now_ns();
  int retries = 0;
  const bool ok = send_bridge_uds_message(
    uds_addr, &msg, bridge_msg_wire_size<BridgeMsgServicePayload>(), logger, &retries);
  if (bridge_profile_enabled()) {
    bridge_profile_write(
      std::string(R"({"ev":"reg","kind":"service","t_ns":)") + std::to_string(start_ns) +
      R"(,"dur_us":)" + std::to_string((bridge_profile_now_ns() - start_ns) / 1000) +
      R"(,"retries":)" + std::to_string(retries) + R"(,"ok":)" + (ok ? "true" : "false") +
      R"(,"name":")" + service_name + R"("})");
  }
}

}  // namespace agnocast
