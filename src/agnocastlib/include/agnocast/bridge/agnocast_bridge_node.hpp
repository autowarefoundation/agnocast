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
// the topic's endpoints from the kernel module without waiting for its next poll. Sent once, and a
// failure is ignored: the manager reads the kernel module on every pass of its worker anyway, at
// least once a second, so a wake that is lost (the manager is not listening yet, or its queue is
// full) only delays the bridge.
inline void notify_bridge_of_pubsub()
{
  if (get_bridge_mode() != BridgeMode::On) {
    return;
  }

  BridgeMsg msg{};
  msg.type = BridgeMsgType::Wake;
  const std::string uds_addr = create_uds_addr_for_bridge_request();
  try_send_bridge_uds_message(uds_addr, &msg, BRIDGE_WAKE_MSG_SIZE);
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

  const std::string uds_addr = create_uds_addr_for_bridge_request();
  send_bridge_uds_message(uds_addr, &msg, bridge_msg_wire_size<BridgeMsgServicePayload>(), logger);
}

}  // namespace agnocast
