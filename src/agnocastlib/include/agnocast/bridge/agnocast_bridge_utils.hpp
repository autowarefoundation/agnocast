#pragma once

#include "agnocast/agnocast_ioctl.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"

#include <rclcpp/rclcpp.hpp>

#include <rclcpp/version.h>

#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace agnocast
{

enum class BridgeMode { Off, On };

// The QoS of a group of a topic's Agnocast endpoints that one bridge part serves: the subscribers
// of one QoS for R2A, or the publishers of one QoS for A2R.
struct BridgeGroup
{
  bool is_r2a;
  uint32_t qos_depth;
  bool qos_is_transient_local;
  // Always false for A2R: an Agnocast publisher has no reliability.
  bool qos_is_reliable;

  bool operator<(const BridgeGroup & other) const
  {
    return std::tie(is_r2a, qos_depth, qos_is_transient_local, qos_is_reliable) <
           std::tie(
             other.is_r2a, other.qos_depth, other.qos_is_transient_local, other.qos_is_reliable);
  }
};

// The head of every bridge manager's node name (get_bridge_node_name()), with or without
// AGNOCAST_BRIDGE_NODE_NAME_SUFFIX: the ROS 2 endpoints of the bridges are told apart by it.
inline constexpr const char * BRIDGE_NODE_NAME_PREFIX = "agnocast_bridge_node_";

BridgeMode get_bridge_mode();
// The type name an endpoint registers with the kmod: empty when it does not fit the kmod's buffer.
std::string type_name_for_kmod(const std::string & topic_name, const std::string & type_name);
std::string get_bridge_node_name(uint64_t self_ipc_ns_inode);
// The group an Agnocast endpoint of the application falls into.
BridgeGroup bridge_group_of(const topic_endpoint_ret & endpoint);
// The groups a topic's endpoints fall into, each with the type of its first endpoint. Skipped are
// the bridges' own endpoints and the ones without a type name (none was given, or it was too long
// for the kernel module).
std::map<BridgeGroup, std::string> group_bridge_endpoints(
  const std::vector<topic_endpoint_ret> & endpoints);
// The group's QoS as it is put in the CIE callback group IDs of its part, such as
// "@Depth10@TransientLocal@Reliable", so that the parts of one topic and direction get different
// IDs. An A2R group has no reliability.
std::string bridge_group_label(const BridgeGroup & group);
// Bridge manager only: the next bridge-internal subscription made on this thread is added to the
// kernel module paused, so that nothing reaches it before the manager routes it to its group.
void set_next_bridge_subscription_paused(bool paused);
bool take_next_bridge_subscription_paused();
rclcpp::QoS get_subscriber_qos(const std::string & topic_name, topic_local_id_t subscriber_id);
rclcpp::QoS get_publisher_qos(const std::string & topic_name, topic_local_id_t publisher_id);
// The Agnocast publishers and subscribers of a topic, the bridges' own left out; -1 on error.
int get_agnocast_publisher_count(const std::string & topic_name);
int get_agnocast_subscriber_count(const std::string & topic_name);
#if RCLCPP_VERSION_MAJOR < 28
std::set<std::string> collect_external_ros2_client_service_names(rclcpp::Node * node);
#endif
// The services of the ROS 2 graph, leaving out those of `node` itself (the bridge's own).
std::set<std::string> collect_external_ros2_service_names(rclcpp::Node * node);
rclcpp::QoS get_service_qos(const std::string & service_name);
bool is_agnocast_service_alive(const std::string & service_name, std::string & reason);
std::pair<std::string, std::string> split_full_node_name(const std::string & fqn);

void register_service_bridge(
  const std::string & service_type, const std::string & service_name, BridgeDirection direction,
  const std::optional<std::pair<std::string, std::string>> & shadow_node_identity);

/// @brief A builder class for creating bridge registration messages.
///
/// It detects errors such as string truncation when copying string fields, and
/// `build_message()` returns the error reason. However, it does not check whether
/// the computed message as a whole is valid. It's the caller's responsibility to invoke a correct
/// set of setters to build a valid message.
class BridgeRegistrationMsgBuilder
{
  BridgeMsgServicePayload service_{};
  BridgeDirection direction_{BridgeDirection::ROS2_TO_AGNOCAST};
  bool failed_;
  std::string reason_;

  BridgeRegistrationMsgBuilder & fail(const char * format, ...);
  int checked_snprintf(
    const std::string & member, char * buffer, size_t size, const char * format, ...);

public:
  BridgeRegistrationMsgBuilder();

  BridgeRegistrationMsgBuilder & set_direction(BridgeDirection direction);
  BridgeRegistrationMsgBuilder & set_service_type(const char * service_type);
  BridgeRegistrationMsgBuilder & set_service_name(const char * service_name);
  BridgeRegistrationMsgBuilder & set_shadow_node_identity(
    const std::optional<std::pair<std::string, std::string>> & shadow_node_identity);

  std::pair<BridgeMsg, std::string> build_message();
};

}  // namespace agnocast
