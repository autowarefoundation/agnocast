#pragma once

#include "agnocast/agnocast_public_api.hpp"
#include "agnocast/agnocast_publisher.hpp"
#include "rclcpp/rclcpp.hpp"

#include "agnocast_cie_config_msgs/msg/callback_group_info.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace agnocast
{

std::string create_callback_group_id(
  const rclcpp::CallbackGroup::SharedPtr & group,
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node,
  const std::vector<std::string> & agnocast_topics);

template <typename NodeT>
std::string create_callback_group_id(
  const rclcpp::CallbackGroup::SharedPtr & group, const std::shared_ptr<NodeT> & node,
  const std::vector<std::string> & agnocast_topics)
{
  return create_callback_group_id(group, node->get_node_base_interface(), agnocast_topics);
}

// Marks `group` as a bridge group, so that its callback group ID ends with "@BridgeR2A" or
// "@BridgeA2R", then `qos_label` if one is given. Without the marker, the R2A and A2R groups of one
// topic get the same ID; without the label, so do the groups of one topic and direction that the
// bridge makes for different QoS.
void set_bridge_direction(
  const rclcpp::CallbackGroup::SharedPtr & group, bool is_r2a, const std::string & qos_label = "");

/// @brief Name a callback group, so that its callback group ID is "<node>@Name(<name>)".
/// The ID then stays the same when the topics, services, clients or timers of the group change.
/// Call it right after create_callback_group(), before the executor spins, because the executor
/// computes the ID when it first sees the group. A call after that logs a warning and does not
/// change the ID of the running thread, so a group created while the executor spins cannot be
/// named reliably. A second call replaces the name. If another callback group already has the
/// same ID, a warning is logged, and both groups get that ID. Do not call it from the function
/// passed to `node->for_each_callback_group()`, because both lock the same node mutex.
/// @param node The node that owns `group`.
/// @param group The callback group to name.
/// @param name One or more of the characters [A-Za-z0-9_].
/// @throws std::invalid_argument If `node` or `group` is null, `group` does not belong to `node`,
/// or `name` is not valid.
AGNOCAST_PUBLIC
void set_callback_group_name(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node,
  const rclcpp::CallbackGroup::SharedPtr & group, const std::string & name);

/// @brief Overload for a node pointer, so that a node constructor can pass `this`.
/// @tparam NodeT Node type (rclcpp::Node or agnocast::Node).
AGNOCAST_PUBLIC
template <typename NodeT>
void set_callback_group_name(
  NodeT * node, const rclcpp::CallbackGroup::SharedPtr & group, const std::string & name)
{
  if (node == nullptr) {
    throw std::invalid_argument("set_callback_group_name: node must not be null");
  }
  set_callback_group_name(node->get_node_base_interface(), group, name);
}

// Caution: Do not call in parallel
// Caution: Must be called after rclcpp::init() called
rclcpp::Publisher<agnocast_cie_config_msgs::msg::CallbackGroupInfo>::SharedPtr
create_rclcpp_client_publisher();

// Caution: Do not call in parallel
// Caution: Requires agnocast kernel module
agnocast::Publisher<agnocast_cie_config_msgs::msg::CallbackGroupInfo>::SharedPtr
create_agnocast_client_publisher();

// `publisher` is assumed to be the return value of create_rclcpp_client_publisher()
void publish_callback_group_info(
  const rclcpp::Publisher<agnocast_cie_config_msgs::msg::CallbackGroupInfo>::SharedPtr & publisher,
  int64_t tid, const std::string & callback_group_id);

// `publisher` is assumed to be the return value of create_agnocast_client_publisher()
void publish_callback_group_info(
  const agnocast::Publisher<agnocast_cie_config_msgs::msg::CallbackGroupInfo>::SharedPtr &
    publisher,
  int64_t tid, const std::string & callback_group_id);

}  // namespace agnocast
