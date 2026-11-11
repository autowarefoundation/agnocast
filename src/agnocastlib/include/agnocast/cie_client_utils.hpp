#pragma once

#include "agnocast/agnocast_publisher.hpp"
#include "rclcpp/rclcpp.hpp"

#include "agnocast_cie_config_msgs/msg/callback_group_info.hpp"

#include <memory>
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
// "@BridgeA2R". Without the marker, the R2A and A2R groups of one topic get the same ID.
// A non-empty `fixed_name` stands in the ID for the list of the group's entities, for a group whose
// entities come and go while its thread is made again (the bridge's shared parameter-service
// groups): the ID then stays the same, so the thread configurator applies the same settings.
void set_bridge_direction(
  const rclcpp::CallbackGroup::SharedPtr & group, bool is_r2a, const std::string & fixed_name = "");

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
