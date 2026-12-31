#pragma once

#include "agnocast_cie_thread_configurator/non_ros_thread_ipc.hpp"
#include "rclcpp/rclcpp.hpp"

#include "agnocast_cie_config_msgs/msg/callback_group_info.hpp"

#include <cstddef>
#include <functional>
#include <memory>
#include <set>
#include <vector>

namespace agnocast_cie_thread_configurator
{

// The two channels through which threads announce themselves to a daemon,
// namely the CallbackGroupInfo topic (one subscription per ROS domain) and
// the non-ROS thread socket. Each extra domain gets its own node and context.
// The caller spins these nodes (domain_nodes()), for example with
// spin_with_domain_nodes() below.
//
// on_callback_group runs on the thread that spins the node of its domain, so
// calls for different domains can run at the same time. on_non_ros_thread
// runs on the listener's private thread until stop() joins it.
class AnnouncementSources
{
public:
  using CallbackGroupInfo = agnocast_cie_config_msgs::msg::CallbackGroupInfo;
  using CallbackGroupCallback =
    std::function<void(size_t /*domain_id*/, CallbackGroupInfo::SharedPtr)>;

  // The default-domain subscription lives on node; a domain_ids entry equal
  // to default_domain_id is skipped.
  AnnouncementSources(
    rclcpp::Node & node, size_t default_domain_id, const std::set<size_t> & domain_ids,
    CallbackGroupCallback on_callback_group, NonRosThreadInfoListener::Callback on_non_ros_thread);

  const std::vector<rclcpp::Node::SharedPtr> & domain_nodes() const { return domain_nodes_; }
  void stop() noexcept { non_ros_thread_listener_.stop(); }

private:
  NonRosThreadInfoListener non_ros_thread_listener_;
  std::vector<rclcpp::Node::SharedPtr> domain_nodes_;
  std::vector<rclcpp::Subscription<CallbackGroupInfo>::SharedPtr> subscriptions_;
};

// Spin the main node on the calling thread and each node of another domain on its own thread,
// until the context of the main node shuts down. Then shut down the domain contexts and join
// their threads. An exception from a domain thread is rethrown here. When this function returns,
// the main context has finished its shutdown, so the caller can destroy the nodes.
// Each domain node has its own context, and an executor accepts only nodes of its own context
// (rclcpp in ROS 2 Lyrical throws in add_node() otherwise), so each context gets an executor.
// Callbacks of different domains can run at the same time, so the nodes must lock shared state.
void spin_with_domain_nodes(
  const rclcpp::Node::SharedPtr & main_node,
  const std::vector<rclcpp::Node::SharedPtr> & domain_nodes);

}  // namespace agnocast_cie_thread_configurator
