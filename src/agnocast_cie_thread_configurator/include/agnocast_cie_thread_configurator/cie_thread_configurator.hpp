#pragma once

#include "agnocast_cie_thread_configurator/non_ros_thread_ipc.hpp"
#include "rclcpp/rclcpp.hpp"

#include <sys/syscall.h>
#include <unistd.h>

#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace agnocast_cie_thread_configurator
{

// Topic on which the agnocastlib client publishers announce callback groups
// to the daemons.
constexpr const char * k_callback_group_info_topic =
  "/agnocast_cie_thread_configurator/callback_group_info";

// Get default domain ID via rcl_get_default_domain_id() (never throws;
// falls back to 0 on unset, empty, unparsable, or out-of-range values).
size_t get_default_domain_id();

// Create a node for a different domain
rclcpp::Node::SharedPtr create_node_for_domain(size_t domain_id);

// Spin the main node on the calling thread and each node of another domain on its own thread,
// until the context of the main node shuts down. Then shut down the domain contexts and join
// their threads. An exception from a domain thread is rethrown here.
// Each domain node has its own context, and an executor accepts only nodes of its own context
// (rclcpp in ROS 2 Lyrical throws in add_node() otherwise), so each context gets an executor.
// Callbacks of different domains can run at the same time, so the nodes must lock shared state.
void spin_with_domain_nodes(
  const rclcpp::Node::SharedPtr & main_node,
  const std::vector<rclcpp::Node::SharedPtr> & domain_nodes);

/// Spawn a thread whose scheduling policy can be managed through
/// cie_thread_configurator.
/// Caution: the `thread_name` must be unique among threads managed by
/// cie_thread_configurator.
template <class F, class... Args>
std::thread spawn_non_ros2_thread(const char * thread_name, F && f, Args &&... args)
{
  std::thread t([thread_name = std::string(thread_name), func = std::forward<F>(f),
                 captured_args = std::make_tuple(std::forward<Args>(args)...)]() mutable {
    NonRosThreadInfo info;
    info.tid = static_cast<int64_t>(syscall(SYS_gettid));
    info.name = std::move(thread_name);
    send_non_ros_thread_info(info);
    std::apply(std::move(func), std::move(captured_args));
  });
  return t;
}

}  // namespace agnocast_cie_thread_configurator
