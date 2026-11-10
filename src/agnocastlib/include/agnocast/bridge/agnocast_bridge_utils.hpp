#pragma once

#include "agnocast/agnocast_ioctl.hpp"
#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"

#include <rclcpp/rclcpp.hpp>

#include <rclcpp/version.h>

#include <chrono>
#include <cstring>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace agnocast
{

enum class BridgeMode { Off, On };

// PoC profiling of bridge startup. When AGNOCAST_BRIDGE_PROFILE names a directory, each process
// appends JSON lines to <dir>/<manager|app>_<pid>.jsonl. Times are CLOCK_REALTIME nanoseconds so
// that lines from different processes line up.
bool bridge_profile_enabled();

// PoC (bridge manager only): the next bridge-internal subscription created on this thread starts
// paused in the kmod, before any executor can queue a receive for it. The manager routes and
// resumes it once it knows its id.
void set_next_bridge_subscription_paused(bool paused);
bool take_next_bridge_subscription_paused();
int64_t bridge_profile_now_ns();

// Startup profiling of the bridge manager: where the last agnocast generic endpoint spent its time.
struct EndpointCreateProfile
{
  int64_t init_us = 0;              // registration with the kmod (publisher init_base)
  int64_t ts_cpp_us = 0;            // typesupport library rosidl_typesupport_cpp
  int64_t ts_introspection_us = 0;  // typesupport library rosidl_typesupport_introspection_cpp
};
EndpointCreateProfile & last_endpoint_create_profile();
void bridge_profile_write(const std::string & json_line);

BridgeMode get_bridge_mode();
// The message type name an endpoint gives the kernel module: empty when the kmod cannot hold it,
// as the bridge needs the whole name, warned with the bridge on (review R7-6, R8-7, R10-10).
std::string type_name_for_kmod(const std::string & topic_name, const std::string & type_name);
std::string get_bridge_node_name(uint64_t self_ipc_ns_inode);
// Own-domain Agnocast publishers / subscribers of the topic, the bridge's left out; -1 on error.
int get_agnocast_publisher_count(const std::string & topic_name);
int get_agnocast_subscriber_count(const std::string & topic_name);
// The service names that ROS 2 nodes other than `node` serve (review R1-8).
std::set<std::string> collect_external_ros2_service_names(rclcpp::Node * node);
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

// rclcpp::create_generic_publisher() and create_generic_subscription(), with the typesupport
// library from get_typesupport_library_cached(): rclcpp's own looks it up again, through the whole
// ament index, for every endpoint, which made most of the time of a bridge's ROS 2 endpoint.
inline std::shared_ptr<rclcpp::GenericPublisher> create_generic_publisher_cached(
  const std::shared_ptr<rclcpp::Node> & node, const std::string & topic_name,
  const std::string & topic_type, const rclcpp::QoS & qos)
{
  auto topics = node->get_node_topics_interface();
  const rclcpp::PublisherOptions options;
  auto publisher = std::make_shared<rclcpp::GenericPublisher>(
    topics->get_node_base_interface(),
    get_typesupport_library_cached(topic_type, "rosidl_typesupport_cpp"), topic_name, topic_type,
    qos, options);
  topics->add_publisher(publisher, options.callback_group);
  return publisher;
}

template <typename CallbackT>
std::shared_ptr<rclcpp::GenericSubscription> create_generic_subscription_cached(
  const std::shared_ptr<rclcpp::Node> & node, const std::string & topic_name,
  const std::string & topic_type, const rclcpp::QoS & qos, CallbackT && callback,
  const rclcpp::SubscriptionOptions & options)
{
  auto topics = node->get_node_topics_interface();
  auto ts_lib = get_typesupport_library_cached(topic_type, "rosidl_typesupport_cpp");
#if RCLCPP_VERSION_MAJOR >= 28
  // As rclcpp's create_generic_subscription() on Jazzy (not built here: this machine has Humble).
  rclcpp::AnySubscriptionCallback<rclcpp::SerializedMessage, std::allocator<void>> any_callback(
    *options.get_allocator());
  any_callback.set(std::forward<CallbackT>(callback));
  auto subscription = std::make_shared<rclcpp::GenericSubscription>(
    topics->get_node_base_interface(), std::move(ts_lib), topic_name, topic_type, qos, any_callback,
    options);
#else
  auto subscription = std::make_shared<rclcpp::GenericSubscription>(
    topics->get_node_base_interface(), std::move(ts_lib), topic_name, topic_type, qos,
    std::forward<CallbackT>(callback), options);
#endif
  topics->add_subscription(subscription, options.callback_group);
  return subscription;
}

}  // namespace agnocast
