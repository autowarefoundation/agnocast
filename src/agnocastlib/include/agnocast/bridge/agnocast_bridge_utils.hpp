#pragma once

#include "agnocast/agnocast_ioctl.hpp"
#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"

#include <rclcpp/rclcpp.hpp>

#include <rclcpp/version.h>

#include <cstring>
#include <functional>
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
// Whether node_names, as rclcpp::Node::get_node_names() returns them, holds full_name more than
// once, as when two bridges in one domain share an AGNOCAST_BRIDGE_NODE_NAME_SUFFIX.
bool is_node_name_shared(
  const std::vector<std::string> & node_names, const std::string & full_name);
// The groups a topic's endpoints fall into, each with the type of its first endpoint. Skipped are
// the bridges' own endpoints and the ones without a type name (none was given, or it was too long
// for the kernel module).
std::map<BridgeGroup, std::string> group_bridge_endpoints(
  const std::vector<topic_endpoint_ret> & endpoints);
// The group's QoS as it is put in the CIE callback group IDs of its part, such as
// "@Depth10@TransientLocal@Reliable", so that the parts of one topic and direction get different
// IDs. An A2R group has no reliability.
std::string bridge_group_label(const BridgeGroup & group);
// Whether a ROS 2 publisher and subscriber of these QoS may be matched, as ROS 2 decides it. When
// it cannot tell (a policy is unknown or the system default), they are taken to match. An unset
// deadline or liveliness lease is taken as infinite, as DDS does.
bool ros2_qos_may_match(const rclcpp::QoS & publisher_qos, const rclcpp::QoS & subscription_qos);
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
// The DDS topic that carries the requests of the ROS 2 service `service_name`, under the name the
// DDS-based RMWs give it: its clients publish it and its services subscribe to it.
std::string ros2_service_request_topic(const std::string & service_name);
// Whether a ROS 2 node other than `self` holds an endpoint of `service_name`: a client with
// `client`, else a service. With `skip_bridges`, the nodes of every bridge manager (named with
// BRIDGE_NODE_NAME_PREFIX) are left out as well. Throws when the graph cannot be asked.
bool has_ros2_service_endpoint(
  const rclcpp::Node & self, const std::string & service_name, bool client, bool skip_bridges);
rclcpp::QoS get_service_qos(const std::string & service_name);
bool is_agnocast_service_alive(const std::string & service_name, std::string & reason);
std::pair<std::string, std::string> split_full_node_name(const std::string & fqn);

void register_service_bridge(
  const std::string & service_type, const std::string & service_name, BridgeDirection direction,
  const std::optional<std::pair<std::string, std::string>> & shadow_node_identity);

// The registration of an Agnocast service or client with the bridge, as kept in the kernel module
// for the type of its request topic: the service type, then for a service with a shadow node its
// namespace and name, each after a space (no type or ROS name holds one). Empty when it does not
// fit a type name. Set only where the registration is sent: by a Default role, with the bridge
// mode On.
std::string encode_service_registration(
  const std::string & service_type,
  const std::optional<std::pair<std::string, std::string>> & shadow_node_identity);
// The reverse of encode_service_registration(); false if `text` is not one.
bool decode_service_registration(
  const std::string & text, std::string & service_type,
  std::optional<std::pair<std::string, std::string>> & shadow_node_identity);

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
  // As rclcpp's create_generic_subscription() does from Jazzy on.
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

using BridgeRelay = std::function<void(const rclcpp::SerializedMessage &)>;

// Wraps the relay of a topic bridge so that a message it throws on, as rclcpp's publish() does on a
// middleware error, is dropped. The executor's child threads catch nothing, so the exception would
// end the bridge manager, and every bridge with it. One warning a second at most tells how many
// were dropped. `bridge_name` names the bridge in it. The state is not locked: the wrapped relay
// must be called from a mutually exclusive callback group.
BridgeRelay drop_on_exception(
  BridgeRelay relay, const rclcpp::Logger & logger, const std::string & bridge_name);

}  // namespace agnocast
