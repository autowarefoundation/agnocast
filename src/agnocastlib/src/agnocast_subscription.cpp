#include "agnocast/bridge/agnocast_bridge_node.hpp"
#include "agnocast/internal/qos_parameters.hpp"
#include "agnocast/internal/type_registry_writer.hpp"
#include "agnocast/node/agnocast_node.hpp"
#include "rclcpp/typesupport_helpers.hpp"
#include "rclcpp/version.h"
#include "rcpputils/shared_library.hpp"

#include <rmw/rmw.h>
#include <rmw/serialized_message.h>
#include <sys/eventfd.h>

#include <type_traits>

namespace agnocast
{

SubscriptionBase::SubscriptionBase(rclcpp::Node * node, const std::string & topic_name)
: topic_name_(node->get_node_topics_interface()->resolve_topic_name(topic_name))
{
  validate_ld_preload();
}

SubscriptionBase::SubscriptionBase(
  agnocast::Node * node, const std::string & topic_name)  // NOLINT(modernize-pass-by-value)
: topic_name_(node->get_node_topics_interface()->resolve_topic_name(topic_name))
{
  validate_ld_preload();
}

void SubscriptionBase::initialize(
  const rclcpp::QoS & qos, const bool is_take_sub, const bool ignore_local_publications,
  SubscriptionRole role, const std::string & node_name, const std::string & type_name)
{
  // Announce to the per-IPC-namespace discovery agent before the kmod call so
  // the registry line is in place whenever a later snapshot sees the
  // ioctl-side endpoint. Empty `type_name` (e.g. service types) skips this.
  if (!type_name.empty()) {
    internal::TypeRegistryWriter::instance().register_type(
      topic_name_, type_name, "sub", node_name);
  }

  // Take subscribers poll and need no notification fd.
  int efd = -1;
  if (!is_take_sub) {
    efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (efd == -1) {
      RCLCPP_ERROR(logger, "eventfd creation failed: %s", strerror(errno));
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }
  }

  union ioctl_add_subscriber_args add_subscriber_args = {};
  add_subscriber_args.topic_name = {topic_name_.c_str(), topic_name_.size()};
  add_subscriber_args.node_name = {node_name.c_str(), node_name.size()};
  // A type name the kernel module cannot hold is left out: the endpoint works as before, and the
  // bridge, which needs the type, skips it (review R7-6).
  const bool type_name_fits = type_name.size() < TYPE_NAME_BUFFER_SIZE;
  const std::string kmod_type_name = type_name_fits ? type_name : std::string();
  // Only with the bridge on: with it off nothing is bridged anyway (review R9 check).
  if (!type_name_fits && get_bridge_mode() == BridgeMode::On) {
    RCLCPP_WARN(
      logger,
      "The type name of '%s' is %zu characters, more than the bridge handles (%d): the topic is "
      "not bridged to ROS 2.",
      topic_name_.c_str(), type_name.size(), TYPE_NAME_BUFFER_SIZE - 1);
  }
  add_subscriber_args.type_name = {kmod_type_name.c_str(), kmod_type_name.size()};
  add_subscriber_args.qos_depth = static_cast<uint32_t>(qos.depth());
  add_subscriber_args.qos_is_transient_local =
    qos.durability() == rclcpp::DurabilityPolicy::TransientLocal;
  add_subscriber_args.qos_is_reliable = qos.reliability() == rclcpp::ReliabilityPolicy::Reliable;
  add_subscriber_args.is_take_sub = is_take_sub;
  add_subscriber_args.ignore_local_publications = ignore_local_publications;
  add_subscriber_args.is_bridge = (role == SubscriptionRole::BridgeInternal);
  add_subscriber_args.eventfd = efd;
  if (ioctl(agnocast_fd, AGNOCAST_ADD_SUBSCRIBER_CMD, &add_subscriber_args) < 0) {
    RCLCPP_ERROR(logger, "AGNOCAST_ADD_SUBSCRIBER_CMD failed: %s", strerror(errno));
    if (efd >= 0) {
      close(efd);
    }
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }

  id_ = add_subscriber_args.ret_id;
  notify_eventfd_ = efd;

  if (role == SubscriptionRole::BridgeInternal && take_next_bridge_subscription_paused()) {
    struct ioctl_set_bridge_route_args route_args = {};
    route_args.topic_name = {topic_name_.c_str(), topic_name_.size()};
    route_args.id = id_;
    route_args.peer_id = -1;
    route_args.is_publisher = false;
    route_args.paused = true;
    if (ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_ROUTE_CMD, &route_args) < 0) {
      RCLCPP_ERROR(logger, "AGNOCAST_SET_BRIDGE_ROUTE_CMD failed: %s", strerror(errno));
    }
  }

  if (role == SubscriptionRole::Default) {
    if (!type_name.empty()) {
      notify_bridge_of_pubsub(topic_name_);
    } else {
      RCLCPP_ERROR(
        logger,
        "R2A bridge registration is skipped because the type_name is empty (topic: '%s'). "
        "Please make sure to specify the valid message type in normal use case.",
        topic_name_.c_str());
    }
  }
}

template <typename NodeT>
void SubscriptionBase::init_base(
  NodeT * node, const rclcpp::QoS & qos, const std::string & type_name, bool is_take_sub,
  const SubscriptionOptions & options, SubscriptionRole role)
{
  const bool override_qos = !options.qos_overriding_options.get_policy_kinds().empty();
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr node_parameters =
    override_qos ? node->get_node_parameters_interface() : nullptr;
  actual_qos_ = override_qos ? internal::declare_qos_parameters(
                                 options.qos_overriding_options, node_parameters, topic_name_, qos,
                                 internal::QosOverrideEntity::Subscription)
                             : qos;

  validate_subscription_qos(actual_qos_);

  const std::string node_name = node->get_fully_qualified_name();
  initialize(
    actual_qos_, is_take_sub, options.ignore_local_publications, role, node_name, type_name);
}

template void SubscriptionBase::init_base<rclcpp::Node>(
  rclcpp::Node *, const rclcpp::QoS &, const std::string &, bool, const SubscriptionOptions &,
  SubscriptionRole);

template void SubscriptionBase::init_base<agnocast::Node>(
  agnocast::Node *, const rclcpp::QoS &, const std::string &, bool, const SubscriptionOptions &,
  SubscriptionRole);

uint32_t get_publisher_count_core(const std::string & topic_name)
{
  union ioctl_get_publisher_num_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  if (ioctl(agnocast_fd, AGNOCAST_GET_PUBLISHER_NUM_CMD, &args) < 0) {
    RCLCPP_ERROR(logger, "AGNOCAST_GET_PUBLISHER_NUM_CMD failed: %s", strerror(errno));
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }

  // The kmod leaves bridge publishers out, and the bridge manager writes only the ROS 2 publishers
  // outside itself.
  return args.ret_publisher_num + args.ret_ros2_publisher_num;
}

void close_notify_eventfd(int notify_eventfd)
{
  if (notify_eventfd >= 0) {
    close(notify_eventfd);
  }
}

rclcpp::CallbackGroup::SharedPtr get_default_callback_group_for_tracepoint(agnocast::Node * node)
{
  return node->get_node_base_interface()->get_default_callback_group();
}

GenericSubscription::TypeSupportBundle GenericSubscription::load_typesupport_impl(
  const std::string & topic_type)
{
  TypeSupportBundle result;
  const int64_t t = bridge_profile_now_ns();
  result.library = get_typesupport_library_cached(topic_type, "rosidl_typesupport_cpp");
  last_endpoint_create_profile().ts_cpp_us = (bridge_profile_now_ns() - t) / 1000;
  // rclcpp::get_typesupport_handle() was deprecated in Jazzy (rclcpp 28) in favor of
  // rclcpp::get_message_typesupport_handle() to distinguish message handles from service handles.
#if RCLCPP_VERSION_MAJOR >= 28
  result.handle =
    rclcpp::get_message_typesupport_handle(topic_type, "rosidl_typesupport_cpp", *result.library);
#else
  result.handle =
    rclcpp::get_typesupport_handle(topic_type, "rosidl_typesupport_cpp", *result.library);
#endif
  return result;
}

bool GenericSubscription::serialize_message(
  const void * raw, const rosidl_message_type_support_t * type_support,
  rclcpp::SerializedMessage & out)
{
  const rmw_ret_t ret = rmw_serialize(raw, type_support, &out.get_rcl_serialized_message());
  if (ret != RMW_RET_OK) {
    RCLCPP_ERROR(
      logger, "rmw_serialize failed (rmw_ret=%d); skipping message", static_cast<int>(ret));
    rmw_reset_error();
    return false;
  }
  return true;
}

}  // namespace agnocast
