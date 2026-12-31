#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include "agnocast/agnocast.hpp"
#include "agnocast/bridge/agnocast_bridge_node.hpp"

#include <rclcpp/rclcpp.hpp>

#include <rmw/validate_node_name.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace agnocast
{

BridgeMode get_bridge_mode()
{
  const char * env_val = std::getenv("AGNOCAST_BRIDGE_MODE");
  if (env_val == nullptr) {
    return BridgeMode::On;
  }

  std::string val = env_val;
  std::transform(val.begin(), val.end(), val.begin(), ::tolower);

  if (val == "0" || val == "off") {
    return BridgeMode::Off;
  }
  if (val == "on") {
    return BridgeMode::On;
  }

  RCLCPP_WARN_ONCE(logger, "Unknown AGNOCAST_BRIDGE_MODE: %s. Fallback to ON.", env_val);
  return BridgeMode::On;
}

std::string type_name_for_kmod(const std::string & topic_name, const std::string & type_name)
{
  if (type_name.size() < TYPE_NAME_BUFFER_SIZE) {
    return type_name;
  }
  if (get_bridge_mode() == BridgeMode::On) {
    RCLCPP_WARN(
      logger,
      "The type name of '%s' is %zu characters, more than the bridge handles (%d): the topic is "
      "not bridged to ROS 2.",
      topic_name.c_str(), type_name.size(), TYPE_NAME_BUFFER_SIZE - 1);
  }
  return {};
}

BridgeGroup bridge_group_of(const topic_endpoint_ret & endpoint)
{
  return BridgeGroup{
    !endpoint.is_publisher, endpoint.qos_depth, endpoint.qos_is_transient_local,
    !endpoint.is_publisher && endpoint.qos_is_reliable};
}

std::map<BridgeGroup, std::string> group_bridge_endpoints(
  const std::vector<topic_endpoint_ret> & endpoints)
{
  std::map<BridgeGroup, std::string> groups;
  for (const auto & ep : endpoints) {
    if (ep.is_bridge || ep.type_name[0] == '\0') {
      continue;
    }
    const auto * type_name = static_cast<const char *>(ep.type_name);
    groups.emplace(
      bridge_group_of(ep), std::string(type_name, strnlen(type_name, sizeof(ep.type_name))));
  }
  return groups;
}

std::string bridge_group_label(const BridgeGroup & group)
{
  std::string label = "@Depth" + std::to_string(group.qos_depth);
  label += group.qos_is_transient_local ? "@TransientLocal" : "@Volatile";
  if (group.is_r2a) {
    label += group.qos_is_reliable ? "@Reliable" : "@BestEffort";
  }
  return label;
}

namespace
{
// An unset deadline or liveliness lease means none, as an infinite one does. rmw reports either
// for the same endpoint depending on where it is read (an endpoint made with them unset, its actual
// QoS, the graph), and the check takes an unset one not to offer what an infinite one asks for.
rclcpp::QoS with_unset_durations_infinite(rclcpp::QoS qos)
{
  rmw_qos_profile_t & profile = qos.get_rmw_qos_profile();
  const rmw_time_t unset = RMW_DURATION_UNSPECIFIED;
  if (rmw_time_equal(profile.deadline, unset)) {
    profile.deadline = RMW_DURATION_INFINITE;
  }
  if (rmw_time_equal(profile.liveliness_lease_duration, unset)) {
    profile.liveliness_lease_duration = RMW_DURATION_INFINITE;
  }
  return qos;
}
}  // namespace

bool ros2_qos_may_match(const rclcpp::QoS & publisher_qos, const rclcpp::QoS & subscription_qos)
{
  try {
    return rclcpp::qos_check_compatible(
             with_unset_durations_infinite(publisher_qos),
             with_unset_durations_infinite(subscription_qos))
             .compatibility != rclcpp::QoSCompatibility::Error;
  } catch (const rclcpp::exceptions::QoSCheckCompatibleException &) {
    return true;
  }
}

namespace
{
thread_local bool next_bridge_subscription_paused = false;
}  // namespace

void set_next_bridge_subscription_paused(bool paused)
{
  next_bridge_subscription_paused = paused;
}

bool take_next_bridge_subscription_paused()
{
  const bool paused = next_bridge_subscription_paused;
  next_bridge_subscription_paused = false;
  return paused;
}

std::string get_bridge_node_name(const uint64_t self_ipc_ns_inode)
{
  std::string default_name =
    BRIDGE_NODE_NAME_PREFIX + std::to_string(self_ipc_ns_inode) + "_" + std::to_string(getpid());

  const char * env_val = std::getenv("AGNOCAST_BRIDGE_NODE_NAME_SUFFIX");
  if (env_val == nullptr || *env_val == '\0') {
    return default_name;
  }

  // Container names may contain '-' and '.', which are not allowed in ROS 2 node names.
  std::string suffix = env_val;
  std::replace(suffix.begin(), suffix.end(), '-', '_');
  std::replace(suffix.begin(), suffix.end(), '.', '_');

  std::string node_name = BRIDGE_NODE_NAME_PREFIX + suffix;

  // rmw rejects node names longer than RMW_NODE_NAME_MAX_NAME_LENGTH.
  const bool valid = node_name.size() <= RMW_NODE_NAME_MAX_NAME_LENGTH &&
                     std::all_of(suffix.begin(), suffix.end(), [](const unsigned char c) {
                       return std::isalnum(c) != 0 || c == '_';
                     });
  if (!valid) {
    RCLCPP_WARN(
      logger,
      "AGNOCAST_BRIDGE_NODE_NAME_SUFFIX='%s' does not form a valid ROS 2 node name. "
      "Falling back to the default node name '%s'.",
      env_val, default_name.c_str());
    return default_name;
  }

  return node_name;
}

bool is_node_name_shared(const std::vector<std::string> & node_names, const std::string & full_name)
{
  return std::count(node_names.begin(), node_names.end(), full_name) > 1;
}

rclcpp::QoS get_subscriber_qos(const std::string & topic_name, topic_local_id_t subscriber_id)
{
  struct ioctl_get_subscriber_qos_args get_subscriber_qos_args = {};
  get_subscriber_qos_args.topic_name = {topic_name.c_str(), topic_name.size()};
  get_subscriber_qos_args.subscriber_id = subscriber_id;

  if (ioctl(agnocast_fd, AGNOCAST_GET_SUBSCRIBER_QOS_CMD, &get_subscriber_qos_args) < 0) {
    // This exception is intended to be caught by the factory function that instantiates the bridge.
    throw std::runtime_error("Failed to fetch subscriber QoS from agnocast kernel module");
  }
  return rclcpp::QoS(get_subscriber_qos_args.ret_depth)
    .durability(
      get_subscriber_qos_args.ret_is_transient_local ? rclcpp::DurabilityPolicy::TransientLocal
                                                     : rclcpp::DurabilityPolicy::Volatile)
    .reliability(
      get_subscriber_qos_args.ret_is_reliable ? rclcpp::ReliabilityPolicy::Reliable
                                              : rclcpp::ReliabilityPolicy::BestEffort);
}

rclcpp::QoS get_publisher_qos(const std::string & topic_name, topic_local_id_t publisher_id)
{
  struct ioctl_get_publisher_qos_args get_publisher_qos_args = {};
  get_publisher_qos_args.topic_name = {topic_name.c_str(), topic_name.size()};
  get_publisher_qos_args.publisher_id = publisher_id;

  if (ioctl(agnocast_fd, AGNOCAST_GET_PUBLISHER_QOS_CMD, &get_publisher_qos_args) < 0) {
    // This exception is intended to be caught by the factory function that instantiates the bridge.
    throw std::runtime_error("Failed to fetch publisher QoS from agnocast kernel module");
  }

  return rclcpp::QoS(get_publisher_qos_args.ret_depth)
    .durability(
      get_publisher_qos_args.ret_is_transient_local ? rclcpp::DurabilityPolicy::TransientLocal
                                                    : rclcpp::DurabilityPolicy::Volatile);
}

int get_agnocast_subscriber_count(const std::string & topic_name)
{
  union ioctl_get_subscriber_num_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  if (ioctl(agnocast_fd, AGNOCAST_GET_SUBSCRIBER_NUM_CMD, &args) < 0) {
    RCLCPP_ERROR(logger, "AGNOCAST_GET_SUBSCRIBER_NUM_CMD failed: %s", strerror(errno));
    return -1;
  }
  return static_cast<int>(
    args.ret_other_process_subscriber_num + args.ret_same_process_subscriber_num);
}

int get_agnocast_publisher_count(const std::string & topic_name)
{
  union ioctl_get_publisher_num_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  if (ioctl(agnocast_fd, AGNOCAST_GET_PUBLISHER_NUM_CMD, &args) < 0) {
    RCLCPP_ERROR(logger, "AGNOCAST_GET_PUBLISHER_NUM_CMD failed: %s", strerror(errno));
    return -1;
  }
  return static_cast<int>(args.ret_publisher_num);
}

#if RCLCPP_VERSION_MAJOR < 28
std::set<std::string> collect_external_ros2_client_service_names(rclcpp::Node * node)
{
  std::set<std::string> service_names;
  if (node == nullptr) {
    return service_names;
  }

  const std::string self_name = node->get_name();
  const std::string self_ns = node->get_namespace();
  const auto graph = node->get_node_graph_interface();

  for (const auto & full_name : node->get_node_names()) {
    const auto [ns, name] = split_full_node_name(full_name);

    // The container node holds the ROS 2 client of every A2R bridge, which is not demand for an
    // R2A one.
    if (name == self_name && ns == self_ns) {
      continue;
    }

    // The node may have left the graph since get_node_names().
    try {
      for (const auto & entry : graph->get_client_names_and_types_by_node(name, ns)) {
        service_names.insert(entry.first);
      }
    } catch (const std::exception &) {
      continue;
    }
  }

  return service_names;
}
#endif

// The node name that rmw_dds_common gives an endpoint whose node is not known.
constexpr const char * UNKNOWN_NODE_NAME = "_NODE_NAME_UNKNOWN_";

std::string ros2_service_request_topic(const std::string & service_name)
{
  return "rq" + service_name + "Request";
}

bool has_ros2_service_endpoint(
  const rclcpp::Node & self, const std::string & service_name, const bool client,
  const bool skip_bridges)
{
  // Asked by the service's request topic. Asking node by node instead would miss the endpoints of a
  // node that shares its name with another one, and rclcpp has a query by service only
  // since 30.1.3.
  const std::string request_topic = ros2_service_request_topic(service_name);
  const auto infos = client ? self.get_publishers_info_by_topic(request_topic, true)
                            : self.get_subscriptions_info_by_topic(request_topic, true);
  const std::string self_name = self.get_name();
  const std::string self_ns = self.get_namespace();
  return std::any_of(infos.begin(), infos.end(), [&](const rclcpp::TopicEndpointInfo & info) {
    // An endpoint can be discovered a little before the node that holds it. Until its node is
    // known, it cannot be told from the bridges' own, so it is not counted yet.
    if (info.node_name() == UNKNOWN_NODE_NAME) {
      return false;
    }
    if (info.node_name() == self_name && info.node_namespace() == self_ns) {
      return false;
    }
    return !skip_bridges || info.node_name().rfind(BRIDGE_NODE_NAME_PREFIX, 0) != 0;
  });
}

rclcpp::QoS get_service_qos(const std::string & service_name)
{
  const std::string request_topic_name = create_service_request_topic_name(service_name);

  auto topic_info_buffer = std::make_unique<std::array<topic_info_ret, 1>>();
  ioctl_topic_info_args topic_info_args = {};
  topic_info_args.topic_name = {request_topic_name.c_str(), request_topic_name.size()};
  topic_info_args.topic_info_ret_buffer_addr =
    reinterpret_cast<uint64_t>(topic_info_buffer->data());
  topic_info_args.topic_info_ret_buffer_size = 1;
  topic_info_args.domain_id = get_ros_domain_id();

  if (ioctl(agnocast_fd, AGNOCAST_GET_TOPIC_SUBSCRIBER_INFO_CMD, &topic_info_args) < 0) {
    if (errno == ENOBUFS) {
      throw std::runtime_error("Multiple target agnocast services found");
    }
    throw std::runtime_error(
      "Failed to fetch target service information from agnocast kernel module");
  }

  if (topic_info_args.ret_topic_info_ret_num <= 0) {
    throw std::runtime_error("No target agnocast service found");
  }

  const topic_info_ret & info = (*topic_info_buffer)[0];

  // We know the durability policy is set to Volatile because this is a service.
  rclcpp::QoS qos = rclcpp::QoS(info.qos_depth)
                      .durability(rclcpp::DurabilityPolicy::Volatile)
                      .reliability(
                        info.qos_is_reliable ? rclcpp::ReliabilityPolicy::Reliable
                                             : rclcpp::ReliabilityPolicy::BestEffort);
  return qos;
}

bool is_agnocast_service_alive(const std::string & service_name, std::string & reason)
{
  // TODO(bdm-k): Add a dedicated service-liveness ioctl so we can validate target service state
  // directly without using get_service_qos() as a probe.
  try {
    (void)get_service_qos(service_name);
    return true;
  } catch (const std::exception & e) {
    reason = e.what();
    return false;
  } catch (...) {
    reason = "Unknown error";
    return false;
  }
}

std::pair<std::string, std::string> split_full_node_name(const std::string & fqn)
{
  const auto pos = fqn.find_last_of('/');
  std::string ns = (pos == 0) ? "/" : fqn.substr(0, pos);
  std::string name = fqn.substr(pos + 1);
  return {std::move(ns), std::move(name)};
}

BridgeRegistrationMsgBuilder::BridgeRegistrationMsgBuilder() : failed_(false)
{
}

// NOLINTBEGIN(cert-dcl50-cpp, cppcoreguidelines-pro-bounds-array-to-pointer-decay,
// hicpp-no-array-decay)
BridgeRegistrationMsgBuilder & BridgeRegistrationMsgBuilder::fail(const char * format, ...)
{
  va_list args;
  va_start(args, format);
  int n = vsnprintf(nullptr, 0, format, args);
  va_end(args);

  if (n < 0) {
    failed_ = true;
    reason_ = "Failed to format error message";
    return *this;
  }

  std::string buf(n + 1, '\0');
  va_start(args, format);
  vsnprintf(buf.data(), n + 1, format, args);
  va_end(args);
  // Drop the trailing null terminator.
  buf.resize(n);

  failed_ = true;
  reason_ = std::move(buf);
  return *this;
}

int BridgeRegistrationMsgBuilder::checked_snprintf(
  const std::string & member, char * buffer, size_t size, const char * format, ...)
{
  if (failed_) return -1;

  va_list args;
  va_start(args, format);
  int n = vsnprintf(buffer, size, format, args);
  va_end(args);

  if (n < 0) {
    fail("snprintf() for '%s' returned a negative value", member.c_str());
  } else if (static_cast<size_t>(n) >= size) {
    fail(
      "snprintf() for '%s' failed; length must be %zu characters or fewer", member.c_str(),
      size - 1);
  }

  return n;
}
// NOLINTEND(cert-dcl50-cpp, cppcoreguidelines-pro-bounds-array-to-pointer-decay,
// hicpp-no-array-decay)

BridgeRegistrationMsgBuilder & BridgeRegistrationMsgBuilder::set_direction(
  BridgeDirection direction)
{
  direction_ = direction;
  return *this;
}

BridgeRegistrationMsgBuilder & BridgeRegistrationMsgBuilder::set_service_type(
  const char * service_type)
{
  checked_snprintf(
    "service_type", static_cast<char *>(service_.service_type), SERVICE_TYPE_BUFFER_SIZE, "%s",
    service_type);
  return *this;
}

BridgeRegistrationMsgBuilder & BridgeRegistrationMsgBuilder::set_service_name(
  const char * service_name)
{
  checked_snprintf(
    "service_name", static_cast<char *>(service_.service_name), SERVICE_NAME_BUFFER_SIZE, "%s",
    service_name);
  return *this;
}

BridgeRegistrationMsgBuilder & BridgeRegistrationMsgBuilder::set_shadow_node_identity(
  const std::optional<std::pair<std::string, std::string>> & shadow_node_identity)
{
  service_.create_shadow_node = shadow_node_identity.has_value();

  const char * shadow_node_namespace =
    shadow_node_identity.has_value() ? shadow_node_identity->first.c_str() : "";
  const char * shadow_node_name =
    shadow_node_identity.has_value() ? shadow_node_identity->second.c_str() : "";

  checked_snprintf(
    "shadow_node_namespace", static_cast<char *>(service_.shadow_node_namespace),
    NODE_NAME_BUFFER_SIZE, "%s", shadow_node_namespace);
  checked_snprintf(
    "shadow_node_name", static_cast<char *>(service_.shadow_node_name), NODE_NAME_BUFFER_SIZE, "%s",
    shadow_node_name);

  return *this;
}

std::pair<BridgeMsg, std::string> BridgeRegistrationMsgBuilder::build_message()
{
  BridgeMsg msg{};
  msg.type = BridgeMsgType::Service;
  service_.direction = direction_;
  msg.payload.service = service_;
  return {msg, failed_ ? std::move(reason_) : std::string{}};
}

std::string encode_service_registration(
  const std::string & service_type,
  const std::optional<std::pair<std::string, std::string>> & shadow_node_identity)
{
  std::string text = service_type;
  if (shadow_node_identity.has_value()) {
    text += ' ' + shadow_node_identity->first + ' ' + shadow_node_identity->second;
  }
  return text.size() < TYPE_NAME_BUFFER_SIZE ? text : std::string{};
}

bool decode_service_registration(
  const std::string & text, std::string & service_type,
  std::optional<std::pair<std::string, std::string>> & shadow_node_identity)
{
  // Leaves the outputs as they were unless `text` is one.
  if (text.empty()) {
    return false;
  }
  const auto first = text.find(' ');
  if (first == std::string::npos) {
    service_type = text;
    shadow_node_identity.reset();
    return true;
  }
  const auto second = text.find(' ', first + 1);
  if (
    first == 0 || second == std::string::npos || second == first + 1 || second + 1 == text.size() ||
    text.find(' ', second + 1) != std::string::npos) {
    return false;
  }
  service_type = text.substr(0, first);
  shadow_node_identity.emplace(text.substr(first + 1, second - first - 1), text.substr(second + 1));
  return true;
}

void register_service_bridge(
  const std::string & service_type, const std::string & service_name, BridgeDirection direction,
  const std::optional<std::pair<std::string, std::string>> & shadow_node_identity)
{
  if (get_bridge_mode() != BridgeMode::On) {
    return;
  }
  send_service_bridge_registration_by_type_name(
    service_type, service_name, direction, shadow_node_identity);
}

BridgeRelay drop_on_exception(
  BridgeRelay relay, const rclcpp::Logger & logger, const std::string & bridge_name)
{
  constexpr auto WARN_INTERVAL = std::chrono::seconds(1);
  struct DropWarnState
  {
    std::chrono::steady_clock::time_point last_warn{};
    size_t dropped = 0;
  };

  const auto state = std::make_shared<DropWarnState>();
  return [relay = std::move(relay), logger, bridge_name, WARN_INTERVAL,
          state](const rclcpp::SerializedMessage & msg) {
    std::string error;
    try {
      relay(msg);
      return;
    } catch (const std::exception & e) {
      error = e.what();
    } catch (...) {
      error = "unknown exception";
    }

    state->dropped++;
    const auto now = std::chrono::steady_clock::now();
    if (
      state->last_warn != std::chrono::steady_clock::time_point{} &&
      now - state->last_warn < WARN_INTERVAL) {
      return;
    }
    RCLCPP_WARN(
      logger, "%s dropped %zu messages it failed to pass on: %s", bridge_name.c_str(),
      state->dropped, error.c_str());
    state->last_warn = now;
    state->dropped = 0;
  };
}

}  // namespace agnocast
