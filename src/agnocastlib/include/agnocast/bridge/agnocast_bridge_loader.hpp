#pragma once

#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_plugin_api.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace agnocast
{

// Startup profiling of the v2.4.1 path (worker thread only): the steps of the last pub/sub bridge.
struct BridgeCreateProfile
{
  int64_t lookup_us = 0;
  int64_t agno_us = 0;
  int64_t ros_us = 0;
  int64_t agno_init_us = 0;
  int64_t agno_ts_cpp_us = 0;
  int64_t agno_ts_intro_us = 0;
  bool plugin = false;
};
BridgeCreateProfile & last_bridge_create_profile();

// PoC startup profiling: the steps of the last generic R2A service bridge made on this process.
struct ServiceCreateProfile
{
  int64_t client_us = 0;   // the bridge-internal Agnocast client
  int64_t copier_us = 0;   // the request copier (typesupport)
  int64_t service_us = 0;  // the ROS 2 service
};
ServiceCreateProfile & last_service_create_profile();

class BridgeLoader
{
public:
  explicit BridgeLoader(const rclcpp::Logger & logger);
  ~BridgeLoader();

  PubsubBridgeResult create_r2a_pubsub_bridge(
    rclcpp::Node::SharedPtr node, const std::string & topic_name, const std::string & message_type,
    const rclcpp::QoS & qos);

  PubsubBridgeResult create_a2r_pubsub_bridge(
    rclcpp::Node::SharedPtr node, const std::string & topic_name, const std::string & message_type,
    const rclcpp::QoS & qos);

  ServiceBridgeEntity create_r2a_service_bridge(
    rclcpp::Node::SharedPtr node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos);

  ServiceBridgeEntity create_a2r_service_bridge(
    rclcpp::Node::SharedPtr node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos);

  // Generic R2A service bridge placed in the given groups, for callers that put many services in
  // one group. The returned entity carries the same groups.
  static ServiceBridgeEntity create_r2a_service_bridge_in_groups(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const rclcpp::CallbackGroup::SharedPtr & srv_cb_group,
    const rclcpp::CallbackGroup::SharedPtr & client_cb_group);

  // Generic A2R service bridge in two steps, for show mode: the ROS 2 client first, which makes the
  // Agnocast client visible in ROS 2, then the bridge-internal Agnocast service once the ROS 2
  // service exists. The returned handles own their entities.
  static std::shared_ptr<void> create_a2r_service_ros2_client(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const rclcpp::CallbackGroup::SharedPtr & client_cb_group);
  static std::shared_ptr<void> create_a2r_service_agnocast_server(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const std::shared_ptr<void> & ros_client, const rclcpp::CallbackGroup::SharedPtr & srv_cb_group);

private:
  rclcpp::Logger logger_;

  // path -> handle
  std::unordered_map<std::string, void *> loaded_libraries_;
  // Where the plugin library may be: found once, as it does not change while the process runs.
  // Finding it walks every prefix of AMENT_PREFIX_PATH, all of them when no plugin is installed.
  std::optional<std::vector<std::string>> library_paths_;

  static PubsubBridgeResult create_r2a_pubsub_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & topic_name,
    const std::string & message_type, const rclcpp::QoS & qos);

  static PubsubBridgeResult create_a2r_pubsub_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & topic_name,
    const std::string & message_type, const rclcpp::QoS & qos);

  static ServiceBridgeEntity create_r2a_service_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    rclcpp::CallbackGroup::SharedPtr srv_cb_group = nullptr,
    rclcpp::CallbackGroup::SharedPtr client_cb_group = nullptr);

  static ServiceBridgeEntity create_a2r_service_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos);

  static std::string convert_type_to_snake_case(const std::string & message_type);
  static std::vector<std::string> generate_library_paths();
  void * load_library_from_paths(const std::vector<std::string> & paths, std::string & last_error);
  void * get_bridge_factory_symbol(
    const std::string & type_name, const std::string & symbol_name_prefix, bool is_service);
};

}  // namespace agnocast
