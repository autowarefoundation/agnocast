#pragma once

#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_plugin_api.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace agnocast
{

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

  // The two steps of an A2R service bridge, for a bridge manager that shows the ROS 2 client as
  // soon as an Agnocast client exists and adds the Agnocast service only while a ROS 2 service
  // does. The client is a vendor_rclcpp::GenericClient. The service's handle owns the Agnocast
  // service and holds the client.
  static std::shared_ptr<void> create_a2r_service_ros2_client(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const rclcpp::CallbackGroup::SharedPtr & client_cb_group);
  static std::shared_ptr<void> create_a2r_service_agnocast_server(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const std::shared_ptr<void> & ros2_client,
    const rclcpp::CallbackGroup::SharedPtr & srv_cb_group);

private:
  rclcpp::Logger logger_;

  // path -> handle
  std::unordered_map<std::string, void *> loaded_libraries_;
  // Where the plugin library may be: found once, as it does not change while the process runs.
  // Finding it walks every prefix of AMENT_PREFIX_PATH, all of them when no plugin is installed.
  const std::vector<std::string> library_paths_;

  static PubsubBridgeResult create_r2a_pubsub_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & topic_name,
    const std::string & message_type, const rclcpp::QoS & qos);

  static PubsubBridgeResult create_a2r_pubsub_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & topic_name,
    const std::string & message_type, const rclcpp::QoS & qos);

  static ServiceBridgeEntity create_r2a_service_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos);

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
