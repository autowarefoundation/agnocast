#pragma once

#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_plugin_api.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace agnocast
{

// PoC startup profiling: the steps of the last generic R2A service bridge made on this process.
struct ServiceCreateProfile
{
  int64_t client_us = 0;   // the bridge-internal Agnocast client
  int64_t copier_us = 0;   // the request copier (typesupport)
  int64_t service_us = 0;  // the ROS 2 service
  bool plugin = false;     // made by the plugin (the steps above are then not measured)
};
ServiceCreateProfile & last_service_create_profile();

class BridgeLoader
{
public:
  explicit BridgeLoader(const rclcpp::Logger & logger);
  ~BridgeLoader();

  ServiceBridgeEntity create_r2a_service_bridge(
    rclcpp::Node::SharedPtr node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos);

  // Generic R2A service bridge placed in the given groups, for callers that put many services in
  // one group. The returned entity carries the same groups.
  static ServiceBridgeEntity create_r2a_service_bridge_in_groups(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const rclcpp::CallbackGroup::SharedPtr & srv_cb_group,
    const rclcpp::CallbackGroup::SharedPtr & client_cb_group);

  // Generic A2R service bridge in two steps: the ROS 2 client first, which makes the
  // Agnocast client visible in ROS 2, then the bridge-internal Agnocast service once the ROS 2
  // service exists. The returned handles own their entities.
  static std::shared_ptr<void> create_a2r_service_ros2_client(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const rclcpp::CallbackGroup::SharedPtr & client_cb_group);
  static std::shared_ptr<void> create_a2r_service_agnocast_server(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const std::shared_ptr<void> & ros_client, const rclcpp::CallbackGroup::SharedPtr & srv_cb_group,
    // Set by the manager to have the service drop the requests it holds, on its own thread, before
    // it sends any more (review R11-2). May be null.
    const std::shared_ptr<std::atomic<bool>> & drop_requests = nullptr);

private:
  rclcpp::Logger logger_;

  // path -> handle
  std::unordered_map<std::string, void *> loaded_libraries_;
  // Where the plugin library may be: found once, as it does not change while the process runs.
  // Finding it walks every prefix of AMENT_PREFIX_PATH, all of them when no plugin is installed.
  std::optional<std::vector<std::string>> library_paths_;

  static ServiceBridgeEntity create_r2a_service_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    rclcpp::CallbackGroup::SharedPtr srv_cb_group = nullptr,
    rclcpp::CallbackGroup::SharedPtr client_cb_group = nullptr);

  static std::string convert_type_to_snake_case(const std::string & message_type);
  static std::vector<std::string> generate_library_paths();
  void * load_library_from_paths(const std::vector<std::string> & paths, std::string & last_error);
  void * get_bridge_factory_symbol(
    const std::string & type_name, const std::string & symbol_name_prefix, bool is_service);
};

}  // namespace agnocast
