#pragma once

#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_plugin_api.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace agnocast
{

// The ROS 2 client an A2R service bridge sends through. A deeper one is put in `next` by the
// manager and taken by the bridge's Agnocast service on its own thread, where it sends, once
// `current` has no request waiting for a response: a DDS client's depth cannot change, and making
// the Agnocast service again would take new topic-local ids, which the kernel module never reuses.
struct A2RClientSlot
{
  std::mutex mtx;
  std::shared_ptr<void> current;
  std::shared_ptr<void> next;
};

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

  // The generic R2A service bridge in the given groups, for the parameter services, which share
  // one server group and one client group. The returned entity carries the same groups.
  static ServiceBridgeEntity create_r2a_service_bridge_in_groups(
    const rclcpp::Node::SharedPtr & node, const std::string & service_name,
    const std::string & service_type, const rclcpp::QoS & qos,
    const rclcpp::CallbackGroup::SharedPtr & srv_cb_group,
    const rclcpp::CallbackGroup::SharedPtr & client_cb_group);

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
    const std::shared_ptr<A2RClientSlot> & client_slot,
    const rclcpp::CallbackGroup::SharedPtr & srv_cb_group,
    // Set by the manager to have the service drop the requests it holds, on its own thread, before
    // it sends any more. May be null.
    const std::shared_ptr<std::atomic<bool>> & drop_requests = nullptr);

private:
  rclcpp::Logger logger_;

  // path -> handle
  std::unordered_map<std::string, void *> loaded_libraries_;

  static PubsubBridgeResult create_r2a_pubsub_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & topic_name,
    const std::string & message_type, const rclcpp::QoS & qos);

  static PubsubBridgeResult create_a2r_pubsub_bridge_generic(
    const rclcpp::Node::SharedPtr & node, const std::string & topic_name,
    const std::string & message_type, const rclcpp::QoS & qos);

  // Makes its own groups when none are given.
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
