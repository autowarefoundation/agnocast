#pragma once

#include "rclcpp/qos.hpp"

#include <cstddef>
#include <memory>

namespace agnocast
{
class Node;

// Keeps a node's /rosout publisher registered. Destroying it removes only that publisher, so nodes
// that share a logger name do not remove each other's.
class RosoutRegistration;

// Creates a /rosout publisher for the node with the given QoS, registers it under the node's logger
// name, and installs the rcutils output handler that publishes to it (only on the first call).
std::shared_ptr<RosoutRegistration> setup_rosout_handler(Node * node, const rclcpp::QoS & qos);

// Removes all registered publishers and restores the output handler that was there before, so that
// a later agnocast::init() can set rosout up again. Called by agnocast::shutdown().
void shutdown_rosout_handler();

// Returns the number of currently registered rosout publishers (for testing).
size_t get_rosout_publisher_count();

}  // namespace agnocast
