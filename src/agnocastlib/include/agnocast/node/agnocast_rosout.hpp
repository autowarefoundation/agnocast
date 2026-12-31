#pragma once

#include "rclcpp/qos.hpp"

#include <rcutils/logging.h>

#include <cstdarg>
#include <cstddef>
#include <memory>

namespace agnocast
{
class Node;

// Keeps a node's /rosout publisher registered. Destroying it removes only that publisher, so nodes
// that share a logger name do not remove each other's.
class RosoutRegistration;

// Creates a /rosout publisher for the node with the given QoS and registers it under the node's
// logger name.
std::shared_ptr<RosoutRegistration> register_rosout_publisher(Node * node, const rclcpp::QoS & qos);

// Removes all registered publishers. Called by agnocast::shutdown().
void clear_rosout_publishers();

// Output handler for rcl_logging_configure_with_output_handler(). Wraps rcl's default one, and also
// publishes the logs of the registered nodes to /rosout.
void rosout_output_handler(
  const rcutils_log_location_t * location, int severity, const char * name,
  rcutils_time_point_value_t timestamp, const char * format, va_list * args) noexcept;

// Returns the number of currently registered rosout publishers (for testing).
size_t get_rosout_publisher_count();

}  // namespace agnocast
