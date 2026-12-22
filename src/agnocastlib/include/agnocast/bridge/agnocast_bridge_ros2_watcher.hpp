#pragma once

#include <rclcpp/logger.hpp>

#include <cstddef>
#include <memory>
#include <set>
#include <string>

namespace agnocast
{

// Tells which ROS 2 topics had an endpoint come or go, from the DDS discovery of the RMW's own
// participant, so that the bridge manager syncs the ROS 2 side of those topics only. Made only
// where the RMW is CycloneDDS and agnocastlib was built with it.
class Ros2EndpointWatcher
{
public:
  // nullptr when the endpoints cannot be watched: the bridge manager then syncs every topic.
  static std::unique_ptr<Ros2EndpointWatcher> create(
    const rclcpp::Logger & logger, size_t domain_id);
  virtual ~Ros2EndpointWatcher() = default;
  // The topics whose endpoints came or went since the last call, by their ROS 2 names.
  virtual std::set<std::string> take_changed_topics() = 0;
};

}  // namespace agnocast

// In libagnocast_cyclonedds_watcher.so, which create() loads only where the RMW is CycloneDDS:
// libagnocast.so itself must load where CycloneDDS is not installed. The caller owns the result.
extern "C" agnocast::Ros2EndpointWatcher * agnocast_create_cyclonedds_watcher(
  const rclcpp::Logger & logger, size_t domain_id);
