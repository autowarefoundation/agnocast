#pragma once

#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include <rclcpp/logger.hpp>
#include <rclcpp/qos.hpp>

#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace agnocast
{

// The QoS written for one direction of one topic, in domain_bridge's keys. A field left out is
// unset. A deadline or lifespan of "auto" is kept as unset with its `_auto` flag.
struct BridgeQosOverride
{
  std::optional<rclcpp::ReliabilityPolicy> reliability;
  std::optional<rclcpp::DurabilityPolicy> durability;
  std::optional<rclcpp::HistoryPolicy> history;
  std::optional<std::size_t> depth;
  std::optional<int64_t> deadline_ns;
  bool deadline_auto = false;
  std::optional<int64_t> lifespan_ns;
  bool lifespan_auto = false;
};

struct BridgeTopicConfig
{
  // Whether the topic's groups wait for a ROS 2 peer instead of being made at startup.
  bool wait_for_ros2 = false;
  std::optional<BridgeQosOverride> r2a_qos;  // ROS 2 -> Agnocast
  std::optional<BridgeQosOverride> a2r_qos;  // Agnocast -> ROS 2
};

struct BridgeConfig
{
  // Whether a static config file was read. Without one, every topic is made at startup and split by
  // QoS.
  bool in_effect = false;
  // `unlisted_topics.wait_for_ros2`: whether a topic not written under `topics` waits for a ROS 2
  // peer.
  bool unlisted_wait_for_ros2 = false;
  std::map<std::string, BridgeTopicConfig> topics;
  // The topics of the domain_bridge configs, made at startup even when they would wait, unlisted
  // or written with `wait_for_ros2: true`. Read only when waits_for_any().
  std::set<std::string> domain_bridge_topics;
  std::string path;  // empty when no config file was read

  // The entry of `topic_name`, or nullptr when it is not written or the config is not in effect.
  const BridgeTopicConfig * find(const std::string & topic_name) const;

  // Whether the groups of `topic_name` are made before any ROS 2 peer is seen.
  bool creates_up_front(const std::string & topic_name) const;

  // Whether any topic, unlisted or written, waits for a ROS 2 peer.
  bool waits_for_any() const;

  // `unlisted_services.wait_for_ros2`: whether a service not written under `services` waits for a
  // ROS 2 peer.
  bool unlisted_services_wait_for_ros2 = false;
  // `services.<name>.wait_for_ros2` of each service written under `services`.
  std::map<std::string, bool> services;

  // Whether the bridge of `service_name` is made before any ROS 2 peer is seen: for R2A (an
  // Agnocast service) a ROS 2 client, for A2R (Agnocast clients) a ROS 2 service.
  bool creates_service_up_front(const std::string & service_name) const;
};

// Parses the config file at `path`. A wrong value is skipped alone, with the reason added to
// `reasons`: a bad QoS field leaves the rest of its topic in effect, a topic or service name not
// starting with '/' drops that entry. Only a file that cannot be read as a whole (missing, broken
// YAML, or not a map) throws std::runtime_error naming the path and the reason.
BridgeConfig parse_bridge_config_file(const std::string & path, std::vector<std::string> & reasons);

// The topic names a domain_bridge config bridges: each topic and its `remap` target, made absolute,
// for every topic with a domain pair, as the discovery agent reads them. Throws std::runtime_error
// when the file cannot be read.
std::set<std::string> parse_domain_bridge_topics(const std::string & path);

// The domain_bridge configs the discovery agent reads: AGNOCAST_DOMAIN_BRIDGE_CONFIG (':'
// separated), or else /etc/agnocast/domain_bridge.yaml and /etc/agnocast/domain_bridge.d/*.yaml.
std::vector<std::string> domain_bridge_config_paths();

// The bridge static config read when AGNOCAST_BRIDGE_STATIC_CONFIG is not set, next to the
// domain_bridge config: one file for every application on the machine, as the bridge manager of an
// IPC namespace and domain serves them all.
constexpr const char * BRIDGE_STATIC_CONFIG_DEFAULT_PATH = "/etc/agnocast/bridge.yaml";

// The bridge static config to read: the file AGNOCAST_BRIDGE_STATIC_CONFIG names, or else
// `default_path` if it is a file. The variable set but empty means no config, even with the default
// file there, so that one run can do without it. std::nullopt means no config.
std::optional<std::string> static_config_path(
  const std::string & default_path = BRIDGE_STATIC_CONFIG_DEFAULT_PATH);

// The QoS the bridge parts of a group are made with. For a group of one QoS, the group's own; for
// a static-QoS group, the Agnocast side from all its Agnocast endpoints and the ROS 2 side from the
// static config.
struct BridgePartQos
{
  BridgeGroup agnocast{};
  // Set for a static-QoS group only. Its bridge endpoints carry the whole topic, not one QoS.
  std::optional<rclcpp::QoS> ros2;
};

// The Agnocast endpoints of one direction of a topic that a static-QoS group serves.
struct StaticGroupPeers
{
  uint32_t depth_max = 0;
  bool any_transient_local = false;
  bool any_volatile = false;
  bool any_best_effort = false;

  // Takes in the endpoints of one QoS group (see group_bridge_endpoints()).
  void add(const BridgeGroup & group);
};

// The QoS of a static-QoS group's parts. The ROS 2 side takes the fields written in the config;
// the others are copied from the group's Agnocast endpoints, as without the config, taking the
// value that matches the most ROS 2 endpoints when they differ: an R2A reader requests the weakest,
// an A2R writer offers the strongest. The Agnocast side reaches all of them: as deep as the
// deepest, and transient local if any is (R2A) or if the ROS 2 side is (A2R, to take the history it
// offers).
BridgePartQos static_part_qos(
  const BridgeQosOverride & written, bool is_r2a, const StaticGroupPeers & peers);

// The Agnocast endpoints on the other side in other IPC namespaces of the domain, as the discovery
// agent tells of them (DaemonPubSub): for A2R, a subscriber of a topic this namespace publishes;
// for R2A, a publisher of one it subscribes to. The agent tells every second while one is there, so
// each is kept for LEASE after it was last told of. By (topic, is_r2a).
class BridgeGossipPeers
{
public:
  using Clock = std::chrono::steady_clock;
  static constexpr auto LEASE = std::chrono::seconds(5);

  // Returns whether the peer was not known: new, or its lease had run out.
  bool note(const std::string & topic_name, bool is_r2a, Clock::time_point now);
  // Drops the peers whose lease has run out.
  void expire(Clock::time_point now);
  // Whether the peer is known: told of and not yet dropped by expire().
  bool has(const std::string & topic_name, bool is_r2a) const;

private:
  std::map<std::pair<std::string, bool>, Clock::time_point> until_;
};

// Whether the bridge parts of a group are to be made or kept: when its topic is created up front,
// when they were made already (they stay while the group's Agnocast endpoints do), or when the
// waiting group is looked at and sees the other side. `has_other_side` is called only in the last
// case, since it may read the ROS 2 graph.
template <typename HasOtherSide>
bool makes_bridge_group(
  bool up_front, bool made, bool waiting_check, HasOtherSide && has_other_side)
{
  return up_front || made || (waiting_check && has_other_side());
}

// Reads the bridge static config (see static_config_path()), and the domain_bridge configs when
// any topic waits, and logs which config is in use and every value skipped. Without a config,
// or when the file cannot be read (logged as an error), returns a config not in effect.
BridgeConfig load_bridge_config(const rclcpp::Logger & logger);

}  // namespace agnocast
