#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <vector>

namespace
{

using agnocast::BridgeGroup;
using agnocast::topic_endpoint_ret;
using agnocast::topic_local_id_t;

topic_endpoint_ret endpoint(
  const topic_local_id_t id, const bool is_publisher, const char * type_name, const uint32_t depth,
  const bool transient_local = false, const bool reliable = true, const bool is_bridge = false)
{
  topic_endpoint_ret ep{};
  ep.id = id;
  ep.is_publisher = is_publisher;
  ep.qos_depth = depth;
  ep.qos_is_transient_local = transient_local;
  ep.qos_is_reliable = reliable;
  ep.is_bridge = is_bridge;
  std::strncpy(ep.type_name, type_name, sizeof(ep.type_name) - 1);
  return ep;
}

constexpr bool kPublisher = true;
constexpr bool kSubscriber = false;
constexpr const char * kType = "std_msgs/msg/String";

}  // namespace

TEST(GroupBridgeEndpointsTest, groups_subscribers_for_r2a_and_publishers_for_a2r)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, kPublisher, kType, 1), endpoint(1, kSubscriber, kType, 5, true)};

  const auto groups = agnocast::group_bridge_endpoints(endpoints);

  ASSERT_EQ(groups.size(), 2u);
  EXPECT_EQ(groups.count(BridgeGroup{false, 1, false, false}), 1u);
  EXPECT_EQ(groups.count(BridgeGroup{true, 5, true, true}), 1u);
  EXPECT_EQ(groups.at(BridgeGroup{true, 5, true, true}), kType);
}

TEST(GroupBridgeEndpointsTest, puts_the_endpoints_of_one_qos_in_one_group)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, kSubscriber, kType, 1),
    endpoint(1, kSubscriber, kType, 1),
    endpoint(2, kSubscriber, kType, 1, false, false),
    endpoint(3, kSubscriber, kType, 10),
    endpoint(4, kPublisher, kType, 1, false, true),
    endpoint(5, kPublisher, kType, 1, false, false)};

  const auto groups = agnocast::group_bridge_endpoints(endpoints);

  // Subscribers: depth 1 reliable, depth 1 best effort, depth 10. Publishers, which have no
  // reliability: depth 1.
  ASSERT_EQ(groups.size(), 4u);
  EXPECT_EQ(groups.count(BridgeGroup{true, 1, false, true}), 1u);
  EXPECT_EQ(groups.count(BridgeGroup{true, 1, false, false}), 1u);
  EXPECT_EQ(groups.count(BridgeGroup{true, 10, false, true}), 1u);
  EXPECT_EQ(groups.count(BridgeGroup{false, 1, false, false}), 1u);
}

TEST(GroupBridgeEndpointsTest, skips_an_endpoint_without_a_type_name)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, kSubscriber, "", 1), endpoint(1, kSubscriber, kType, 5)};

  const auto groups = agnocast::group_bridge_endpoints(endpoints);

  ASSERT_EQ(groups.size(), 1u);
  EXPECT_EQ(groups.count(BridgeGroup{true, 5, false, true}), 1u);
}

TEST(GroupBridgeEndpointsTest, skips_a_bridge_endpoint)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, kSubscriber, kType, 1, false, true, true), endpoint(1, kSubscriber, kType, 5)};

  const auto groups = agnocast::group_bridge_endpoints(endpoints);

  ASSERT_EQ(groups.size(), 1u);
  EXPECT_EQ(groups.count(BridgeGroup{true, 5, false, true}), 1u);
}

TEST(GroupBridgeEndpointsTest, has_no_group_when_none_is_left)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(1, kSubscriber, "", 1), endpoint(2, kSubscriber, kType, 1, false, true, true)};

  EXPECT_TRUE(agnocast::group_bridge_endpoints(endpoints).empty());
  EXPECT_TRUE(agnocast::group_bridge_endpoints({}).empty());
}

TEST(BridgeGroupLabelTest, tells_apart_the_groups_of_one_direction)
{
  EXPECT_EQ(
    agnocast::bridge_group_label(BridgeGroup{true, 10, true, true}),
    "@Depth10@TransientLocal@Reliable");
  EXPECT_EQ(
    agnocast::bridge_group_label(BridgeGroup{true, 1, false, false}),
    "@Depth1@Volatile@BestEffort");
  // An A2R group has no reliability.
  EXPECT_EQ(agnocast::bridge_group_label(BridgeGroup{false, 5, false, false}), "@Depth5@Volatile");
}

TEST(Ros2QosMayMatchTest, follows_ros2_and_takes_an_unknown_policy_to_match)
{
  const auto qos = [](const bool reliable, const bool transient_local) {
    rclcpp::QoS q{rclcpp::KeepLast(1)};
    if (reliable) {
      q.reliable();
    } else {
      q.best_effort();
    }
    if (transient_local) {
      q.transient_local();
    } else {
      q.durability_volatile();
    }
    return q;
  };
  // A volatile publisher does not reach a transient-local subscriber, nor a best-effort one a
  // reliable subscriber.
  EXPECT_FALSE(agnocast::ros2_qos_may_match(qos(true, false), qos(true, true)));
  EXPECT_FALSE(agnocast::ros2_qos_may_match(qos(false, false), qos(true, false)));
  EXPECT_TRUE(agnocast::ros2_qos_may_match(qos(true, true), qos(false, false)));
  EXPECT_TRUE(agnocast::ros2_qos_may_match(qos(true, false), qos(true, false)));

  // The graph reports an unset deadline and liveliness lease as infinite, and an endpoint's actual
  // QoS may too: either way round, unset and infinite match. A finite deadline asked for is not
  // offered by an unset one.
  rclcpp::QoS reported = qos(true, false);
  reported.get_rmw_qos_profile().deadline = RMW_DURATION_INFINITE;
  reported.get_rmw_qos_profile().liveliness_lease_duration = RMW_DURATION_INFINITE;
  EXPECT_TRUE(agnocast::ros2_qos_may_match(reported, reported));
  EXPECT_TRUE(agnocast::ros2_qos_may_match(qos(true, false), reported));
  EXPECT_TRUE(agnocast::ros2_qos_may_match(reported, qos(true, false)));
  rclcpp::QoS with_deadline = qos(true, false);
  with_deadline.deadline(rclcpp::Duration::from_seconds(1.0));
  EXPECT_FALSE(agnocast::ros2_qos_may_match(qos(true, false), with_deadline));

  rclcpp::QoS unknown = qos(true, true);
  unknown.durability(rclcpp::DurabilityPolicy::Unknown);
  EXPECT_TRUE(agnocast::ros2_qos_may_match(qos(true, false), unknown));
}
