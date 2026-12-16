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
