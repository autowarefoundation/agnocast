#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <set>
#include <vector>

namespace
{

using agnocast::topic_endpoint_ret;
using agnocast::topic_local_id_t;

topic_endpoint_ret endpoint(
  const topic_local_id_t id, const bool is_publisher, const char * type_name,
  const bool is_bridge = false)
{
  topic_endpoint_ret ep{};
  ep.id = id;
  ep.is_publisher = is_publisher;
  ep.is_bridge = is_bridge;
  std::strncpy(ep.type_name, type_name, sizeof(ep.type_name) - 1);
  return ep;
}

constexpr bool kR2A = true;
constexpr bool kA2R = false;
const std::set<topic_local_id_t> kNoFailedIds;

}  // namespace

TEST(FindBridgeSourceEndpointTest, takes_a_subscriber_for_r2a_and_a_publisher_for_a2r)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, true, "std_msgs/msg/String"), endpoint(1, false, "std_msgs/msg/String")};

  const auto * r2a = agnocast::find_bridge_source_endpoint(endpoints, kR2A, kNoFailedIds);
  ASSERT_NE(r2a, nullptr);
  EXPECT_EQ(r2a->id, 1);

  const auto * a2r = agnocast::find_bridge_source_endpoint(endpoints, kA2R, kNoFailedIds);
  ASSERT_NE(a2r, nullptr);
  EXPECT_EQ(a2r->id, 0);
}

TEST(FindBridgeSourceEndpointTest, skips_an_endpoint_without_a_type_name)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, false, ""), endpoint(1, false, "std_msgs/msg/String")};

  const auto * source = agnocast::find_bridge_source_endpoint(endpoints, kR2A, kNoFailedIds);
  ASSERT_NE(source, nullptr);
  EXPECT_EQ(source->id, 1);
}

TEST(FindBridgeSourceEndpointTest, skips_a_bridge_endpoint)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, false, "std_msgs/msg/String", true), endpoint(1, false, "std_msgs/msg/String")};

  const auto * source = agnocast::find_bridge_source_endpoint(endpoints, kR2A, kNoFailedIds);
  ASSERT_NE(source, nullptr);
  EXPECT_EQ(source->id, 1);
}

TEST(FindBridgeSourceEndpointTest, skips_an_endpoint_a_bridge_failed_with)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, false, "std_msgs/msg/String"), endpoint(1, false, "std_msgs/msg/String")};

  const auto * source = agnocast::find_bridge_source_endpoint(endpoints, kR2A, {0});
  ASSERT_NE(source, nullptr);
  EXPECT_EQ(source->id, 1);
}

TEST(FindBridgeSourceEndpointTest, returns_null_when_none_is_left)
{
  const std::vector<topic_endpoint_ret> endpoints = {
    endpoint(0, true, "std_msgs/msg/String"), endpoint(1, false, ""),
    endpoint(2, false, "std_msgs/msg/String", true), endpoint(3, false, "std_msgs/msg/String")};

  EXPECT_EQ(agnocast::find_bridge_source_endpoint(endpoints, kR2A, {3}), nullptr);
  const std::vector<topic_endpoint_ret> no_endpoints;
  EXPECT_EQ(agnocast::find_bridge_source_endpoint(no_endpoints, kA2R, kNoFailedIds), nullptr);
}
