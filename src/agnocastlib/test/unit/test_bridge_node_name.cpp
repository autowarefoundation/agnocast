#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdlib>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace
{

std::string default_name_for(const uint64_t ipc_ns_inode)
{
  return "agnocast_bridge_node_" + std::to_string(ipc_ns_inode) + "_" + std::to_string(getpid());
}

class GetBridgeNodeNameTest : public ::testing::Test
{
protected:
  void SetUp() override { unsetenv("AGNOCAST_BRIDGE_NODE_NAME_SUFFIX"); }
  void TearDown() override { unsetenv("AGNOCAST_BRIDGE_NODE_NAME_SUFFIX"); }
};

TEST_F(GetBridgeNodeNameTest, default_name_when_env_unset)
{
  EXPECT_EQ(agnocast::get_bridge_node_name(123), default_name_for(123));
}

TEST_F(GetBridgeNodeNameTest, default_name_when_env_empty)
{
  setenv("AGNOCAST_BRIDGE_NODE_NAME_SUFFIX", "", 1);
  EXPECT_EQ(agnocast::get_bridge_node_name(123), default_name_for(123));
}

TEST_F(GetBridgeNodeNameTest, suffix_appended_when_env_set)
{
  setenv("AGNOCAST_BRIDGE_NODE_NAME_SUFFIX", "planning_main_ecu", 1);
  EXPECT_EQ(agnocast::get_bridge_node_name(123), "agnocast_bridge_node_planning_main_ecu");
}

TEST_F(GetBridgeNodeNameTest, hyphen_and_dot_replaced_with_underscore)
{
  setenv("AGNOCAST_BRIDGE_NODE_NAME_SUFFIX", "planning-container.1", 1);
  EXPECT_EQ(agnocast::get_bridge_node_name(123), "agnocast_bridge_node_planning_container_1");
}

TEST_F(GetBridgeNodeNameTest, invalid_characters_fall_back_to_default)
{
  setenv("AGNOCAST_BRIDGE_NODE_NAME_SUFFIX", "plan/ning", 1);
  EXPECT_EQ(agnocast::get_bridge_node_name(123), default_name_for(123));
}

TEST_F(GetBridgeNodeNameTest, too_long_suffix_falls_back_to_default)
{
  // Long enough that the resulting node name exceeds RMW_NODE_NAME_MAX_NAME_LENGTH (255).
  const std::string long_suffix(256, 'a');
  setenv("AGNOCAST_BRIDGE_NODE_NAME_SUFFIX", long_suffix.c_str(), 1);
  EXPECT_EQ(agnocast::get_bridge_node_name(123), default_name_for(123));
}

TEST(IsNodeNameSharedTest, true_only_when_the_name_is_listed_more_than_once)
{
  const std::string self = "/agnocast_bridge_node_planning";
  EXPECT_FALSE(agnocast::is_node_name_shared({}, self));
  EXPECT_FALSE(agnocast::is_node_name_shared({self, "/talker"}, self));
  // Another namespace, or a longer name with the same start, is another node.
  EXPECT_FALSE(agnocast::is_node_name_shared(
    {self, "/ns/agnocast_bridge_node_planning", "/agnocast_bridge_node_planning_2"}, self));
  EXPECT_TRUE(agnocast::is_node_name_shared({self, "/talker", self}, self));
}

TEST(ServiceRegistrationTest, round_trip_without_shadow_node)
{
  const std::string text =
    agnocast::encode_service_registration("std_srvs/srv/Trigger", std::nullopt);
  EXPECT_EQ(text, "std_srvs/srv/Trigger");
  std::string type;
  std::optional<std::pair<std::string, std::string>> identity{std::make_pair("/x", "y")};
  ASSERT_TRUE(agnocast::decode_service_registration(text, type, identity));
  EXPECT_EQ(type, "std_srvs/srv/Trigger");
  EXPECT_FALSE(identity.has_value());
}

TEST(ServiceRegistrationTest, round_trip_with_shadow_node)
{
  for (const auto & ns : {std::string("/"), std::string("/a/b")}) {
    const std::string text = agnocast::encode_service_registration(
      "std_srvs/srv/Trigger", std::make_pair(ns, std::string("node")));
    std::string type;
    std::optional<std::pair<std::string, std::string>> identity;
    ASSERT_TRUE(agnocast::decode_service_registration(text, type, identity)) << text;
    EXPECT_EQ(type, "std_srvs/srv/Trigger");
    ASSERT_TRUE(identity.has_value());
    EXPECT_EQ(identity->first, ns);
    EXPECT_EQ(identity->second, "node");
  }
}

TEST(ServiceRegistrationTest, empty_when_too_long)
{
  EXPECT_TRUE(
    agnocast::encode_service_registration(std::string(TYPE_NAME_BUFFER_SIZE, 'a'), std::nullopt)
      .empty());
}

TEST(ServiceRegistrationTest, malformed_text_leaves_outputs_alone)
{
  for (const auto & text :
       {std::string(""), std::string(" a b"), std::string("t a"), std::string("t  b"),
        std::string("t a "), std::string("t a b c")}) {
    std::string type = "kept";
    std::optional<std::pair<std::string, std::string>> identity{std::make_pair("/x", "y")};
    EXPECT_FALSE(agnocast::decode_service_registration(text, type, identity)) << "'" << text << "'";
    EXPECT_EQ(type, "kept");
    ASSERT_TRUE(identity.has_value());
    EXPECT_EQ(identity->first, "/x");
  }
}

}  // namespace
