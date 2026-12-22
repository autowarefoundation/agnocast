#include "agnocast/bridge/agnocast_bridge_config.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

// Each test writes its YAML to a file of its own under the test temp directory. The files are left
// in place.
class BridgeConfigTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::string tmpl = ::testing::TempDir() + "agnocast_bridge_config_test_XXXXXX";
    const int fd = mkstemp(tmpl.data());
    ASSERT_GE(fd, 0);
    close(fd);
    path_ = tmpl;
  }

  void write(const std::string & text) const { std::ofstream(path_) << text; }

  agnocast::BridgeConfig parse(const std::string & text)
  {
    write(text);
    skipped_.clear();
    return agnocast::parse_bridge_config_file(path_, skipped_);
  }

  std::string path_;
  std::vector<std::string> skipped_;
};

TEST_F(BridgeConfigTest, no_config_creates_every_topic_up_front_without_qos)
{
  const agnocast::BridgeConfig config;
  EXPECT_FALSE(config.in_effect);
  EXPECT_TRUE(config.creates_up_front("/any"));
  EXPECT_EQ(config.find("/any"), nullptr);
}

TEST_F(BridgeConfigTest, empty_file_creates_every_topic_up_front)
{
  const auto config = parse("");
  EXPECT_TRUE(config.in_effect);
  EXPECT_TRUE(config.creates_up_front("/any"));
  EXPECT_TRUE(skipped_.empty());
}

TEST_F(BridgeConfigTest, qos_only_keeps_every_topic_up_front)
{
  const auto config = parse(
    "topics:\n"
    "  /a:\n"
    "    r2a_qos: {reliability: best_effort, depth: 5}\n");
  EXPECT_TRUE(config.creates_up_front("/a"));
  EXPECT_TRUE(config.creates_up_front("/b"));
  const auto * topic = config.find("/a");
  ASSERT_NE(topic, nullptr);
  ASSERT_TRUE(topic->r2a_qos.has_value());
  EXPECT_FALSE(topic->a2r_qos.has_value());
  EXPECT_EQ(topic->r2a_qos->reliability, rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(topic->r2a_qos->depth, 5U);
  EXPECT_TRUE(skipped_.empty());
}

TEST_F(BridgeConfigTest, unlisted_topics_wait_when_asked)
{
  auto config = parse(
    "unlisted_topics: {wait_for_ros2: true}\n"
    "topics:\n"
    "  /a: {}\n"
    "  /b:\n"
    "    wait_for_ros2: true\n"
    "    a2r_qos: {durability: transient_local, deadline: 100000000, lifespan: auto}\n");
  EXPECT_TRUE(config.unlisted_wait_for_ros2);
  EXPECT_TRUE(config.creates_up_front("/a"));
  EXPECT_FALSE(config.creates_up_front("/b"));
  EXPECT_FALSE(config.creates_up_front("/c"));
  config.domain_bridge_topics.insert("/c");
  EXPECT_TRUE(config.creates_up_front("/c"));
  const auto & qos = config.find("/b")->a2r_qos;
  ASSERT_TRUE(qos.has_value());
  EXPECT_EQ(qos->durability, rclcpp::DurabilityPolicy::TransientLocal);
  EXPECT_EQ(qos->deadline_ns, 100000000);
  EXPECT_TRUE(qos->lifespan_auto);
  EXPECT_TRUE(skipped_.empty());
}

TEST_F(BridgeConfigTest, a_domain_bridge_topic_is_made_up_front_even_when_written_to_wait)
{
  auto config = parse(
    "topics:\n"
    "  /a: {wait_for_ros2: true}\n"
    "  /b: {wait_for_ros2: true}\n");
  EXPECT_FALSE(config.unlisted_wait_for_ros2);
  EXPECT_TRUE(config.waits_for_any());
  EXPECT_FALSE(config.creates_up_front("/a"));
  config.domain_bridge_topics.insert("/a");
  EXPECT_TRUE(config.creates_up_front("/a"));
  EXPECT_FALSE(config.creates_up_front("/b"));
  EXPECT_TRUE(config.creates_up_front("/c"));
  EXPECT_TRUE(skipped_.empty());
}

TEST_F(BridgeConfigTest, nothing_waits_without_wait_for_ros2)
{
  EXPECT_FALSE(agnocast::BridgeConfig{}.waits_for_any());
  const auto config = parse(
    "topics:\n"
    "  /a: {r2a_qos: {depth: 5}}\n");
  EXPECT_FALSE(config.waits_for_any());
  EXPECT_TRUE(skipped_.empty());
}

TEST_F(BridgeConfigTest, services_wait_when_asked_apart_from_topics)
{
  EXPECT_TRUE(agnocast::BridgeConfig{}.creates_service_up_front("/any"));

  auto config = parse(
    "unlisted_topics: {wait_for_ros2: true}\n"
    "unlisted_services: {wait_for_ros2: true}\n"
    "services:\n"
    "  /a: {}\n"
    "  /b: {wait_for_ros2: true}\n"
    "  /c: {wait_for_ros2: false}\n");
  EXPECT_TRUE(config.unlisted_services_wait_for_ros2);
  EXPECT_TRUE(config.creates_service_up_front("/a"));
  EXPECT_FALSE(config.creates_service_up_front("/b"));
  EXPECT_TRUE(config.creates_service_up_front("/c"));
  EXPECT_FALSE(config.creates_service_up_front("/unlisted"));
  // The domain_bridge topics are made at startup; a service of the name is not.
  config.domain_bridge_topics.insert("/unlisted");
  EXPECT_FALSE(config.creates_service_up_front("/unlisted"));
  EXPECT_TRUE(skipped_.empty());

  // Topics waiting leave the services made at startup, and the other way round.
  const auto topics_only = parse("unlisted_topics: {wait_for_ros2: true}\n");
  EXPECT_TRUE(topics_only.creates_service_up_front("/any"));
  const auto services_only = parse("unlisted_services: {wait_for_ros2: true}\n");
  EXPECT_TRUE(services_only.creates_up_front("/any"));
  EXPECT_FALSE(services_only.creates_service_up_front("/any"));
}

TEST_F(BridgeConfigTest, a_wrong_service_value_is_skipped_alone)
{
  const auto config = parse(
    "unlisted_services: 3\n"
    "services:\n"
    "  /a: {wait_for_ros2: true, r2a_qos: {depth: 1}}\n"
    "  /b: {wait_for_ros2: perhaps}\n"
    "  c: {}\n"
    "  /d: 7\n");
  EXPECT_FALSE(config.unlisted_services_wait_for_ros2);
  EXPECT_FALSE(config.creates_service_up_front("/a"));  // r2a_qos skipped, the wait kept
  EXPECT_TRUE(config.creates_service_up_front("/b"));
  EXPECT_EQ(config.services.count("c"), 0U);
  EXPECT_TRUE(config.creates_service_up_front("/d"));  // taken as {}
  EXPECT_EQ(config.services.count("/d"), 1U);
  // unlisted_services, r2a_qos, wait_for_ros2, the name 'c', /d's body.
  EXPECT_EQ(skipped_.size(), 5U);
}

TEST_F(BridgeConfigTest, enabled_is_an_unknown_key)
{
  const auto config = parse(
    "enabled: false\n"
    "unlisted_topics: {wait_for_ros2: true}\n"
    "topics:\n"
    "  /a: {wait_for_ros2: true, r2a_qos: {depth: 5}}\n");
  EXPECT_TRUE(config.in_effect);
  EXPECT_FALSE(config.creates_up_front("/a"));
  EXPECT_FALSE(config.creates_up_front("/b"));
  EXPECT_NE(config.find("/a"), nullptr);
  EXPECT_EQ(skipped_.size(), 1U);
}

TEST_F(BridgeConfigTest, depth_must_be_positive)
{
  const auto config = parse(
    "topics:\n"
    "  /a:\n"
    "    r2a_qos: {depth: 0}\n"
    "    a2r_qos: {depth: -1}\n"
    "  /b:\n"
    "    r2a_qos: {depth: 1}\n");
  const auto * a = config.find("/a");
  ASSERT_NE(a, nullptr);
  ASSERT_TRUE(a->r2a_qos.has_value());
  EXPECT_FALSE(a->r2a_qos->depth.has_value());
  ASSERT_TRUE(a->a2r_qos.has_value());
  EXPECT_FALSE(a->a2r_qos->depth.has_value());
  EXPECT_EQ(config.find("/b")->r2a_qos->depth, 1U);
  EXPECT_EQ(skipped_.size(), 2U);
}

TEST_F(BridgeConfigTest, a_negative_deadline_or_lifespan_is_infinite_and_left_unset)
{
  const auto config = parse(
    "topics:\n"
    "  /a:\n"
    "    a2r_qos: {deadline: -1, lifespan: -5}\n"
    "    r2a_qos: {deadline: 0, lifespan: 7}\n");
  const auto * a = config.find("/a");
  ASSERT_NE(a, nullptr);
  EXPECT_FALSE(a->a2r_qos->deadline_ns.has_value());
  EXPECT_FALSE(a->a2r_qos->deadline_auto);
  EXPECT_FALSE(a->a2r_qos->lifespan_ns.has_value());
  EXPECT_FALSE(a->a2r_qos->lifespan_auto);
  EXPECT_EQ(a->r2a_qos->deadline_ns, 0);
  EXPECT_EQ(a->r2a_qos->lifespan_ns, 7);
  EXPECT_TRUE(skipped_.empty());
}

TEST_F(BridgeConfigTest, a_wrong_value_is_skipped_alone)
{
  const auto config = parse(
    "unlisted_topics: {wait_for_ros2: maybe}\n"
    "typo_key: 1\n"
    "topics:\n"
    "  /a:\n"
    "    r2a_qos: {reliability: relable, depth: 5, color: red}\n"
    "    a2r_qos: 3\n"
    "  /b: {wait_for_ros2: perhaps}\n"
    "  c: {}\n"
    "  /d: 7\n");
  EXPECT_FALSE(config.unlisted_wait_for_ros2);  // skipped: the default
  const auto * a = config.find("/a");
  ASSERT_NE(a, nullptr);
  ASSERT_TRUE(a->r2a_qos.has_value());
  EXPECT_FALSE(a->r2a_qos->reliability.has_value());
  EXPECT_EQ(a->r2a_qos->depth, 5U);
  EXPECT_FALSE(a->a2r_qos.has_value());
  EXPECT_TRUE(config.creates_up_front("/a"));
  EXPECT_TRUE(config.creates_up_front("/b"));  // wait_for_ros2 skipped: made at startup
  EXPECT_EQ(config.find("c"), nullptr);
  EXPECT_NE(config.find("/d"), nullptr);  // taken as {}
  // wait_for_ros2 (x2), typo_key, reliability, color, a2r_qos, the name 'c', /d's body.
  EXPECT_EQ(skipped_.size(), 8U);
}

TEST_F(BridgeConfigTest, a_file_unreadable_as_a_whole_throws)
{
  const std::vector<std::string> bad = {
    "topics: [\n",
    "- just a list\n",
  };
  for (const auto & text : bad) {
    EXPECT_THROW(parse(text), std::runtime_error) << text;
  }
  std::vector<std::string> skipped;
  EXPECT_THROW(agnocast::parse_bridge_config_file(path_ + "_missing", skipped), std::runtime_error);
}

TEST_F(BridgeConfigTest, domain_bridge_topics_as_the_agent_reads_them)
{
  write(
    "from_domain: 0\n"
    "to_domain: 1\n"
    "topics:\n"
    "  relative: {type: std_msgs/msg/Int64}\n"
    "  /from: {type: std_msgs/msg/Int64, remap: to}\n");
  const auto names = agnocast::parse_domain_bridge_topics(path_);
  EXPECT_EQ(names, (std::set<std::string>{"/relative", "/from", "/to"}));

  write(
    "topics:\n"
    "  /no_domains: {type: std_msgs/msg/Int64}\n"
    "  /own_domains: {type: std_msgs/msg/Int64, from_domain: 2, to_domain: 3}\n");
  EXPECT_EQ(agnocast::parse_domain_bridge_topics(path_), (std::set<std::string>{"/own_domains"}));

  write("topics: [\n");
  EXPECT_THROW(agnocast::parse_domain_bridge_topics(path_), std::runtime_error);
}

TEST_F(BridgeConfigTest, domain_bridge_config_paths_from_the_variable)
{
  setenv("AGNOCAST_DOMAIN_BRIDGE_CONFIG", "/x.yaml::/y.yaml:", 1);
  EXPECT_EQ(
    agnocast::domain_bridge_config_paths(), (std::vector<std::string>{"/x.yaml", "/y.yaml"}));
  unsetenv("AGNOCAST_DOMAIN_BRIDGE_CONFIG");
}

// path_ stands for the default file: it exists, as /etc/agnocast/bridge.yaml would.
TEST_F(BridgeConfigTest, static_config_path_from_the_variable_or_the_default_file)
{
  const std::string missing = path_ + ".missing";

  setenv("AGNOCAST_BRIDGE_STATIC_CONFIG", "/x.yaml", 1);
  EXPECT_EQ(agnocast::static_config_path(path_), std::optional<std::string>("/x.yaml"));

  // Set but empty: no config, even with the default file there.
  setenv("AGNOCAST_BRIDGE_STATIC_CONFIG", "", 1);
  EXPECT_EQ(agnocast::static_config_path(path_), std::nullopt);

  unsetenv("AGNOCAST_BRIDGE_STATIC_CONFIG");
  EXPECT_EQ(agnocast::static_config_path(path_), std::optional<std::string>(path_));
  EXPECT_EQ(agnocast::static_config_path(missing), std::nullopt);
}

using agnocast::BridgeGossipPeers;
using agnocast::BridgeGroup;
using agnocast::BridgeQosOverride;
using agnocast::StaticGroupPeers;
using std::chrono::milliseconds;
using std::chrono::seconds;

TEST(BridgeGossipPeersTest, a_peer_is_kept_for_the_lease_after_it_was_last_told_of)
{
  BridgeGossipPeers peers;
  const auto t0 = BridgeGossipPeers::Clock::time_point{} + seconds(100);

  EXPECT_TRUE(peers.note("/a", true, t0));
  EXPECT_TRUE(peers.has("/a", true));
  EXPECT_FALSE(peers.has("/a", false));  // the other direction is another peer
  EXPECT_FALSE(peers.has("/b", true));

  // Told of again within the lease: not new, and the lease runs from now.
  EXPECT_FALSE(peers.note("/a", true, t0 + seconds(4)));
  peers.expire(t0 + seconds(8));
  EXPECT_TRUE(peers.has("/a", true));
  peers.expire(t0 + seconds(4) + BridgeGossipPeers::LEASE);
  EXPECT_FALSE(peers.has("/a", true));

  EXPECT_TRUE(peers.note("/a", true, t0 + seconds(10)));
}

TEST(BridgeGossipPeersTest, a_peer_whose_lease_ran_out_is_new_even_before_it_is_dropped)
{
  BridgeGossipPeers peers;
  const auto t0 = BridgeGossipPeers::Clock::time_point{} + seconds(100);

  EXPECT_TRUE(peers.note("/a", false, t0));
  EXPECT_FALSE(peers.note("/a", false, t0 + BridgeGossipPeers::LEASE - milliseconds(1)));
  EXPECT_TRUE(peers.note("/a", false, t0 + BridgeGossipPeers::LEASE * 2));
}

TEST(MakesBridgeGroupTest, looks_at_the_other_side_only_for_a_waiting_group_being_checked)
{
  int asked = 0;
  const auto other_side = [&asked](bool answer) {
    return [&asked, answer] {
      ++asked;
      return answer;
    };
  };

  EXPECT_TRUE(agnocast::makes_bridge_group(true, false, false, other_side(false)));
  EXPECT_TRUE(agnocast::makes_bridge_group(false, true, true, other_side(false)));
  EXPECT_FALSE(agnocast::makes_bridge_group(false, false, false, other_side(true)));
  EXPECT_EQ(asked, 0);

  EXPECT_FALSE(agnocast::makes_bridge_group(false, false, true, other_side(false)));
  EXPECT_TRUE(agnocast::makes_bridge_group(false, false, true, other_side(true)));
  EXPECT_EQ(asked, 2);
}

StaticGroupPeers peers_of(const std::vector<BridgeGroup> & groups)
{
  StaticGroupPeers peers;
  for (const auto & group : groups) {
    peers.add(group);
  }
  return peers;
}

TEST(StaticPartQosTest, r2a_copies_the_weakest_request_and_reaches_every_subscriber)
{
  // Agnocast subscribers: depth 3 transient local reliable, depth 7 volatile best effort.
  const auto peers =
    peers_of({BridgeGroup{true, 3, true, true}, BridgeGroup{true, 7, false, false}});

  const auto qos = agnocast::static_part_qos(BridgeQosOverride{}, true, peers);

  ASSERT_TRUE(qos.ros2.has_value());
  EXPECT_EQ(qos.ros2->depth(), 7u);
  EXPECT_EQ(qos.ros2->reliability(), rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_EQ(qos.ros2->durability(), rclcpp::DurabilityPolicy::Volatile);
  EXPECT_TRUE(qos.agnocast.is_r2a);
  EXPECT_EQ(qos.agnocast.qos_depth, 7u);
  EXPECT_TRUE(qos.agnocast.qos_is_transient_local);
}

TEST(StaticPartQosTest, a2r_offers_the_strongest_and_takes_its_history_when_transient_local)
{
  // Agnocast publishers: depth 2 volatile, depth 5 transient local.
  const auto peers =
    peers_of({BridgeGroup{false, 2, false, false}, BridgeGroup{false, 5, true, false}});

  const auto qos = agnocast::static_part_qos(BridgeQosOverride{}, false, peers);

  ASSERT_TRUE(qos.ros2.has_value());
  EXPECT_EQ(qos.ros2->depth(), 5u);
  EXPECT_EQ(qos.ros2->reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(qos.ros2->durability(), rclcpp::DurabilityPolicy::TransientLocal);
  EXPECT_FALSE(qos.agnocast.is_r2a);
  EXPECT_EQ(qos.agnocast.qos_depth, 5u);
  EXPECT_TRUE(qos.agnocast.qos_is_transient_local);
}

TEST(StaticPartQosTest, written_fields_take_the_ros2_side_and_the_rest_is_copied)
{
  const auto peers = peers_of({BridgeGroup{true, 3, true, false}});
  BridgeQosOverride written;
  written.depth = 20;
  written.reliability = rclcpp::ReliabilityPolicy::Reliable;
  written.deadline_ns = 100'000'000;

  const auto qos = agnocast::static_part_qos(written, true, peers);

  ASSERT_TRUE(qos.ros2.has_value());
  EXPECT_EQ(qos.ros2->depth(), 20u);
  EXPECT_EQ(qos.ros2->reliability(), rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_EQ(qos.ros2->durability(), rclcpp::DurabilityPolicy::TransientLocal);  // copied
  EXPECT_EQ(qos.ros2->deadline().nanoseconds(), 100'000'000);
  // The Agnocast side follows the Agnocast endpoints, not the written depth.
  EXPECT_EQ(qos.agnocast.qos_depth, 3u);
  EXPECT_TRUE(qos.agnocast.qos_is_transient_local);
}

TEST(StaticPartQosTest, a2r_written_volatile_takes_no_history_and_keep_all_is_kept)
{
  const auto peers = peers_of({BridgeGroup{false, 4, true, false}});
  BridgeQosOverride written;
  written.durability = rclcpp::DurabilityPolicy::Volatile;
  written.history = rclcpp::HistoryPolicy::KeepAll;

  const auto qos = agnocast::static_part_qos(written, false, peers);

  ASSERT_TRUE(qos.ros2.has_value());
  EXPECT_EQ(qos.ros2->history(), rclcpp::HistoryPolicy::KeepAll);
  EXPECT_EQ(qos.ros2->durability(), rclcpp::DurabilityPolicy::Volatile);
  EXPECT_FALSE(qos.agnocast.qos_is_transient_local);
}

}  // namespace
