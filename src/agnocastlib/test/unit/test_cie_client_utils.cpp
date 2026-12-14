#include "agnocast/agnocast.hpp"
#include "agnocast/cie_client_utils.hpp"

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/bool.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <vector>

class CreateCallbackGroupIdTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_node");
  }

  void TearDown() override { rclcpp::shutdown(); }

  rclcpp::Node::SharedPtr node_;
};

TEST_F(CreateCallbackGroupIdTest, EmptyGroup)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::vector<std::string> agnocast_topics;

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert
  EXPECT_EQ(id, "/test_node");
}

TEST_F(CreateCallbackGroupIdTest, SubscriptionOnly)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group;
  auto sub = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_a", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);

  std::vector<std::string> agnocast_topics;

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert
  EXPECT_EQ(id, "/test_node@Subscription(/topic_a)");
}

TEST_F(CreateCallbackGroupIdTest, TimerOnly)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto timer = node_->create_wall_timer(std::chrono::seconds(1), []() {}, group);

  std::vector<std::string> agnocast_topics;

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert
  EXPECT_EQ(id, "/test_node@Timer(1000000000)");
}

TEST_F(CreateCallbackGroupIdTest, AgnocastTimerOnly)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto timer = agnocast::create_timer(
    node_, std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME),
    rclcpp::Duration(std::chrono::seconds(1)), []() {}, group);

  std::vector<std::string> agnocast_topics;

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert
  EXPECT_EQ(id, "/test_node@Timer(1000000000)");
}

TEST_F(CreateCallbackGroupIdTest, AgnocastTimersInSeparateGroups)
{
  // Arrange
  auto clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  auto group_a = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto timer_a = agnocast::create_timer(
    node_, clock, rclcpp::Duration(std::chrono::seconds(1)), []() {}, group_a);
  auto group_b = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto timer_b = agnocast::create_timer(
    node_, clock, rclcpp::Duration(std::chrono::seconds(2)), []() {}, group_b);

  std::vector<std::string> agnocast_topics;

  // Act
  auto id_a = agnocast::create_callback_group_id(group_a, node_, agnocast_topics);
  auto id_b = agnocast::create_callback_group_id(group_b, node_, agnocast_topics);

  // Assert: each ID contains only the timer of its own group
  EXPECT_EQ(id_a, "/test_node@Timer(1000000000)");
  EXPECT_EQ(id_b, "/test_node@Timer(2000000000)");
}

TEST_F(CreateCallbackGroupIdTest, MultipleEntriesSorted)
{
  // Arrange: create subscriptions in reverse alphabetical order
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group;
  auto sub_b = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_b", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);
  auto sub_a = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_a", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);
  auto timer = node_->create_wall_timer(std::chrono::seconds(1), []() {}, group);

  std::vector<std::string> agnocast_topics;

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert: entries should be sorted alphabetically
  EXPECT_EQ(id, "/test_node@Subscription(/topic_a)@Subscription(/topic_b)@Timer(1000000000)");
}

TEST_F(CreateCallbackGroupIdTest, AgnocastSubscription)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::vector<std::string> agnocast_topics = {"/topic_a"};

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert
  EXPECT_EQ(id, "/test_node@Subscription(/topic_a)");
}

TEST_F(CreateCallbackGroupIdTest, AgnocastService)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::vector<std::string> agnocast_topics = {"/AGNOCAST_SRV_REQUEST/my_service"};

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert
  EXPECT_EQ(id, "/test_node@Service(/my_service)");
}

TEST_F(CreateCallbackGroupIdTest, AgnocastClient)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::vector<std::string> agnocast_topics = {"/AGNOCAST_SRV_RESPONSE/my_service_SEP_client_node"};

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert
  EXPECT_EQ(id, "/test_node@Client(/my_service)");
}

TEST_F(CreateCallbackGroupIdTest, AgnocastAndRclcppProduceSameOutput)
{
  // Arrange: non-Agnocast case with rclcpp subscription
  auto group_rclcpp = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group_rclcpp;
  auto sub = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_a", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);
  std::vector<std::string> empty_agnocast_topics;

  // Arrange: Agnocast case with agnocast topic instead of rclcpp subscription
  auto group_agnocast = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::vector<std::string> agnocast_topics = {"/topic_a"};

  // Act
  auto id_rclcpp = agnocast::create_callback_group_id(group_rclcpp, node_, empty_agnocast_topics);
  auto id_agnocast = agnocast::create_callback_group_id(group_agnocast, node_, agnocast_topics);

  // Assert
  EXPECT_EQ(id_rclcpp, id_agnocast);
}

TEST_F(CreateCallbackGroupIdTest, MixedAgnocastAndRclcppSorted)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group;
  auto sub = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_b", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);
  std::vector<std::string> agnocast_topics = {"/topic_a"};

  // Act
  auto id = agnocast::create_callback_group_id(group, node_, agnocast_topics);

  // Assert: both labeled "Subscription" and sorted alphabetically
  EXPECT_EQ(id, "/test_node@Subscription(/topic_a)@Subscription(/topic_b)");
}

TEST_F(CreateCallbackGroupIdTest, BridgeGroupsOfOneTopicShowDirection)
{
  // Arrange: an R2A bridge group holds an rclcpp subscription, an A2R bridge group holds an
  // Agnocast subscription on the same topic.
  auto group_r2a = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group_r2a;
  auto sub = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_a", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);
  agnocast::set_bridge_direction(group_r2a, true);

  auto group_a2r = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_bridge_direction(group_a2r, false);

  // Act
  auto id_r2a = agnocast::create_callback_group_id(group_r2a, node_, {});
  auto id_a2r = agnocast::create_callback_group_id(group_a2r, node_, {"/topic_a"});

  // Assert
  EXPECT_EQ(id_r2a, "/test_node@Subscription(/topic_a)@BridgeR2A");
  EXPECT_EQ(id_a2r, "/test_node@Subscription(/topic_a)@BridgeA2R");
}

TEST_F(CreateCallbackGroupIdTest, FixedBridgeNameStaysAsEntitiesChange)
{
  // Arrange: a bridge group with a fixed name, as the shared parameter-service groups have.
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_bridge_direction(group, true, "ParameterServices");
  const auto id_empty = agnocast::create_callback_group_id(group, node_, {});

  // Act: entities come into the group.
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group;
  auto sub = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_a", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);
  const auto id_filled =
    agnocast::create_callback_group_id(group, node_, {"/AGNOCAST_SRV_RESPONSE/srv_SEP_1"});

  // Assert: the name stands for the entities, so the ID does not change.
  EXPECT_EQ(id_empty, "/test_node@ParameterServices@BridgeR2A");
  EXPECT_EQ(id_filled, id_empty);
}

TEST_F(CreateCallbackGroupIdTest, NodeBaseInterfaceOverload)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::vector<std::string> agnocast_topics;

  // Act: Call the NodeBaseInterface overload directly
  auto id =
    agnocast::create_callback_group_id(group, node_->get_node_base_interface(), agnocast_topics);

  // Assert
  EXPECT_EQ(id, "/test_node");
}
