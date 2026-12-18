#include "agnocast/agnocast.hpp"
#include "agnocast/cie_client_utils.hpp"

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/bool.hpp>

#include <gtest/gtest.h>
#include <rcutils/logging.h>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <stdexcept>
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

TEST_F(CreateCallbackGroupIdTest, BridgeGroupsOfOneTopicAndDirectionShowTheirQos)
{
  // Arrange: two R2A bridge groups of one topic, made for subscribers of different QoS.
  auto group_depth1 = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto group_depth10 = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_bridge_direction(group_depth1, true, "@Depth1@Volatile@Reliable");
  agnocast::set_bridge_direction(group_depth10, true, "@Depth10@Volatile@Reliable");

  // Act
  auto id_depth1 = agnocast::create_callback_group_id(group_depth1, node_, {"/topic_a"});
  auto id_depth10 = agnocast::create_callback_group_id(group_depth10, node_, {"/topic_a"});

  // Assert
  EXPECT_EQ(id_depth1, "/test_node@Subscription(/topic_a)@BridgeR2A@Depth1@Volatile@Reliable");
  EXPECT_EQ(id_depth10, "/test_node@Subscription(/topic_a)@BridgeR2A@Depth10@Volatile@Reliable");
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

namespace
{

std::atomic_int duplicate_name_warnings{0};
std::atomic_int late_name_warnings{0};

void count_name_warnings(
  const rcutils_log_location_t * /*location*/, int /*severity*/, const char * /*name*/,
  rcutils_time_point_value_t /*timestamp*/, const char * format, va_list * args)
{
  char buf[1024];
  va_list args_copy;
  va_copy(args_copy, *args);
  vsnprintf(buf, sizeof(buf), format, args_copy);
  va_end(args_copy);
  if (std::strstr(buf, "is already used by another callback group") != nullptr) {
    ++duplicate_name_warnings;
  }
  if (std::strstr(buf, "was called after an executor took the group") != nullptr) {
    ++late_name_warnings;
  }
}

}  // namespace

class SetCallbackGroupNameTest : public CreateCallbackGroupIdTest
{
protected:
  void SetUp() override
  {
    CreateCallbackGroupIdTest::SetUp();
    duplicate_name_warnings = 0;
    late_name_warnings = 0;
    previous_handler_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(count_name_warnings);
  }

  void TearDown() override
  {
    rcutils_logging_set_output_handler(previous_handler_);
    CreateCallbackGroupIdTest::TearDown();
  }

  rcutils_logging_output_handler_t previous_handler_{nullptr};
};

TEST_F(SetCallbackGroupNameTest, NamedGroupIdIgnoresEntities)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_callback_group_name(node_.get(), group, "main");
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group;
  auto sub_a = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_a", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);
  const auto before = agnocast::create_callback_group_id(group, node_, {"/topic_b"});

  // Act: the group gets a timer, another subscription and another Agnocast subscription
  auto timer = node_->create_wall_timer(std::chrono::seconds(1), []() {}, group);
  auto sub_c = node_->create_subscription<std_msgs::msg::Bool>(
    "/topic_c", 10, [](const std::shared_ptr<const std_msgs::msg::Bool>) {}, sub_options);
  const auto after = agnocast::create_callback_group_id(group, node_, {"/topic_b", "/topic_d"});

  // Assert
  EXPECT_EQ(before, "/test_node@Name(main)");
  EXPECT_EQ(after, before);
}

TEST_F(SetCallbackGroupNameTest, NamedDefaultGroup)
{
  // Arrange
  const auto node_base = node_->get_node_base_interface();
  const auto group = node_base->get_default_callback_group();

  // Act: the NodeBaseInterface overload
  agnocast::set_callback_group_name(node_base, group, "default_1");

  // Assert
  EXPECT_EQ(agnocast::create_callback_group_id(group, node_, {}), "/test_node@Name(default_1)");
}

TEST_F(SetCallbackGroupNameTest, UnnamedGroupIdUnchangedByNamedSibling)
{
  // Arrange
  auto unnamed = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto timer = node_->create_wall_timer(std::chrono::seconds(1), []() {}, unnamed);
  const auto before = agnocast::create_callback_group_id(unnamed, node_, {});

  // Act
  auto named = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_callback_group_name(node_.get(), named, "main");

  // Assert
  EXPECT_EQ(before, "/test_node@Timer(1000000000)");
  EXPECT_EQ(agnocast::create_callback_group_id(unnamed, node_, {}), before);
}

TEST_F(SetCallbackGroupNameTest, DuplicateNameInOneNodeWarns)
{
  // Arrange
  auto group_a = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto group_b = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_callback_group_name(node_.get(), group_a, "main");
  ASSERT_EQ(duplicate_name_warnings, 0);

  // Act
  agnocast::set_callback_group_name(node_.get(), group_b, "main");

  // Assert: a warning at the call, and both groups keep the name
  EXPECT_EQ(duplicate_name_warnings, 1);
  EXPECT_EQ(agnocast::create_callback_group_id(group_a, node_, {}), "/test_node@Name(main)");
  EXPECT_EQ(agnocast::create_callback_group_id(group_b, node_, {}), "/test_node@Name(main)");
}

TEST_F(SetCallbackGroupNameTest, NameReusedWithoutDuplicateDoesNotWarn)
{
  // Another node can use the same name.
  auto other_node = std::make_shared<rclcpp::Node>("other_node");
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto other_group =
    other_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_callback_group_name(node_.get(), group, "main");
  agnocast::set_callback_group_name(other_node.get(), other_group, "main");

  // A group can get the same name again.
  agnocast::set_callback_group_name(node_.get(), group, "main");

  // The name of a destroyed group is free again.
  {
    auto destroyed = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    agnocast::set_callback_group_name(node_.get(), destroyed, "sub");
  }
  auto group_c = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_callback_group_name(node_.get(), group_c, "sub");

  EXPECT_EQ(duplicate_name_warnings, 0);
}

TEST_F(SetCallbackGroupNameTest, SecondCallReplacesName)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  agnocast::set_callback_group_name(node_.get(), group, "first");

  // Act
  agnocast::set_callback_group_name(node_.get(), group, "second");

  // Assert
  EXPECT_EQ(agnocast::create_callback_group_id(group, node_, {}), "/test_node@Name(second)");
  EXPECT_EQ(duplicate_name_warnings, 0);
}

TEST_F(SetCallbackGroupNameTest, NameAfterExecutorTookGroupWarns)
{
  // Arrange
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_callback_group(group, node_->get_node_base_interface());

  // Act
  agnocast::set_callback_group_name(node_.get(), group, "late");

  // Assert
  EXPECT_EQ(late_name_warnings, 1);
}

TEST_F(SetCallbackGroupNameTest, GroupOfAnotherNodeThrows)
{
  auto other_node = std::make_shared<rclcpp::Node>("other_node");
  auto group = other_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  EXPECT_THROW(
    agnocast::set_callback_group_name(node_.get(), group, "main"), std::invalid_argument);
}

TEST_F(SetCallbackGroupNameTest, InvalidArgumentsThrow)
{
  auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  for (const char * name : {"", "a@b", "a*", "a/b", "a b", "a(b)", "caf\xc3\xa9"}) {
    EXPECT_THROW(agnocast::set_callback_group_name(node_.get(), group, name), std::invalid_argument)
      << "name: '" << name << "'";
  }
  EXPECT_THROW(
    agnocast::set_callback_group_name(node_.get(), nullptr, "main"), std::invalid_argument);
  rclcpp::Node * null_node = nullptr;
  EXPECT_THROW(agnocast::set_callback_group_name(null_node, group, "main"), std::invalid_argument);
  EXPECT_THROW(
    agnocast::set_callback_group_name(
      rclcpp::node_interfaces::NodeBaseInterface::SharedPtr{}, group, "main"),
    std::invalid_argument);

  // A rejected name leaves the group with its entity-based ID.
  EXPECT_EQ(agnocast::create_callback_group_id(group, node_, {}), "/test_node");
}
