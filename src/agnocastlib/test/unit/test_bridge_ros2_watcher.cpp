#include "agnocast/bridge/agnocast_bridge_ros2_watcher.hpp"

#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>

#include <gtest/gtest.h>
#include <rmw/rmw.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <set>
#include <string>
#include <thread>

namespace
{

using std_msgs::msg::String;
using namespace std::chrono_literals;

rclcpp::Node::SharedPtr make_node(const std::string & name, const rclcpp::Context::SharedPtr & ctx)
{
  return std::make_shared<rclcpp::Node>(name, rclcpp::NodeOptions().context(ctx));
}

rclcpp::Context::SharedPtr make_context()
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  return context;
}

// Run once for each RMW, which RMW_IMPLEMENTATION selects for the whole process (see
// CMakeLists.txt).
class Ros2EndpointWatcherTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    context_ = make_context();
    node_ = make_node("watcher_test_node", context_);
  }

  void TearDown() override
  {
    watcher_.reset();
    node_.reset();
    context_->shutdown("test end");
  }

  static bool is_cyclonedds()
  {
    return std::string(rmw_get_implementation_identifier()) == "rmw_cyclonedds_cpp";
  }

  [[nodiscard]] std::unique_ptr<agnocast::Ros2EndpointWatcher> create() const
  {
    return agnocast::Ros2EndpointWatcher::create(
      node_->get_logger(), node_->get_node_base_interface()->get_context()->get_domain_id());
  }

  // Whether the watcher tells the topic within the timeout. All it tells is added to told_.
  bool tells(const std::string & topic_name)
  {
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < end) {
      const auto changed = watcher_->take_changed_topics();
      told_.insert(changed.begin(), changed.end());
      if (changed.count(topic_name) > 0) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  // Leaves out what the watcher still tells of the changes so far.
  void drain()
  {
    std::this_thread::sleep_for(300ms);
    watcher_->take_changed_topics();
  }

  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<agnocast::Ros2EndpointWatcher> watcher_;
  std::set<std::string> told_;
};

TEST_F(Ros2EndpointWatcherTest, not_made_for_another_rmw)
{
  if (is_cyclonedds()) {
    GTEST_SKIP() << "the RMW is CycloneDDS";
  }
  EXPECT_EQ(create(), nullptr);
}

class CycloneEndpointWatcherTest : public Ros2EndpointWatcherTest
{
protected:
  void SetUp() override
  {
    if (!is_cyclonedds()) {
      GTEST_SKIP() << "the RMW is not CycloneDDS";
    }
    Ros2EndpointWatcherTest::SetUp();
    watcher_ = create();
    ASSERT_NE(watcher_, nullptr);
  }

  void TearDown() override
  {
    if (context_) {
      Ros2EndpointWatcherTest::TearDown();
    }
  }
};

TEST_F(CycloneEndpointWatcherTest, tells_a_publisher_of_its_own_participant_coming_and_going)
{
  auto publisher = node_->create_publisher<String>("/watcher_test/own_pub", 1);
  EXPECT_TRUE(tells("/watcher_test/own_pub"));
  drain();
  publisher.reset();
  EXPECT_TRUE(tells("/watcher_test/own_pub"));
}

TEST_F(CycloneEndpointWatcherTest, tells_endpoints_of_another_participant_coming_and_going)
{
  const auto other_context = make_context();
  auto other_node = make_node("watcher_test_other_node", other_context);
  auto publisher = other_node->create_publisher<String>("/watcher_test/other_pub", 1);
  EXPECT_TRUE(tells("/watcher_test/other_pub"));
  auto subscription = other_node->create_subscription<String>(
    "/watcher_test/other_sub", 1, [](const String::ConstSharedPtr &) {});
  EXPECT_TRUE(tells("/watcher_test/other_sub"));
  drain();
  publisher.reset();
  EXPECT_TRUE(tells("/watcher_test/other_pub"));
  subscription.reset();
  EXPECT_TRUE(tells("/watcher_test/other_sub"));
  other_node.reset();
  other_context->shutdown("test end");
}

TEST_F(CycloneEndpointWatcherTest, tells_a_topic_that_was_there_before_the_watcher)
{
  watcher_.reset();
  auto publisher = node_->create_publisher<String>("/watcher_test/before", 1);
  watcher_ = create();
  ASSERT_NE(watcher_, nullptr);
  EXPECT_TRUE(tells("/watcher_test/before"));
  drain();
  // Its topic is known although it goes away without its data.
  publisher.reset();
  EXPECT_TRUE(tells("/watcher_test/before"));
}

TEST_F(CycloneEndpointWatcherTest, tells_nothing_without_a_change)
{
  const auto publisher = node_->create_publisher<String>("/watcher_test/unchanged", 1);
  EXPECT_TRUE(tells("/watcher_test/unchanged"));
  drain();
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(watcher_->take_changed_topics().count("/watcher_test/unchanged"), 0U);
}

TEST_F(CycloneEndpointWatcherTest, does_not_tell_services)
{
  const auto service = node_->create_service<std_srvs::srv::Empty>(
    "/watcher_test/service",
    [](const std_srvs::srv::Empty::Request::SharedPtr, std_srvs::srv::Empty::Response::SharedPtr) {
    });
  // Made after the service, so that the service's endpoints would have been told by now.
  const auto publisher = node_->create_publisher<String>("/watcher_test/after_service", 1);
  EXPECT_TRUE(tells("/watcher_test/after_service"));
  EXPECT_TRUE(std::none_of(told_.begin(), told_.end(), [](const std::string & topic) {
    return topic.find("/watcher_test/service") != std::string::npos;
  }));
}

TEST_F(CycloneEndpointWatcherTest, not_made_when_the_participant_is_ambiguous)
{
  watcher_.reset();
  const auto other_context = make_context();
  auto other_node = make_node("watcher_test_other_node", other_context);
  EXPECT_EQ(create(), nullptr);
  other_node.reset();
  other_context->shutdown("test end");
}

}  // namespace
