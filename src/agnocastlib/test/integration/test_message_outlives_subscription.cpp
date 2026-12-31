// A received message must stay valid and releasable after its Subscription is destroyed.

#include "agnocast/agnocast.hpp"

#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <utility>

using namespace std::chrono_literals;
using StringMsg = std_msgs::msg::String;

class MessageOutlivesSubscriptionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_message_outlives_subscription");
  }

  void TearDown() override
  {
    node_.reset();
    rclcpp::shutdown();
  }

  // Long enough to be stored outside the std::string itself.
  static std::string payload(const int i) { return std::string(4096, static_cast<char>('a' + i)); }

  static void publish(agnocast::Publisher<StringMsg> & publisher, const std::string & data)
  {
    auto message = publisher.borrow_loaned_message();
    message->data = data;
    publisher.publish(std::move(message));
  }

  static bool wait_until(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!condition()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }

  std::shared_ptr<rclcpp::Node> node_;
  const rclcpp::QoS qos_{1};
};

TEST_F(MessageOutlivesSubscriptionTest, taken_message_stays_valid_while_the_publisher_goes_on)
{
  // Arrange
  const std::string topic = "/test_message_outlives_subscription/take";
  auto publisher = agnocast::create_publisher<StringMsg>(node_.get(), topic, qos_);
  auto subscription =
    std::make_shared<agnocast::TakeSubscription<StringMsg>>(node_.get(), topic, qos_);
  publish(*publisher, payload(0));
  auto message = subscription->take();
  ASSERT_TRUE(message);

  // Act: publish enough to reclaim any unreferenced message.
  subscription.reset();
  for (int i = 1; i <= 20; ++i) {
    publish(*publisher, payload(i));
  }

  // Assert
  EXPECT_EQ(message->data, payload(0));
  EXPECT_EQ(publisher->get_subscription_count(), 1U);
  message.reset();
  EXPECT_EQ(publisher->get_subscription_count(), 0U);
}

TEST_F(MessageOutlivesSubscriptionTest, the_last_copy_of_the_last_message_removes_the_subscriber)
{
  // Arrange
  const std::string topic = "/test_message_outlives_subscription/copies";
  auto publisher = agnocast::create_publisher<StringMsg>(node_.get(), topic, qos_);
  auto subscription =
    std::make_shared<agnocast::TakeSubscription<StringMsg>>(node_.get(), topic, qos_);
  publish(*publisher, payload(0));
  auto first = subscription->take();
  publish(*publisher, payload(1));
  auto second = subscription->take();
  ASSERT_TRUE(first);
  ASSERT_TRUE(second);
  auto copy_of_second = second;

  // Act & Assert
  subscription.reset();
  first.reset();
  second.reset();
  EXPECT_EQ(publisher->get_subscription_count(), 1U);
  EXPECT_EQ(copy_of_second->data, payload(1));
  copy_of_second.reset();
  EXPECT_EQ(publisher->get_subscription_count(), 0U);
}

TEST_F(MessageOutlivesSubscriptionTest, message_outlives_both_the_subscription_and_the_publisher)
{
  // Arrange
  const std::string topic = "/test_message_outlives_subscription/publisher_gone";
  auto publisher = agnocast::create_publisher<StringMsg>(node_.get(), topic, qos_);
  auto subscription =
    std::make_shared<agnocast::TakeSubscription<StringMsg>>(node_.get(), topic, qos_);
  publish(*publisher, payload(0));
  auto message = subscription->take();
  ASSERT_TRUE(message);

  // Act
  subscription.reset();
  publisher.reset();

  // Assert
  EXPECT_EQ(message->data, payload(0));
  message.reset();
}

TEST_F(MessageOutlivesSubscriptionTest, subscription_destroyed_while_its_callback_runs)
{
  // Arrange
  const std::string topic = "/test_message_outlives_subscription/callback";
  auto publisher = agnocast::create_publisher<StringMsg>(node_.get(), topic, qos_);
  std::atomic_bool started{false};
  std::promise<void> destroyed;
  std::string data_after_destruction;
  std::atomic_bool finished{false};
  auto subscription = agnocast::create_subscription<StringMsg>(
    node_.get(), topic, qos_, [&](const agnocast::ipc_shared_ptr<const StringMsg> & message) {
      started = true;
      destroyed.get_future().wait_for(10s);
      data_after_destruction = message->data;
      finished = true;
    });
  agnocast::SingleThreadedAgnocastExecutor executor;
  executor.add_node(node_);
  std::thread spin_thread([&executor]() { executor.spin(); });

  // Act
  publish(*publisher, payload(0));
  const bool callback_started = wait_until([&started]() { return started.load(); });
  subscription.reset();
  for (int i = 1; i <= 20; ++i) {
    publish(*publisher, payload(i));
  }
  destroyed.set_value();

  // Assert
  EXPECT_TRUE(callback_started);
  EXPECT_TRUE(wait_until([&finished]() { return finished.load(); }));
  EXPECT_EQ(data_after_destruction, payload(0));
  EXPECT_TRUE(wait_until([&publisher]() { return publisher->get_subscription_count() == 0U; }));

  // Cleanup
  executor.cancel();
  spin_thread.join();
}

TEST_F(MessageOutlivesSubscriptionTest, no_callback_starts_after_the_subscription_is_destroyed)
{
  // Arrange: enough messages to leave both the rest of a batch and a queued receive.
  const std::string topic = "/test_message_outlives_subscription/batch";
  constexpr int message_num = 3 * MAX_RECEIVE_NUM;
  const rclcpp::QoS qos{message_num};
  auto publisher = agnocast::create_publisher<StringMsg>(node_.get(), topic, qos);
  std::atomic_int called{0};
  agnocast::ipc_shared_ptr<const StringMsg> held;
  agnocast::Subscription<StringMsg>::SharedPtr subscription;
  subscription = agnocast::create_subscription<StringMsg>(
    node_.get(), topic, qos, [&](const agnocast::ipc_shared_ptr<const StringMsg> & message) {
      if (called == 0) {
        held = message;
        subscription.reset();
      }
      called++;
    });
  for (int i = 0; i < message_num; ++i) {
    publish(*publisher, payload(i % 20));
  }

  // Act
  agnocast::SingleThreadedAgnocastExecutor executor;
  executor.add_node(node_);
  std::thread spin_thread([&executor]() { executor.spin(); });
  EXPECT_TRUE(wait_until([&called]() { return called > 0; }));
  std::this_thread::sleep_for(300ms);
  executor.cancel();
  spin_thread.join();

  // Assert
  EXPECT_EQ(called, 1);
  ASSERT_TRUE(held);
  EXPECT_EQ(held->data, payload(0));
  EXPECT_EQ(publisher->get_subscription_count(), 1U);
  held.reset();
  EXPECT_EQ(publisher->get_subscription_count(), 0U);
}

TEST_F(MessageOutlivesSubscriptionTest, client_destroyed_while_its_response_callback_runs)
{
  // Arrange
  using SetBool = std_srvs::srv::SetBool;
  const std::string service_name = "/test_message_outlives_subscription/service";
  auto service = agnocast::create_service<SetBool>(
    node_.get(), service_name,
    [](
      const agnocast::ipc_shared_ptr<SetBool::Request> & request,
      agnocast::ipc_shared_ptr<SetBool::Response> && response) {
      response->success = request->data;
    });
  auto client = agnocast::create_client<SetBool>(node_.get(), service_name);
  std::atomic_bool started{false};
  std::promise<void> destroyed;
  std::atomic_bool success{false};
  agnocast::SingleThreadedAgnocastExecutor executor;
  executor.add_node(node_);
  std::thread spin_thread([&executor]() { executor.spin(); });

  // Act
  auto request = client->borrow_loaned_request();
  request->data = true;
  client->async_send_request(
    std::move(request), [&](agnocast::Client<SetBool>::SharedFuture response) {
      started = true;
      destroyed.get_future().wait_for(10s);
      success = response.get()->success;
    });
  const bool callback_started = wait_until([&started]() { return started.load(); });
  client.reset();
  destroyed.set_value();

  // Assert
  EXPECT_TRUE(callback_started);
  EXPECT_TRUE(wait_until([&success]() { return success.load(); }));
  std::this_thread::sleep_for(100ms);

  // Cleanup
  executor.cancel();
  spin_thread.join();
}
