#include "agnocast/agnocast.hpp"
#include "agnocast/node/agnocast_node.hpp"

#include "std_msgs/msg/string.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <string>

using StringMsg = std_msgs::msg::String;

// Subscriber counts as seen by a publisher. Agnocast delivers to every same-process subscriber
// through shared memory, so such a subscriber is counted by both getters, and neither count
// depends on `use_intra_process_comms`.
class PublisherCountIntegrationTest : public ::testing::Test
{
protected:
  void SetUp() override { agnocast::init(0, nullptr); }

  void TearDown() override
  {
    if (agnocast::ok()) {
      agnocast::shutdown();
    }
  }

  static std::shared_ptr<agnocast::Node> make_node(
    const std::string & name, bool use_intra_process = false)
  {
    rclcpp::NodeOptions options;
    options.use_intra_process_comms(use_intra_process);
    return std::make_shared<agnocast::Node>(name, options);
  }
};

TEST_F(PublisherCountIntegrationTest, counts_are_zero_without_a_subscriber)
{
  auto node = make_node("test_pub_count_no_sub");
  auto pub = node->create_publisher<StringMsg>("/test_pub_count_no_sub", 1);

  EXPECT_EQ(pub->get_subscription_count(), 0u);
  EXPECT_EQ(pub->get_intra_process_subscription_count(), 0u);
}

TEST_F(PublisherCountIntegrationTest, same_process_subscriber_is_counted)
{
  auto node = make_node("test_pub_count_same_process");
  const std::string topic = "/test_pub_count_same_process";
  auto pub = node->create_publisher<StringMsg>(topic, 1);
  auto sub = node->create_subscription<StringMsg>(
    topic, 1, [](const agnocast::ipc_shared_ptr<StringMsg> &) {});

  EXPECT_EQ(pub->get_subscription_count(), 1u);
  EXPECT_EQ(pub->get_intra_process_subscription_count(), 1u);
}

TEST_F(PublisherCountIntegrationTest, counts_do_not_depend_on_use_intra_process_comms)
{
  for (const bool use_intra_process : {false, true}) {
    const std::string suffix = use_intra_process ? "_on" : "_off";
    auto node = make_node("test_pub_count_option" + suffix, use_intra_process);
    const std::string topic = "/test_pub_count_option" + suffix;
    auto pub = node->create_publisher<StringMsg>(topic, 1);
    auto sub = node->create_subscription<StringMsg>(
      topic, 1, [](const agnocast::ipc_shared_ptr<StringMsg> &) {});

    EXPECT_EQ(pub->get_subscription_count(), 1u) << "use_intra_process_comms=" << use_intra_process;
    EXPECT_EQ(pub->get_intra_process_subscription_count(), 1u)
      << "use_intra_process_comms=" << use_intra_process;
  }
}

TEST_F(PublisherCountIntegrationTest, counts_drop_when_the_subscriber_is_destroyed)
{
  auto node = make_node("test_pub_count_sub_destroyed");
  const std::string topic = "/test_pub_count_sub_destroyed";
  auto pub = node->create_publisher<StringMsg>(topic, 1);
  {
    auto sub = node->create_subscription<StringMsg>(
      topic, 1, [](const agnocast::ipc_shared_ptr<StringMsg> &) {});
    ASSERT_EQ(pub->get_subscription_count(), 1u);
    ASSERT_EQ(pub->get_intra_process_subscription_count(), 1u);
  }

  EXPECT_EQ(pub->get_subscription_count(), 0u);
  EXPECT_EQ(pub->get_intra_process_subscription_count(), 0u);
}

TEST_F(PublisherCountIntegrationTest, subscriber_churn_preserves_outstanding_samples)
{
  auto node = make_node("test_subscriber_churn");
  const std::string topic = "/test_subscriber_churn";
  auto pub = node->create_publisher<StringMsg>(topic, 1);
  auto anchor = node->create_take_subscription<StringMsg>(topic, 1);
  auto first = pub->borrow_loaned_message();
  first->data = "retained";
  pub->publish(std::move(first));
  auto retained = anchor->take();
  ASSERT_TRUE(retained);

  // Keep the topic alive while more subscribers come and go than fit in the bitmap.
  for (int i = 0; i < MAX_TOPIC_LOCAL_ID; ++i) {
    auto sub = node->create_take_subscription<StringMsg>(topic, 1);
    auto loan = pub->borrow_loaned_message();
    loan->data = std::to_string(i);
    pub->publish(std::move(loan));
    auto sample = sub->take();
    ASSERT_TRUE(sample);
    ASSERT_EQ(sample->data, std::to_string(i));
  }
  EXPECT_EQ(retained->data, "retained");
}
