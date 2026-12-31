#include <agnocast/agnocast.hpp>
#include <agnocast/node/agnocast_context.hpp>
#include <agnocast/node/agnocast_only_callback_isolated_executor.hpp>
#include <agnocast/node/agnocast_only_executor.hpp>

#include <agnocast_cie_config_msgs/msg/callback_group_info.hpp>

#include <gtest/gtest.h>
#include <rcutils/logging.h>
#include <sys/resource.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <future>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

class AgnocastOnlyDummyNode : public agnocast::Node
{
public:
  AgnocastOnlyDummyNode() : agnocast::Node("agnocast_only_dummy_node")
  {
    callback_group_1_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    callback_group_2_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  }

private:
  rclcpp::CallbackGroup::SharedPtr callback_group_1_;
  rclcpp::CallbackGroup::SharedPtr callback_group_2_;
};

class AgnocastOnlyCIEInfoReceiverNode : public rclcpp::Node
{
public:
  AgnocastOnlyCIEInfoReceiverNode()
  : Node("agnocast_only_cie_info_receiver", "/agnocast_cie_thread_configurator")
  {
    subscription_ = this->create_subscription<agnocast_cie_config_msgs::msg::CallbackGroupInfo>(
      "/agnocast_cie_thread_configurator/callback_group_info", rclcpp::QoS(1000).keep_all(),
      [this](const agnocast_cie_config_msgs::msg::CallbackGroupInfo::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        received_messages_.push_back(*msg);
      });
  }

  std::vector<agnocast_cie_config_msgs::msg::CallbackGroupInfo> get_received_messages()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return received_messages_;
  }

  std::vector<agnocast_cie_config_msgs::msg::CallbackGroupInfo> get_received_messages_for_node(
    const std::string & node_name) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<agnocast_cie_config_msgs::msg::CallbackGroupInfo> filtered;
    for (const auto & msg : received_messages_) {
      if (msg.callback_group_id.rfind(node_name, 0) == 0) {
        filtered.push_back(msg);
      }
    }
    return filtered;
  }

private:
  rclcpp::Subscription<agnocast_cie_config_msgs::msg::CallbackGroupInfo>::SharedPtr subscription_;
  mutable std::mutex mutex_;
  std::vector<agnocast_cie_config_msgs::msg::CallbackGroupInfo> received_messages_;
};

class AgnocastOnlyCallbackIsolatedExecutorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    agnocast::init(0, nullptr);
  }
  void TearDown() override
  {
    rclcpp::shutdown();
    agnocast::shutdown();
  }
};

TEST_F(AgnocastOnlyCallbackIsolatedExecutorTest, test_spin_publishes_callback_group_info)
{
  // Arrange
  auto receiver_node = std::make_shared<AgnocastOnlyCIEInfoReceiverNode>();
  rclcpp::executors::SingleThreadedExecutor receiver_executor;
  receiver_executor.add_node(receiver_node);
  std::thread receiver_thread([&receiver_executor]() { receiver_executor.spin(); });

  auto test_node = std::make_shared<AgnocastOnlyDummyNode>();
  auto callback_isolated_executor =
    std::make_shared<agnocast::AgnocastOnlyCallbackIsolatedExecutor>();
  callback_isolated_executor->add_node(test_node);

  // Act
  std::thread callback_isolated_thread(
    [&callback_isolated_executor]() { callback_isolated_executor->spin(); });

  const std::string test_node_name = test_node->get_fully_qualified_name();
  auto start_time = std::chrono::steady_clock::now();
  constexpr auto timeout = std::chrono::seconds(10);
  while (receiver_node->get_received_messages_for_node(test_node_name).size() < 3u) {
    ASSERT_LT(std::chrono::steady_clock::now() - start_time, timeout)
      << "Timed out waiting for 3 callback group info messages";
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  callback_isolated_executor->cancel();
  if (callback_isolated_thread.joinable()) {
    callback_isolated_thread.join();
  }
  receiver_executor.cancel();
  if (receiver_thread.joinable()) {
    receiver_thread.join();
  }

  // Assert: only count messages from the test node, excluding bridge node messages
  ASSERT_EQ(
    receiver_node->get_received_messages_for_node(test_node_name).size(),
    3u);  // 1 default + 2 created
}

// Regression test: calling cancel() through a base-class pointer must dispatch to
// AgnocastOnlyCallbackIsolatedExecutor::cancel(), not AgnocastOnlyExecutor::cancel().
// Without virtual, the base cancel() only writes to shutdown_event_fd_ which the CIE's
// condition-variable-based spin loop doesn't monitor, causing spin() to hang.
TEST_F(AgnocastOnlyCallbackIsolatedExecutorTest, cancel_via_base_class_pointer_unblocks_spin)
{
  // Arrange
  auto cie = std::make_shared<agnocast::AgnocastOnlyCallbackIsolatedExecutor>();
  std::shared_ptr<agnocast::AgnocastOnlyExecutor> base_ptr = cie;

  auto test_node = std::make_shared<AgnocastOnlyDummyNode>();
  cie->add_node(test_node);

  std::atomic_bool spin_exited{false};
  std::thread spin_thread([&cie, &spin_exited]() {
    cie->spin();
    spin_exited = true;
  });

  // Wait for spin() to start and enter the monitoring loop
  auto start_time = std::chrono::steady_clock::now();
  constexpr auto timeout = std::chrono::seconds(10);
  while (!spin_exited) {
    ASSERT_LT(std::chrono::steady_clock::now() - start_time, timeout)
      << "Timed out waiting for spin() to start";
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    // Act: cancel through the base-class pointer
    base_ptr->cancel();
  }

  if (spin_thread.joinable()) {
    spin_thread.join();
  }

  // Assert
  EXPECT_TRUE(spin_exited) << "spin() did not unblock after cancel() via base class pointer";
}

namespace
{

// The callback groups that AgnocastOnlyCallbackIsolatedExecutor reported it could not make a child
// thread for, by the id in the log. Each group is reported on its first failure, so every group
// without a thread is named; a single report for the whole process would name only one.
std::mutex spawn_failure_mutex;
std::set<std::string> spawn_failure_groups;

size_t spawn_failure_group_num()
{
  std::lock_guard<std::mutex> lock(spawn_failure_mutex);
  return spawn_failure_groups.size();
}

void spawn_failure_log_handler(
  const rcutils_log_location_t * /*location*/, int /*severity*/, const char * /*name*/,
  rcutils_time_point_value_t /*timestamp*/, const char * format, va_list * args)
{
  char buf[1024];
  va_list args_copy;
  va_copy(args_copy, *args);
  vsnprintf(buf, sizeof(buf), format, args_copy);
  va_end(args_copy);
  constexpr const char * prefix = "Could not start a child thread for callback group ";
  const char * found = std::strstr(buf, prefix);
  if (found == nullptr) {
    return;
  }
  const std::string rest{found + std::strlen(prefix)};
  std::lock_guard<std::mutex> lock(spawn_failure_mutex);
  spawn_failure_groups.insert(rest.substr(0, rest.find(": ")));
}

}  // namespace

// Regression test: a child thread that cannot be made must not end spin(). The group is left
// without a child and spawned again once threads can be made.
TEST_F(
  AgnocastOnlyCallbackIsolatedExecutorTest, spawns_a_child_again_after_a_thread_could_not_be_made)
{
  if (geteuid() == 0) {
    GTEST_SKIP() << "RLIMIT_NPROC does not limit root";
  }
  auto cie = std::make_shared<agnocast::AgnocastOnlyCallbackIsolatedExecutor>();
  auto node = std::make_shared<agnocast::Node>("spawn_retry_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic_bool fired{false};
  auto timer =
    node->create_wall_timer(std::chrono::milliseconds(10), [&]() { fired = true; }, group);
  cie->add_node(node);

  // The logs of the failed spawns show that a spawn was tried while threads were limited, and
  // that each group without a thread is named: the node's default group and `group`.
  {
    std::lock_guard<std::mutex> lock(spawn_failure_mutex);
    spawn_failure_groups.clear();
  }
  const auto previous_handler = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(spawn_failure_log_handler);

  // The thread that spins is made before threads are limited.
  std::promise<void> start;
  std::thread spin_thread([&cie, started = start.get_future()]() {
    started.wait();
    cie->spin();
  });

  // Act: no thread can be made while RLIMIT_NPROC is below the threads this user already runs.
  // The results are kept and asserted only after the limit is restored and spin_thread is joined,
  // so that a failure neither leaves the limit lowered nor ends the binary with a joinable thread.
  rlimit original{};
  const bool got_limit = getrlimit(RLIMIT_NPROC, &original) == 0;
  bool limited = false;
  if (got_limit) {
    rlimit lowered = original;
    lowered.rlim_cur = 1;
    limited = setrlimit(RLIMIT_NPROC, &lowered) == 0;
  }
  start.set_value();
  const auto log_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (limited && spawn_failure_group_num() < 2 &&
         std::chrono::steady_clock::now() < log_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const size_t logged_groups = spawn_failure_group_num();
  const bool fired_while_limited = fired;
  const bool restored = !limited || setrlimit(RLIMIT_NPROC, &original) == 0;

  const auto fire_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (limited && restored && !fired && std::chrono::steady_clock::now() < fire_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const bool fired_after_restore = fired;

  cie->cancel();
  spin_thread.join();
  rcutils_logging_set_output_handler(previous_handler);

  // Assert
  ASSERT_TRUE(got_limit);
  ASSERT_TRUE(limited);
  ASSERT_TRUE(restored) << "RLIMIT_NPROC could not be restored";
  EXPECT_GE(logged_groups, 2U) << "Each group without a child thread must be reported; "
                                  "reported: "
                               << logged_groups;
  EXPECT_FALSE(fired_while_limited) << "The child thread must not have been made";
  EXPECT_TRUE(fired_after_restore) << "The group must be spawned again once threads can be made";
}
