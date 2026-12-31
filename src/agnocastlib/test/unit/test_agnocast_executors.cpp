#include "agnocast/agnocast.hpp"
#include "agnocast/agnocast_callback_isolated_executor.hpp"
#include "agnocast/agnocast_utils.hpp"
#include "agnocast/cie_client_utils.hpp"
#include "agnocast/node/agnocast_node.hpp"
#include "agnocast_cie_thread_configurator/cie_thread_configurator.hpp"

#include <gtest/gtest.h>
#include <rcutils/logging.h>
#include <sys/resource.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <future>
#include <mutex>
#include <set>
#include <string>
#include <thread>

using namespace std::chrono_literals;

class CallbackIsolatedAgnocastExecutorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    executor =
      std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>(rclcpp::ExecutorOptions());
  }

  void TearDown() override { rclcpp::shutdown(); }

  // A deadline bounds a failing test, not the production shutdown protocol.
  bool wait_for_registration(
    const rclcpp::CallbackGroup::SharedPtr & group, const std::future<void> & finished)
  {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!group->get_associated_with_executor_atomic().load()) {
      if (
        finished.wait_for(0ms) == std::future_status::ready ||
        std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
      std::this_thread::yield();
    }
    return true;
  }

  std::shared_ptr<agnocast::CallbackIsolatedAgnocastExecutor> executor;
};

TEST_F(CallbackIsolatedAgnocastExecutorTest, add_remove_callback_group)
{
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  executor->add_callback_group(group, node->get_node_base_interface());

  auto groups = executor->get_manually_added_callback_groups();
  EXPECT_EQ(groups.size(), 1);
  EXPECT_TRUE(groups[0].lock() == group);

  executor->remove_callback_group(group);
  groups = executor->get_manually_added_callback_groups();
  EXPECT_EQ(groups.size(), 0);
}

TEST_F(CallbackIsolatedAgnocastExecutorTest, add_remove_node)
{
  auto node = std::make_shared<rclcpp::Node>("test_node");

  executor->add_node(node->get_node_base_interface());

  auto nodes = executor->get_automatically_added_callback_groups_from_nodes();
  EXPECT_EQ(nodes.size(), 1);

  executor->remove_node(node->get_node_base_interface());
  nodes = executor->get_automatically_added_callback_groups_from_nodes();
  EXPECT_EQ(nodes.size(), 0);
}

TEST_F(CallbackIsolatedAgnocastExecutorTest, get_all_callback_groups)
{
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto node2 = std::make_shared<rclcpp::Node>("test_node2");

  executor->add_callback_group(group, node->get_node_base_interface());
  executor->add_node(node2);

  auto groups = executor->get_all_callback_groups();
  EXPECT_EQ(groups.size(), 2);

  executor->remove_callback_group(group);
  groups = executor->get_all_callback_groups();
  EXPECT_EQ(groups.size(), 1);

  executor->remove_node(node2);
  groups = executor->get_all_callback_groups();
  EXPECT_EQ(groups.size(), 0);
}

// Verify that agnocast::Node's get_notify_guard_condition() does not throw
// when created with a valid context (i.e., after rclcpp::init()).
// This is required because rclcpp::Executor::add_node() calls
// get_notify_guard_condition() in add_callback_group_to_map() to register
// the node's guard condition in the executor's wait set.
// agnocast::Node uses its own epoll-based dispatch and does not need this
// guard condition, but it must be available for executor compatibility.
TEST_F(CallbackIsolatedAgnocastExecutorTest, agnocast_node_add_to_executor)
{
  rclcpp::NodeOptions options;
  options.start_parameter_services(false);
  auto node = std::make_shared<agnocast::Node>("test_agnocast_node", options);
  auto node_base = node->get_node_base_interface();

#if !RCLCPP_VERSION_GTE(29, 6, 1)
  EXPECT_NO_THROW(node_base->get_notify_guard_condition());
#endif
  EXPECT_NO_THROW(executor->add_node(node_base));

  auto groups = executor->get_automatically_added_callback_groups_from_nodes();
  EXPECT_EQ(groups.size(), 1);

  executor->remove_node(node_base);
  groups = executor->get_automatically_added_callback_groups_from_nodes();
  EXPECT_EQ(groups.size(), 0);
}

TEST_F(CallbackIsolatedAgnocastExecutorTest, cancel)
{
  // Arrange
  auto node = std::make_shared<rclcpp::Node>("test_node");
  bool timer_called = false;
  auto timer = node->create_wall_timer(
    std::chrono::milliseconds(10), [&timer_called]() { timer_called = true; });
  executor->add_node(node);
  bool spin_finished = false;
  std::thread spin_thread([this, &spin_finished]() {
    executor->spin();
    spin_finished = true;
  });
  while (!timer_called) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  // Act
  EXPECT_NO_THROW(executor->cancel());
  if (spin_thread.joinable()) {
    spin_thread.join();
  }

  // Assert
  EXPECT_TRUE(spin_finished) << "Spin should have finished after cancel";
}

// Stress the narrow interval between child registration and entry into spin() through the
// public CIE cleanup paths.
TEST_F(CallbackIsolatedAgnocastExecutorTest, CancelImmediatelyAfterChildRegistration)
{
  for (int iteration = 0; iteration < 32; ++iteration) {
    SCOPED_TRACE(iteration);
    auto node = std::make_shared<rclcpp::Node>("cie_cancel_startup_test");
    auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor =
      std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>(rclcpp::ExecutorOptions{}, 1, 1);
    executor->add_callback_group(group, node->get_node_base_interface());

    std::packaged_task<void()> spin([executor = executor]() { executor->spin(); });
    auto finished = spin.get_future();
    std::thread worker(std::move(spin));

    const bool registered = wait_for_registration(group, finished);
    executor->cancel();
    const auto result = finished.wait_for(2s);
    if (result != std::future_status::ready) {
      rclcpp::shutdown();
    }
    worker.join();
    ASSERT_TRUE(registered);
    ASSERT_EQ(result, std::future_status::ready);
    EXPECT_NO_THROW(finished.get());
  }
}

TEST_F(CallbackIsolatedAgnocastExecutorTest, RemoveCallbackGroupImmediatelyAfterChildRegistration)
{
  for (int iteration = 0; iteration < 32; ++iteration) {
    SCOPED_TRACE(iteration);
    auto node = std::make_shared<rclcpp::Node>("cie_remove_startup_test");
    auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    executor =
      std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>(rclcpp::ExecutorOptions{}, 1, 1);
    executor->add_callback_group(group, node->get_node_base_interface());

    std::packaged_task<void()> spin([executor = executor]() { executor->spin(); });
    auto finished = spin.get_future();
    std::thread worker(std::move(spin));
    const bool registered = wait_for_registration(group, finished);

    auto removed = std::async(std::launch::async, [executor = executor, group]() {
      executor->remove_callback_group(group);
    });
    const auto result = removed.wait_for(2s);
    executor->cancel();
    if (result != std::future_status::ready || finished.wait_for(2s) != std::future_status::ready) {
      rclcpp::shutdown();
    }
    worker.join();
    removed.wait();
    ASSERT_TRUE(registered);
    ASSERT_EQ(result, std::future_status::ready);
    EXPECT_NO_THROW(removed.get());
    EXPECT_NO_THROW(finished.get());
  }
}

// Regression test: stop_callback_group() must (1) cancel the correct child executor,
// (2) wait for an in-flight callback to finish, and (3) prevent further callbacks for that group.
TEST_F(CallbackIsolatedAgnocastExecutorTest, stop_callback_group_waits_and_stops)
{
  // Arrange: two callback groups, each with a timer.
  auto node = std::make_shared<rclcpp::Node>("test_node");

  auto group_a = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto group_b = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  std::atomic_bool callback_a_started{false};
  std::atomic_bool callback_a_finished{false};
  std::atomic_int callback_a_count{0};
  auto timer_a = node->create_wall_timer(
    std::chrono::milliseconds(10),
    [&]() {
      callback_a_started = true;
      // Hold the callback long enough for the main thread to call stop_callback_group()
      // while this callback is still in-flight.
      std::this_thread::sleep_for(std::chrono::milliseconds(300));
      callback_a_count++;
      callback_a_finished = true;
    },
    group_a);

  std::atomic_int callback_b_count{0};
  auto timer_b =
    node->create_wall_timer(std::chrono::milliseconds(10), [&]() { callback_b_count++; }, group_b);

  executor->add_node(node);

  std::thread spin_thread([this]() { executor->spin(); });

  // Wait for group_a's callback to start (it will sleep for 300ms inside).
  {
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!callback_a_started) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline)
        << "Timed out waiting for callback_a to start";
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  // Act: stop group_a while its callback is in-flight.
  // This must block until the callback finishes.
  EXPECT_FALSE(callback_a_finished) << "Callback should still be running when stop is called";
  executor->stop_callback_group(group_a);

  // Assert (2): callback completed before stop_callback_group() returned.
  EXPECT_TRUE(callback_a_finished) << "stop_callback_group() must wait for in-flight callback";

  // Assert (3): no further callbacks for group_a after stop.
  int count_after_stop = callback_a_count.load();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(callback_a_count.load(), count_after_stop)
    << "No further callbacks should run for the stopped group";

  // Assert (1): group_b is unaffected and still running.
  int count_b_before = callback_b_count.load();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_GT(callback_b_count.load(), count_b_before) << "Other callback groups must keep running";

  // Cleanup
  executor->cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
}

// remove_callback_group() during spin() must wait for an in-flight callback and prevent further
// ones, and the group must run again once it is added back.
TEST_F(CallbackIsolatedAgnocastExecutorTest, remove_callback_group_stops_child_and_allows_re_adding)
{
  // Arrange
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);

  std::atomic_int started_count{0};
  std::atomic_int finished_count{0};
  auto timer = node->create_wall_timer(
    10ms,
    [&]() {
      started_count++;
      std::this_thread::sleep_for(100ms);
      finished_count++;
    },
    group);

  const auto wait_for_callback_after = [&started_count](const int count) {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (started_count <= count && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(1ms);
    }
    return started_count > count;
  };

  executor->add_callback_group(group, node->get_node_base_interface());
  std::thread spin_thread([this]() { executor->spin(); });
  EXPECT_TRUE(wait_for_callback_after(0)) << "The added group must run";

  // Act
  executor->remove_callback_group(group);

  // Assert
  const int count_after_remove = started_count;
  EXPECT_EQ(finished_count, count_after_remove) << "Must wait for the in-flight callback";
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(started_count, count_after_remove) << "No callback may run for the removed group";

  executor->add_callback_group(group, node->get_node_base_interface());
  EXPECT_TRUE(wait_for_callback_after(count_after_remove)) << "The group added back must run";

  // Cleanup
  executor->cancel();
  spin_thread.join();
}

// Removing a group from its own callback cannot wait for that callback, so it must not deadlock.
TEST_F(CallbackIsolatedAgnocastExecutorTest, remove_callback_group_from_its_own_callback)
{
  // Arrange
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);

  std::atomic_int count{0};
  std::atomic_bool removed{false};
  auto timer = node->create_wall_timer(
    10ms,
    [&]() {
      count++;
      executor->remove_callback_group(group);
      removed = true;
    },
    group);

  // Act
  executor->add_callback_group(group, node->get_node_base_interface());
  std::thread spin_thread([this]() { executor->spin(); });
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (!removed && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(1ms);
  }

  // Assert
  EXPECT_TRUE(removed);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(count, 1) << "No callback may run for the removed group";

  // Cleanup
  executor->cancel();
  spin_thread.join();
}

// remove_node() during spin() must stop every group added with the node, wait for their in-flight
// callbacks and keep the node's manually added groups running. The node must run again once it is
// added back.
TEST_F(CallbackIsolatedAgnocastExecutorTest, remove_node_stops_children_and_allows_re_adding)
{
  // Arrange
  struct Counts
  {
    std::atomic_int started{0};
    std::atomic_int finished{0};
  };
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group_a = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto group_b = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto manual_group =
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);

  Counts a;
  Counts b;
  Counts manual;
  const auto create_timer = [&node](
                              Counts & counts, const rclcpp::CallbackGroup::SharedPtr & group) {
    return node->create_wall_timer(
      10ms,
      [&counts]() {
        counts.started++;
        std::this_thread::sleep_for(50ms);
        counts.finished++;
      },
      group);
  };
  auto timer_a = create_timer(a, group_a);
  auto timer_b = create_timer(b, group_b);
  auto manual_timer = create_timer(manual, manual_group);

  const auto wait_for_callback_after = [](const Counts & counts, const int count) {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (counts.started <= count && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(1ms);
    }
    return counts.started > count;
  };

  executor->add_node(node);
  executor->add_callback_group(manual_group, node->get_node_base_interface());
  std::thread spin_thread([this]() { executor->spin(); });
  EXPECT_TRUE(wait_for_callback_after(a, 0));
  EXPECT_TRUE(wait_for_callback_after(b, 0));
  EXPECT_TRUE(wait_for_callback_after(manual, 0));

  // Act
  executor->remove_node(node);

  // Assert
  const int a_after_remove = a.started;
  const int b_after_remove = b.started;
  EXPECT_EQ(a.finished, a_after_remove) << "Must wait for the in-flight callback";
  EXPECT_EQ(b.finished, b_after_remove) << "Must wait for the in-flight callback";
  EXPECT_TRUE(wait_for_callback_after(manual, manual.started + 2))
    << "The manually added group must keep running";
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(a.started, a_after_remove) << "No callback may run for the removed node";
  EXPECT_EQ(b.started, b_after_remove) << "No callback may run for the removed node";

  executor->add_node(node);
  EXPECT_TRUE(wait_for_callback_after(a, a_after_remove)) << "The node added back must run";
  EXPECT_TRUE(wait_for_callback_after(b, b_after_remove)) << "The node added back must run";

  // Cleanup
  executor->cancel();
  spin_thread.join();
}

// Regression test: stop_callback_group() must not deadlock with spin() shutdown.
// spin()'s shutdown path also acquires child_resources_mutex_ to cancel and join child threads.
// If stop_callback_group() and spin() shutdown race, they must not deadlock.
TEST_F(CallbackIsolatedAgnocastExecutorTest, stop_callback_group_does_not_deadlock_with_cancel)
{
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  std::atomic_bool callback_started{false};
  auto timer = node->create_wall_timer(
    std::chrono::milliseconds(10),
    [&]() {
      callback_started = true;
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    },
    group);

  executor->add_node(node);

  std::atomic_bool spin_finished{false};
  std::thread spin_thread([this, &spin_finished]() {
    executor->spin();
    spin_finished = true;
  });

  {
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!callback_started) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline)
        << "Timed out waiting for callback to start";
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  // Race: stop_callback_group and cancel at the same time.
  std::thread stop_thread([this, &group]() { executor->stop_callback_group(group); });
  executor->cancel();

  auto start = std::chrono::steady_clock::now();
  constexpr auto timeout = std::chrono::seconds(10);
  while (!spin_finished) {
    ASSERT_LT(std::chrono::steady_clock::now() - start, timeout)
      << "Deadlock detected: spin() did not exit";
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  if (stop_thread.joinable()) {
    stop_thread.join();
  }
  if (spin_thread.joinable()) {
    spin_thread.join();
  }

  EXPECT_TRUE(spin_finished);
}

// Regression test: cancel() called from within a child thread's callback must not deadlock.
// cancel() acquires child_resources_mutex_, so spin()'s shutdown path must not hold
// that mutex while joining child threads.
//
// Deadlock sequence if child_resources_mutex_ is held during thread join:
//   1. Timer callback fires in a child thread, starts a long sleep
//   2. External cancel() sets spinning=false, causing spin()'s monitoring loop to exit
//   3. spin()'s shutdown acquires child_resources_mutex_ and tries to join child threads
//   4. Timer callback wakes from sleep, calls cancel(), blocks on child_resources_mutex_
//   5. Child thread can't exit → spin() can't join → deadlock
TEST_F(CallbackIsolatedAgnocastExecutorTest, cancel_from_child_callback_does_not_deadlock)
{
  // Arrange
  auto node = std::make_shared<rclcpp::Node>("test_node");
  std::atomic_bool callback_started{false};
  auto timer = node->create_wall_timer(std::chrono::milliseconds(10), [&]() {
    callback_started = true;
    // Keep this callback alive while external cancel triggers spin()'s shutdown path.
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    // Call cancel() on the parent executor. If child_resources_mutex_ is held during
    // thread join in spin()'s shutdown, this blocks and causes a deadlock.
    executor->cancel();
  });
  executor->add_node(node);

  std::atomic_bool spin_finished{false};
  std::thread spin_thread([this, &spin_finished]() {
    executor->spin();
    spin_finished = true;
  });

  // Wait for the child callback to start executing.
  while (!callback_started) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  // Act: cancel externally while the child callback is still sleeping.
  executor->cancel();

  // Assert: spin() must exit within the timeout. A deadlock would hang forever.
  auto start = std::chrono::steady_clock::now();
  constexpr auto timeout = std::chrono::seconds(10);
  while (!spin_finished) {
    ASSERT_LT(std::chrono::steady_clock::now() - start, timeout)
      << "Deadlock detected: spin() did not exit after cancel() from child callback";
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  if (spin_thread.joinable()) {
    spin_thread.join();
  }

  EXPECT_TRUE(spin_finished);
}

// Regression test: a stop_callback_group() that comes while spin() is shutting down must still wait
// for the group's in-flight callback and for its child executor to be gone. spin() moves its
// children out of the child lists before joining them, so the stop used to find no child and return
// while the callback was still running.
TEST_F(CallbackIsolatedAgnocastExecutorTest, stop_callback_group_waits_for_a_child_spin_is_stopping)
{
  executor =
    std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>(rclcpp::ExecutorOptions{}, 1, 1);
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // The callback runs until the test releases it, or for 10 s at most.
  std::atomic_bool callback_started{false};
  std::atomic_bool release_callback{false};
  auto timer = node->create_wall_timer(
    std::chrono::milliseconds(10),
    [&]() {
      if (callback_started.exchange(true)) {
        return;
      }
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (!release_callback && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
      }
    },
    group);
  executor->add_node(node);

  std::thread spin_thread([this]() { executor->spin(); });
  // Whatever fails below, the callback is released and spin() is cancelled and joined.
  struct Cleanup
  {
    std::function<void()> run;
    ~Cleanup() { run(); }
  } cleanup{[&]() {
    release_callback = true;
    executor->cancel();
    spin_thread.join();
  }};

  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!callback_started) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline)
        << "Timed out waiting for the callback to start";
      std::this_thread::sleep_for(5ms);
    }
  }

  // Act: let spin() leave its monitoring loop (polling every 1 ms) and take the children out, then
  // stop the group while spin() is still joining its child. If the stop comes before spin() has
  // taken the child out, it stops the child itself instead, and the assertions below still hold:
  // the contract checked is that stop_callback_group() returns only after the in-flight callback.
  executor->cancel();
  std::this_thread::sleep_for(100ms);
  auto stopped = std::async(
    std::launch::async, [executor = executor, group]() { executor->stop_callback_group(group); });

  // Assert
  EXPECT_EQ(stopped.wait_for(200ms), std::future_status::timeout)
    << "stop_callback_group() must wait for the in-flight callback";
  release_callback = true;
  ASSERT_EQ(stopped.wait_for(10s), std::future_status::ready)
    << "stop_callback_group() must return once the callback has finished";
  EXPECT_FALSE(group->get_associated_with_executor_atomic().load())
    << "The child executor must be gone once stop_callback_group() returns";
}

namespace
{

// The thread id of the child running group, as the child announces it on the CIE topic; -1 if none
// comes within 5 s.
int64_t child_thread_id(
  const rclcpp::CallbackGroup::SharedPtr & group, const rclcpp::Node::SharedPtr & node)
{
  const std::string group_id = agnocast::create_callback_group_id(group, node, {});
  auto listener = std::make_shared<rclcpp::Node>("child_thread_id_listener");
  std::atomic<int64_t> thread_id{-1};
  auto subscription =
    listener->create_subscription<agnocast_cie_config_msgs::msg::CallbackGroupInfo>(
      agnocast_cie_thread_configurator::k_callback_group_info_topic,
      rclcpp::QoS(1000).keep_all().reliable().transient_local(),
      [&](const agnocast_cie_config_msgs::msg::CallbackGroupInfo & info) {
        if (info.callback_group_id == group_id) {
          thread_id = info.thread_id;
        }
      });
  rclcpp::executors::SingleThreadedExecutor listener_executor;
  listener_executor.add_node(listener);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (thread_id < 0 && std::chrono::steady_clock::now() < deadline) {
    listener_executor.spin_some(10ms);
  }
  return thread_id;
}

// The times the thread has gone to sleep by itself, as in a wait; -1 if it cannot be read.
int64_t voluntary_context_switches(int64_t thread_id)
{
  std::ifstream status("/proc/self/task/" + std::to_string(thread_id) + "/status");
  const std::string key = "voluntary_ctxt_switches:";
  std::string line;
  while (std::getline(status, line)) {
    if (line.rfind(key, 0) == 0) {
      return std::stoll(line.substr(key.size()));
    }
  }
  return -1;
}

}  // namespace

// In the bridge, an Agnocast child waits without a timeout while its group has no ROS 2 entity, so
// only its wake eventfd brings it back. These tests give the group an Agnocast timer that never
// fires during the test, so the child has nothing else to wake it.
class BridgeIdleChildTest : public CallbackIsolatedAgnocastExecutorTest
{
protected:
  void SetUp() override
  {
    CallbackIsolatedAgnocastExecutorTest::SetUp();
    agnocast::is_bridge_process = true;
  }

  void TearDown() override
  {
    agnocast::is_bridge_process = false;
    CallbackIsolatedAgnocastExecutorTest::TearDown();
  }
};

// An idle child must not wake by itself, unlike a child that waits for next_exec_timeout_ms, and an
// Agnocast entity added to the group while it waits must be picked up: the update request wakes it.
TEST_F(BridgeIdleChildTest, picks_up_an_agnocast_timer_added_while_idle)
{
  executor =
    std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>(rclcpp::ExecutorOptions{}, 50, 1);
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  auto idle_timer = agnocast::create_timer(
    node.get(), clock, rclcpp::Duration(std::chrono::hours(1)), []() {}, group);
  executor->add_node(node);

  // Declared before spin_thread, so that they outlive the child: a timer dropped while the child
  // takes its event ends the process, and the callback writes fired.
  std::atomic_bool fired{false};
  agnocast::TimerBase::SharedPtr timer;
  std::thread spin_thread([this]() { executor->spin(); });
  struct Cleanup
  {
    std::function<void()> run;
    ~Cleanup() { run(); }
  } cleanup{[&]() {
    executor->cancel();
    spin_thread.join();
  }};

  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!group->get_associated_with_executor_atomic().load()) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline)
        << "Timed out waiting for the child to start";
      std::this_thread::sleep_for(5ms);
    }
  }
  const int64_t child_tid = child_thread_id(group, node);
  ASSERT_GE(child_tid, 0) << "The child did not announce its thread";
  // Let the child reach its untimed wait.
  std::this_thread::sleep_for(100ms);

  // A child that waits 50 ms at a time sleeps about 6 times in 300 ms.
  const int64_t switches_before = voluntary_context_switches(child_tid);
  std::this_thread::sleep_for(300ms);
  const int64_t switches_after = voluntary_context_switches(child_tid);
  ASSERT_GE(switches_before, 0);
  EXPECT_LE(switches_after - switches_before, 1) << "The idle child woke by itself";

  // Act
  timer = agnocast::create_timer(
    node.get(), clock, rclcpp::Duration(std::chrono::milliseconds(10)),
    [&fired]() { fired = true; }, group);

  // Assert
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!fired && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_TRUE(fired) << "The idle child must wake up for a timer added to its group";
}

// stop_callback_group() and cancel() must wake an idle child instead of waiting for it forever.
TEST_F(BridgeIdleChildTest, stop_callback_group_wakes_an_idle_child)
{
  executor =
    std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>(rclcpp::ExecutorOptions{}, 50, 1);
  auto node = std::make_shared<rclcpp::Node>("test_node");
  // Added by hand and removed before the stop, so that the monitoring loop does not spawn a child
  // for it again once the stop has dropped the old one.
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  auto clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  auto idle_timer = agnocast::create_timer(
    node.get(), clock, rclcpp::Duration(std::chrono::hours(1)), []() {}, group);
  executor->add_callback_group(group, node->get_node_base_interface());

  std::thread spin_thread([this]() { executor->spin(); });
  struct Cleanup
  {
    std::function<void()> run;
    ~Cleanup() { run(); }
  } cleanup{[&]() {
    executor->cancel();
    if (spin_thread.joinable()) {
      spin_thread.join();
    }
  }};

  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!group->get_associated_with_executor_atomic().load()) {
      ASSERT_LT(std::chrono::steady_clock::now(), deadline)
        << "Timed out waiting for the child to start";
      std::this_thread::sleep_for(5ms);
    }
  }
  std::this_thread::sleep_for(100ms);

  // Act
  executor->remove_callback_group(group);
  auto stopped = std::async(
    std::launch::async, [executor = executor, group]() { executor->stop_callback_group(group); });

  // Assert
  const bool stopped_in_time = stopped.wait_for(5s) == std::future_status::ready;
  agnocast::TimerBase::SharedPtr waking_timer;
  if (!stopped_in_time) {
    // A new Agnocast entity of the group wakes the child, so that the stop returns and the test
    // fails here instead of hanging in the destructor of the future.
    waking_timer = agnocast::create_timer(
      node.get(), clock, rclcpp::Duration(std::chrono::hours(1)), []() {}, group);
    stopped.wait();
  }
  ASSERT_TRUE(stopped_in_time) << "stop_callback_group() must wake the idle child";
  EXPECT_FALSE(group->get_associated_with_executor_atomic().load());
}

namespace
{

// The callback groups that CallbackIsolatedAgnocastExecutor reported it could not make a child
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
TEST_F(CallbackIsolatedAgnocastExecutorTest, spawns_a_child_again_after_a_thread_could_not_be_made)
{
  if (geteuid() == 0) {
    GTEST_SKIP() << "RLIMIT_NPROC does not limit root";
  }
  executor =
    std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>(rclcpp::ExecutorOptions{}, 1, 1);
  auto node = std::make_shared<rclcpp::Node>("test_node");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic_bool fired{false};
  auto timer =
    node->create_wall_timer(std::chrono::milliseconds(10), [&]() { fired = true; }, group);
  executor->add_node(node);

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
  std::thread spin_thread([this, started = start.get_future()]() {
    started.wait();
    executor->spin();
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

  executor->cancel();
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
