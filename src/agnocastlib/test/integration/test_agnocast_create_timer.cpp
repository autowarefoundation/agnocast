#include "agnocast/node/agnocast_context.hpp"
#include "agnocast/node/agnocast_node.hpp"
#include "agnocast/node/agnocast_only_single_threaded_executor.hpp"

#include <gtest/gtest.h>
#include <rcl/time.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

using namespace std::chrono_literals;

// Timers created by create_timer(), seen from the user: which callbacks a spinning executor runs,
// and how often, as the wall clock or the ROS time of the node's clock moves.
class CreateTimerTest : public ::testing::Test
{
protected:
  // Longer than any period in the tests, to check that a timer does not fire.
  static constexpr auto NO_FIRE_WAIT = 300ms;

  void SetUp() override
  {
    reset_context();
    agnocast::init(0, nullptr);
    node_ = std::make_shared<agnocast::Node>("test_create_timer");
    executor_ = std::make_shared<agnocast::AgnocastOnlySingleThreadedExecutor>();
    executor_->add_node(node_);
  }

  void TearDown() override
  {
    executor_.reset();
    node_.reset();
    agnocast::shutdown();
    reset_context();
  }

  // Spins the executor in a thread until stop() or the end of the scope. Declare it after the
  // timers and the variables their callbacks use, so that it stops before they are destroyed, also
  // when an ASSERT fails.
  class Spinner
  {
  public:
    explicit Spinner(agnocast::AgnocastOnlySingleThreadedExecutor & executor)
    : executor_(executor), thread_([&executor]() { executor.spin(); })
    {
    }
    ~Spinner() { stop(); }
    Spinner(const Spinner &) = delete;
    Spinner & operator=(const Spinner &) = delete;
    Spinner(Spinner &&) = delete;
    Spinner & operator=(Spinner &&) = delete;

    void stop()
    {
      if (thread_.joinable()) {
        executor_.cancel();
        thread_.join();
      }
    }

  private:
    agnocast::AgnocastOnlySingleThreadedExecutor & executor_;
    std::thread thread_;
  };

  static bool wait_until(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!condition()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
      std::this_thread::sleep_for(5ms);
    }
    return true;
  }

  void enable_ros_time()
  {
    auto clock = node_->get_clock();
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
  }

  void set_ros_time(const std::chrono::nanoseconds time)
  {
    auto clock = node_->get_clock();
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), time.count()), RCL_RET_OK);
  }

  std::shared_ptr<agnocast::Node> node_;
  std::shared_ptr<agnocast::AgnocastOnlySingleThreadedExecutor> executor_;

private:
  static void reset_context()
  {
    std::lock_guard<std::mutex> lock(agnocast::g_context_mtx);
    agnocast::g_context = agnocast::Context{};
  }
};

TEST_F(CreateTimerTest, wall_clock_fires_each_timer_at_its_own_period)
{
  std::atomic<int> count_50ms{0};
  std::atomic<int> count_100ms{0};
  std::atomic<int> count_150ms{0};
  auto timer_50ms = node_->create_timer(50ms, [&count_50ms]() { count_50ms++; });
  auto timer_100ms = node_->create_timer(100ms, [&count_100ms]() { count_100ms++; });
  auto timer_150ms = node_->create_timer(150ms, [&count_150ms]() { count_150ms++; });

  Spinner spinner(*executor_);
  EXPECT_TRUE(wait_until([&]() { return count_50ms > 0 && count_100ms > 0 && count_150ms > 0; }));
  spinner.stop();

  EXPECT_GE(count_50ms, count_100ms);
  EXPECT_GE(count_100ms, count_150ms);
}

TEST_F(CreateTimerTest, zero_period_timer_fires_repeatedly)
{
  std::atomic<int> count{0};
  auto timer = node_->create_timer(0ms, [&count]() { count++; });

  Spinner spinner(*executor_);

  EXPECT_TRUE(wait_until([&]() { return count >= 10; }));
}

TEST_F(CreateTimerTest, ros_time_takes_over_from_wall_clock_when_enabled)
{
  std::atomic<int> count{0};
  auto timer = node_->create_timer(100ms, [&count]() { count++; });
  Spinner spinner(*executor_);
  ASSERT_TRUE(wait_until([&]() { return count > 0; }));

  enable_ros_time();
  // Let a callback that the wall clock has already started finish.
  std::this_thread::sleep_for(50ms);
  const int count_at_enable = count;
  std::this_thread::sleep_for(NO_FIRE_WAIT);
  ASSERT_EQ(count, count_at_enable) << "The wall clock still drives the timer";

  // From the timer's view this is a jump back from the current wall time, so it only restarts the
  // period at 1 s.
  set_ros_time(1s);
  set_ros_time(1200ms);
  EXPECT_TRUE(wait_until([&]() { return count > count_at_enable; }));
}

TEST_F(CreateTimerTest, ros_time_fires_each_timer_at_its_own_period)
{
  enable_ros_time();
  set_ros_time(1s);

  std::atomic<int> count_100ms{0};
  std::atomic<int> count_200ms{0};
  std::atomic<int> count_300ms{0};
  auto timer_100ms = node_->create_timer(100ms, [&count_100ms]() { count_100ms++; });
  auto timer_200ms = node_->create_timer(200ms, [&count_200ms]() { count_200ms++; });
  auto timer_300ms = node_->create_timer(300ms, [&count_300ms]() { count_300ms++; });
  Spinner spinner(*executor_);

  std::this_thread::sleep_for(NO_FIRE_WAIT);
  ASSERT_EQ(count_100ms, 0) << "The wall clock drives a timer created in ROS time";

  set_ros_time(1150ms);
  EXPECT_TRUE(wait_until([&]() { return count_100ms >= 1; }));
  EXPECT_EQ(count_100ms, 1);
  EXPECT_EQ(count_200ms, 0);
  EXPECT_EQ(count_300ms, 0);

  set_ros_time(1250ms);
  EXPECT_TRUE(wait_until([&]() { return count_100ms >= 2 && count_200ms >= 1; }));
  EXPECT_EQ(count_100ms, 2);
  EXPECT_EQ(count_200ms, 1);
  EXPECT_EQ(count_300ms, 0);

  set_ros_time(1350ms);
  EXPECT_TRUE(wait_until([&]() { return count_100ms >= 3 && count_300ms >= 1; }));
  EXPECT_EQ(count_100ms, 3);
  EXPECT_EQ(count_200ms, 1);
  EXPECT_EQ(count_300ms, 1);
}

TEST_F(CreateTimerTest, backward_ros_time_jump_restarts_the_period_without_firing)
{
  enable_ros_time();
  set_ros_time(1s);
  std::atomic<int> count{0};
  auto timer = node_->create_timer(100ms, [&count]() { count++; });
  Spinner spinner(*executor_);
  set_ros_time(1200ms);
  ASSERT_TRUE(wait_until([&]() { return count == 1; }));

  set_ros_time(200ms);
  std::this_thread::sleep_for(NO_FIRE_WAIT);
  ASSERT_EQ(count, 1) << "The backward jump fired the timer";

  set_ros_time(400ms);
  EXPECT_TRUE(wait_until([&]() { return count == 2; }));
}

TEST_F(CreateTimerTest, large_forward_ros_time_jump_does_not_fire_once_per_skipped_period)
{
  enable_ros_time();
  set_ros_time(1s);
  std::atomic<int> count{0};
  auto timer = node_->create_timer(100ms, [&count]() { count++; });
  Spinner spinner(*executor_);

  // Skips 10 periods.
  set_ros_time(2s);
  EXPECT_TRUE(wait_until([&]() { return count > 0; }));
  std::this_thread::sleep_for(NO_FIRE_WAIT);

  EXPECT_EQ(count, 1);
}
