#include "agnocast/agnocast_callback_isolated_executor.hpp"
#include "agnocast/agnocast_multi_threaded_executor.hpp"
#include "agnocast/agnocast_single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <memory>

using namespace std::chrono_literals;

namespace
{

// On timeout, shuts the context down so that spin() returns and the test fails instead of hanging.
bool spin_returns_within(std::future<void> & spin, std::chrono::milliseconds timeout)
{
  if (spin.wait_for(timeout) == std::future_status::ready) {
    return true;
  }
  rclcpp::shutdown();
  return false;
}

}  // namespace

template <typename ExecutorT>
class AgnocastExecutorCancelTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

using AgnocastExecutorTypes = ::testing::Types<
  agnocast::SingleThreadedAgnocastExecutor, agnocast::MultiThreadedAgnocastExecutor,
  agnocast::CallbackIsolatedAgnocastExecutor>;
TYPED_TEST_SUITE(AgnocastExecutorCancelTest, AgnocastExecutorTypes);

TYPED_TEST(AgnocastExecutorCancelTest, CancelBeforeSpinStopsOnlyTheNextSpin)
{
  auto executor = std::make_shared<TypeParam>();
  auto start_spin = [executor]() {
    return std::async(std::launch::async, [executor]() { executor->spin(); });
  };

  executor->cancel();
  auto first_spin = start_spin();
  ASSERT_TRUE(spin_returns_within(first_spin, 2s)) << "spin() ignored a cancel() that preceded it";

  auto second_spin = start_spin();
  EXPECT_EQ(second_spin.wait_for(200ms), std::future_status::timeout)
    << "spin() returned without a new cancel()";
  executor->cancel();
  ASSERT_TRUE(spin_returns_within(second_spin, 2s)) << "spin() ignored cancel()";
}
