#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include <gtest/gtest.h>
#include <rcutils/logging.h>

#include <cstdarg>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

constexpr const char * kLoggerName = "test_bridge_relay";

std::vector<std::string> g_warnings;

void log_capture_handler(
  const rcutils_log_location_t * /*location*/, int severity, const char * name,
  rcutils_time_point_value_t /*timestamp*/, const char * format, va_list * args)
{
  if (
    severity != RCUTILS_LOG_SEVERITY_WARN || name == nullptr || std::string(name) != kLoggerName) {
    return;
  }
  char buf[1024];
  va_list args_copy;
  va_copy(args_copy, *args);
  vsnprintf(buf, sizeof(buf), format, args_copy);
  va_end(args_copy);
  g_warnings.emplace_back(buf);
}

class DropOnExceptionTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    g_warnings.clear();
    ASSERT_EQ(rcutils_logging_initialize(), RCUTILS_RET_OK);
    previous_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(log_capture_handler);
  }

  void TearDown() override { rcutils_logging_set_output_handler(previous_); }

  rclcpp::SerializedMessage msg_;

private:
  rcutils_logging_output_handler_t previous_ = nullptr;
};

}  // namespace

TEST_F(DropOnExceptionTest, passes_messages_on_after_one_that_throws)
{
  int calls = 0;
  int passed = 0;
  const auto relay = agnocast::drop_on_exception(
    [&calls, &passed](const rclcpp::SerializedMessage &) {
      if (++calls == 1) {
        throw std::runtime_error("publish failed");
      }
      passed++;
    },
    rclcpp::get_logger(kLoggerName), "A2R bridge of '/foo'");

  EXPECT_NO_THROW(relay(msg_));
  EXPECT_NO_THROW(relay(msg_));

  EXPECT_EQ(calls, 2);
  EXPECT_EQ(passed, 1);
  ASSERT_EQ(g_warnings.size(), 1u);
  EXPECT_NE(g_warnings[0].find("A2R bridge of '/foo' dropped 1 messages"), std::string::npos);
  EXPECT_NE(g_warnings[0].find("publish failed"), std::string::npos);
}

TEST_F(DropOnExceptionTest, drops_a_message_that_throws_something_else_than_std_exception)
{
  const auto relay = agnocast::drop_on_exception(
    [](const rclcpp::SerializedMessage &) { throw 1; }, rclcpp::get_logger(kLoggerName),
    "R2A bridge of '/foo'");

  EXPECT_NO_THROW(relay(msg_));

  EXPECT_EQ(g_warnings.size(), 1u);
}

TEST_F(DropOnExceptionTest, warns_once_for_messages_dropped_in_a_row)
{
  const auto relay = agnocast::drop_on_exception(
    [](const rclcpp::SerializedMessage &) { throw std::runtime_error("publish failed"); },
    rclcpp::get_logger(kLoggerName), "A2R bridge of '/foo'");

  for (int i = 0; i < 10; i++) {
    EXPECT_NO_THROW(relay(msg_));
  }

  EXPECT_EQ(g_warnings.size(), 1u);
}
