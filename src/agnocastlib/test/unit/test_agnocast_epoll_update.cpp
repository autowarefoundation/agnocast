#include "agnocast/agnocast_epoll_update_dispatcher.hpp"

#include <rclcpp/rclcpp.hpp>

#include <gtest/gtest.h>
#include <sys/eventfd.h>
#include <unistd.h>

#include <cstdint>

namespace agnocast
{

namespace
{
void drain(agnocast::EpollUpdateTracker & tracker)
{
  (void)tracker.take_update_request();
}
}  // namespace

TEST(EpollUpdateDispatcherTest, NotifyAllSendsToSingleTracker)
{
  auto tracker = EpollUpdateDispatcher::get_instance().register_tracker();
  drain(tracker);

  EXPECT_FALSE(tracker.take_update_request());

  EpollUpdateDispatcher::get_instance().request_update_all();

  EXPECT_TRUE(tracker.take_update_request());
}

TEST(EpollUpdateDispatcherTest, NotifyDoesNotAffectUnrelatedTrackers)
{
  auto tracker1 = EpollUpdateDispatcher::get_instance().register_tracker();
  auto tracker2 = EpollUpdateDispatcher::get_instance().register_tracker();
  auto tracker3 = EpollUpdateDispatcher::get_instance().register_tracker();
  drain(tracker1);
  drain(tracker2);
  drain(tracker3);

  EXPECT_FALSE(tracker1.take_update_request());
  EXPECT_FALSE(tracker2.take_update_request());
  EXPECT_FALSE(tracker3.take_update_request());

  EpollUpdateDispatcher::get_instance().request_update(tracker2.id());

  EXPECT_FALSE(tracker1.take_update_request());
  EXPECT_TRUE(tracker2.take_update_request());
  EXPECT_FALSE(tracker3.take_update_request());
}

namespace
{
// The value an EFD_NONBLOCK eventfd holds, drained; 0 when it was not written.
uint64_t take_wakes(int fd)
{
  uint64_t count = 0;
  if (read(fd, &count, sizeof(count)) != static_cast<ssize_t>(sizeof(count))) {
    return 0;
  }
  return count;
}
}  // namespace

// A new entity wakes only the executor of its own group, and every tracker still gets the request.
TEST(EpollUpdateDispatcherTest, NotifyAllWritesTheWakeFdOnlyForTheEntitysGroup)
{
  auto tracker = EpollUpdateDispatcher::get_instance().register_tracker();
  drain(tracker);
  const int fd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  ASSERT_NE(fd, -1);
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("epoll_update_wake_group_test");
  auto own_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  auto other_group =
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  tracker.set_wake_fd(fd, own_group.get());

  EpollUpdateDispatcher::get_instance().request_update_all(other_group.get());
  const bool requested_for_other = tracker.take_update_request();
  const uint64_t wakes_for_other = take_wakes(fd);

  EpollUpdateDispatcher::get_instance().request_update_all(own_group.get());
  const bool requested_for_own = tracker.take_update_request();
  const uint64_t wakes_for_own = take_wakes(fd);

  EpollUpdateDispatcher::get_instance().request_update(tracker.id());
  const uint64_t wakes_for_tracker = take_wakes(fd);

  tracker.set_wake_fd(-1, nullptr);
  EpollUpdateDispatcher::get_instance().request_update_all(own_group.get());
  const uint64_t wakes_after_unset = take_wakes(fd);
  close(fd);
  other_group.reset();
  own_group.reset();
  node.reset();
  rclcpp::shutdown();

  EXPECT_TRUE(requested_for_other);
  EXPECT_EQ(wakes_for_other, 0U);
  EXPECT_TRUE(requested_for_own);
  EXPECT_EQ(wakes_for_own, 1U);
  EXPECT_EQ(wakes_for_tracker, 1U);
  EXPECT_EQ(wakes_after_unset, 0U);
}

TEST(EpollUpdateTrackerTest, InitialStateIsSet)
{
  // A freshly registered tracker has need_update=true by design so that
  // the executor performs an epoll update on startup.
  auto tracker = EpollUpdateDispatcher::get_instance().register_tracker();
  EXPECT_TRUE(tracker.take_update_request());
}

TEST(EpollUpdateTrackerTest, TakeUpdateRequestClearsFlag)
{
  auto tracker = EpollUpdateDispatcher::get_instance().register_tracker();
  drain(tracker);

  EXPECT_FALSE(tracker.take_update_request());

  EpollUpdateDispatcher::get_instance().request_update(tracker.id());

  EXPECT_TRUE(tracker.take_update_request());
  // Second call must return false — flag was cleared by the first call.
  EXPECT_FALSE(tracker.take_update_request());
}

TEST(EpollUpdateTrackerTest, TakeUpdateRequestIdempotentWhenNotSet)
{
  auto tracker = EpollUpdateDispatcher::get_instance().register_tracker();
  drain(tracker);

  EXPECT_FALSE(tracker.take_update_request());
  EXPECT_FALSE(tracker.take_update_request());
}

TEST(EpollUpdateTrackerTest, TakeUpdateRequestDoesNotAffectOtherTrackers)
{
  auto tracker1 = EpollUpdateDispatcher::get_instance().register_tracker();
  auto tracker2 = EpollUpdateDispatcher::get_instance().register_tracker();
  drain(tracker1);
  drain(tracker2);

  EXPECT_FALSE(tracker1.take_update_request());
  EXPECT_FALSE(tracker2.take_update_request());

  EpollUpdateDispatcher::get_instance().request_update_all();

  // Only tracker1 consumes the flag; tracker2 must remain set.
  EXPECT_TRUE(tracker1.take_update_request());
  EXPECT_TRUE(tracker2.take_update_request());
}

TEST(EpollUpdateTrackerTest, TakeUpdateRequestReturnsAfterMultipleNotifies)
{
  auto tracker = EpollUpdateDispatcher::get_instance().register_tracker();
  drain(tracker);

  // Notify multiple times; flag is boolean so only one read is needed.
  EpollUpdateDispatcher::get_instance().request_update(tracker.id());
  EpollUpdateDispatcher::get_instance().request_update(tracker.id());

  EXPECT_TRUE(tracker.take_update_request());
  EXPECT_FALSE(tracker.take_update_request());
}

}  // namespace agnocast
