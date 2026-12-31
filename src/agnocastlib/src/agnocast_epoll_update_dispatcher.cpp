#include "agnocast/agnocast_epoll_update_dispatcher.hpp"

#include <unistd.h>

#include <atomic>
#include <cstdint>

namespace agnocast
{

namespace
{
void write_wake_fd(int fd)
{
  if (fd < 0) {
    return;
  }
  // EFD_NONBLOCK; a write fails only when the counter would overflow, and then it is readable.
  const uint64_t one = 1;
  const ssize_t ret = write(fd, &one, sizeof(one));
  (void)ret;
}
}  // namespace

EpollUpdateTracker EpollUpdateDispatcher::register_tracker()
{
  uint64_t new_id = next_tracker_id_.fetch_add(1, std::memory_order_relaxed);

  auto context = std::make_shared<TrackerContext>();

  {
    std::lock_guard<std::mutex> lock(mutex_);
    trackers_.emplace(new_id, context);
  }

  return {new_id, context};
}

void EpollUpdateDispatcher::request_update_all(const rclcpp::CallbackGroup * group)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto & [id, context] : trackers_) {
    context->need_update.store(true, std::memory_order_release);
    if (group != nullptr && context->wake_group == group) {
      write_wake_fd(context->wake_fd);
    }
  }
}

void EpollUpdateDispatcher::request_update(uint64_t tracker_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = trackers_.find(tracker_id);
  if (it != trackers_.end()) {
    it->second->need_update.store(true, std::memory_order_release);
    write_wake_fd(it->second->wake_fd);
  }
}

void EpollUpdateDispatcher::unregister_tracker(uint64_t tracker_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  trackers_.erase(tracker_id);
}

EpollUpdateTracker::~EpollUpdateTracker()
{
  if (id_ != 0) {
    EpollUpdateDispatcher::get_instance().unregister_tracker(id_);
  }
}

void EpollUpdateTracker::set_wake_fd(int fd, const rclcpp::CallbackGroup * group)
{
  if (!context_) {
    return;
  }
  std::lock_guard<std::mutex> lock(EpollUpdateDispatcher::get_instance().mutex_);
  context_->wake_fd = fd;
  context_->wake_group = fd == -1 ? nullptr : group;
}

bool EpollUpdateTracker::take_update_request()
{
  if (!context_) {
    return false;
  }
  return context_->need_update.exchange(false, std::memory_order_acquire);
}

}  // namespace agnocast
