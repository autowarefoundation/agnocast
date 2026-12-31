#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <unordered_map>

namespace rclcpp
{
class CallbackGroup;
}  // namespace rclcpp

namespace agnocast
{

class EpollUpdateTracker;

struct TrackerContext
{
  std::atomic<bool> need_update{true};
  // An eventfd written after an update request for this tracker, or -1. Guarded by the
  // dispatcher's mutex.
  int wake_fd = -1;
  // The group whose new entities also write wake_fd. Guarded by the dispatcher's mutex.
  const rclcpp::CallbackGroup * wake_group = nullptr;
};

class EpollUpdateDispatcher
{
public:
  static EpollUpdateDispatcher & get_instance()
  {
    static EpollUpdateDispatcher instance;
    return instance;
  }

  // Sets the update request of every tracker, and writes the wake fd only of the tracker that
  // stands for group, the group of the new entity: an executor blocked in its epoll wait handles
  // the other groups' requests when something else wakes it.
  void request_update_all(const rclcpp::CallbackGroup * group = nullptr);

  void request_update(uint64_t tracker_id);

  EpollUpdateTracker register_tracker();

private:
  EpollUpdateDispatcher() = default;
  friend class EpollUpdateTracker;

  void unregister_tracker(uint64_t tracker_id);

  std::atomic<uint64_t> next_tracker_id_{1};

  std::mutex mutex_;
  std::unordered_map<uint64_t, std::shared_ptr<TrackerContext>> trackers_;
};

class EpollUpdateTracker
{
public:
  EpollUpdateTracker(const EpollUpdateTracker &) = delete;
  EpollUpdateTracker & operator=(const EpollUpdateTracker &) = delete;
  EpollUpdateTracker(EpollUpdateTracker && other) = delete;
  EpollUpdateTracker & operator=(EpollUpdateTracker && other) = delete;
  ~EpollUpdateTracker();

  [[nodiscard]] bool take_update_request();

  [[nodiscard]] uint64_t id() const { return id_; }

  // Have an update request for this tracker, or for a new entity of group, also write this eventfd,
  // so that an executor blocked in its epoll wait notices it; -1 stops it. No request writes the
  // old fd once this returns.
  void set_wake_fd(int fd, const rclcpp::CallbackGroup * group);

private:
  friend class EpollUpdateDispatcher;

  EpollUpdateTracker(uint64_t tracker_id, std::shared_ptr<TrackerContext> context)
  : id_(tracker_id), context_(std::move(context))
  {
  }

  uint64_t id_;
  std::shared_ptr<TrackerContext> context_;
};

}  // namespace agnocast
