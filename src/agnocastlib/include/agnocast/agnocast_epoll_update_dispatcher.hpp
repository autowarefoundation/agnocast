#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <unordered_map>

namespace agnocast
{

class EpollUpdateTracker;

struct TrackerContext
{
  std::atomic<bool> need_update{true};
  // PoC: an eventfd written after each update request, or -1. Guarded by the dispatcher's mutex.
  int wake_fd = -1;
};

class EpollUpdateDispatcher
{
public:
  static EpollUpdateDispatcher & get_instance()
  {
    static EpollUpdateDispatcher instance;
    return instance;
  }

  void request_update_all();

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

  // PoC: have each update request also write this eventfd, so that an executor blocked in its epoll
  // wait notices it; -1 stops it. No request writes the old fd once this returns.
  void set_wake_fd(int fd);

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
