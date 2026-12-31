#pragma once

#include "agnocast/agnocast_epoll.hpp"
#include "agnocast/agnocast_epoll_update_dispatcher.hpp"
#include "agnocast/agnocast_smart_pointer.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <utility>

namespace agnocast
{

// Capped slightly below UINT32_MAX to provide a safe margin against
// atomic wrap-around (overflow back to 0) during concurrent fetch_add calls.
constexpr uint32_t MAX_CALLBACK_INFO_ID_SAFETY_MARGIN = 1000;
constexpr uint32_t MAX_CALLBACK_INFO_ID = UINT32_MAX - MAX_CALLBACK_INFO_ID_SAFETY_MARGIN;

struct AgnocastExecutable;

// A subscriber registered with the kernel module, removed when this is destroyed. Shared by the
// Subscription and the messages it received: only a registered subscriber can hold references.
class SubscriberRegistration
{
  const std::string topic_name_;
  const topic_local_id_t id_;
  std::atomic<bool> subscription_destroyed_{false};

public:
  SubscriberRegistration(std::string topic_name, const topic_local_id_t id)
  : topic_name_(std::move(topic_name)), id_(id)
  {
  }
  ~SubscriberRegistration();

  SubscriberRegistration(const SubscriberRegistration &) = delete;
  SubscriberRegistration & operator=(const SubscriberRegistration &) = delete;
  SubscriberRegistration(SubscriberRegistration &&) = delete;
  SubscriberRegistration & operator=(SubscriberRegistration &&) = delete;

  // The callback must not be called after this, as what it captured may be gone.
  void set_subscription_destroyed() { subscription_destroyed_.store(true); }
  bool is_subscription_destroyed() const { return subscription_destroyed_.load(); }
};

// Base class for a type-erased object
class AnyObject
{
public:
  virtual ~AnyObject() = default;
  virtual const std::type_info & type() const = 0;
};

// Class for a specific message type
template <typename T>
class TypedMessagePtr : public AnyObject
{
  agnocast::ipc_shared_ptr<T> ptr_;

public:
  explicit TypedMessagePtr(agnocast::ipc_shared_ptr<T> p) : ptr_(std::move(p)) {}

  const std::type_info & type() const override { return typeid(T); }

  agnocast::ipc_shared_ptr<T> && get() && { return std::move(ptr_); }
};

// Type for type-erased callback function
using TypeErasedCallback = std::function<void(AnyObject &&)>;

// Type for message creator function that constructs a type-erased message
// envelope (AnyObject) from a raw shared-memory pointer and its metadata.
using MessageCreator = std::function<std::unique_ptr<AnyObject>(
  void *, const std::string &, const topic_local_id_t, const int64_t,
  std::shared_ptr<const void> registration)>;

struct CallbackInfo
{
  std::string topic_name;
  topic_local_id_t subscriber_id;
  // Weak, so that copies waiting in the executors' queues do not keep the subscriber registered.
  std::weak_ptr<const SubscriberRegistration> registration;
  bool is_transient_local;
  int notify_eventfd;
  rclcpp::CallbackGroup::SharedPtr callback_group;
  TypeErasedCallback callback;
  MessageCreator message_creator;
  bool need_epoll_update = true;
  // Set by rearm_callback_group(): receive once when registered with an epoll again.
  bool need_initial_receive = false;
};

std::vector<std::string> get_agnocast_topics_by_group(
  const rclcpp::CallbackGroup::SharedPtr & group);

// For a group whose executor was stopped and that is about to be added again: the next executor
// registers the group's subscriptions with its epoll and tries one receive for each, since a wakeup
// the stopped executor consumed is not delivered again.
void rearm_callback_group(const rclcpp::CallbackGroup::SharedPtr & group);

// Lock ordering: when acquiring both id2_callback_info_mtx and id2_timer_info_mtx,
// always lock id2_callback_info_mtx first to avoid deadlocks.
extern std::mutex id2_callback_info_mtx;
extern std::unordered_map<uint32_t, CallbackInfo> id2_callback_info;
extern std::atomic<uint32_t> next_callback_info_id;

uint32_t allocate_callback_info_id();

template <typename T, typename Func>
TypeErasedCallback get_erased_callback(Func && callback)
{
  return [callback = std::forward<Func>(callback)](AnyObject && arg) {
    if (typeid(T) == arg.type()) {
      auto && typed_arg = static_cast<TypedMessagePtr<T> &&>(arg);
      callback(std::move(typed_arg).get());
    } else {
      RCLCPP_ERROR(
        logger, "Agnocast internal implementation error: bad allocation when callback is called");
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }
  };
}

template <typename MessageT, typename Func>
uint32_t register_callback(
  Func && callback, const std::string & topic_name, const topic_local_id_t subscriber_id,
  const std::shared_ptr<const SubscriberRegistration> & registration, const bool is_transient_local,
  int notify_eventfd, rclcpp::CallbackGroup::SharedPtr callback_group)
{
  // NOTE: ipc_shared_ptr<MessageT> and ipc_shared_ptr<MessageT>&& make no difference in the
  // assertion expression below, but we go with ipc_shared_ptr<MessageT>&&.
  static_assert(
    std::is_invocable_v<std::decay_t<Func>, agnocast::ipc_shared_ptr<MessageT> &&> ||
      std::is_invocable_v<std::decay_t<Func>, agnocast::ipc_shared_ptr<const MessageT> &&>,
    "Callback must be callable with ipc_shared_ptr<T> or ipc_shared_ptr<const T> (const&, &&, or "
    "by-value)");

  TypeErasedCallback erased_callback = get_erased_callback<MessageT>(std::forward<Func>(callback));

  auto message_creator = [](
                           void * ptr, const std::string & topic_name,
                           const topic_local_id_t subscriber_id, const int64_t entry_id,
                           std::shared_ptr<const void> registration) {
    return std::make_unique<TypedMessagePtr<MessageT>>(agnocast::ipc_shared_ptr<MessageT>(
      static_cast<MessageT *>(ptr), topic_name, subscriber_id, entry_id, std::move(registration)));
  };

  uint32_t callback_info_id = allocate_callback_info_id();
  const rclcpp::CallbackGroup * const group = callback_group.get();

  {
    std::lock_guard<std::mutex> lock(id2_callback_info_mtx);
    id2_callback_info[callback_info_id] = CallbackInfo{
      topic_name,
      subscriber_id,
      registration,
      is_transient_local,
      notify_eventfd,
      std::move(callback_group),
      std::move(erased_callback),
      std::move(message_creator)};
  }

  EpollUpdateDispatcher::get_instance().request_update_all(group);

  return callback_info_id;
}

// The publisher of the message whose callback is running on this thread, or -1 outside one. The
// bridge's receivers use it to pass each publisher's messages on through a ROS 2 publisher of its
// own.
topic_local_id_t get_receiving_publisher_id();

void receive_and_execute_message(
  uint32_t callback_info_id, pid_t my_pid, const CallbackInfo & callback_info,
  std::mutex & ready_agnocast_executables_mutex,
  std::vector<AgnocastExecutable> & ready_agnocast_executables);

void enqueue_receive_and_execute(
  uint32_t callback_info_id, pid_t my_pid, const CallbackInfo & callback_info,
  std::mutex & ready_agnocast_executables_mutex,
  std::vector<AgnocastExecutable> & ready_agnocast_executables);

class SubscriptionEventHandler : public EpollEventHandler
{
  pid_t my_pid_;
  std::mutex * ready_agnocast_executables_mutex_;
  std::vector<AgnocastExecutable> * ready_agnocast_executables_;

public:
  SubscriptionEventHandler(
    const pid_t my_pid, std::mutex * ready_agnocast_executables_mutex,
    std::vector<AgnocastExecutable> * ready_agnocast_executables)
  : my_pid_(my_pid),
    ready_agnocast_executables_mutex_(ready_agnocast_executables_mutex),
    ready_agnocast_executables_(ready_agnocast_executables)
  {
  }

  [[nodiscard]] EpollEventType get_type() const override { return EpollEventType::Subscription; }

  void prepare_epoll(int epoll_fd, const CallbackGroupValidator & validate_callback_group) override;

  void handle(EpollEventLocalID event_local_id) override;
};

}  // namespace agnocast
