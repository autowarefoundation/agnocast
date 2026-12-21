#pragma once

#include "agnocast/agnocast_callback_info.hpp"
#include "agnocast/agnocast_ioctl.hpp"
#include "agnocast/agnocast_public_api.hpp"
#include "agnocast/agnocast_smart_pointer.hpp"
#include "agnocast/agnocast_tracepoint_wrapper.h"
#include "agnocast/agnocast_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rcpputils/shared_library.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

#include <unistd.h>

#include <cstdint>
#include <memory>
#include <string>

namespace agnocast
{
class Node;

extern std::mutex mmap_mtx;

void map_read_only_area(const pid_t pid, const uint64_t shm_addr, const uint64_t shm_size);

// Get the default callback group from an agnocast::Node for tracepoint use.
// Defined in .cpp to avoid circular inclusion between agnocast_subscription.hpp and
// agnocast_node.hpp.
rclcpp::CallbackGroup::SharedPtr get_default_callback_group_for_tracepoint(agnocast::Node * node);
const void * get_node_base_address(Node * node);
const void * get_node_base_address(rclcpp::Node * node);

/**
 * @brief Options for configuring an Agnocast subscription.
 */
AGNOCAST_PUBLIC
struct SubscriptionOptions
{
  /// Callback group for the subscription (nullptr = default group).
  rclcpp::CallbackGroup::SharedPtr callback_group{nullptr};
  /// If true, messages from publishers in the same process are ignored.
  bool ignore_local_publications{false};
  /// QoS parameter override options (same semantics as rclcpp).
  rclcpp::QosOverridingOptions qos_overriding_options{};
  /// Internal: set by agnocast::Service and GenericService on their request topic. Leave empty.
  /// The service's registration with the bridge (see encode_service_registration()), kept in the
  /// kernel module as the topic's type so that a bridge manager started after the service can
  /// still learn of it.
  std::string service_registration{};
};

/**
 * @brief Role of a subscription with respect to the ROS<->Agnocast bridge.
 *
 * Encodes two properties of a subscription:
 *   - whether it is used by the bridge implementation itself
 *   - whether it wakes the bridge manager on construction
 *
 * The bridge manager decides what to bridge from the endpoints it reads from the kmod, leaving out
 * those marked `is_bridge` and the topics of Agnocast services. The wake only makes it read them at
 * once rather than on its next pass: apart from BridgeInternal, the role does not decide whether a
 * subscription is bridged.
 *
 *   | Role            | kmod `is_bridge` | wakes the bridge manager |
 *   |-----------------|------------------|--------------------------|
 *   | Default         | false            | yes                      |
 *   | AgnocastOnly    | false            | no                       |
 *   | BridgeInternal  | true             | no                       |
 */
enum class SubscriptionRole : uint8_t {
  /// User-created subscription; wakes the bridge manager.
  Default,
  /// Used internally by the service/client implementation, on the topics of Agnocast services,
  /// which the bridge manager leaves to the service bridges; does not wake the bridge manager.
  /// Not intended for direct use by application code.
  AgnocastOnly,
  /// Used by the bridge implementation itself; marked as bridge in kmod, so that the bridge manager
  /// leaves it out, and does not wake the bridge manager.
  /// Not intended for direct use by application code.
  BridgeInternal,
};

// These are cut out of the class for information hiding.
void close_notify_eventfd(int notify_eventfd);
uint32_t get_publisher_count_core(const std::string & topic_name);
// Counts only the ROS 2 publishers the bridge reaches this subscriber from.
uint32_t get_publisher_count_core(
  const std::string & topic_name, const topic_local_id_t subscriber_id);

template <typename NodeT>
rclcpp::CallbackGroup::SharedPtr get_valid_callback_group(
  NodeT * node, const SubscriptionOptions & options)
{
  rclcpp::CallbackGroup::SharedPtr callback_group = options.callback_group;

  if (callback_group) {
    if (!node->get_node_base_interface()->callback_group_in_node(callback_group)) {
      RCLCPP_ERROR(logger, "Cannot create agnocast subscription, callback group not in node.");
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }
  } else {
    callback_group = node->get_node_base_interface()->get_default_callback_group();
  }

  return callback_group;
}

class SubscriptionBase
{
public:
  topic_local_id_t get_id() const { return id_; }

protected:
  topic_local_id_t id_{-1};
  const std::string topic_name_;
  int notify_eventfd_ = -1;  // publish-notification eventfd (-1 for take subscriptions)
  // The depth is a placeholder: rclcpp::QoS has no default constructor.
  rclcpp::QoS actual_qos_{1};
  // `service_registration` (see SubscriptionOptions) is registered with the kernel module in
  // place of the empty `type_name`.
  void initialize(
    const rclcpp::QoS & qos, const bool is_take_sub, const bool ignore_local_publications,
    SubscriptionRole role, const std::string & node_name, const std::string & type_name,
    const std::string & service_registration = "");

  template <typename NodeT>
  void init_base(
    NodeT * node, const rclcpp::QoS & qos, const std::string & type_name, bool is_take_sub,
    const SubscriptionOptions & options, SubscriptionRole role);

public:
  SubscriptionBase(rclcpp::Node * node, const std::string & topic_name);
  SubscriptionBase(agnocast::Node * node, const std::string & topic_name);

  /**
   * @brief Return the fully-resolved topic name.
   * @return Null-terminated topic name string.
   */
  AGNOCAST_PUBLIC
  const char * get_topic_name() const { return topic_name_.c_str(); }

  // As in ROS 2, a ROS 2 publisher is counted only if its QoS matches the bridge's ROS 2
  // subscriber that passes its messages on to this subscriber.
  uint32_t get_publisher_count() const { return get_publisher_count_core(topic_name_, id_); }

  /**
   * @brief Return the QoS passed at construction with any `qos_overriding_options` applied.
   *
   * Unlike `rclcpp::SubscriptionBase::get_actual_qos()`, the value is not RMW-resolved:
   * there is no DDS entity to query, so `SystemDefault` and the policies Agnocast ignores are
   * reported as requested.
   *
   * @return Effective QoS of this subscription.
   */
  AGNOCAST_PUBLIC
  rclcpp::QoS get_actual_qos() const { return actual_qos_; }

  virtual ~SubscriptionBase()
  {
    if (id_ >= 0) {
      // NOTE: Unmapping memory when a subscriber is destroyed is not implemented. Multiple
      // subscribers
      // may share the same mmap region, requiring reference counting in kmod. Since leaving the
      // memory mapped should not cause any functional issues, this is left as future work.
      struct ioctl_remove_subscriber_args remove_subscriber_args
      {
      };
      remove_subscriber_args.topic_name = {topic_name_.c_str(), topic_name_.size()};
      remove_subscriber_args.subscriber_id = id_;
      if (ioctl(agnocast_fd, AGNOCAST_REMOVE_SUBSCRIBER_CMD, &remove_subscriber_args) < 0) {
        RCLCPP_WARN(logger, "Failed to remove subscriber (id=%d) from kernel.", id_);
      }
    }

    close_notify_eventfd(notify_eventfd_);
  }
};

/**
 * @brief Agnocast subscription for a compile-time known message type.
 *
 * Delivers messages via a callback that is invoked each time a publisher
 * writes to the topic. Allocate instances with
 * `agnocast::create_subscription<MessageT>()` or construct directly.
 *
 * @tparam MessageT  ROS message type.
 */
AGNOCAST_PUBLIC
template <typename MessageT>
class Subscription : public SubscriptionBase
{
  uint32_t callback_info_id_;

  // Returns rosidl message name for MessageT, or empty string if MessageT is not a rosidl message
  // type.
  static std::string get_message_type_name()
  {
    if constexpr (rosidl_generator_traits::is_message<MessageT>::value) {
      return rosidl_generator_traits::name<MessageT>();
    }
    return std::string{};
  }

  template <typename NodeT, typename Func>
  void constructor_impl(
    NodeT * node, const std::string & type_name, const rclcpp::QoS & qos, Func && callback,
    const agnocast::SubscriptionOptions & options, SubscriptionRole role)
  {
    rclcpp::CallbackGroup::SharedPtr callback_group = get_valid_callback_group(node, options);

    [[maybe_unused]] const void * callback_addr = static_cast<const void *>(&callback);
    const std::string callback_symbol = agnocast::get_callback_symbol(callback);

    init_base(node, qos, type_name, false, options, role);

    const bool is_transient_local =
      actual_qos_.durability() == rclcpp::DurabilityPolicy::TransientLocal;
    callback_info_id_ = agnocast::register_callback<MessageT>(
      std::forward<Func>(callback), topic_name_, id_, is_transient_local, notify_eventfd_,
      callback_group);

    {
      [[maybe_unused]] uint64_t pid_callback_info_id =
        (static_cast<uint64_t>(getpid()) << 32) | callback_info_id_;
      TRACEPOINT(
        agnocast_subscription_init, static_cast<const void *>(this), get_node_base_address(node),
        callback_addr, static_cast<const void *>(callback_group.get()), callback_symbol.c_str(),
        topic_name_.c_str(), actual_qos_.depth(), pid_callback_info_id);
    }
  }

public:
  using SharedPtr = std::shared_ptr<Subscription<MessageT>>;

  template <typename Func>
  Subscription(
    rclcpp::Node * node, const std::string & topic_name, const rclcpp::QoS & qos, Func && callback,
    agnocast::SubscriptionOptions options, SubscriptionRole role = SubscriptionRole::Default)
  : SubscriptionBase(node, topic_name)
  {
    constructor_impl(
      node, get_message_type_name(), qos, std::forward<Func>(callback), options, role);
  }

  template <typename Func>
  Subscription(
    agnocast::Node * node, const std::string & topic_name, const rclcpp::QoS & qos,
    Func && callback, agnocast::SubscriptionOptions options,
    SubscriptionRole role = SubscriptionRole::Default)
  : SubscriptionBase(node, topic_name)
  {
    constructor_impl(
      node, get_message_type_name(), qos, std::forward<Func>(callback), options, role);
  }

  template <typename Func, typename U = MessageT, std::enable_if_t<std::is_void_v<U>, int> = 0>
  Subscription(
    rclcpp::Node * node, const std::string & topic_name, const std::string & type_name,
    const rclcpp::QoS & qos, Func && callback, agnocast::SubscriptionOptions options,
    SubscriptionRole role)
  : SubscriptionBase(node, topic_name)
  {
    constructor_impl(node, type_name, qos, std::forward<Func>(callback), options, role);
  }

  template <typename Func, typename U = MessageT, std::enable_if_t<std::is_void_v<U>, int> = 0>
  Subscription(
    agnocast::Node * node, const std::string & topic_name, const std::string & type_name,
    const rclcpp::QoS & qos, Func && callback, agnocast::SubscriptionOptions options,
    SubscriptionRole role)
  : SubscriptionBase(node, topic_name)
  {
    constructor_impl(node, type_name, qos, std::forward<Func>(callback), options, role);
  }

  ~Subscription()
  {
    // Stale entries and fd reuse:
    //   Remove from callback info map to prevent stale references on re-subscription and to avoid
    //   fd reuse conflicts. ~SubscriptionBase() closes the eventfd once this body returns, after
    //   which the OS may reuse the same fd number for a new subscription. If the old entry remained
    //   in id2_callback_info, adding the new fd to epoll (EPOLL_CTL_ADD) could fail with EEXIST
    //   because epoll would still associate that fd number with the stale entry.
    //
    // Lock scope and deadlock avoidance:
    //   Move the entry out under the lock, but destroy it only after releasing the lock. The
    //   callback may own the last reference to another Subscription (e.g. a Client held by a
    //   relayed service callback); destroying it under the lock would make the nested
    //   ~Subscription() lock id2_callback_info_mtx on this thread again and deadlock.
    CallbackInfo callback_info;
    {
      std::lock_guard<std::mutex> lock(id2_callback_info_mtx);
      const auto it = id2_callback_info.find(callback_info_id_);
      if (it != id2_callback_info.end()) {
        callback_info = std::move(it->second);
        id2_callback_info.erase(it);
      }
    }
  }
};

// NOTE on Subscription<void>:
//   Subscription<void> is the subscription counterpart of TypeErasedPublisher. We do not create a
//   separate TypeErasedSubscription class because it would share most of its code with
//   Subscription<MessageT>, making a void specialization the cleaner choice.

/**
 * @brief Agnocast polling take-subscription for a compile-time known message type.
 *
 * Does not use a callback; the caller retrieves one message per call by calling take(), which
 * returns the newest message only with a history depth of 1. See take() for the behaviour with a
 * greater depth. Allocate instances with `agnocast::create_take_subscription<MessageT>()`.
 *
 * @tparam MessageT  ROS message type.
 */
AGNOCAST_PUBLIC
template <typename MessageT>
class TakeSubscription : public SubscriptionBase
{
private:
  // Cached pointer from the most recent take(allow_same_message=true) call.
  // When the same entry is returned again, a copy sharing the same control_block is returned
  // so that the kernel-side reference is not released until all userspace copies are destroyed.
  agnocast::ipc_shared_ptr<const MessageT> last_taken_ptr_;
  std::mutex last_taken_ptr_mtx_;

  template <typename NodeT>
  void constructor_impl(
    NodeT * node, const rclcpp::QoS & qos, const agnocast::SubscriptionOptions & options,
    SubscriptionRole role)
  {
    // Gated to message types — service types pulled in by
    // Service<ServiceT> have no rosidl message name. The empty string
    // signals "skip registry" to initialize().
    std::string type_name;
    if constexpr (rosidl_generator_traits::is_message<MessageT>::value) {
      type_name = rosidl_generator_traits::name<MessageT>();
    }
    init_base(node, qos, type_name, true, options, role);

    if (options.callback_group) {
      RCLCPP_WARN(
        logger,
        "SubscriptionOptions::callback_group is ignored for the take-subscription on topic '%s': "
        "it has no callback to dispatch.",
        topic_name_.c_str());
    }
  }

public:
  using SharedPtr = std::shared_ptr<TakeSubscription<MessageT>>;

  TakeSubscription(
    rclcpp::Node * node, const std::string & topic_name, const rclcpp::QoS & qos,
    agnocast::SubscriptionOptions options = agnocast::SubscriptionOptions(),
    SubscriptionRole role = SubscriptionRole::Default)
  : SubscriptionBase(node, topic_name)
  {
    constructor_impl(node, qos, options, role);

#ifndef TRACETOOLS_DISABLED
    {
      auto default_cbg = node->get_node_base_interface()->get_default_callback_group();
      auto dummy_cb = []() {};
      std::string dummy_cb_symbols = "dummy_take" + topic_name_;
      TRACEPOINT(
        agnocast_subscription_init, static_cast<const void *>(this),
        static_cast<const void *>(
          node->get_node_base_interface()->get_shared_rcl_node_handle().get()),
        static_cast<const void *>(&dummy_cb), static_cast<const void *>(default_cbg.get()),
        dummy_cb_symbols.c_str(), topic_name_.c_str(), actual_qos_.depth(), 0);
    }
#endif
  }

  TakeSubscription(
    agnocast::Node * node, const std::string & topic_name, const rclcpp::QoS & qos,
    agnocast::SubscriptionOptions options = agnocast::SubscriptionOptions(),
    SubscriptionRole role = SubscriptionRole::Default)
  : SubscriptionBase(node, topic_name)
  {
    constructor_impl(node, qos, options, role);

#ifndef TRACETOOLS_DISABLED
    {
      auto default_cbg = get_default_callback_group_for_tracepoint(node);
      auto dummy_cb = []() {};
      std::string dummy_cb_symbols = "dummy_take" + topic_name_;
      TRACEPOINT(
        agnocast_subscription_init, static_cast<const void *>(this),
        static_cast<const void *>(get_node_base_address(node)),
        static_cast<const void *>(&dummy_cb), static_cast<const void *>(default_cbg.get()),
        dummy_cb_symbols.c_str(), topic_name_.c_str(), actual_qos_.depth(), 0);
    }
#endif
  }

  /**
   * @brief Retrieve one message from the topic.
   *
   * Reads are non-destructive: entries stay in shared memory and a per-subscriber watermark
   * tracks how far this subscriber has read. Exactly one message is returned per call regardless
   * of the history depth. The search always starts at the newest entry and walks back at most
   * `depth` deliverable entries, so a subscriber that falls behind by more than `depth` has the
   * entries outside that window skipped silently.
   *
   * @param allow_same_message  If true, returns the oldest entry within the subscription's
   *                            history depth, and may return the same message as the previous
   *                            call. Once at least `depth` messages have been published, that
   *                            entry lags the newest one by exactly `depth - 1` and the lag does
   *                            not recover, so this mode yields the latest value only with
   *                            depth 1.
   *                            If false, returns the oldest entry within that window not yet
   *                            received by this subscriber: messages arrive in order, but the
   *                            sequence is not gap-free when falling behind.
   * @return Shared pointer to the message, or empty if unavailable.
   */
  AGNOCAST_PUBLIC
  agnocast::ipc_shared_ptr<const MessageT> take(bool allow_same_message = false)
  {
    if (allow_same_message) {
      RCLCPP_WARN_ONCE(
        logger,
        "TakeSubscription::take(allow_same_message=true) is planned to be removed, so its use is "
        "not recommended: it returns the same message repeatedly and only means 'the latest value' "
        "with a history depth of 1. Keep the last returned message on the caller side and use "
        "take(false) instead.");
    }

    publisher_shm_info pub_shm_infos[MAX_PUBLISHER_NUM]{};

    union ioctl_take_msg_args take_args;
    take_args.topic_name = {topic_name_.c_str(), topic_name_.size()};
    take_args.subscriber_id = id_;
    take_args.allow_same_message = allow_same_message;
    take_args.pub_shm_info_addr = reinterpret_cast<uint64_t>(pub_shm_infos);
    take_args.pub_shm_info_size = MAX_PUBLISHER_NUM;

    {
      // Must cover the ioctl and the mapping below: it pairs the returned publisher info with the
      // mmap that makes it usable, and it is what serializes same-subscriber takes for the kernel
      // module, which holds only read locks. See mmap_mtx in agnocast.cpp.
      std::lock_guard<std::mutex> lock(mmap_mtx);

      if (ioctl(agnocast_fd, AGNOCAST_TAKE_MSG_CMD, &take_args) < 0) {
        RCLCPP_ERROR(logger, "AGNOCAST_TAKE_MSG_CMD failed: %s", strerror(errno));
        close(agnocast_fd);
        exit(EXIT_FAILURE);
      }

      for (uint32_t i = 0; i < take_args.ret_pub_shm_num; i++) {
        const pid_t pid = pub_shm_infos[i].pid;
        const uint64_t addr = pub_shm_infos[i].shm_addr;
        const uint64_t size = pub_shm_infos[i].shm_size;
        map_read_only_area(pid, addr, size);
      }
    }

    if (take_args.ret_addr == 0) {
      TRACEPOINT(agnocast_take, static_cast<void *>(this), 0, 0);
      return agnocast::ipc_shared_ptr<const MessageT>();
    }

    TRACEPOINT(
      agnocast_take, static_cast<void *>(this), reinterpret_cast<void *>(take_args.ret_addr),
      take_args.ret_entry_id);

    if (allow_same_message) {
      // Declared outside the lock scope so that its destructor (which may call ioctl to release
      // the kernel reference) runs after the mutex is released, avoiding unnecessary contention.
      agnocast::ipc_shared_ptr<const MessageT> old_ptr;
      {
        std::lock_guard<std::mutex> lock(last_taken_ptr_mtx_);

        // When the kernel returned the same entry as last time, return a copy of the cached
        // pointer (sharing the same control_block) instead of creating a new one.
        // This keeps the kernel-side reference alive until all copies are destroyed.
        if (last_taken_ptr_ && last_taken_ptr_.get_entry_id() == take_args.ret_entry_id) {
          return last_taken_ptr_;
        }

        MessageT * ptr = reinterpret_cast<MessageT *>(take_args.ret_addr);
        auto result =
          agnocast::ipc_shared_ptr<const MessageT>(ptr, topic_name_, id_, take_args.ret_entry_id);
        old_ptr = std::move(last_taken_ptr_);
        last_taken_ptr_ = result;
        return result;
      }
    }

    MessageT * ptr = reinterpret_cast<MessageT *>(take_args.ret_addr);
    return agnocast::ipc_shared_ptr<const MessageT>(ptr, topic_name_, id_, take_args.ret_entry_id);
  }
};

/**
 * @brief Agnocast polling subscriber for a compile-time known message type.
 *
 * Wraps TakeSubscription<MessageT> and exposes a simple take_data() API that keeps returning the
 * message it last obtained until a newer one becomes available (or an empty pointer if nothing has
 * been published yet). It is meant for a history depth of 1, the only depth at which the message
 * it returns is the most recent one; see take_data().
 *
 * @tparam MessageT  ROS message type.
 *
 * @note This class is planned to move to `autoware_agnocast_wrapper` and be removed from agnocast:
 * it reproduces Autoware's polling subscriber, which is an Autoware-specific API that agnocast does
 * not intend to maintain as public API.
 */
AGNOCAST_PUBLIC
template <typename MessageT>
class PollingSubscriber
{
  typename TakeSubscription<MessageT>::SharedPtr subscriber_;

public:
  using SharedPtr = std::shared_ptr<PollingSubscriber<MessageT>>;

  explicit PollingSubscriber(
    rclcpp::Node * node, const std::string & topic_name, const rclcpp::QoS & qos = rclcpp::QoS{1},
    agnocast::SubscriptionOptions options = agnocast::SubscriptionOptions(),
    SubscriptionRole role = SubscriptionRole::Default)
  {
    subscriber_ =
      std::make_shared<TakeSubscription<MessageT>>(node, topic_name, qos, options, role);
  };

  explicit PollingSubscriber(
    agnocast::Node * node, const std::string & topic_name, const rclcpp::QoS & qos = rclcpp::QoS{1},
    agnocast::SubscriptionOptions options = agnocast::SubscriptionOptions(),
    SubscriptionRole role = SubscriptionRole::Default)
  {
    subscriber_ =
      std::make_shared<TakeSubscription<MessageT>>(node, topic_name, qos, options, role);
  };

  /// @deprecated Behaves identically to take_data(), including the history-depth caveat
  /// documented there.
  [[deprecated(
    "agnocast::PollingSubscriber is planned to move to autoware_agnocast_wrapper and be removed "
    "from agnocast. Obtain a polling subscriber from the wrapper, or use "
    "agnocast::create_take_subscription(): its take() returns each message at most once, so keep "
    "the last returned message on the caller side to keep the latched behaviour.")]]
  const agnocast::ipc_shared_ptr<const MessageT> takeData()
  {
    return subscriber_->take(true);
  };
  /// @brief Retrieve one message, keeping the one obtained last until it leaves the history
  /// window. Returns an empty pointer if no message has been published yet.
  /// @note Assumes a history depth of 1, the only depth at which the returned message is the
  /// newest one. With a greater depth it lags the newest by exactly `depth - 1` once at least
  /// `depth` messages have been published, and the lag does not recover; see
  /// TakeSubscription::take().
  /// @return Shared pointer to the retrieved message.
  AGNOCAST_PUBLIC
  [[deprecated(
    "agnocast::PollingSubscriber is planned to move to autoware_agnocast_wrapper and be removed "
    "from agnocast. Obtain a polling subscriber from the wrapper, or use "
    "agnocast::create_take_subscription(): its take() returns each message at most once, so keep "
    "the last returned message on the caller side to keep the latched behaviour.")]]
  const agnocast::ipc_shared_ptr<const MessageT> take_data()
  {
    return subscriber_->take(true);
  };

  /// @brief Return the QoS of the wrapped take-subscription. See
  /// SubscriptionBase::get_actual_qos() for the contract.
  /// @return Effective QoS of this subscriber.
  AGNOCAST_PUBLIC
  rclcpp::QoS get_actual_qos() const { return subscriber_->get_actual_qos(); }
};

/// @brief Mirrors `rclcpp::GenericSubscription` semantics: the topic type is supplied
/// as a runtime string (e.g. "std_msgs/msg/String") rather than a compile-time
/// template argument. The typesupport library is loaded eagerly and held by the
/// subscription callback.
///
/// Messages are delivered to the callback as serialized data, outside of Agnocast shared memory.
///
/// The supported callback signatures are:
///   - `void(std::shared_ptr<rclcpp::SerializedMessage>)` (and `const` / `const`-T variants)
///   - `void(std::unique_ptr<rclcpp::SerializedMessage>)` (and `const` / `const`-T variants)
///   - `void(rclcpp::SerializedMessage &)` (and `const` variants)
AGNOCAST_PUBLIC
class GenericSubscription : public Subscription<void>
{
  struct TypeSupportBundle
  {
    std::shared_ptr<rcpputils::SharedLibrary> library;
    const rosidl_message_type_support_t * handle{nullptr};
  };

  static TypeSupportBundle load_typesupport_impl(const std::string & topic_type);

  static bool serialize_message(
    const void * raw, const rosidl_message_type_support_t * type_support,
    rclcpp::SerializedMessage & out);

  template <typename Func>
  static auto get_subscription_callback(Func && callback, const std::string & topic_type)
  {
    using F = std::decay_t<Func>;
    static_assert(
      std::is_invocable_v<F, std::shared_ptr<rclcpp::SerializedMessage>> ||
        std::is_invocable_v<F, std::unique_ptr<rclcpp::SerializedMessage>> ||
        std::is_invocable_v<F, rclcpp::SerializedMessage &>,
      "This callback type cannot be handled as a GenericCallback. "
      "Callback must be invocable with one of the following arguments "
      "(or any types implicitly convertible from them, e.g., const variants): "
      "std::unique_ptr<rclcpp::SerializedMessage>, "
      "std::shared_ptr<rclcpp::SerializedMessage>, or "
      "rclcpp::SerializedMessage &.");

    TypeSupportBundle ts_bundle = load_typesupport_impl(topic_type);

    return [callback = std::forward<Func>(callback),
            ts_bundle = std::move(ts_bundle)](ipc_shared_ptr<void> && message) {
      if constexpr (std::is_invocable_v<F, std::shared_ptr<rclcpp::SerializedMessage>>) {
        auto serialized = std::make_shared<rclcpp::SerializedMessage>();
        if (!serialize_message(message.get(), ts_bundle.handle, *serialized)) {
          return;
        }
        message.reset();
        callback(std::move(serialized));
      } else if constexpr (std::is_invocable_v<F, std::unique_ptr<rclcpp::SerializedMessage>>) {
        auto serialized = std::make_unique<rclcpp::SerializedMessage>();
        if (!serialize_message(message.get(), ts_bundle.handle, *serialized)) {
          return;
        }
        message.reset();
        callback(std::move(serialized));
      } else {
        rclcpp::SerializedMessage serialized;
        if (!serialize_message(message.get(), ts_bundle.handle, serialized)) {
          return;
        }
        message.reset();
        callback(serialized);
      }
    };
  }

public:
  using SharedPtr = std::shared_ptr<GenericSubscription>;

  template <typename Func>
  GenericSubscription(
    rclcpp::Node * node, const std::string & topic_name, const std::string & topic_type,
    const rclcpp::QoS & qos, Func && callback,
    agnocast::SubscriptionOptions options = agnocast::SubscriptionOptions(),
    SubscriptionRole role = SubscriptionRole::Default)
  : Subscription<void>(
      node, topic_name, topic_type, qos,
      get_subscription_callback(std::forward<Func>(callback), topic_type), options, role)
  {
  }

  template <typename Func>
  GenericSubscription(
    agnocast::Node * node, const std::string & topic_name, const std::string & topic_type,
    const rclcpp::QoS & qos, Func && callback,
    agnocast::SubscriptionOptions options = agnocast::SubscriptionOptions(),
    SubscriptionRole role = SubscriptionRole::Default)
  : Subscription<void>(
      node, topic_name, topic_type, qos,
      get_subscription_callback(std::forward<Func>(callback), topic_type), options, role)
  {
  }
};

}  // namespace agnocast
