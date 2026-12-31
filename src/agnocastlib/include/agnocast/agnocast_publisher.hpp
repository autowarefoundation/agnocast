#pragma once

#include "agnocast/agnocast_ioctl.hpp"
#include "agnocast/agnocast_public_api.hpp"
#include "agnocast/agnocast_smart_pointer.hpp"
#include "agnocast/agnocast_tracepoint_wrapper.h"
#include "agnocast/agnocast_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"

#include <sys/types.h>
#include <unistd.h>

#include <cstdint>

namespace agnocast
{
class Node;

const void * get_node_base_address(Node * node);

// These are cut out of the class for information hiding.
// `service_registration` (see PublisherOptions) is registered with the kernel module in place of
// the empty `type_name`.
topic_local_id_t initialize_publisher(
  const std::string & topic_name, const std::string & node_name, const rclcpp::QoS & qos,
  const bool is_bridge, const std::string & type_name,
  const std::string & service_registration = "");
union ioctl_publish_msg_args publish_core(
  [[maybe_unused]] const void * publisher_handle, /* for CARET */ const std::string & topic_name,
  const topic_local_id_t publisher_id, const uint64_t msg_virtual_address);
uint32_t get_subscription_count_core(const std::string & topic_name);
// Counts only the ROS 2 subscribers the bridge reaches from this publisher.
uint32_t get_subscription_count_core(
  const std::string & topic_name, const topic_local_id_t publisher_id);
uint32_t get_same_process_subscription_count_core(const std::string & topic_name);
void increment_borrowed_publisher_num();
void decrement_borrowed_publisher_num();

extern int agnocast_fd;
extern "C" uint32_t agnocast_get_borrowed_publisher_num();

/**
 * @brief Options for configuring an Agnocast publisher.
 */
AGNOCAST_PUBLIC
struct PublisherOptions
{
  /// QoS parameter override options (same semantics as rclcpp).
  rclcpp::QosOverridingOptions qos_overriding_options{};
  /// Internal: set by agnocast::Client and GenericClient on their request topic. Leave empty.
  /// The client's registration with the bridge (see encode_service_registration()), kept in the
  /// kernel module as the topic's type so that a bridge manager started after the client can still
  /// learn of it.
  std::string service_registration{};
};

/**
 * @brief Role of a publisher with respect to the Agnocast<->ROS bridge.
 *
 * Encodes two properties of a publisher:
 *   - whether it is used by the bridge implementation itself
 *   - whether it wakes the bridge manager on construction
 *
 * The bridge manager decides what to bridge from the endpoints it reads from the kmod, leaving out
 * those marked `is_bridge` and the topics of Agnocast services. The wake only makes it read them at
 * once rather than on its next pass: apart from BridgeInternal, the role does not decide whether a
 * publisher is bridged.
 *
 *   | Role            | kmod `is_bridge` | wakes the bridge manager |
 *   |-----------------|------------------|--------------------------|
 *   | Default         | false            | yes                      |
 *   | AgnocastOnly    | false            | no                       |
 *   | BridgeInternal  | true             | no                       |
 */
enum class PublisherRole : uint8_t {
  /// User-created publisher; wakes the bridge manager.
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

// Base class for Agnocast publishers. This class handles the common operations
// shared with all Agnocast publishers, such as kernel registration, GID generation, and
// waking the bridge manager.
class PublisherBase
{
  void generate_gid();

protected:
  topic_local_id_t id_ = -1;
  std::string topic_name_;
  rmw_gid_t gid_;
  // The depth is a placeholder: rclcpp::QoS has no default constructor.
  rclcpp::QoS actual_qos_{1};

  template <typename NodeT>
  void init_base(
    NodeT * node, const std::string & topic_name, const std::string & type_name,
    const rclcpp::QoS & qos, const PublisherOptions & options, const PublisherRole role);

public:
  PublisherBase() = default;
  virtual ~PublisherBase();

  /**
   * @brief Return the fully-resolved topic name.
   * @return Null-terminated topic name string.
   */
  AGNOCAST_PUBLIC
  const char * get_topic_name() const { return topic_name_.c_str(); }

  /**
   * @brief Return the GID of this publisher, unique across both Agnocast and ROS 2.
   * @return Publisher GID.
   */
  AGNOCAST_PUBLIC
  const rmw_gid_t & get_gid() const { return gid_; }

  /**
   * @brief Return the per-topic id the kernel module assigned to this publisher.
   * @return Publisher id.
   */
  AGNOCAST_PUBLIC
  topic_local_id_t get_id() const { return id_; }

  /**
   * @brief Return the total subscriber count for this topic (Agnocast + ROS 2 via bridge),
   * including Agnocast subscribers in the publisher's own process. As in ROS 2, a ROS 2 subscriber
   * is counted only if its QoS matches the bridge's ROS 2 publisher that carries this publisher's
   * messages.
   *
   * A same-process subscriber that set `ignore_local_publications` is counted even though it never
   * receives.
   * @return Total subscriber count.
   */
  AGNOCAST_PUBLIC
  uint32_t get_subscription_count() const { return get_subscription_count_core(topic_name_, id_); }

  /**
   * @brief Return the number of Agnocast subscribers in the publisher's own process.
   *
   * Unlike `rclcpp::Publisher::get_intra_process_subscription_count()`, this does not depend on
   * `use_intra_process_comms` or on QoS compatibility: Agnocast has no equivalent of rclcpp's
   * intra-process manager to exclude a subscriber from. The count can therefore be larger than
   * what rclcpp reports for the same configuration.
   *
   * @return Intra-process subscriber count.
   */
  AGNOCAST_PUBLIC
  uint32_t get_intra_process_subscription_count() const
  {
    return get_same_process_subscription_count_core(topic_name_);
  }

  /**
   * @brief Return the number of Agnocast subscribers in the publisher's own process.
   * @deprecated Renamed to get_intra_process_subscription_count(). Note that
   * get_subscription_count() now includes these subscribers, so adding the two together
   * double-counts them.
   * @return Agnocast same-process subscriber count.
   */
  AGNOCAST_PUBLIC
  uint32_t get_intra_subscription_count() const
  {
    RCLCPP_WARN_ONCE(
      logger,
      "PublisherBase::get_intra_subscription_count() is deprecated. Use "
      "get_intra_process_subscription_count() instead. Note that get_subscription_count() now "
      "includes these subscribers, so adding the two together double-counts them.");
    return get_intra_process_subscription_count();
  }

  /**
   * @brief Return the QoS passed at construction with any `qos_overriding_options` applied.
   *
   * Unlike `rclcpp::PublisherBase::get_actual_qos()`, the value is not RMW-resolved:
   * there is no DDS entity to query, so `SystemDefault` and the policies Agnocast ignores are
   * reported as requested.
   *
   * @return Effective QoS of this publisher.
   */
  AGNOCAST_PUBLIC
  rclcpp::QoS get_actual_qos() const { return actual_qos_; }
};

/**
 * @brief Mirrors `rclcpp::Publisher` semantics: the topic type is supplied as a template
 * type argument `MessageT`. It allocates a memory region for a message using
 * borrow_loaned_message() and publishes it via zero-copy IPC using publish().
 *
 * @tparam MessageT ROS message type.
 */
AGNOCAST_PUBLIC
template <typename MessageT>
class Publisher : public PublisherBase
{
  template <typename NodeT>
  void constructor_impl(
    NodeT * node, const std::string & topic_name, const rclcpp::QoS & qos,
    const PublisherOptions & options, const PublisherRole role)
  {
    // Gated to message types only — service types pulled in by
    // Service<ServiceT> have no rosidl message name. The empty string
    // signals "skip registry" to initialize_publisher.
    std::string type_name;
    if constexpr (rosidl_generator_traits::is_message<MessageT>::value) {
      type_name = rosidl_generator_traits::name<MessageT>();
    }

    this->init_base(node, topic_name, type_name, qos, options, role);
  }

public:
  using SharedPtr = std::shared_ptr<Publisher<MessageT>>;

  Publisher(
    rclcpp::Node * node, const std::string & topic_name, const rclcpp::QoS & qos,
    const PublisherOptions & options, const PublisherRole role = PublisherRole::Default)
  {
    constructor_impl(node, topic_name, qos, options, role);

    TRACEPOINT(
      agnocast_publisher_init, static_cast<const void *>(this),
      static_cast<const void *>(
        node->get_node_base_interface()->get_shared_rcl_node_handle().get()),
      topic_name_.c_str(), actual_qos_.depth());
  }

  Publisher(
    agnocast::Node * node, const std::string & topic_name, const rclcpp::QoS & qos,
    const PublisherOptions & options = PublisherOptions{},
    const PublisherRole role = PublisherRole::Default)
  {
    constructor_impl(node, topic_name, qos, options, role);

    TRACEPOINT(
      agnocast_publisher_init, static_cast<const void *>(this),
      static_cast<const void *>(get_node_base_address(node)), topic_name_.c_str(),
      actual_qos_.depth());
  }

  /**
   * @brief Allocate a new default-constructed message in shared memory. The caller must either
   * pass the returned pointer to publish() or let it go out of scope (which frees the memory).
   *
   * @return Owned pointer to the newly allocated message in shared memory.
   */
  AGNOCAST_PUBLIC
  ipc_shared_ptr<MessageT> borrow_loaned_message()
  {
    increment_borrowed_publisher_num();
    // Both message construction and allocation of the loan's control block can throw.
    MessageT * ptr = nullptr;
    try {
      ptr = new MessageT();
      return ipc_shared_ptr<MessageT>(ptr, topic_name_, id_);
    } catch (...) {
      decrement_borrowed_publisher_num();
      delete ptr;
      throw;
    }
  }

  /**
   * @brief Publish a message via zero-copy IPC. Ownership is transferred: after this call, the
   * passed-in ipc_shared_ptr and all copies sharing its control block are invalidated —
   * dereferencing them calls std::terminate().
   *
   * @param message Message obtained from borrow_loaned_message(). Must be moved in.
   */
  AGNOCAST_PUBLIC
  void publish(ipc_shared_ptr<MessageT> && message)
  {
    if (!message || !message.matches_topic(topic_name_)) {
      RCLCPP_ERROR(logger, "Invalid message to publish.");
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }

    // Capture raw pointer BEFORE invalidation (get() returns nullptr after invalidation).
    const uint64_t msg_virtual_address = reinterpret_cast<uint64_t>(message.get());

    // Invalidate all references sharing this handle's control block.
    // Any remaining copies held elsewhere will fail-fast on dereference.
    message.invalidate_all_references();

    decrement_borrowed_publisher_num();

    const union ioctl_publish_msg_args publish_msg_args =
      publish_core(this, topic_name_, id_, msg_virtual_address);

    for (uint32_t i = 0; i < publish_msg_args.ret_released_num; i++) {
      MessageT * release_ptr = reinterpret_cast<MessageT *>(publish_msg_args.ret_released_addrs[i]);
      delete release_ptr;
    }

    message.reset();
  }
};

/**
 * @brief A type-erased Agnocast publisher.
 *
 * There are four differences between this and Publisher:
 *
 * 1. borrow_loaned_message() takes a size and returns an ipc_shared_ptr<void> that points to a
 *    shared memory block of the requested size.
 * 2. publish() takes a deleter as well as the message. Because the message is type-erased, the
 *    publisher cannot know how to free it, so the caller must provide a deleter.
 * 3. If a user decides not to publish a borrowed message, they must call cancel_message() with a
 *    deleter to free the memory.
 * 4. The constructor is just a thin wrapper around init_base(). As this class is intended for
 *    internal use only, flexibility is prioritized.
 *
 * NOTE: This is the publisher counterpart of Subscription<void>. This is not implemented as
 * Publisher<void> because there is a clear semantic difference between a typed and type-erased
 * publisher as described above.
 */
class TypeErasedPublisher : public PublisherBase
{
public:
  using SharedPtr = std::shared_ptr<TypeErasedPublisher>;

  TypeErasedPublisher(
    rclcpp::Node * node, const std::string & topic_name, const std::string & topic_type,
    const rclcpp::QoS & qos, const PublisherOptions & options, const PublisherRole role);

  TypeErasedPublisher(
    agnocast::Node * node, const std::string & topic_name, const std::string & topic_type,
    const rclcpp::QoS & qos, const PublisherOptions & options, const PublisherRole role);

  ipc_shared_ptr<void> borrow_loaned_message(size_t size);

  template <typename Deleter>
  void cancel_message(ipc_shared_ptr<void> && message, Deleter && deleter)
  {
    if (!message || !message.matches_topic(topic_name_)) {
      RCLCPP_ERROR(logger, "Invalid message to cancel.");
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }

    void * delete_ptr = message.get();

    message.invalidate_all_references();

    decrement_borrowed_publisher_num();

    deleter(delete_ptr);

    message.reset();
  }

  template <typename Deleter>
  void publish(ipc_shared_ptr<void> && message, Deleter && deleter)
  {
    if (!message || !message.matches_topic(topic_name_)) {
      RCLCPP_ERROR(logger, "Invalid message to publish.");
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }

    const uint64_t msg_virtual_address = reinterpret_cast<uint64_t>(message.get());

    message.invalidate_all_references();

    decrement_borrowed_publisher_num();

    const union ioctl_publish_msg_args publish_msg_args =
      publish_core(this, topic_name_, id_, msg_virtual_address);

    for (uint32_t i = 0; i < publish_msg_args.ret_released_num; i++) {
      void * release_ptr = reinterpret_cast<void *>(publish_msg_args.ret_released_addrs[i]);
      deleter(release_ptr);
    }

    message.reset();
  }
};

/**
 * @brief Mirrors `rclcpp::GenericPublisher` semantics: the topic type is supplied as a
 * runtime string (e.g. "std_msgs/msg/String") rather than a compile-time
 * template argument. The typesupport library is loaded eagerly in the
 * constructor and held for the publisher's lifetime.
 *
 * Messages are passed to `publish()` as `rclcpp::SerializedMessage` objects
 * and are deserialized into Agnocast shared memory within the `publish()` call.
 */
AGNOCAST_PUBLIC
class GenericPublisher : public TypeErasedPublisher
{
  // Keeps the dynamically loaded typesupport and introspection shared libraries
  // (.so) alongside their handles for the lifetime of the publisher.
  std::shared_ptr<rcpputils::SharedLibrary> ts_lib_;
  const rosidl_message_type_support_t * type_support_handle_{nullptr};
  std::shared_ptr<rcpputils::SharedLibrary> ts_lib_introspection_;
  const rosidl_typesupport_introspection_cpp::MessageMembers * members_{nullptr};

  void load_type_support(const std::string & topic_type);

public:
  using SharedPtr = std::shared_ptr<GenericPublisher>;

  AGNOCAST_PUBLIC
  GenericPublisher(
    rclcpp::Node * node, const std::string & topic_name, const std::string & topic_type,
    const rclcpp::QoS & qos, const PublisherOptions & options = PublisherOptions{},
    PublisherRole role = PublisherRole::Default);

  AGNOCAST_PUBLIC
  GenericPublisher(
    agnocast::Node * node, const std::string & topic_name, const std::string & topic_type,
    const rclcpp::QoS & qos, const PublisherOptions & options = PublisherOptions{},
    PublisherRole role = PublisherRole::Default);

  /**
   * @brief Deserialize a serialized message into Agnocast shared memory and
   * publish it via zero-copy IPC.
   *
   * @param serialized_msg Serialized ROS 2 message to deserialize and publish.
   */
  AGNOCAST_PUBLIC
  void publish(const rclcpp::SerializedMessage & serialized_msg);
};

}  // namespace agnocast
