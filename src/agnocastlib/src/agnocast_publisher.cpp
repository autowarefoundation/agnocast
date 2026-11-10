#include "agnocast/agnocast_publisher.hpp"

#include "agnocast/bridge/agnocast_bridge_node.hpp"
#include "agnocast/internal/qos_parameters.hpp"
#include "agnocast/internal/type_registry_writer.hpp"
#include "agnocast/node/agnocast_node.hpp"

#include <rclcpp/typesupport_helpers.hpp>
#include <rosidl_runtime_cpp/message_initialization.hpp>

#include <rcutils/allocator.h>
#include <rmw/rmw.h>
#include <rmw/serialized_message.h>
#include <sys/types.h>

#include <new>
#include <type_traits>

namespace agnocast
{

// Keep the initial-exec TLS model here: it avoids the following infinite recursion that causes a
// SIGSEGV:
// 1. heaphook malloc() is called.
// 2. agnocast_get_borrowed_publisher_num() is called and accesses a thread_local variable.
// 3. __tls_get_addr() is called to resolve the address.
// 4. _dl_resize_dtv() is called to resize the DTV region. This occurs when new .so libraries are
//    loaded via dlopen() and the number of managed TLS variables increases.
// 5. _dl_resize_dtv() calls malloc(), which loops back to step 1.
__attribute__((tls_model("initial-exec"))) thread_local uint32_t borrowed_publisher_num = 0;

extern "C" uint32_t agnocast_get_borrowed_publisher_num()
{
  return borrowed_publisher_num;
}

void increment_borrowed_publisher_num()
{
  borrowed_publisher_num++;
}

void decrement_borrowed_publisher_num()
{
  if (borrowed_publisher_num == 0) {
    RCLCPP_ERROR(
      logger,
      "The number of publish() called exceeds the number of borrow_loaned_message() called.");
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }
  borrowed_publisher_num--;
}

topic_local_id_t initialize_publisher(
  const std::string & topic_name, const std::string & node_name, const rclcpp::QoS & qos,
  const bool is_bridge, const std::string & type_name)
{
  validate_ld_preload();

  // Announce to the per-IPC-namespace discovery agent before the kmod call so
  // the registry line is in place whenever a later snapshot sees the
  // ioctl-side endpoint. Empty `type_name` (e.g. service types) skips this.
  // A service request topic, whose publisher carries the service type for the bridge, stays out.
  if (!type_name.empty() && topic_name.rfind("/AGNOCAST_SRV_", 0) != 0) {
    internal::TypeRegistryWriter::instance().register_type(topic_name, type_name, "pub", node_name);
  }

  union ioctl_add_publisher_args pub_args = {};
  pub_args.topic_name = {topic_name.c_str(), topic_name.size()};
  pub_args.node_name = {node_name.c_str(), node_name.size()};
  // A type name the kernel module cannot hold is left out: the endpoint works as before, and the
  // bridge, which needs the type, skips it (review R7-6).
  const bool type_name_fits = type_name.size() < TYPE_NAME_BUFFER_SIZE;
  const std::string kmod_type_name = type_name_fits ? type_name : std::string();
  // Only with the bridge on: with it off nothing is bridged anyway (review R9 check).
  if (!type_name_fits && get_bridge_mode() == BridgeMode::On) {
    RCLCPP_WARN(
      logger,
      "The type name of '%s' is %zu characters, more than the bridge handles (%d): the topic is "
      "not bridged to ROS 2.",
      topic_name.c_str(), type_name.size(), TYPE_NAME_BUFFER_SIZE - 1);
  }
  pub_args.type_name = {kmod_type_name.c_str(), kmod_type_name.size()};
  pub_args.qos_depth = qos.depth();
  pub_args.qos_is_transient_local = qos.durability() == rclcpp::DurabilityPolicy::TransientLocal;
  pub_args.is_bridge = is_bridge;
  if (ioctl(agnocast_fd, AGNOCAST_ADD_PUBLISHER_CMD, &pub_args) < 0) {
    RCLCPP_ERROR(logger, "AGNOCAST_ADD_PUBLISHER_CMD failed: %s", strerror(errno));
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }

  return pub_args.ret_id;
}

union ioctl_publish_msg_args publish_core(
  [[maybe_unused]] const void * publisher_handle /* for CARET */, const std::string & topic_name,
  const topic_local_id_t publisher_id, const uint64_t msg_virtual_address)
{
  union ioctl_publish_msg_args publish_msg_args = {};
  publish_msg_args.topic_name = {topic_name.c_str(), topic_name.size()};
  publish_msg_args.publisher_id = publisher_id;
  publish_msg_args.msg_virtual_address = msg_virtual_address;

  if (ioctl(agnocast_fd, AGNOCAST_PUBLISH_MSG_CMD, &publish_msg_args) < 0) {
    RCLCPP_ERROR(logger, "AGNOCAST_PUBLISH_MSG_CMD failed: %s", strerror(errno));
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }

  TRACEPOINT(agnocast_publish, publisher_handle, publish_msg_args.ret_entry_id);

  return publish_msg_args;
}

uint32_t get_subscription_count_core(const std::string & topic_name)
{
  union ioctl_get_subscriber_num_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  if (ioctl(agnocast_fd, AGNOCAST_GET_SUBSCRIBER_NUM_CMD, &args) < 0) {
    RCLCPP_ERROR(logger, "AGNOCAST_GET_SUBSCRIBER_NUM_CMD failed: %s", strerror(errno));
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }

  // The kmod leaves bridge subscribers out, and the bridge manager writes only the ROS 2
  // subscribers outside itself.
  return args.ret_other_process_subscriber_num + args.ret_same_process_subscriber_num +
         args.ret_ros2_subscriber_num;
}

uint32_t get_same_process_subscription_count_core(const std::string & topic_name)
{
  union ioctl_get_subscriber_num_args get_subscriber_count_args = {};
  get_subscriber_count_args.topic_name = {topic_name.c_str(), topic_name.size()};
  if (ioctl(agnocast_fd, AGNOCAST_GET_SUBSCRIBER_NUM_CMD, &get_subscriber_count_args) < 0) {
    RCLCPP_ERROR(logger, "AGNOCAST_GET_SUBSCRIBER_NUM_CMD failed: %s", strerror(errno));
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }

  return get_subscriber_count_args.ret_same_process_subscriber_num;
}

template <typename NodeT>
void PublisherBase::init_base(
  NodeT * node, const std::string & topic_name, const std::string & type_name,
  const rclcpp::QoS & qos, const PublisherOptions & options, const PublisherRole role)
{
  if (options.do_always_ros2_publish) {
    RCLCPP_ERROR(
      logger,
      "The 'do_always_ros2_publish' option is deprecated. "
      "Use the AGNOCAST_BRIDGE_MODE environment variable instead.");
  }

  topic_name_ = node->get_node_topics_interface()->resolve_topic_name(topic_name);

  auto node_parameters = node->get_node_parameters_interface();
  actual_qos_ = !options.qos_overriding_options.get_policy_kinds().empty()
                  ? internal::declare_qos_parameters(
                      options.qos_overriding_options, node_parameters, topic_name_, qos,
                      internal::QosOverrideEntity::Publisher)
                  : qos;

  validate_publisher_qos(actual_qos_);

  const bool is_bridge = (role == PublisherRole::BridgeInternal);
  const std::string node_name = node->get_fully_qualified_name();
  id_ = initialize_publisher(topic_name_, node_name, actual_qos_, is_bridge, type_name);
  generate_gid();

  if (role == PublisherRole::Default) {
    if (!type_name.empty()) {
      notify_bridge_of_pubsub(topic_name_);
    } else {
      RCLCPP_ERROR(
        logger,
        "A2R bridge registration is skipped because the type_name is empty (topic: '%s'). "
        "Please make sure to specify the valid message type in normal use case.",
        topic_name_.c_str());
    }
  }
}

template void PublisherBase::init_base<rclcpp::Node>(
  rclcpp::Node *, const std::string &, const std::string &, const rclcpp::QoS &,
  const PublisherOptions &, PublisherRole);
template void PublisherBase::init_base<agnocast::Node>(
  agnocast::Node *, const std::string &, const std::string &, const rclcpp::QoS &,
  const PublisherOptions &, PublisherRole);

void PublisherBase::generate_gid()
{
  constexpr size_t kPidOffset = 2;
  constexpr size_t kHashOffset = 6;
  constexpr size_t kHashSize = 6;
  constexpr size_t kPubIdOffset = 12;

  std::memset(static_cast<void *>(&gid_.data[0]), 0, RMW_GID_STORAGE_SIZE);

  // [0-1]: Agnocast identifier
  gid_.data[0] = 'A';
  gid_.data[1] = 'G';

  // [2-5]: Process ID
  const auto pid = static_cast<uint32_t>(getpid());
  std::memcpy(static_cast<void *>(&gid_.data[kPidOffset]), &pid, sizeof(pid));

  // [6-11]: topic_name hash (upper 6 bytes)
  const uint64_t topic_hash = static_cast<uint64_t>(std::hash<std::string>{}(topic_name_));
  std::memcpy(static_cast<void *>(&gid_.data[kHashOffset]), &topic_hash, kHashSize);

  // [12-15]: publisher id
  std::memcpy(static_cast<void *>(&gid_.data[kPubIdOffset]), &id_, sizeof(id_));

  // [16-23]: reserved

  gid_.implementation_identifier = "agnocast";
}

PublisherBase::~PublisherBase()
{
  if (id_ >= 0) {
    // NOTE: When a publisher is destroyed, subscribers should unmap its memory, but this is not yet
    // implemented. Since multiple publishers in the same process share a mempool, process-level
    // reference counting in kmod is needed. Leaving memory mapped causes no functional issues, so
    // this is left as future work.
    struct ioctl_remove_publisher_args remove_publisher_args
    {
    };
    remove_publisher_args.topic_name = {topic_name_.c_str(), topic_name_.size()};
    remove_publisher_args.publisher_id = id_;
    if (ioctl(agnocast_fd, AGNOCAST_REMOVE_PUBLISHER_CMD, &remove_publisher_args) < 0) {
      RCLCPP_WARN(logger, "Failed to remove publisher (id=%d) from kernel.", id_);
    }
  }
}

TypeErasedPublisher::TypeErasedPublisher(
  rclcpp::Node * node, const std::string & topic_name, const std::string & topic_type,
  const rclcpp::QoS & qos, const agnocast::PublisherOptions & options, const PublisherRole role)
{
  const int64_t init_start = bridge_profile_now_ns();
  this->init_base(node, topic_name, topic_type, qos, options, role);
  last_endpoint_create_profile().init_us = (bridge_profile_now_ns() - init_start) / 1000;

  TRACEPOINT(
    agnocast_publisher_init, static_cast<const void *>(this),
    static_cast<const void *>(node->get_node_base_interface()->get_shared_rcl_node_handle().get()),
    topic_name_.c_str(), actual_qos_.depth());
}

TypeErasedPublisher::TypeErasedPublisher(
  agnocast::Node * node, const std::string & topic_name, const std::string & topic_type,
  const rclcpp::QoS & qos, const agnocast::PublisherOptions & options, const PublisherRole role)
{
  this->init_base(node, topic_name, topic_type, qos, options, role);

  TRACEPOINT(
    agnocast_publisher_init, static_cast<const void *>(this),
    static_cast<const void *>(get_node_base_address(node)), topic_name_.c_str(),
    actual_qos_.depth());
}

ipc_shared_ptr<void> TypeErasedPublisher::borrow_loaned_message(size_t size)
{
  increment_borrowed_publisher_num();
  void * ptr = ::operator new(size);
  return ipc_shared_ptr<void>(ptr, topic_name_, id_);
}

void GenericPublisher::load_type_support(const std::string & topic_type)
{
  // The typesupport functions may throw exceptions if the shared libraries
  // fail to load or an invalid message type name is provided. These
  // exceptions are not handled here, causing the constructor to exit
  // immediately.
  auto & prof = last_endpoint_create_profile();
  int64_t t = bridge_profile_now_ns();
  ts_lib_ = get_typesupport_library_cached(topic_type, "rosidl_typesupport_cpp");
  prof.ts_cpp_us = (bridge_profile_now_ns() - t) / 1000;
  t = bridge_profile_now_ns();
  ts_lib_introspection_ =
    get_typesupport_library_cached(topic_type, "rosidl_typesupport_introspection_cpp");
  prof.ts_introspection_us = (bridge_profile_now_ns() - t) / 1000;
#if RCLCPP_VERSION_MAJOR >= 28
  type_support_handle_ =
    rclcpp::get_message_typesupport_handle(topic_type, "rosidl_typesupport_cpp", *ts_lib_);
  const rosidl_message_type_support_t * introspection_handle =
    rclcpp::get_message_typesupport_handle(
      topic_type, "rosidl_typesupport_introspection_cpp", *ts_lib_introspection_);
#else
  type_support_handle_ =
    rclcpp::get_typesupport_handle(topic_type, "rosidl_typesupport_cpp", *ts_lib_);
  const rosidl_message_type_support_t * introspection_handle = rclcpp::get_typesupport_handle(
    topic_type, "rosidl_typesupport_introspection_cpp", *ts_lib_introspection_);
#endif
  members_ = static_cast<const rosidl_typesupport_introspection_cpp::MessageMembers *>(
    introspection_handle->data);
}

GenericPublisher::GenericPublisher(
  rclcpp::Node * node, const std::string & topic_name, const std::string & topic_type,
  const rclcpp::QoS & qos, const PublisherOptions & options, PublisherRole role)
: TypeErasedPublisher(node, topic_name, topic_type, qos, options, role)
{
  load_type_support(topic_type);
}

GenericPublisher::GenericPublisher(
  agnocast::Node * node, const std::string & topic_name, const std::string & topic_type,
  const rclcpp::QoS & qos, const PublisherOptions & options, PublisherRole role)
: TypeErasedPublisher(node, topic_name, topic_type, qos, options, role)
{
  load_type_support(topic_type);
}

void GenericPublisher::publish(const rclcpp::SerializedMessage & serialized_msg)
{
  // Mirror the pre-conditions checked by rclcpp::SerializationBase::deserialize_message
  // to avoid a SIGSEGV inside rmw_deserialize on malformed input.
  if (serialized_msg.capacity() == 0) {
    RCLCPP_ERROR(
      logger,
      "GenericPublisher::publish: serialized message has capacity of zero; dropping message");
    return;
  }
  if (serialized_msg.size() == 0) {
    RCLCPP_ERROR(
      logger, "GenericPublisher::publish: serialized message has size of zero; dropping message");
    return;
  }

  ipc_shared_ptr<void> message = borrow_loaned_message(members_->size_of_);
  void * ptr = message.get();

  // Invoke the constructor of the message type at ptr.
  // Type-specific initialization is unnecessary because the message object
  // will be immediately populated with data by rmw_deserialize.
  // Perform minimal initialization only.
  members_->init_function(ptr, rosidl_runtime_cpp::MessageInitialization::SKIP);

  const rmw_ret_t ret =
    rmw_deserialize(&serialized_msg.get_rcl_serialized_message(), type_support_handle_, ptr);

  auto deleter = [this](void * release_ptr) {
    members_->fini_function(release_ptr);
    ::operator delete(release_ptr);
  };

  if (ret != RMW_RET_OK) {
    cancel_message(std::move(message), deleter);
    RCLCPP_ERROR(
      logger, "rmw_deserialize failed in GenericPublisher (rmw_ret=%d); dropping message",
      static_cast<int>(ret));
    return;
  }

  TypeErasedPublisher::publish(std::move(message), deleter);
}

}  // namespace agnocast
