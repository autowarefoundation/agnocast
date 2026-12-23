
#include "agnocast/bridge/agnocast_bridge_manager.hpp"

#include "agnocast/agnocast_callback_isolated_executor.hpp"
#include "agnocast/agnocast_ioctl.hpp"
#include "agnocast/agnocast_subscription.hpp"
#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"
#include "agnocast/bridge/agnocast_bridge_node.hpp"
#include "agnocast/bridge/agnocast_bridge_utils.hpp"
#include "agnocast/cie_client_utils.hpp"
#include "agnocast/vendor/rclcpp/generic_client.hpp"
#include "rclcpp/version.h"

#include <sys/prctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <deque>
#include <functional>
#include <iterator>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

namespace agnocast
{

BridgeManager::BridgeManager()
: logger_(rclcpp::get_logger("agnocast_bridge_manager")),
  clock_(std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME)),
  self_ipc_ns_inode_(get_self_ipc_ns_inode()),
  event_loop_(logger_),
  loader_(std::make_shared<BridgeLoader>(logger_))
{
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }

  rclcpp::InitOptions init_options{};
  init_options.shutdown_on_signal = false;
  rclcpp::init(0, nullptr, init_options);

  config_ = load_bridge_config(logger_);
}

BridgeManager::~BridgeManager()
{
  request_shutdown();

  // Join before any member is destroyed: the worker uses container_node_,
  // executor_ and the pending_msgs_ mutex/CV, which live only until this returns.
  if (worker_thread_.joinable()) {
    worker_thread_.join();
  }

  if (graph_watch_thread_.joinable()) {
    graph_watch_thread_.join();
  }

  if (executor_thread_.joinable()) {
    executor_thread_.join();
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
}

void BridgeManager::run()
{
  constexpr int EVENT_LOOP_TIMEOUT_MS = 1000;

  std::string proc_name = "agno_pbr_" + std::to_string(getpid());
  prctl(PR_SET_NAME, proc_name.c_str(), 0, 0, 0);

  start_ros_execution();
  start_worker_thread();

  event_loop_.set_message_handler(
    [this](const void * data, std::size_t size) { this->parse_and_enqueue(data, size); });
  event_loop_.set_signal_handler([this]() { this->on_signal(); });
  event_loop_.set_socket_handler([]() { return BridgeManager::on_socket_request(); });

  while (!shutdown_requested_) {
    if (!event_loop_.spin_once(EVENT_LOOP_TIMEOUT_MS)) {
      RCLCPP_ERROR(logger_, "Event loop spin failed.");
      request_shutdown();
      break;
    }
  }
  // The addresses are given up before the threads are joined, which can take a while: the kernel
  // module may already have started the next manager for this IPC namespace and domain, which
  // binds them (see bind_bridge_address()).
  event_loop_.close_sockets();
}

void BridgeManager::worker_loop()
{
  // Also the maintenance polling interval, not just a safety net for the CV: the
  // sweep below must run periodically (bridge teardown, the ROS 2 side of the bridges) even
  // while no message arrives. Do not drop it in favour of a plain wait().
  constexpr auto WORKER_TIMEOUT = std::chrono::milliseconds(1000);
  auto next_sweep = std::chrono::steady_clock::now() + WORKER_TIMEOUT;

  while (!shutdown_requested_) {
    std::deque<BridgeMsg> batch;
    bool graph_changed = false;
    {
      std::unique_lock<std::mutex> lk(pending_msgs_mtx_);
      pending_msgs_cv_.wait_until(lk, next_sweep, [this]() {
        return shutdown_requested_.load(std::memory_order_relaxed) || !pending_msgs_.empty() ||
               ros2_graph_changed_;
      });
      batch.swap(pending_msgs_);
      graph_changed = ros2_graph_changed_;
      ros2_graph_changed_ = false;
    }

    // Before the sweep too, which does not update the counts this compares with: one left stale
    // would hide a later subscriber.
    if (graph_changed && !shutdown_requested_.load(std::memory_order_relaxed)) {
      start_waiting_a2r_receivers();
    }
    // Woken by the ROS 2 graph only. The sweep keeps its time, however often the graph changes.
    if (batch.empty() && std::chrono::steady_clock::now() < next_sweep) {
      continue;
    }

    for (const auto & msg : batch) {
      if (shutdown_requested_.load(std::memory_order_relaxed)) {
        break;
      }
      dispatch_bridge_message(msg);
    }

    // Gate the creating steps and re-check between them: each can dlopen a plugin
    // and build DDS entities, so shutdown may arrive mid-sweep. The reclaiming
    // steps are left ungated; letting them finish keeps the state consistent.
    const auto shutting_down = [this]() {
      return shutdown_requested_.load(std::memory_order_relaxed);
    };

    if (shutting_down()) {
      break;
    }
    sync_pubsub_bridges();

    if (shutting_down()) {
      break;
    }
    sync_r2a_services();

    if (shutting_down()) {
      break;
    }
    constexpr auto A2R_SERVICE_SYNC_INTERVAL = std::chrono::seconds(1);
    const auto now = std::chrono::steady_clock::now();
    if (a2r_service_sync_due_ || now - last_a2r_service_sync_ >= A2R_SERVICE_SYNC_INTERVAL) {
      a2r_service_sync_due_ = false;
      last_a2r_service_sync_ = now;
      learn_services_from_kmod();
      sync_a2r_services();
    }

    check_and_request_shutdown();
    next_sweep = std::chrono::steady_clock::now() + WORKER_TIMEOUT;
  }
}

void BridgeManager::graph_watch_loop()
{
  // Keeps a burst of changes, such as many nodes starting at once, from waking the worker for each.
  // The change for a node wakes the worker, and the one for its subscriber comes some 20 to 30 ms
  // later: with an interval longer than that, the subscriber waits for the rest of it and misses
  // messages meanwhile (one of a 10 Hz topic with 100 ms).
  constexpr auto GRAPH_WAKE_INTERVAL = std::chrono::milliseconds(10);
  // How long a shutdown may wait for this thread.
  constexpr auto WAIT_TIMEOUT = std::chrono::milliseconds(200);

  try {
    // Not graph_event_, which the worker clears.
    const auto event = container_node_->get_graph_event();
    while (!shutdown_requested_) {
      container_node_->wait_for_graph_change(event, WAIT_TIMEOUT);
      if (!event->check_and_clear()) {
        continue;
      }
      {
        std::lock_guard<std::mutex> lk(pending_msgs_mtx_);
        ros2_graph_changed_ = true;
      }
      pending_msgs_cv_.notify_one();
      // A change meanwhile stays in the event, for the next wait.
      std::this_thread::sleep_for(GRAPH_WAKE_INTERVAL);
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      logger_,
      "Failed to wait for a change of the ROS 2 graph: %s. A new ROS 2 subscriber may miss up to "
      "1 s of messages from now on",
      e.what());
  }
}

void BridgeManager::start_ros_execution()
{
  const std::string node_name = get_bridge_node_name(self_ipc_ns_inode_);
  container_node_ = std::make_shared<rclcpp::Node>(node_name);
  graph_event_ = container_node_->get_graph_event();

  // We must not use single-threaded executors because of how service bridges work. Service bridges
  // require two callback groups to execute concurrently. If a single-threaded executor is used, it
  // can deadlock. See the service bridge implementation for details.
  executor_ = std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>();
  executor_->add_node(container_node_);

  executor_thread_ = std::thread([this]() {
    try {
      this->executor_->spin();
    } catch (const std::exception & e) {
      if (ioctl(agnocast_fd, AGNOCAST_NOTIFY_BRIDGE_SHUTDOWN_CMD) < 0) {
        RCLCPP_ERROR(logger_, "Failed to notify bridge shutdown: %s", strerror(errno));
      }
      request_shutdown();
      RCLCPP_ERROR(logger_, "Executor Thread CRASHED: %s", e.what());
    }
  });
}

void BridgeManager::start_worker_thread()
{
  worker_thread_ = std::thread([this]() { this->worker_loop(); });
  // It only makes an A2R receiver start sooner, so the manager goes on without it.
  try {
    graph_watch_thread_ = std::thread([this]() { this->graph_watch_loop(); });
  } catch (const std::system_error & e) {
    RCLCPP_WARN(
      logger_,
      "Failed to start the thread that waits for a change of the ROS 2 graph: %s. A new ROS 2 "
      "subscriber may miss up to 1 s of messages",
      e.what());
  }
}

void BridgeManager::parse_and_enqueue(const void * data, std::size_t size)
{
  if (shutdown_requested_.load(std::memory_order_relaxed)) {
    return;
  }

  if (size < offsetof(BridgeMsg, payload)) {
    RCLCPP_WARN(
      logger_,
      "bridge msg too small to carry a discriminator: got %zu bytes, expected at least %zu", size,
      offsetof(BridgeMsg, payload));
    return;
  }

  BridgeMsg msg{};
  const size_t copy_size = std::min(size, sizeof(BridgeMsg));
  std::memcpy(&msg, data, copy_size);

  const auto validate_variant_size = [&](size_t expected) -> bool {
    if (size < expected) {
      RCLCPP_WARN(
        logger_, "bridge msg (type=%u) truncated: got %zu bytes, expected at least %zu",
        static_cast<uint32_t>(msg.type), size, expected);
      return false;
    }
    return true;
  };

  switch (msg.type) {
    case BridgeMsgType::Service:
      if (!validate_variant_size(bridge_msg_wire_size<BridgeMsgServicePayload>())) {
        return;
      }
      break;
    case BridgeMsgType::Wake:
      if (!validate_variant_size(BRIDGE_WAKE_MSG_SIZE)) {
        return;
      }
      break;
    case BridgeMsgType::DaemonPubSub:
      if (!validate_variant_size(bridge_msg_wire_size<BridgeMsgDaemonPubSubPayload>())) {
        return;
      }
      break;
    case BridgeMsgType::DaemonService:
      if (!validate_variant_size(bridge_msg_wire_size<BridgeMsgDaemonServicePayload>())) {
        return;
      }
      break;
    default:
      RCLCPP_WARN(
        logger_, "Received bridge message with unknown type: %u", static_cast<uint32_t>(msg.type));
      return;
  }

  constexpr size_t PENDING_MSGS_WARN_THRESHOLD = 2000;
  bool exceeded_threshold = false;
  {
    std::lock_guard<std::mutex> lk(pending_msgs_mtx_);
    pending_msgs_.push_back(msg);
    exceeded_threshold = pending_msgs_.size() > PENDING_MSGS_WARN_THRESHOLD;
  }
  pending_msgs_cv_.notify_one();

  if (exceeded_threshold) {
    constexpr int BACKLOG_WARN_INTERVAL_MS = 10000;
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, BACKLOG_WARN_INTERVAL_MS,
      "Pending bridge message backlog exceeded %zu; worker thread may not be keeping up.",
      PENDING_MSGS_WARN_THRESHOLD);
  }
}

namespace
{

// The services every agnocast::Node makes for its parameters.
bool is_parameter_service(const std::string & service_name, const std::string & service_type)
{
  static const std::array<std::pair<std::string, std::string>, 6> PARAMETER_SERVICES = {{
    {"/get_parameters", "rcl_interfaces/srv/GetParameters"},
    {"/get_parameter_types", "rcl_interfaces/srv/GetParameterTypes"},
    {"/set_parameters", "rcl_interfaces/srv/SetParameters"},
    {"/set_parameters_atomically", "rcl_interfaces/srv/SetParametersAtomically"},
    {"/describe_parameters", "rcl_interfaces/srv/DescribeParameters"},
    {"/list_parameters", "rcl_interfaces/srv/ListParameters"},
  }};
  return std::any_of(PARAMETER_SERVICES.begin(), PARAMETER_SERVICES.end(), [&](const auto & entry) {
    const std::string & suffix = entry.first;
    return service_type == entry.second && service_name.size() > suffix.size() &&
           service_name.compare(service_name.size() - suffix.size(), suffix.size(), suffix) == 0;
  });
}

}  // namespace

void BridgeManager::dispatch_bridge_message(const BridgeMsg & msg)
{
  switch (msg.type) {
    case BridgeMsgType::Service: {
      const auto & payload = msg.payload.service;
      if (payload.direction == BridgeDirection::ROS2_TO_AGNOCAST) {
        show_service(payload);
      } else {
        show_a2r_client(payload);
      }
      // A new Agnocast service may take a name an A2R service bridge holds.
      a2r_service_sync_due_ = true;
      break;
    }
    case BridgeMsgType::DaemonPubSub: {
      // The discovery agent found an Agnocast endpoint on the other side in another IPC namespace
      // of the domain: for A2R, a subscriber of a topic this namespace publishes; for R2A, a
      // publisher of one it subscribes to. Taken as a ROS 2 endpoint outside the bridges by a group
      // that waits for one (see sync_pubsub_bridges()), and not as an order to make a group: the
      // bridge of the other namespace is not counted as one, so without this two namespaces would
      // wait for each other. The agent tells it every second while it holds.
      const auto & payload = msg.payload.daemon_pubsub;
      const std::string topic_name(
        static_cast<const char *>(payload.topic_name),
        strnlen(static_cast<const char *>(payload.topic_name), sizeof(payload.topic_name)));
      const bool is_r2a = payload.direction == BridgeDirection::ROS2_TO_AGNOCAST;
      if (gossip_peers_.note(topic_name, is_r2a, std::chrono::steady_clock::now())) {
        new_gossip_topics_.insert(topic_name);
      }
      break;
    }
    case BridgeMsgType::Wake:
    case BridgeMsgType::DaemonService:
      // Wake: the endpoints are read from the kernel module on every pass of the worker loop; the
      // message only wakes the worker, so that a new endpoint is bridged without waiting.
      // DaemonService: nothing to do: the daemon asks for the R2A bridge of a service that an
      // Agnocast service in another IPC namespace waits for, and every R2A service bridge is made
      // up front.
      break;
    default: {
      // parse_and_enqueue() must reject every unknown type before enqueuing,
      // so reaching here means the two switches drifted out of sync.
      RCLCPP_ERROR(
        logger_,
        "Agnocast internal implementation error: dispatch_bridge_message got unknown type %u",
        static_cast<uint32_t>(msg.type));
      break;
    }
  }
}

void BridgeManager::request_shutdown()
{
  // Write the flag under the same mutex that the worker's cv predicate reads.
  // Without this pairing, a shutdown could be missed if the worker evaluates
  // the predicate just before this store and then sleeps.
  {
    std::lock_guard<std::mutex> lk(pending_msgs_mtx_);
    shutdown_requested_ = true;
  }
  pending_msgs_cv_.notify_all();

  if (executor_) {
    executor_->cancel();
  }

  // Wake up the event loop immediately so that spin_once() returns and the run() loop can observe
  // shutdown_requested_.
  event_loop_.wakeup();
}

void BridgeManager::on_signal()
{
  if (ioctl(agnocast_fd, AGNOCAST_NOTIFY_BRIDGE_SHUTDOWN_CMD) < 0) {
    RCLCPP_ERROR(logger_, "Failed to notify bridge shutdown: %s", strerror(errno));
  }
  request_shutdown();
}

std::string BridgeManager::on_socket_request()
{
  static const std::string response = R"({"pid":)" + std::to_string(getpid()) + "}";
  return response;
}

namespace
{

// Every Agnocast service request and response topic starts with this (see
// create_service_request_topic_name() and create_service_response_topic_name()).
constexpr const char * SERVICE_TOPIC_PREFIX = "/AGNOCAST_SRV_";
constexpr int LIST_FAILURE_WARN_INTERVAL_MS = 10000;
// The first sizes of the buffers below, grown on -ENOBUFS.
constexpr size_t INITIAL_TOPIC_NUM = 256;
constexpr size_t INITIAL_ENDPOINT_NUM = 16;

struct ListedTopic
{
  std::string name;
  uint32_t domain_id;
};

// Called only from the worker thread. The buffers are kept and grown on -ENOBUFS.
// The list holds every topic of the IPC namespace, of all domains and service topics included,
// and fails as a whole past MAX_TOPIC_NUM topics, as it does for agnocast_ioctl_wrapper's list.
std::vector<ListedTopic> list_agnocast_topics(bool & ok)
{
  static std::vector<char> names(INITIAL_TOPIC_NUM * TOPIC_NAME_BUFFER_SIZE);
  static std::vector<uint32_t> domains(INITIAL_TOPIC_NUM);
  ok = false;
  for (;;) {
    union ioctl_topic_list_args args = {};
    args.topic_name_buffer_addr = reinterpret_cast<uint64_t>(names.data());
    args.domain_id_buffer_addr = reinterpret_cast<uint64_t>(domains.data());
    args.topic_name_buffer_size = static_cast<uint32_t>(domains.size());
    if (ioctl(agnocast_fd, AGNOCAST_GET_TOPIC_LIST_CMD, &args) == 0) {
      std::vector<ListedTopic> topics;
      topics.reserve(args.ret_topic_num);
      for (uint32_t i = 0; i < args.ret_topic_num; i++) {
        const char * name = &names[static_cast<size_t>(i) * TOPIC_NAME_BUFFER_SIZE];
        topics.push_back({std::string(name, strnlen(name, TOPIC_NAME_BUFFER_SIZE)), domains[i]});
      }
      ok = true;
      return topics;
    }
    if (errno != ENOBUFS || domains.size() >= MAX_TOPIC_NUM) {
      return {};
    }
    const size_t size = std::min(domains.size() * 4, static_cast<size_t>(MAX_TOPIC_NUM));
    names.resize(size * TOPIC_NAME_BUFFER_SIZE);
    domains.resize(size);
  }
}

// Called only from the worker thread. The buffer is kept and grown on -ENOBUFS.
std::vector<topic_endpoint_ret> get_topic_endpoints(
  const std::string & topic_name, uint32_t domain_id, bool & ok, uint64_t & topic_generation)
{
  constexpr size_t MAX_ENDPOINT_NUM = MAX_PUBLISHER_NUM + MAX_SUBSCRIBER_NUM;
  static std::vector<topic_endpoint_ret> buffer(INITIAL_ENDPOINT_NUM);
  ok = false;
  for (;;) {
    union ioctl_topic_endpoints_args args = {};
    args.topic_name = {topic_name.c_str(), topic_name.size()};
    args.endpoint_ret_buffer_addr = reinterpret_cast<uint64_t>(buffer.data());
    args.endpoint_ret_buffer_size = static_cast<uint32_t>(buffer.size());
    args.domain_id = domain_id;
    if (ioctl(agnocast_fd, AGNOCAST_GET_TOPIC_ENDPOINTS_CMD, &args) == 0) {
      ok = true;
      topic_generation = args.ret_topic_generation;
      return {buffer.begin(), buffer.begin() + args.ret_endpoint_num};
    }
    if (errno != ENOBUFS || buffer.size() >= MAX_ENDPOINT_NUM) {
      return {};
    }
    buffer.resize(std::min(buffer.size() * 4, MAX_ENDPOINT_NUM));
  }
}

// Writes the topic's ROS 2 subscribers and publishers outside the bridge, so that the Agnocast
// publishers and subscriptions count them.
void write_ros2_nums(const std::string & topic_name, uint32_t subscribers, uint32_t publishers)
{
  struct ioctl_set_ros2_subscriber_num_args sub_args = {};
  sub_args.topic_name = {topic_name.c_str(), topic_name.size()};
  sub_args.ros2_subscriber_num = subscribers;
  if (ioctl(agnocast_fd, AGNOCAST_SET_ROS2_SUBSCRIBER_NUM_CMD, &sub_args) < 0) {
    throw std::runtime_error(
      std::string("AGNOCAST_SET_ROS2_SUBSCRIBER_NUM_CMD failed: ") + strerror(errno));
  }
  struct ioctl_set_ros2_publisher_num_args pub_args = {};
  pub_args.topic_name = {topic_name.c_str(), topic_name.size()};
  pub_args.ros2_publisher_num = publishers;
  if (ioctl(agnocast_fd, AGNOCAST_SET_ROS2_PUBLISHER_NUM_CMD, &pub_args) < 0) {
    throw std::runtime_error(
      std::string("AGNOCAST_SET_ROS2_PUBLISHER_NUM_CMD failed: ") + strerror(errno));
  }
}

RequestTopicView view_request_topic(const std::string & service_name)
{
  RequestTopicView view;
  uint64_t generation = 0;
  const auto endpoints = get_topic_endpoints(
    create_service_request_topic_name(service_name), get_ros_domain_id(), view.ok, generation);
  uint32_t server_depth = 0;
  bool server_reliable = false;
  for (const auto & ep : endpoints) {
    if (ep.is_bridge) {
      auto & id = ep.is_publisher ? view.bridge_client_id : view.bridge_server_id;
      id = std::max(id, ep.id);
      continue;
    }
    if (ep.is_publisher) {
      view.clients++;
      view.client_depth_sum = static_cast<uint32_t>(std::min<uint64_t>(
        static_cast<uint64_t>(view.client_depth_sum) + ep.qos_depth, BRIDGE_QOS_DEPTH_MAX));
      continue;
    }
    view.servers++;
    server_depth = std::max(server_depth, ep.qos_depth);
    server_reliable = server_reliable || ep.qos_is_reliable;
  }
  if (view.servers > 0) {
    view.server_qos = rclcpp::QoS(std::max<uint32_t>(server_depth, 1))
                        .durability(rclcpp::DurabilityPolicy::Volatile)
                        .reliability(
                          server_reliable ? rclcpp::ReliabilityPolicy::Reliable
                                          : rclcpp::ReliabilityPolicy::BestEffort);
  }
  return view;
}

// Routes a bridge endpoint to the Agnocast endpoints of its group, and pauses or resumes a
// receiver. An endpoint that is not routed would carry the whole topic: a bridge publisher would
// reach every group's subscribers, and a receiver made paused would stay so. The group's Agnocast
// endpoints count ros2_peer_num ROS 2 endpoints as their own.
void route_to_group(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, const BridgeGroup & group,
  uint32_t ros2_peer_num, bool paused = false)
{
  struct ioctl_set_bridge_route_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  args.id = id;
  args.is_publisher = is_publisher;
  args.paused = paused;
  args.by_qos = true;
  args.qos_is_transient_local = group.qos_is_transient_local;
  args.qos_is_reliable = group.qos_is_reliable;
  args.qos_depth = group.qos_depth;
  args.ros2_peer_num = ros2_peer_num;
  if (ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_ROUTE_CMD, &args) < 0) {
    throw std::runtime_error(
      std::string("AGNOCAST_SET_BRIDGE_ROUTE_CMD failed: ") + strerror(errno));
  }
}

// Routes the bridge endpoint of a part: to its group, or, for a static-QoS group, the only one of
// its topic and direction, to the whole topic.
void route_part(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, const BridgeGroup & group,
  bool static_qos, uint32_t ros2_peer_num, bool paused = false)
{
  if (!static_qos) {
    route_to_group(topic_name, id, is_publisher, group, ros2_peer_num, paused);
    return;
  }
  struct ioctl_set_bridge_route_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  args.id = id;
  args.is_publisher = is_publisher;
  args.paused = paused;
  args.by_qos = false;
  args.ros2_peer_num = ros2_peer_num;
  if (ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_ROUTE_CMD, &args) < 0) {
    throw std::runtime_error(
      std::string("AGNOCAST_SET_BRIDGE_ROUTE_CMD failed: ") + strerror(errno));
  }
}

// Changes the depth of a bridge endpoint in the kernel module, in place: a new endpoint would take
// a new topic-local id. Returns the error, or an empty string.
std::string set_bridge_depth(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, uint32_t depth,
  bool transient_local)
{
  struct ioctl_set_bridge_qos_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  args.id = id;
  args.is_publisher = is_publisher;
  args.qos_is_transient_local = transient_local;
  args.qos_depth = depth;
  if (ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_QOS_CMD, &args) < 0) {
    return strerror(errno);
  }
  return "";
}

// Pauses or resumes a bridge subscriber that carries its whole topic, such as an A2R service
// bridge's request subscriber. Returns the error, or an empty string.
std::string set_bridge_paused(const std::string & topic_name, topic_local_id_t id, bool paused)
{
  struct ioctl_set_bridge_route_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  args.id = id;
  args.is_publisher = false;
  args.paused = paused;
  args.by_qos = false;
  if (ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_ROUTE_CMD, &args) < 0) {
    return strerror(errno);
  }
  return "";
}

// A depth the kernel module takes for a bridge endpoint: at least 1, at most BRIDGE_QOS_DEPTH_MAX.
uint32_t bridge_depth(uint64_t depth)
{
  return static_cast<uint32_t>(std::clamp<uint64_t>(depth, 1, BRIDGE_QOS_DEPTH_MAX));
}

// The QoS of the ROS 2 endpoint of a group's part: the group's QoS. DDS has no depth 0.
rclcpp::QoS group_ros2_qos(const BridgeGroup & group)
{
  rclcpp::QoS qos{rclcpp::KeepLast(std::max<uint32_t>(group.qos_depth, 1))};
  // An A2R writer is reliable, so that both reliable and best-effort ROS 2 subscribers match it.
  if (!group.is_r2a || group.qos_is_reliable) {
    qos.reliable();
  } else {
    qos.best_effort();
  }
  if (group.qos_is_transient_local) {
    // A transient-local A2R group has one writer per Agnocast publisher (see
    // PublisherWriterTable), each keeping that publisher's history.
    qos.transient_local();
  }
  return qos;
}

// The QoS of the Agnocast endpoint of a group's part, which has no reliability.
rclcpp::QoS group_agnocast_qos(const BridgeGroup & group)
{
  rclcpp::QoS qos{rclcpp::KeepLast(std::max<uint32_t>(group.qos_depth, 1))};
  if (group.qos_is_transient_local) {
    qos.transient_local();
  }
  return qos;
}

// The QoS as it is put in the CIE callback group IDs of a part (see bridge_group_label()).
std::string part_label(const BridgeGroup & group, const BridgePartQos & qos)
{
  return qos.ros2 ? "@Static" : bridge_group_label(group);
}

// The callback of an R2A reader. Humble takes only a callback of
// std::shared_ptr<SerializedMessage>, and Jazzy deep-copies the message for one, but not for a
// callback of a const reference.
template <typename Relay>
auto r2a_reader_callback(Relay relay)
{
#if RCLCPP_VERSION_MAJOR >= 28
  return [relay](const rclcpp::SerializedMessage & msg) { relay(msg); };
#else
  return [relay](const std::shared_ptr<rclcpp::SerializedMessage> & msg) { relay(*msg); };
#endif
}

}  // namespace

void BridgeManager::sync_pubsub_bridges()
{
  bool listed = false;
  const auto topics = list_agnocast_topics(listed);
  if (!listed) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, LIST_FAILURE_WARN_INTERVAL_MS, "Failed to list the Agnocast topics: %s",
      strerror(errno));
    return;
  }

  const uint32_t own_domain = get_ros_domain_id();
  const auto sync_start = std::chrono::steady_clock::now();
  // check_and_clear() first: a change of the graph during this sync is then seen by the next one.
  const bool graph_changed = graph_event_ && graph_event_->check_and_clear();
  constexpr auto WAITING_CHECK_INTERVAL = std::chrono::seconds(1);
  const bool waiting_check_due =
    graph_changed || sync_start - last_waiting_check_ >= WAITING_CHECK_INTERVAL;
  if (waiting_check_due) {
    last_waiting_check_ = sync_start;
  }
  gossip_peers_.expire(sync_start);
  // The parts that are to stay.
  std::set<PartKey> wanted;
  std::set<std::string> new_topics;
  const auto keep_parts_of = [this, &wanted](const std::string & topic_name) {
    for (const auto & entry : r2a_parts_) {
      if (entry.first.first == topic_name) {
        wanted.insert(entry.first);
      }
    }
    for (const auto & entry : a2r_parts_) {
      if (entry.first.first == topic_name) {
        wanted.insert(entry.first);
      }
    }
    for (const auto & entry : failed_parts_) {
      if (entry.first.first == topic_name) {
        wanted.insert(entry.first);
      }
    }
  };
  for (const auto & topic : topics) {
    // The topics of the Agnocast services carry their requests and responses within Agnocast; the
    // service bridges handle them.
    if (topic.domain_id != own_domain || topic.name.rfind(SERVICE_TOPIC_PREFIX, 0) == 0) {
      continue;
    }

    bool ok = false;
    uint64_t generation = 0;
    const auto listed_at = std::chrono::steady_clock::now();
    const auto endpoints = get_topic_endpoints(topic.name, own_domain, ok, generation);
    if (!ok) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, LIST_FAILURE_WARN_INTERVAL_MS, "Failed to list the endpoints of '%s': %s",
        topic.name.c_str(), strerror(errno));
      // The parts are kept until the endpoints can be read again.
      keep_parts_of(topic.name);
      continue;
    }

    // A direction with its ROS 2 QoS in the static config has one group for all its endpoints.
    const BridgeTopicConfig * topic_config = config_.find(topic.name);
    const auto static_qos_of = [topic_config](bool is_r2a) -> const BridgeQosOverride * {
      if (topic_config == nullptr) {
        return nullptr;
      }
      const auto & written = is_r2a ? topic_config->r2a_qos : topic_config->a2r_qos;
      return written ? &*written : nullptr;
    };
    std::map<BridgeGroup, std::string> groups;
    std::map<bool, StaticGroupPeers> static_peers;
    for (const auto & [group, message_type] : group_bridge_endpoints(endpoints)) {
      if (static_qos_of(group.is_r2a) == nullptr) {
        groups.emplace(group, message_type);
        continue;
      }
      groups.emplace(BridgeGroup{group.is_r2a, STATIC_GROUP_DEPTH, false, false}, message_type);
      static_peers[group.is_r2a].add(group);
    }

    // A topic not made at startup gets a group once there is a ROS 2 endpoint outside the bridges
    // on the other side (see gossip_peers_): a publisher for R2A, a subscriber for A2R. Once made,
    // the group stays while its Agnocast endpoints do, as one made at startup: its A2R receiver is
    // paused while no ROS 2 subscriber is there, and a ROS 2 endpoint coming and going does not
    // make it again each time. The bridges' ROS 2 endpoints, of every IPC namespace, are not
    // counted: another namespace is known by the discovery agent instead.
    const bool up_front = config_.creates_up_front(topic.name);
    const bool waiting_check = waiting_check_due || new_gossip_topics_.count(topic.name) > 0;
    std::optional<bool> plain_ros2_publisher;
    std::optional<bool> plain_ros2_subscriber;
    const auto has_other_side = [&](bool is_r2a) {
      if (gossip_peers_.has(topic.name, is_r2a)) {
        return true;
      }
      const auto is_plain = [](const rclcpp::TopicEndpointInfo & info) {
        return info.node_name().rfind(BRIDGE_NODE_NAME_PREFIX, 0) != 0;
      };
      auto & found = is_r2a ? plain_ros2_publisher : plain_ros2_subscriber;
      if (!found) {
        // A failed graph query must not end the worker thread, and with it the manager. Taken as
        // no other side: only a group not yet made asks, so nothing is dropped, and the waiting
        // check asks again within a second.
        try {
          const auto infos = is_r2a ? container_node_->get_publishers_info_by_topic(topic.name)
                                    : container_node_->get_subscriptions_info_by_topic(topic.name);
          found = std::any_of(infos.begin(), infos.end(), is_plain);
        } catch (const std::exception & e) {
          RCLCPP_WARN(
            logger_, "Failed to look up the ROS 2 %s of '%s': %s",
            is_r2a ? "publishers" : "subscribers", topic.name.c_str(), e.what());
          found = false;
        }
      }
      return *found;
    };

    for (const auto & [group, message_type] : groups) {
      const PartKey key{topic.name, group};

      // The group came back with another type within one sync. Its generation is the same, since
      // the parts' own endpoints keep the topic: left out, its parts are dropped below and made
      // again with the new type next sync.
      const std::string * made_type = nullptr;
      if (group.is_r2a) {
        const auto it = r2a_parts_.find(key);
        made_type = it != r2a_parts_.end() ? &it->second.message_type : nullptr;
      } else {
        const auto it = a2r_parts_.find(key);
        made_type = it != a2r_parts_.end() ? &it->second.message_type : nullptr;
      }
      if (made_type != nullptr && *made_type != message_type) {
        RCLCPP_INFO(
          logger_, "'%s' is now %s (was %s); making its %s bridge again", topic.name.c_str(),
          message_type.c_str(), made_type->c_str(), group.is_r2a ? "R2A" : "A2R");
        continue;
      }
      const bool made = made_type != nullptr || failed_parts_.count(key) > 0;
      // A structured binding cannot be captured before C++20.
      const bool is_r2a = group.is_r2a;
      if (!makes_bridge_group(
            up_front, made, waiting_check, [&] { return has_other_side(is_r2a); })) {
        continue;
      }
      wanted.insert(key);

      // Parts made for an earlier generation of the topic are made again.
      if (group.is_r2a) {
        const auto it = r2a_parts_.find(key);
        if (it != r2a_parts_.end()) {
          if (it->second.topic_generation == generation) {
            if (it->second.qos.ros2) {
              deepen_static_r2a_sender(key, it->second, static_peers.at(true));
            }
            continue;
          }
          stop_group(it->second.reader_group);
          r2a_parts_.erase(it);
        }
      } else {
        const auto it = a2r_parts_.find(key);
        if (it != a2r_parts_.end()) {
          if (it->second.topic_generation == generation) {
            if (
              it->second.qos.ros2 && deepen_static_a2r_group(it->second, static_peers.at(false))) {
              new_topics.insert(topic.name);
            }
            continue;
          }
          stop_group(it->second.receiver_group);
          a2r_parts_.erase(it);
        }
      }

      auto failed = failed_parts_.find(key);
      if (failed != failed_parts_.end() && failed->second.topic_generation != generation) {
        failed_parts_.erase(failed);
        failed = failed_parts_.end();
      }
      if (failed != failed_parts_.end() && !retry_due(failed->second.retry)) {
        continue;
      }
      const BridgeQosOverride * written = static_qos_of(group.is_r2a);
      const PartQos qos = written != nullptr
                            ? static_part_qos(*written, group.is_r2a, static_peers.at(group.is_r2a))
                            : PartQos{group, std::nullopt};
      if (create_pubsub_parts(key, message_type, generation, qos)) {
        new_topics.insert(topic.name);
      }
    }

    // The writers of the topic's transient-local A2R groups follow the groups' publishers.
    for (auto it = a2r_parts_.lower_bound({topic.name, BridgeGroup{}});
         it != a2r_parts_.end() && it->first.first == topic.name; ++it) {
      if (!it->second.pub_writers || wanted.count(it->first) == 0) {
        continue;
      }
      std::set<topic_local_id_t> publisher_ids;
      const bool static_qos = it->second.qos.ros2.has_value();
      for (const auto & ep : endpoints) {
        if (
          ep.is_publisher && !ep.is_bridge &&
          (static_qos || (!(bridge_group_of(ep) < it->first.second) &&
                          !(it->first.second < bridge_group_of(ep))))) {
          publisher_ids.insert(ep.id);
        }
      }
      sync_pub_writers(it->first, it->second, publisher_ids, listed_at);
      mark_matched_writers(it->first, it->second);
    }
  }

  for (auto it = r2a_parts_.begin(); it != r2a_parts_.end();) {
    if (wanted.count(it->first) > 0) {
      ++it;
      continue;
    }
    stop_group(it->second.reader_group);
    it = r2a_parts_.erase(it);
  }
  for (auto it = a2r_parts_.begin(); it != a2r_parts_.end();) {
    if (wanted.count(it->first) > 0) {
      ++it;
      continue;
    }
    stop_group(it->second.receiver_group);
    it = a2r_parts_.erase(it);
  }
  for (auto it = failed_parts_.begin(); it != failed_parts_.end();) {
    it = wanted.count(it->first) > 0 ? std::next(it) : failed_parts_.erase(it);
  }

  new_gossip_topics_.clear();

  constexpr auto ROS2_FULL_SYNC_INTERVAL = std::chrono::seconds(5);
  const auto now = std::chrono::steady_clock::now();
  const bool full_sync = graph_changed || now - last_full_ros2_sync_ >= ROS2_FULL_SYNC_INTERVAL;
  if (full_sync) {
    last_full_ros2_sync_ = now;
    warn_if_node_name_shared();
  }
  std::set<std::string> bridged_topics;
  // Topics with an A2R receiver to try again.
  std::set<std::string> receiver_retries;
  for (const auto & entry : r2a_parts_) {
    bridged_topics.insert(entry.first.first);
  }
  for (const auto & entry : a2r_parts_) {
    bridged_topics.insert(entry.first.first);
    const auto & retry = entry.second.receiver_retry;
    if (retry.failures > 0 && retry_due(retry)) {
      receiver_retries.insert(entry.first.first);
    }
  }
  for (const auto & topic_name : bridged_topics) {
    const auto failed = failed_ros2_syncs_.find(topic_name);
    const bool due = full_sync || new_topics.count(topic_name) > 0 ||
                     (failed != failed_ros2_syncs_.end() && retry_due(failed->second)) ||
                     receiver_retries.count(topic_name) > 0 ||
                     held_count_topics_.count(topic_name) > 0;
    if (!due) {
      continue;
    }
    // One topic whose ROS 2 side cannot be synced does not stop the others.
    try_sync_ros2_side(topic_name, new_topics.count(topic_name) > 0, false);
  }
  held_count_topics_.clear();
  for (auto it = failed_ros2_syncs_.begin(); it != failed_ros2_syncs_.end();) {
    it = bridged_topics.count(it->first) > 0 ? std::next(it) : failed_ros2_syncs_.erase(it);
  }
}

void BridgeManager::try_sync_ros2_side(
  const std::string & topic_name, bool parts_made, bool hold_counts)
{
  try {
    sync_ros2_side(topic_name, parts_made, hold_counts);
    failed_ros2_syncs_.erase(topic_name);
  } catch (const std::exception & e) {
    if (note_failure(failed_ros2_syncs_[topic_name], e.what())) {
      RCLCPP_WARN(
        logger_, "Failed to sync the ROS 2 side of the bridges of '%s': %s", topic_name.c_str(),
        e.what());
    }
  }
}

void BridgeManager::start_waiting_a2r_receivers()
{
  std::set<std::string> stopped;
  for (const auto & [key, part] : a2r_parts_) {
    if (!part.receiver || part.receiver_paused) {
      stopped.insert(key.first);
    }
  }

  std::vector<std::string> topics;
  try {
    topics = topics_with_new_subscribers(
      stopped,
      [this](const std::string & topic_name) {
        return container_node_->count_subscribers(topic_name);
      },
      last_subscriber_counts_);
  } catch (const std::exception & e) {
    // The sweep syncs every topic for the same change of the graph.
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, LIST_FAILURE_WARN_INTERVAL_MS, "Failed to count the ROS 2 subscribers: %s",
      e.what());
    return;
  }

  for (const auto & topic_name : topics) {
    if (shutdown_requested_.load(std::memory_order_relaxed)) {
      return;
    }
    const auto failed = failed_ros2_syncs_.find(topic_name);
    if (failed != failed_ros2_syncs_.end() && !retry_due(failed->second)) {
      continue;
    }
    held_count_topics_.insert(topic_name);
    try_sync_ros2_side(topic_name, false, true);
  }
}

void BridgeManager::check_and_request_shutdown()
{
  struct ioctl_check_and_request_bridge_shutdown_args args = {};
  if (ioctl(agnocast_fd, AGNOCAST_CHECK_AND_REQUEST_BRIDGE_SHUTDOWN_CMD, &args) < 0) {
    RCLCPP_ERROR(logger_, "Failed to check bridge shutdown from kernel module.");
    return;
  }

  if (args.ret_should_shutdown) {
    request_shutdown();
  }
}

bool BridgeManager::create_pubsub_parts(
  const PartKey & key, const std::string & message_type, uint64_t topic_generation,
  const PartQos & qos)
{
  const auto & [topic_name, group] = key;
  const char * direction = group.is_r2a ? "R2A" : "A2R";

  std::string error;
  try {
    if (group.is_r2a) {
      // The sender first, routed to the group before the reader exists, so that nothing it passes
      // on reaches another group. It has no ROS 2 publisher to count until the ROS 2 side is
      // synced.
      R2APart part;
      part.message_type = message_type;
      part.qos = qos;
      part.sender = std::make_shared<agnocast::GenericPublisher>(
        container_node_.get(), topic_name, message_type, group_agnocast_qos(qos.agnocast),
        agnocast::PublisherOptions{}, agnocast::PublisherRole::BridgeInternal);
      route_part(
        topic_name, part.sender->get_id(), true, group, qos.ros2.has_value(), part.ros2_peer_num);
      // auto_add=false: the group is added to the executor below, after the reader is made, so that
      // it is never classified before its subscription exists.
      part.reader_group =
        container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      rclcpp::SubscriptionOptions options;
      options.ignore_local_publications = true;
      options.callback_group = part.reader_group;
      part.reader = create_generic_subscription_cached(
        container_node_, topic_name, message_type, qos.ros2 ? *qos.ros2 : group_ros2_qos(group),
        r2a_reader_callback(
          [sender = part.sender](const rclcpp::SerializedMessage & msg) { sender->publish(msg); }),
        options);
      part.topic_generation = topic_generation;
      const auto reader_group = part.reader_group;
      r2a_parts_.emplace(key, std::move(part));
      set_bridge_direction(reader_group, true, part_label(group, qos));
      try {
        executor_->add_callback_group(reader_group, container_node_->get_node_base_interface());
      } catch (...) {
        r2a_parts_.erase(key);
        throw;
      }
    } else {
      A2RPart part;
      part.message_type = message_type;
      part.topic_generation = topic_generation;
      part.qos = qos;
      if (qos.agnocast.qos_is_transient_local) {
        // The writers are made by sync_pub_writers(), one per Agnocast publisher.
        part.pub_writers = std::make_shared<PublisherWriterTable>();
      } else {
        part.writer = create_generic_publisher_cached(
          container_node_, topic_name, message_type, qos.ros2 ? *qos.ros2 : group_ros2_qos(group));
      }
      a2r_parts_.emplace(key, std::move(part));
    }
  } catch (const std::exception & e) {
    error = e.what();
  } catch (...) {
    error = "unknown error";
  }

  if (!error.empty()) {
    auto & failed = failed_parts_[key];
    failed.topic_generation = topic_generation;
    if (note_failure(failed.retry, error)) {
      RCLCPP_WARN(
        logger_, "Failed to make the %s bridge of '%s' (type '%s', depth %u group): %s", direction,
        topic_name.c_str(), message_type.c_str(), qos.agnocast.qos_depth, error.c_str());
    }
    if (give_up_if_too_long(failed.retry)) {
      RCLCPP_WARN(
        logger_,
        "Gave up making the %s bridge of '%s' (depth %u group) after %u failures; it is tried "
        "again when the topic is made again.",
        direction, topic_name.c_str(), qos.agnocast.qos_depth, failed.retry.failures);
    }
    return false;
  }
  const auto failed = failed_parts_.find(key);
  if (failed != failed_parts_.end()) {
    RCLCPP_INFO(
      logger_, "Made the %s bridge of '%s' (depth %u group) after %u failures", direction,
      topic_name.c_str(), qos.agnocast.qos_depth, failed->second.retry.failures);
    failed_parts_.erase(failed);
  }
  return true;
}

void BridgeManager::warn_if_node_name_shared()
{
  const std::string self_name = container_node_->get_fully_qualified_name();
  bool shared = false;
  try {
    shared = is_node_name_shared(container_node_->get_node_names(), self_name);
  } catch (const std::exception & e) {
    RCLCPP_DEBUG(logger_, "Failed to list the ROS 2 nodes: %s", e.what());
    return;
  }
  if (shared && !node_name_shared_) {
    // sync_ros2_side() tells the bridge's own endpoints from the others by this name.
    RCLCPP_WARN(
      logger_,
      "Another ROS 2 node is also named '%s'. If it is a bridge with the same "
      "AGNOCAST_BRIDGE_NODE_NAME_SUFFIX, each takes the other's ROS 2 endpoints for its own, and "
      "the two do not bridge to each other. Give each bridge its own suffix.",
      self_name.c_str());
  }
  node_name_shared_ = shared;
}

void BridgeManager::sync_ros2_side(
  const std::string & topic_name, bool parts_made, bool hold_counts)
{
  // The bridge's own endpoints are all on the container node.
  const std::string self_name = container_node_->get_name();
  const std::string self_ns = container_node_->get_namespace();
  const auto is_external = [&self_name, &self_ns](const rclcpp::TopicEndpointInfo & info) {
    return info.node_name() != self_name || info.node_namespace() != self_ns;
  };
  // The R2A parts need the details of the ROS 2 publishers, and the A2R parts those of the ROS 2
  // subscribers. Of a side no part needs, only the number is asked for, which costs less, and the
  // bridge's own endpoints, one for each part of the other direction, are taken off it. The details
  // are still asked for where that would not hold: just after parts were made (the ROS 2 graph may
  // not have their endpoints yet), for a transient-local A2R group (a writer for each publisher),
  // while another node has the container node's name (its endpoints are not told from the bridge's
  // own), and for the topics rclcpp gives every node endpoints on, the container node too.
  uint32_t r2a_part_num = 0;
  for (auto it = r2a_parts_.lower_bound({topic_name, BridgeGroup{}});
       it != r2a_parts_.end() && it->first.first == topic_name; ++it) {
    r2a_part_num++;
  }
  uint32_t a2r_part_num = 0;
  bool has_pub_writers = false;
  for (auto it = a2r_parts_.lower_bound({topic_name, BridgeGroup{}});
       it != a2r_parts_.end() && it->first.first == topic_name; ++it) {
    a2r_part_num++;
    has_pub_writers = has_pub_writers || it->second.pub_writers;
  }
  const bool has_node_endpoints =
    topic_name == "/rosout" || topic_name == "/parameter_events" || topic_name == "/clock";
  const bool needs_both = parts_made || node_name_shared_ || has_node_endpoints;
  const bool needs_subscribers = needs_both || a2r_part_num > 0;
  const bool needs_publishers = needs_both || r2a_part_num > 0 || has_pub_writers;
  std::vector<rclcpp::TopicEndpointInfo> subscribers;
  std::vector<rclcpp::TopicEndpointInfo> publishers;
  if (needs_subscribers) {
    subscribers = container_node_->get_subscriptions_info_by_topic(topic_name);
  }
  if (needs_publishers) {
    publishers = container_node_->get_publishers_info_by_topic(topic_name);
  }
  const auto num_without_own = [](size_t num, uint32_t own) {
    return num > own ? static_cast<uint32_t>(num - own) : 0U;
  };
  const uint32_t external_subscribers =
    needs_subscribers
      ? static_cast<uint32_t>(std::count_if(subscribers.begin(), subscribers.end(), is_external))
      : num_without_own(container_node_->count_subscribers(topic_name), r2a_part_num);
  const uint32_t external_publishers =
    needs_publishers
      ? static_cast<uint32_t>(std::count_if(publishers.begin(), publishers.end(), is_external))
      : num_without_own(container_node_->count_publishers(topic_name), a2r_part_num);
  // A group's ROS 2 endpoint takes the group's QoS and the part's type, so only some of the topic's
  // ROS 2 endpoints match it, and ROS 2 counts only those. Its actual QoS is compared, the one DDS
  // matches with, and an endpoint of another type, which DDS does not match either, is left out.
  // `deepest` is the deepest keep-last depth among the matching subscribers. Only a keep-last depth
  // counts: a keep-all subscriber gets no more than the group's depth, as from a ROS 2 publisher of
  // that depth, whatever depth its RMW reports for it.
  const auto matching_subscribers =
    [&](const std::string & type, const rclcpp::QoS & writer_qos, uint64_t & deepest) {
      uint32_t num = 0;
      deepest = 0;
      for (const auto & info : subscribers) {
        if (
          !is_external(info) || info.topic_type() != type ||
          !ros2_qos_may_match(writer_qos, info.qos_profile())) {
          continue;
        }
        num++;
        if (info.qos_profile().history() == rclcpp::HistoryPolicy::KeepLast) {
          deepest = std::max<uint64_t>(deepest, info.qos_profile().depth());
        }
      }
      return num;
    };
  const auto matching_publishers = [&](const std::string & type, const rclcpp::QoS & reader_qos) {
    return static_cast<uint32_t>(
      std::count_if(publishers.begin(), publishers.end(), [&](const auto & info) {
        return is_external(info) && info.topic_type() == type &&
               ros2_qos_may_match(info.qos_profile(), reader_qos);
      }));
  };

  // R2A: the sender keeps the group's depth, never more. The kernel module hands it only to the
  // group's Agnocast subscribers, each of the group's depth, and hands a subscriber at most its own
  // depth of messages: what a deeper sender kept could reach no one.
  // A failure is reported at the end, as for A2R, so that it does not keep the A2R parts and the
  // ROS 2 numbers of the topic from being synced.
  std::string error;
  for (auto & [key, part] : r2a_parts_) {
    if (key.first != topic_name) {
      continue;
    }
    const uint32_t ros2_peer_num =
      matching_publishers(part.message_type, part.reader->get_actual_qos());
    if (ros2_peer_num != part.ros2_peer_num) {
      try {
        route_part(
          topic_name, part.sender->get_id(), true, key.second, part.qos.ros2.has_value(),
          ros2_peer_num);
        part.ros2_peer_num = ros2_peer_num;
      } catch (const std::exception & e) {
        error = std::string("could not route the R2A sender: ") + e.what();
      }
    }
  }

  for (auto & [key, part] : a2r_parts_) {
    if (key.first != topic_name) {
      continue;
    }
    // The ROS 2 subscribers that can take the receiver's messages: the others do not match the
    // writer. A transient-local group's writers, one per publisher, all take the group's QoS.
    uint64_t deepest_subscriber = 0;
    const uint32_t ros2_peer_num = matching_subscribers(
      part.message_type,
      part.writer ? part.writer->get_actual_qos()
                  : (part.qos.ros2 ? *part.qos.ros2 : group_ros2_qos(key.second)),
      deepest_subscriber);
    // A2R: the receiver takes as many messages as the deepest of those subscribers keeps, when it
    // starts (the latest, if transient-local) and between two wake-ups, and never fewer than the
    // group keeps. The kernel module keeps a transient-local receiver's depth per publisher, as the
    // per-publisher writers do, so a publisher that publishes often does not push out the history
    // of one that publishes rarely.
    const uint32_t depth =
      bridge_depth(std::max<uint64_t>(deepest_subscriber, part.qos.agnocast.qos_depth));
    // A transient-local receiver, once started, keeps running without ROS 2 subscribers, so that
    // its writers' history stays current: a ROS 2 subscriber that comes later gets the latest
    // messages, as from a ROS 2 publisher, and not the ones from before a pause followed by the
    // newer ones at the resume. Any other receiver passes nothing on while no subscriber can take
    // it, which would only make the writer serialize every message for no one.
    if (ros2_peer_num == 0 && (!part.qos.agnocast.qos_is_transient_local || !part.receiver)) {
      // Paused rather than dropped: a new receiver would take a new topic-local id, which the
      // kernel module does not reuse.
      if (part.receiver && !part.receiver_paused) {
        try {
          route_part(
            topic_name, part.receiver->get_id(), false, key.second, part.qos.ros2.has_value(), 0,
            true);
          part.receiver_paused = true;
          part.ros2_peer_num = 0;
          // A subscriber that comes back is new to start_waiting_a2r_receivers(), whatever the
          // count was before.
          last_subscriber_counts_.erase(topic_name);
        } catch (const std::exception & e) {
          error = std::string("could not pause the A2R receiver: ") + e.what();
        }
      }
      if (!part.receiver) {
        part.receiver_retry = RetryState{};
      }
      continue;
    }
    const uint32_t counted_peer_num = hold_counts ? part.ros2_peer_num : ros2_peer_num;
    if (!part.receiver) {
      if (retry_due(part.receiver_retry)) {
        start_a2r_receiver(key, part, depth, counted_peer_num);
      }
      continue;
    }
    // Raised before the resume, which hands out what came while paused.
    if (depth > part.receiver_depth) {
      const std::string raise_error = set_bridge_depth(
        topic_name, part.receiver->get_id(), false, depth,
        part.qos.agnocast.qos_is_transient_local);
      if (raise_error.empty()) {
        part.receiver_depth = depth;
      } else {
        error = "could not raise the depth of the A2R receiver (depth " +
                std::to_string(part.qos.agnocast.qos_depth) + " group) to " +
                std::to_string(depth) + ": " + raise_error;
      }
    }
    if (part.receiver_paused || counted_peer_num != part.ros2_peer_num) {
      const bool resuming = part.receiver_paused;
      try {
        route_part(
          topic_name, part.receiver->get_id(), false, key.second, part.qos.ros2.has_value(),
          counted_peer_num);
        part.receiver_paused = false;
        part.ros2_peer_num = counted_peer_num;
      } catch (const std::exception & e) {
        error = std::string(
                  resuming ? "could not resume the A2R receiver: "
                           : "could not route the A2R receiver: ") +
                e.what();
      }
    }
  }
  // The writers are marked once the receiver and its ROS 2 count are there, which the loop above
  // may have just made: otherwise a writer matched with the first ROS 2 subscribers would be marked
  // only at the next sync. The endpoint sync marks a writer that matches later.
  for (auto it = a2r_parts_.lower_bound({topic_name, BridgeGroup{}});
       it != a2r_parts_.end() && it->first.first == topic_name; ++it) {
    if (it->second.pub_writers) {
      mark_matched_writers(it->first, it->second);
    }
  }

  if (!hold_counts) {
    write_ros2_nums(topic_name, external_subscribers, external_publishers);
  }
  // Tried again with the topic's next ROS 2 sync.
  if (!error.empty()) {
    throw std::runtime_error(error);
  }
}

void BridgeManager::start_a2r_receiver(
  const PartKey & key, A2RPart & part, uint32_t depth, uint32_t ros2_peer_num)
{
  const auto & [topic_name, group] = key;
  std::string error;
  try {
    // auto_add=false: the group is added to the executor below, after the subscription is made and
    // routed, so that it is never classified before its subscription exists.
    auto receiver_group =
      container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    agnocast::SubscriptionOptions options;
    options.ignore_local_publications = true;
    options.callback_group = receiver_group;
    std::function<void(const rclcpp::SerializedMessage &)> relay;
    if (part.pub_writers) {
      relay = [table = part.pub_writers, node = container_node_, topic = topic_name,
               message_type = part.message_type,
               writer_qos = part.qos.ros2 ? *part.qos.ros2 : group_ros2_qos(group),
               depth = part.qos.agnocast.qos_depth,
               logger = logger_](const rclcpp::SerializedMessage & msg) {
        const topic_local_id_t publisher_id = agnocast::get_receiving_publisher_id();
        std::shared_ptr<rclcpp::GenericPublisher> writer;
        {
          std::lock_guard<std::mutex> lock(table->mtx);
          const auto it = table->entries.find(publisher_id);
          if (it != table->entries.end()) {
            writer = it->second.writer;
          } else if (!retry_due(table->relay_retry)) {
            return;  // Dropped until the next try, as when the writer cannot be made.
          }
        }
        if (!writer) {
          // A publisher the manager has not synced yet. Its first messages are often its only
          // ones, so the writer is made here rather than the message dropped. Made outside the
          // lock, which the sync takes; one the sync made meanwhile is used instead.
          std::shared_ptr<rclcpp::GenericPublisher> made;
          try {
            made = create_generic_publisher_cached(node, topic, message_type, writer_qos);
          } catch (const std::exception & e) {
            bool warn = false;
            {
              std::lock_guard<std::mutex> lock(table->mtx);
              warn = note_failure(table->relay_retry, e.what());
            }
            if (warn) {
              RCLCPP_WARN(
                logger,
                "Failed to make a writer of the A2R bridge of '%s' (depth %u group) for a "
                "publisher not synced yet: %s",
                topic.c_str(), depth, e.what());
            }
            return;
          }
          std::lock_guard<std::mutex> lock(table->mtx);
          table->relay_retry = RetryState{};
          writer =
            table->entries
              .try_emplace(
                publisher_id,
                PublisherWriterTable::Entry{std::move(made), std::chrono::steady_clock::now()})
              .first->second.writer;
        }
        // Never null: the table holds only what create_generic_publisher_cached() returned, and
        // that throws rather than returning null.
        // cppcheck-suppress nullPointerRedundantCheck
        writer->publish(msg);
      };
    } else {
      relay = [writer = part.writer](const rclcpp::SerializedMessage & msg) {
        writer->publish(msg);
      };
    }
    // Made paused, so that nothing reaches it before it is routed to the group below.
    set_next_bridge_subscription_paused(true);
    std::shared_ptr<agnocast::GenericSubscription> receiver;
    rclcpp::QoS qos = group_agnocast_qos(part.qos.agnocast);
    qos.keep_last(depth);
    try {
      receiver = std::make_shared<agnocast::GenericSubscription>(
        container_node_.get(), topic_name, part.message_type, qos, relay, options,
        agnocast::SubscriptionRole::BridgeInternal);
    } catch (...) {
      set_next_bridge_subscription_paused(false);
      throw;
    }
    route_part(
      topic_name, receiver->get_id(), false, group, part.qos.ros2.has_value(), ros2_peer_num);
    set_bridge_direction(receiver_group, false, part_label(group, part.qos));
    executor_->add_callback_group(receiver_group, container_node_->get_node_base_interface());
    part.receiver = receiver;
    part.receiver_group = receiver_group;
    part.receiver_depth = depth;
    part.receiver_paused = false;
    part.ros2_peer_num = ros2_peer_num;
  } catch (const std::exception & e) {
    error = e.what();
  } catch (...) {
    error = "unknown error";
  }

  if (!error.empty()) {
    if (note_failure(part.receiver_retry, error)) {
      RCLCPP_WARN(
        logger_, "Failed to make the A2R receiver of '%s' (type '%s', depth %u group): %s",
        topic_name.c_str(), part.message_type.c_str(), part.qos.agnocast.qos_depth, error.c_str());
    }
    if (give_up_if_too_long(part.receiver_retry)) {
      RCLCPP_WARN(
        logger_,
        "Gave up making the A2R receiver of '%s' (depth %u group) after %u failures; it is tried "
        "again when a ROS 2 subscriber matches the group again after none, or the topic is made "
        "again.",
        topic_name.c_str(), part.qos.agnocast.qos_depth, part.receiver_retry.failures);
    }
    return;
  }
  if (part.receiver_retry.failures > 0) {
    RCLCPP_INFO(
      logger_, "Made the A2R receiver of '%s' (depth %u group) after %u failures",
      topic_name.c_str(), part.qos.agnocast.qos_depth, part.receiver_retry.failures);
  }
  part.receiver_retry = RetryState{};
}

void BridgeManager::sync_pub_writers(
  const PartKey & key, A2RPart & part, const std::set<topic_local_id_t> & publisher_ids,
  std::chrono::steady_clock::time_point listed_at)
{
  const auto & [topic_name, group] = key;
  auto & table = *part.pub_writers;
  std::vector<topic_local_id_t> missing;
  // Released after the lock: the receiver's thread takes it for each message. Declared out here on
  // purpose, so that the writers are destroyed only once the lock below is released.
  // cppcheck-suppress variableScope
  std::vector<std::shared_ptr<rclcpp::GenericPublisher>> dropped;
  {
    std::lock_guard<std::mutex> lock(table.mtx);
    for (auto it = table.entries.begin(); it != table.entries.end();) {
      // A writer the receiver made after the list was taken is for a publisher the list missed.
      if (publisher_ids.count(it->first) > 0 || it->second.made_at > listed_at) {
        ++it;
        continue;
      }
      dropped.push_back(std::move(it->second.writer));
      it = table.entries.erase(it);
    }
    for (const auto id : publisher_ids) {
      if (table.entries.count(id) == 0) {
        missing.push_back(id);
      }
    }
  }
  // The wait between retries holds back only the making of writers: those of gone publishers are
  // dropped above on every sync.
  if (missing.empty() || !retry_due(part.pub_writer_retry)) {
    return;
  }
  // Made outside the lock; one the receiver made meanwhile stays.
  for (const auto id : missing) {
    std::shared_ptr<rclcpp::GenericPublisher> made;
    try {
      made = create_generic_publisher_cached(
        container_node_, topic_name, part.message_type,
        part.qos.ros2 ? *part.qos.ros2 : group_ros2_qos(group));
    } catch (const std::exception & e) {
      if (note_failure(part.pub_writer_retry, e.what())) {
        RCLCPP_WARN(
          logger_, "Failed to make a writer of the A2R bridge of '%s' (depth %u group): %s",
          topic_name.c_str(), part.qos.agnocast.qos_depth, e.what());
      }
      return;
    }
    std::lock_guard<std::mutex> lock(table.mtx);
    table.entries.try_emplace(
      id, PublisherWriterTable::Entry{std::move(made), std::chrono::steady_clock::now()});
  }
  part.pub_writer_retry = RetryState{};
}

void BridgeManager::mark_matched_writers(const PartKey & key, A2RPart & part)
{
  // With no ROS 2 subscriber counted, there is nothing to count yet; a writer is marked once it has
  // matched the first ones.
  if (!part.receiver || part.ros2_peer_num == 0) {
    return;
  }
  const auto & topic_name = key.first;
  auto & table = *part.pub_writers;
  std::vector<std::pair<topic_local_id_t, std::shared_ptr<rclcpp::GenericPublisher>>> unmarked;
  {
    std::lock_guard<std::mutex> lock(table.mtx);
    for (const auto & [id, entry] : table.entries) {
      if (!entry.marked_matched) {
        unmarked.emplace_back(id, entry.writer);
      }
    }
  }
  for (const auto & [id, writer] : unmarked) {
    // Counts every ROS 2 subscriber the writer has matched, the bridge's own included, so it can
    // reach the receiver's count a little before all of those it counts have matched.
    if (writer->get_subscription_count() < part.ros2_peer_num) {
      continue;
    }
    struct ioctl_set_bridge_writer_matched_args args = {};
    args.topic_name = {topic_name.c_str(), topic_name.size()};
    args.publisher_id = id;
    if (ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_WRITER_MATCHED_CMD, &args) < 0) {
      // EINVAL: the publisher is gone, and its writer goes with the next sync.
      if (errno != EINVAL && note_failure(part.writer_matched_retry, strerror(errno))) {
        RCLCPP_WARN(
          logger_, "Failed to mark a writer of the A2R bridge of '%s' as matched: %s",
          topic_name.c_str(), strerror(errno));
      }
      continue;
    }
    std::lock_guard<std::mutex> lock(table.mtx);
    if (const auto it = table.entries.find(id); it != table.entries.end()) {
      it->second.marked_matched = true;
    }
  }
}

void BridgeManager::stop_group(const rclcpp::CallbackGroup::SharedPtr & group)
{
  if (!group) {
    return;
  }
  // Mirror the add at creation. Remove before stop so the monitoring loop cannot re-spawn the
  // group mid-teardown.
  executor_->remove_callback_group(group);
  executor_->stop_callback_group(group);
}

// The bridge manager learns of the Agnocast services and clients from the registrations they send
// when they are made, so one started after them, as after the previous one ended abnormally, gets
// none. Their request topics carry the same registration in the kernel module as their type (see
// encode_service_registration()), so the services and clients it does not know of are learned from
// there, as if their registrations came.
void BridgeManager::learn_services_from_kmod()
{
  bool listed = false;
  const auto topics = list_agnocast_topics(listed);
  if (!listed) {
    return;  // Warned by sync_pubsub_bridges().
  }
  const uint32_t own_domain = get_ros_domain_id();
  const std::string request_prefix = create_service_request_topic_name("");
  for (const auto & topic : topics) {
    if (topic.domain_id != own_domain || topic.name.rfind(request_prefix, 0) != 0) {
      continue;
    }
    const std::string service_name = topic.name.substr(request_prefix.size());
    // A name known from a client is still read: a client's registration is kept even while a
    // service of the name is there, which then has to be learned.
    if (r2a_services_.count(service_name) > 0 || failed_services_.count(service_name) > 0) {
      continue;
    }
    bool ok = false;
    uint64_t generation = 0;
    const auto endpoints = get_topic_endpoints(topic.name, own_domain, ok, generation);
    if (!ok) {
      continue;  // Tried again at the next sync.
    }
    // The first registration of a service if there is one, else that of a client. Endpoints of an
    // older Agnocast, or of a service or client that sends none, have an empty type.
    std::optional<bool> from_server;
    std::string service_type;
    std::optional<std::pair<std::string, std::string>> shadow_node_identity;
    for (const auto & ep : endpoints) {
      if (ep.is_bridge || (from_server.has_value() && (*from_server || ep.is_publisher))) {
        continue;
      }
      const auto * type_name = static_cast<const char *>(ep.type_name);
      if (decode_service_registration(
            std::string(type_name, strnlen(type_name, TYPE_NAME_BUFFER_SIZE)), service_type,
            shadow_node_identity)) {
        from_server = !ep.is_publisher;
      }
    }
    if (!from_server.has_value() || (!*from_server && a2r_client_types_.count(service_name) > 0)) {
      continue;
    }

    BridgeRegistrationMsgBuilder builder;
    builder.set_service_name(service_name.c_str())
      .set_direction(
        *from_server ? BridgeDirection::ROS2_TO_AGNOCAST : BridgeDirection::AGNOCAST_TO_ROS2)
      .set_service_type(service_type.c_str())
      .set_shadow_node_identity(*from_server ? shadow_node_identity : std::nullopt);
    auto [msg, error] = builder.build_message();
    if (!error.empty()) {
      continue;  // Did not fit the message, as it would not have when registered.
    }
    RCLCPP_INFO(
      logger_, "Learned of the Agnocast %s '%s' (%s) from the kernel module",
      *from_server ? "service" : "clients of service", service_name.c_str(), service_type.c_str());
    dispatch_bridge_message(msg);
  }
}

void BridgeManager::show_service(const BridgeMsgServicePayload & payload)
{
  const std::string service_name = static_cast<const char *>(payload.service_name);
  const std::string service_type = static_cast<const char *>(payload.service_type);
  if (const auto shown = r2a_services_.find(service_name); shown != r2a_services_.end()) {
    // Another Agnocast service of the name: the bridge's Agnocast client reaches it as well, and
    // keeps as many requests as the deepest of them.
    if (shown->second.type == service_type) {
      deepen_r2a_client(service_name, shown->second, view_request_topic(service_name));
      return;
    }
    // The name came back with another type: the bridge would relay with the old one.
    RCLCPP_INFO(
      logger_, "Service '%s' is now %s (was %s); bridging it again", service_name.c_str(),
      service_type.c_str(), shown->second.type.c_str());
    drop_r2a_service(shown);
    attach_param_groups();
  }

  // An A2R bridge of the name relays the Agnocast clients to ROS 2. Left until the next sync, it
  // would run beside this R2A bridge, whose ROS 2 service it then calls: a request would be served
  // twice or go round. Its Agnocast clients reach the Agnocast service directly, and the bridge is
  // made again from a2r_client_types_ once no Agnocast service of the name is left.
  if (const auto a2r = a2r_services_.find(service_name); a2r != a2r_services_.end()) {
    RCLCPP_INFO(
      logger_, "Dropping the A2R bridge of service '%s': an Agnocast service registered",
      service_name.c_str());
    drop_a2r_service(a2r);
  }

  const bool param_service = is_parameter_service(service_name, service_type);
  std::vector<rclcpp::CallbackGroup::SharedPtr> added_groups;
  std::string error;
  try {
    R2AService part;
    part.type = service_type;
    if (payload.create_shadow_node) {
      part.shadow_node_identity = {
        static_cast<const char *>(payload.shadow_node_namespace),
        static_cast<const char *>(payload.shadow_node_name)};
      std::string shadow_error;
      part.shadow_node = find_or_create_shadow_node(part.shadow_node_identity, shadow_error);
      if (part.shadow_node == nullptr) {
        throw std::runtime_error(shadow_error);
      }
    }
    // The Agnocast service may already be gone: the bridge is then dropped on the next sync.
    const rclcpp::QoS qos = view_request_topic(service_name).server_qos;
    part.client_depth = static_cast<uint32_t>(qos.depth());
    if (param_service && !param_srv_group_) {
      param_srv_group_ =
        container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      param_client_group_ =
        container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      set_bridge_direction(param_srv_group_, true);
      set_bridge_direction(param_client_group_, true);
    }
    part.entity =
      param_service
        ? BridgeLoader::create_r2a_service_bridge_in_groups(
            container_node_, service_name, service_type, qos, param_srv_group_, param_client_group_)
        : loader_->create_r2a_service_bridge(container_node_, service_name, service_type, qos);
    if (part.entity.entity_handle == nullptr) {
      throw std::runtime_error("the bridge loader returned nullptr");
    }
    // The groups are created with auto_add=false and their Agnocast entities now exist, so they
    // are added here, for CIE to classify them by what they hold. The parameter services' groups
    // are added once a part is in them, by attach_param_groups() below.
    if (!param_service) {
      for (const auto & group : {part.entity.srv_cb_group, part.entity.client_cb_group}) {
        if (group) {
          set_bridge_direction(group, true);
          executor_->add_callback_group(group, container_node_->get_node_base_interface());
          added_groups.push_back(group);
        }
      }
    }
    r2a_services_.emplace(service_name, std::move(part));
    if (param_service) {
      attach_param_groups();
    }
  } catch (const std::exception & e) {
    error = e.what();
  } catch (...) {
    error = "unknown error";
  }
  if (!error.empty()) {
    for (const auto & group : added_groups) {
      stop_group(group);
    }
    auto & failed = failed_services_[service_name];
    failed.payload = payload;
    if (note_failure(failed.retry, error)) {
      RCLCPP_WARN(
        logger_, "Failed to make the R2A bridge of service '%s' (type '%s'): %s",
        service_name.c_str(), service_type.c_str(), error.c_str());
    }
    // Each try registers the bridge's Agnocast client with the kernel module, which does not reuse
    // the endpoint numbers of a topic, so the tries must end.
    if (give_up_if_too_long(failed.retry)) {
      RCLCPP_WARN(
        logger_,
        "Gave up making the R2A bridge of service '%s' after %u failures; it is tried again when "
        "an Agnocast service of the name registers again.",
        service_name.c_str(), failed.retry.failures);
    }
    return;
  }
  if (const auto failed = failed_services_.find(service_name); failed != failed_services_.end()) {
    RCLCPP_INFO(
      logger_, "Made the R2A bridge of service '%s' after %u failures", service_name.c_str(),
      failed->second.retry.failures);
    failed_services_.erase(failed);
  }
}

void BridgeManager::sync_r2a_services()
{
  for (auto it = r2a_services_.begin(); it != r2a_services_.end();) {
    const auto view = view_request_topic(it->first);
    // A failed ask keeps the bridge until the next sync.
    if (!view.ok || view.servers > 0) {
      // A deepening that failed when the deeper Agnocast service came is tried again here.
      if (view.ok) {
        deepen_r2a_client(it->first, it->second, view);
      }
      ++it;
      continue;
    }
    RCLCPP_INFO(
      logger_, "Dropping the R2A bridge of service '%s': no Agnocast service left",
      it->first.c_str());
    it = drop_r2a_service(it);
  }
  attach_param_groups();

  std::vector<BridgeMsgServicePayload> due;
  for (auto it = failed_services_.begin(); it != failed_services_.end();) {
    const auto view = view_request_topic(it->first);
    if (r2a_services_.count(it->first) > 0 || (view.ok && view.servers == 0)) {
      it = failed_services_.erase(it);
      continue;
    }
    if (retry_due(it->second.retry)) {
      due.push_back(it->second.payload);
    }
    ++it;
  }
  for (const auto & payload : due) {
    show_service(payload);
  }
}

// A static-QoS R2A group serves all the topic's Agnocast subscribers with one sender, made as deep
// as the deepest of them then (see static_part_qos()). Without the config, a deeper subscriber that
// comes later gets a new group of its own depth; here the one sender is deepened instead, so that
// it keeps as many messages as that subscriber takes when it falls behind. It is never made
// shallower: the subscribers it was made for may still be there.
void BridgeManager::deepen_static_r2a_sender(
  const PartKey & key, R2APart & part, const StaticGroupPeers & peers)
{
  const uint32_t depth = bridge_depth(peers.depth_max);
  if (depth <= part.qos.agnocast.qos_depth || !retry_due(part.sender_depth_retry)) {
    return;
  }
  const std::string error = set_bridge_depth(
    key.first, part.sender->get_id(), true, depth, part.qos.agnocast.qos_is_transient_local);
  if (!error.empty()) {
    if (note_failure(part.sender_depth_retry, error)) {
      RCLCPP_WARN(
        logger_, "Could not deepen the sender of the static R2A bridge of '%s' to %u: %s",
        key.first.c_str(), depth, error.c_str());
    }
    return;
  }
  part.qos.agnocast.qos_depth = depth;
  part.sender_depth_retry = RetryState{};
}

// A static-QoS A2R group takes all the topic's Agnocast publishers with one receiver, never
// shallower than the deepest of them then (see static_part_qos()). Without the config, a deeper
// publisher that comes later gets a new group of its own depth; here the group is deepened instead,
// and the ROS 2 sync of the topic raises the receiver to it (see sync_ros2_side()), so that the
// receiver takes as many messages between two wake-ups as that publisher keeps. A receiver not
// started yet is made at that depth. It is never made shallower: the publishers it was made for
// may still be there. The ROS 2 writer keeps the depth it was made with, as DDS cannot change it.
bool BridgeManager::deepen_static_a2r_group(A2RPart & part, const StaticGroupPeers & peers)
{
  const uint32_t depth = bridge_depth(peers.depth_max);
  if (depth <= part.qos.agnocast.qos_depth) {
    return false;
  }
  part.qos.agnocast.qos_depth = depth;
  return true;
}

void BridgeManager::deepen_r2a_client(
  const std::string & service_name, R2AService & part, const RequestTopicView & view)
{
  if (view.servers == 0 || view.bridge_client_id < 0) {
    return;
  }
  const uint32_t depth = bridge_depth(view.server_qos.depth());
  if (depth <= part.client_depth || !retry_due(part.client_depth_retry)) {
    return;
  }
  std::string error = set_bridge_depth(
    create_service_request_topic_name(service_name), view.bridge_client_id, true, depth, false);
  if (error.empty()) {
    // The responses come back on the client's own response topic, at most one for each request the
    // deeper request side lets through. Its subscriber would take only the newest of its old depth
    // of them and skip the others for good, so it is deepened alike. The client is made on the
    // container node, which names the topic with its request publisher's id.
    const std::string response_topic = create_service_response_topic_name(
      service_name, container_node_->get_fully_qualified_name(), view.bridge_client_id);
    bool ok = false;
    uint64_t generation = 0;
    const auto endpoints = get_topic_endpoints(response_topic, get_ros_domain_id(), ok, generation);
    const auto response_subscriber = std::find_if(
      endpoints.begin(), endpoints.end(),
      [](const auto & ep) { return ep.is_bridge && !ep.is_publisher; });
    error = response_subscriber == endpoints.end()
              ? "the response subscriber of '" + response_topic + "' was not found"
              : set_bridge_depth(response_topic, response_subscriber->id, false, depth, false);
  }
  if (!error.empty()) {
    if (note_failure(part.client_depth_retry, error)) {
      RCLCPP_WARN(
        logger_, "Could not deepen the Agnocast client of the R2A bridge of service '%s' to %u: %s",
        service_name.c_str(), depth, error.c_str());
    }
    return;
  }
  part.client_depth = depth;
  part.client_depth_retry = RetryState{};
}

std::map<std::string, BridgeManager::R2AService>::iterator BridgeManager::drop_r2a_service(
  std::map<std::string, R2AService>::iterator it)
{
  const auto & entity = it->second.entity;
  if (entity.srv_cb_group && entity.srv_cb_group == param_srv_group_) {
    stop_param_groups();
  } else {
    stop_group(entity.srv_cb_group);
    stop_group(entity.client_cb_group);
  }
  const bool had_shadow_node = it->second.shadow_node != nullptr;
  const auto identity = it->second.shadow_node_identity;
  auto next = r2a_services_.erase(it);
  if (had_shadow_node) {
    erase_expired_shadow_node(identity);
  }
  return next;
}

// The parameter services' threads run every parameter service's part. A receive already queued
// there for a dropped Agnocast client would fail in the kernel module, and its callback holds the
// client itself, so the threads are stopped before any part is dropped.
void BridgeManager::stop_param_groups()
{
  if (!param_groups_attached_) {
    return;
  }
  stop_group(param_srv_group_);
  stop_group(param_client_group_);
  param_groups_attached_ = false;
}

void BridgeManager::attach_param_groups()
{
  if (param_groups_attached_ || !param_srv_group_) {
    return;
  }
  const bool has_part = std::any_of(
    r2a_services_.begin(), r2a_services_.end(),
    [this](const auto & entry) { return entry.second.entity.srv_cb_group == param_srv_group_; });
  if (!has_part) {
    return;
  }
  // The new threads' executors register the remaining Agnocast clients' response subscriptions
  // again, and receive once in case the stopped thread had consumed a wakeup.
  rearm_callback_group(param_client_group_);
  // Both groups are added or neither: one left added would be added again by the next try, which
  // the executor answers by ending the process.
  auto add = [this](const rclcpp::CallbackGroup::SharedPtr & group) -> std::string {
    try {
      executor_->add_callback_group(group, container_node_->get_node_base_interface());
      return {};
    } catch (const std::exception & e) {
      return e.what();
    } catch (...) {
      return "unknown error";
    }
  };
  std::string error = add(param_srv_group_);
  if (error.empty()) {
    error = add(param_client_group_);
    if (error.empty()) {
      param_groups_attached_ = true;
      return;
    }
    stop_group(param_srv_group_);
  }
  RCLCPP_WARN_THROTTLE(
    logger_, *clock_, LIST_FAILURE_WARN_INTERVAL_MS,
    "Failed to add the groups of the parameter services' bridges, tried again at the next sync: %s",
    error.c_str());
}

std::shared_ptr<rcl_node_t> BridgeManager::find_or_create_shadow_node(
  const std::pair<std::string, std::string> & identity, std::string & error)
{
  auto checked_rcl_node_options_fini = [](rcl_node_options_t * options) {
    if (rcl_node_options_fini(options) != RCL_RET_OK) {
      RCUTILS_LOG_ERROR_NAMED(
        "agnocast_bridge", "Failed to fini node options: %s", rcl_get_error_string().str);
      rcl_reset_error();
    }
  };

  auto it = shadow_nodes_.find(identity);
  if (it != shadow_nodes_.end()) {
    auto shadow_node = it->second.lock();
    if (shadow_node != nullptr) {
      return shadow_node;
    }
  }

  rcl_context_t * rcl_ctx = rclcpp::contexts::get_global_default_context()->get_rcl_context().get();

  rcl_node_options_t options = rcl_node_get_default_options();
  options.enable_rosout = false;
  options.use_global_arguments = false;
  if (rcl_parse_arguments(0, nullptr, options.allocator, &(options.arguments)) != RCL_RET_OK) {
    rcl_reset_error();
    error = "Failed to parse arguments while creating shadow node";
    checked_rcl_node_options_fini(&options);
    return nullptr;
  }

  auto del = [](rcl_node_t * node) {
    if (rcl_node_is_valid(node)) {
      if (rcl_node_fini(node) != RCL_RET_OK) {
        RCUTILS_LOG_ERROR_NAMED(
          "agnocast_bridge", "Error in destruction of shadow node: %s", rcl_get_error_string().str);
        rcl_reset_error();
      }
    }
    delete node;  // NOLINT(cppcoreguidelines-owning-memory)
  };
  auto node = std::shared_ptr<rcl_node_t>(new rcl_node_t{}, del);

  if (
    rcl_node_init(node.get(), identity.second.c_str(), identity.first.c_str(), rcl_ctx, &options) !=
    RCL_RET_OK) {
    rcl_reset_error();
    error = "Failed to initialize shadow node";
    checked_rcl_node_options_fini(&options);
    return nullptr;
  }

  checked_rcl_node_options_fini(&options);
  shadow_nodes_[identity] = node;
  return node;
}

void BridgeManager::erase_expired_shadow_node(const std::pair<std::string, std::string> & identity)
{
  auto it = shadow_nodes_.find(identity);
  if (it != shadow_nodes_.end() && it->second.expired()) {
    shadow_nodes_.erase(it);
  }
}

void BridgeManager::show_a2r_client(const BridgeMsgServicePayload & payload)
{
  const std::string service_name = static_cast<const char *>(payload.service_name);
  const std::string service_type = static_cast<const char *>(payload.service_type);
  a2r_client_types_[service_name] = service_type;
  show_a2r_client(service_name, service_type);
}

void BridgeManager::show_a2r_client(
  const std::string & service_name, const std::string & service_type)
{
  if (const auto shown = a2r_services_.find(service_name); shown != a2r_services_.end()) {
    // The bridge keeps its type while its Agnocast clients live. Agnocast does not check a client's
    // type against a service's, so the requests of a client of another type are read as the
    // bridge's type, as between two Agnocast endpoints; hence the warning.
    if (shown->second.type != service_type) {
      RCLCPP_WARN(
        logger_, "An Agnocast client of '%s' uses %s, but the service is bridged as %s",
        service_name.c_str(), service_type.c_str(), shown->second.type.c_str());
    }
    return;
  }
  const auto failed = failed_a2r_clients_.find(service_name);
  if (failed != failed_a2r_clients_.end() && !retry_due(failed->second)) {
    return;
  }
  // With an Agnocast service the name is served within Agnocast, and bridged to ROS 2 as R2A.
  const auto view = view_request_topic(service_name);
  if (!view.ok || view.servers > 0) {
    return;
  }
  rclcpp::CallbackGroup::SharedPtr group;
  bool group_added = false;
  std::string error;
  try {
    A2RService part;
    part.type = service_type;
    group =
      container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    set_bridge_direction(group, false);
    // At the deepest depth from the start, for any number of Agnocast clients: a DDS client's
    // depth cannot change.
    rclcpp::QoS client_qos = rclcpp::ServicesQoS();
    client_qos.keep_last(BRIDGE_QOS_DEPTH_MAX);
    part.client = BridgeLoader::create_a2r_service_ros2_client(
      container_node_, service_name, service_type, client_qos, group);
    executor_->add_callback_group(group, container_node_->get_node_base_interface());
    group_added = true;
    part.client_group = group;
    a2r_services_.emplace(service_name, std::move(part));
  } catch (const std::exception & e) {
    error = e.what();
  } catch (...) {
    error = "unknown error";
  }
  if (!error.empty()) {
    if (group_added) {
      stop_group(group);
    }
    if (note_failure(failed_a2r_clients_[service_name], error)) {
      RCLCPP_WARN(
        logger_, "Failed to make the ROS 2 client of the A2R bridge of service '%s': %s",
        service_name.c_str(), error.c_str());
    }
    return;
  }
  if (failed != failed_a2r_clients_.end()) {
    RCLCPP_INFO(
      logger_, "Made the ROS 2 client of the A2R bridge of service '%s' after %u failures",
      service_name.c_str(), failed->second.failures);
    failed_a2r_clients_.erase(failed);
  }
}

void BridgeManager::sync_a2r_services()
{
  // The names not bridged: bridge those whose Agnocast service went away, and forget those whose
  // Agnocast clients are gone.
  for (auto it = a2r_client_types_.begin(); it != a2r_client_types_.end();) {
    if (a2r_services_.count(it->first) > 0) {
      ++it;
      continue;
    }
    const auto view = view_request_topic(it->first);
    if (view.ok && view.clients == 0) {
      failed_a2r_clients_.erase(it->first);
      it = a2r_client_types_.erase(it);
      continue;
    }
    if (view.ok) {
      show_a2r_client(it->first, it->second);
    }
    ++it;
  }
  if (a2r_services_.empty()) {
    return;
  }

  for (auto it = a2r_services_.begin(); it != a2r_services_.end();) {
    const std::string & service_name = it->first;
    auto & part = it->second;
    const auto view = view_request_topic(service_name);
    if (!view.ok) {
      ++it;  // Kept as it is until the kernel module can be asked again.
      continue;
    }
    if (view.clients == 0 || view.servers > 0) {
      RCLCPP_INFO(
        logger_, "Dropping the A2R bridge of service '%s' (Agnocast clients %d, services %d)",
        service_name.c_str(), view.clients, view.servers);
      it = drop_a2r_service(it);
      continue;
    }

    const std::string request_topic = create_service_request_topic_name(service_name);
    // Asked through the bridge's own ROS 2 client, which is matched only with a ROS 2 service of
    // the same type. A failed ask keeps the bridge as it is until the next sync.
    const auto client = std::static_pointer_cast<vendor_rclcpp::GenericClient>(part.client);
    bool ros2_service = false;
    try {
      ros2_service = client->service_is_ready();
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, LIST_FAILURE_WARN_INTERVAL_MS,
        "Failed to ask whether the ROS 2 service of '%s' is ready: %s", service_name.c_str(),
        e.what());
      ++it;
      continue;
    }
    if (ros2_service && !part.server && retry_due(part.server_retry)) {
      rclcpp::CallbackGroup::SharedPtr group;
      std::string error;
      try {
        group = container_node_->create_callback_group(
          rclcpp::CallbackGroupType::MutuallyExclusive, false);
        set_bridge_direction(group, false);
        // The QoS is also that of the response publisher made for each Agnocast client, so it
        // stays ServicesQoS(), as for any Agnocast service: depending on the other clients, a
        // response publisher could be shallower than that. Only the request subscriber follows the
        // Agnocast clients, deepened in place below. Its depth may then differ from what they ask
        // for: it stays at ServicesQoS()'s depth while their depths add up to less.
        const rclcpp::QoS server_qos = rclcpp::ServicesQoS();
        auto drop_requests = std::make_shared<std::atomic<bool>>(false);
        auto server = BridgeLoader::create_a2r_service_agnocast_server(
          container_node_, service_name, part.type, server_qos, part.client, group, drop_requests);
        executor_->add_callback_group(group, container_node_->get_node_base_interface());
        part.server = std::move(server);
        part.server_group = group;
        part.server_drop_requests = std::move(drop_requests);
        part.server_depth = static_cast<uint32_t>(server_qos.depth());
        part.server_depth_retry = {};
        part.server_request_id = view_request_topic(service_name).bridge_server_id;
        part.server_paused = false;
        part.server_retry = {};
      } catch (const std::exception & e) {
        error = e.what();
      } catch (...) {
        error = "unknown error";
      }
      if (!error.empty()) {
        if (note_failure(part.server_retry, error)) {
          RCLCPP_WARN(
            logger_, "Failed to add the Agnocast service of the A2R bridge of service '%s': %s",
            service_name.c_str(), error.c_str());
        }
        // Each try registers the Agnocast service with the kernel module, which does not reuse the
        // endpoint numbers of a topic, so the tries must end.
        if (give_up_if_too_long(part.server_retry)) {
          RCLCPP_WARN(
            logger_,
            "Gave up adding the Agnocast service of the A2R bridge of service '%s' after %u "
            "failures; it is tried again once the ROS 2 service goes away and comes back, or when "
            "the bridge is made again.",
            service_name.c_str(), part.server_retry.failures);
        }
      }
    }

    // More Agnocast clients came: the Agnocast service's request subscriber is deepened in place,
    // paused or not.
    if (
      part.server && part.server_request_id >= 0 && view.client_depth_sum > part.server_depth &&
      retry_due(part.server_depth_retry)) {
      const std::string error = set_bridge_depth(
        request_topic, part.server_request_id, false, view.client_depth_sum, false);
      if (error.empty()) {
        part.server_depth = view.client_depth_sum;
        part.server_depth_retry = {};
      } else if (note_failure(part.server_depth_retry, error)) {
        RCLCPP_WARN(
          logger_,
          "Could not deepen the Agnocast service of the A2R bridge of service '%s' to %u: %s",
          service_name.c_str(), view.client_depth_sum, error.c_str());
      }
    }

    // While the ROS 2 service is gone the Agnocast service is paused, not dropped: a new one would
    // take new topic-local ids, which the kernel module never reuses. A paused bridge subscriber is
    // not counted, so the Agnocast clients see no service meanwhile. The requests waiting for the
    // gone service, held by the Agnocast service or in the ROS 2 client, get no response, as when
    // the service was dropped: the Agnocast service drops them on its own thread, where it sends.
    if (!ros2_service && part.server && !part.server_paused) {
      if (part.server_drop_requests) {
        part.server_drop_requests->store(true);
      }
      if (part.server_request_id < 0) {
        part.server_request_id = view.bridge_server_id;  // Not found when it was made.
      }
      const std::string error = part.server_request_id >= 0
                                  ? set_bridge_paused(request_topic, part.server_request_id, true)
                                  : std::string("its request subscriber was not found");
      if (error.empty()) {
        part.server_paused = true;
      } else {
        RCLCPP_WARN(
          logger_,
          "Could not pause the Agnocast service of the A2R bridge of service '%s' (%s); dropping "
          "it",
          service_name.c_str(), error.c_str());
        drop_a2r_server(part);
      }
    } else if (ros2_service && part.server && part.server_paused) {
      const std::string error = set_bridge_paused(request_topic, part.server_request_id, false);
      if (error.empty()) {
        part.server_paused = false;
      } else {
        // Made again on a later sync instead.
        RCLCPP_WARN(
          logger_,
          "Could not resume the Agnocast service of the A2R bridge of service '%s' (%s); making it "
          "again",
          service_name.c_str(), error.c_str());
        drop_a2r_server(part);
      }
    } else if (!ros2_service) {
      part.server_retry = {};
    }
    ++it;
  }
}

// A request the ROS 2 client still waits a response for holds the Agnocast service through its
// callback, and the client outlives the service, so the service would stay in the kernel module
// without a thread. Dropping those requests first breaks the cycle; their callers get no response,
// as when the ROS 2 service goes away.
void BridgeManager::drop_a2r_server(A2RService & part)
{
  stop_group(part.server_group);
  part.server_group.reset();
  if (part.client) {
    const size_t pruned =
      std::static_pointer_cast<vendor_rclcpp::GenericClient>(part.client)->prune_pending_requests();
    if (pruned > 0) {
      RCLCPP_INFO(logger_, "Dropped %zu requests waiting for a response", pruned);
    }
  }
  part.server.reset();
  part.server_drop_requests.reset();
  part.server_request_id = -1;
  part.server_paused = false;
}

std::map<std::string, BridgeManager::A2RService>::iterator BridgeManager::drop_a2r_service(
  std::map<std::string, A2RService>::iterator it)
{
  drop_a2r_server(it->second);
  stop_group(it->second.client_group);
  return a2r_services_.erase(it);
}

bool BridgeManager::retry_due(const RetryState & state)
{
  return !state.gave_up &&
         (state.failures == 0 || std::chrono::steady_clock::now() >= state.next_try);
}

bool BridgeManager::note_failure(RetryState & state, const std::string & error)
{
  constexpr uint32_t MAX_SHIFT = 5;  // 1 s << 5 = 32 s, capped below.
  constexpr auto MAX_WAIT = std::chrono::seconds(30);
  if (state.failures == 0) {
    state.first_failure = std::chrono::steady_clock::now();
  }
  state.failures++;
  const auto wait = std::min<std::chrono::seconds>(
    std::chrono::seconds(1U << std::min(state.failures - 1, MAX_SHIFT)), MAX_WAIT);
  state.next_try = std::chrono::steady_clock::now() + wait;
  const bool warn = state.failures == 1 || error != state.error;
  state.error = error;
  return warn;
}

bool BridgeManager::give_up_if_too_long(RetryState & state)
{
  // 11 tries: the first, then after waits of 1, 2, 4, 8 and 16 s, then of 30 s.
  constexpr auto PART_RETRY_PERIOD = std::chrono::minutes(3);
  if (
    state.gave_up || state.failures == 0 ||
    std::chrono::steady_clock::now() - state.first_failure < PART_RETRY_PERIOD) {
    return false;
  }
  state.gave_up = true;
  return true;
}

}  // namespace agnocast
