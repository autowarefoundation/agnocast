
#include "agnocast/bridge/agnocast_bridge_manager.hpp"

#include "agnocast/agnocast_callback_isolated_executor.hpp"
#include "agnocast/agnocast_ioctl.hpp"
#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"
#include "agnocast/bridge/agnocast_bridge_utils.hpp"
#include "agnocast/cie_client_utils.hpp"
#include "agnocast/vendor/rclcpp/generic_client.hpp"
#include "agnocast/vendor/rclcpp/generic_service.hpp"
#include "rclcpp/version.h"

#include <dirent.h>
#include <sys/ioctl.h>
#include <sys/prctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iterator>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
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
  profile_event("mgr", R"("phase":"ctor_start")");
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }

  rclcpp::InitOptions init_options{};
  init_options.shutdown_on_signal = false;
  rclcpp::init(0, nullptr, init_options);
  profile_event("mgr", R"("phase":"rclcpp_init_done")");

  if (const char * fail_env = std::getenv("AGNOCAST_BRIDGE_TEST_FAIL")) {
    std::stringstream entries(fail_env);
    std::string entry;
    while (std::getline(entries, entry, ',')) {
      const auto colon = entry.find(':');
      if (colon != std::string::npos) {
        char * end = nullptr;
        TestFailure failure;
        failure.count = static_cast<uint32_t>(std::strtoul(entry.c_str() + colon + 1, &end, 10));
        if (end != nullptr && *end == '@') {
          failure.skip = static_cast<uint32_t>(std::strtoul(end + 1, nullptr, 10));
        }
        test_failures_[entry.substr(0, colon)] = failure;
      }
    }
  }
  if (const char * delay_env = std::getenv("AGNOCAST_BRIDGE_TEST_PUB_WRITERS_DELAY_MS")) {
    test_pub_writers_delay_ms_ = std::atoi(delay_env);
  }
  const char * stats_env = std::getenv("AGNOCAST_BRIDGE_SHOW_STATS");
  if (stats_env != nullptr) {
    show_stats_path_ = stats_env;
  }
}

BridgeManager::~BridgeManager()
{
  request_shutdown();

  // Join before any member is destroyed: the worker uses container_node_,
  // executor_ and the pending_msgs_ mutex/CV, which live only until this returns.
  if (worker_thread_.joinable()) {
    worker_thread_.join();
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
  profile_event("mgr", R"("phase":"ros_started")");
  start_worker_thread();

  event_loop_.set_message_handler(
    [this](const void * data, std::size_t size) { this->parse_and_enqueue(data, size); });
  event_loop_.set_signal_handler([this]() { this->on_signal(); });
  event_loop_.set_socket_handler([this]() { return this->on_socket_request(); });

  while (!shutdown_requested_) {
    if (!event_loop_.spin_once(EVENT_LOOP_TIMEOUT_MS)) {
      RCLCPP_ERROR(logger_, "Event loop spin failed.");
      request_shutdown();
      break;
    }
  }
}

void BridgeManager::worker_loop()
{
  // Also the maintenance polling interval, not just a safety net for the CV: the
  // sweep below must run periodically (the ROS 2 side and the kmod's endpoints change without a
  // message) even while no message arrives. Do not drop it in favour of a plain wait().
  constexpr auto WORKER_TIMEOUT = std::chrono::milliseconds(1000);

  while (!shutdown_requested_) {
    std::deque<BridgeMsg> batch;
    {
      std::unique_lock<std::mutex> lk(pending_msgs_mtx_);
      pending_msgs_cv_.wait_for(lk, WORKER_TIMEOUT, [this]() {
        return shutdown_requested_.load(std::memory_order_relaxed) || !pending_msgs_.empty();
      });
      batch.swap(pending_msgs_);
    }

    const bool profiling = bridge_profile_enabled();
    const int64_t loop_start_ns = profiling ? bridge_profile_now_ns() : 0;
    int64_t mark_ns = loop_start_ns;
    std::string step_fields;
    const auto step = [&](const char * name) {
      if (!profiling) {
        return;
      }
      const int64_t now_ns = bridge_profile_now_ns();
      step_fields +=
        std::string(",\"") + name + "_us\":" + std::to_string((now_ns - mark_ns) / 1000);
      mark_ns = now_ns;
    };

    for (const auto & msg : batch) {
      if (shutdown_requested_.load(std::memory_order_relaxed)) {
        break;
      }
      dispatch_bridge_message(msg);
    }
    step("dispatch");

    // The services' maintenance (the A2R services against the ROS 2 graph, the shown services
    // against the kmod) walks every service, so it runs at most once a second, or right after a
    // service request; a burst of wakes at startup does not repeat it every loop (review R5-9).
    {
      constexpr auto kServiceSync = std::chrono::seconds(1);
      const auto now = std::chrono::steady_clock::now();
      const bool service_request = std::any_of(batch.begin(), batch.end(), [](const BridgeMsg & m) {
        return m.type == BridgeMsgType::Service;
      });
      service_sync_due_ = service_request || now - last_service_sync_ >= kServiceSync;
      if (service_sync_due_) {
        last_service_sync_ = now;
      }
    }

    // Gate the creating steps and re-check between them: each can dlopen a plugin
    // and build DDS entities, so shutdown may arrive mid-sweep.
    const auto shutting_down = [this]() {
      return shutdown_requested_.load(std::memory_order_relaxed);
    };

    // A step that throws (a ROS 2 graph query that rclcpp or rcl rejects, for instance) is logged
    // and tried again on the next loop, rather than ending the worker and with it every bridge of
    // the namespace (review R5-10).
    const auto guarded = [this](const char * what, const auto & sync) {
      try {
        sync();
      } catch (const std::exception & e) {
        RCLCPP_ERROR_THROTTLE(logger_, *clock_, 10000, "Bridge %s step failed: %s", what, e.what());
      }
    };

    if (shutting_down()) {
      break;
    }
    if (service_sync_due_) {
      guarded("service", [this]() { sync_a2r_services(); });
    }
    step("service");

    if (shutting_down()) {
      break;
    }
    guarded("topic", [this]() { sync_shown_groups(); });
    step("show");

    check_and_request_shutdown();
    step("cache");

    if (profiling) {
      profile_event(
        "loop", R"("batch":)" + std::to_string(batch.size()) + R"(,"received":)" +
                  std::to_string(profile_received_msgs_.load()) + R"(,"pending_max":)" +
                  std::to_string(profile_pending_max_.exchange(0)) + R"(,"total_us":)" +
                  std::to_string((bridge_profile_now_ns() - loop_start_ns) / 1000) + step_fields +
                  R"(,"services":)" + std::to_string(shown_services_.size()));
    }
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
  // PoC test hook, AGNOCAST_BRIDGE_TEST_EXEC_TIMEOUT_MS: how long an idle Agnocast child executor
  // waits before it looks at its ROS 2 work again (CIE's default is 50 ms).
  int exec_timeout_ms = 50;
  if (const char * timeout_env = std::getenv("AGNOCAST_BRIDGE_TEST_EXEC_TIMEOUT_MS")) {
    exec_timeout_ms = std::max(1, std::atoi(timeout_env));
  }
  executor_ = std::make_shared<agnocast::CallbackIsolatedAgnocastExecutor>(
    rclcpp::ExecutorOptions{}, exec_timeout_ms);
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
    profile_received_msgs_.fetch_add(1, std::memory_order_relaxed);
    if (pending_msgs_.size() > profile_pending_max_.load(std::memory_order_relaxed)) {
      profile_pending_max_.store(pending_msgs_.size(), std::memory_order_relaxed);
    }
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
      break;
    }
    case BridgeMsgType::Wake:
      // The topics are read from the kmod each sync; the message only wakes the worker, so that a
      // new endpoint is shown without waiting for the timeout.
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

std::string BridgeManager::on_socket_request() const
{
  return R"({"type":"bridge","ipc_ns":)" + std::to_string(self_ipc_ns_inode_) + R"(,"pid":)" +
         std::to_string(getpid()) + "}";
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

namespace
{

struct ListedTopic
{
  std::string name;
  uint32_t domain_id;
};

// *ok tells a failed list from an empty one (review R2-5). The list fails as a whole past
// MAX_TOPIC_NUM topics, service request topics included.
std::vector<ListedTopic> list_agnocast_topics(bool * ok = nullptr)
{
  // Called only from the worker thread. Kept, not made (and zeroed) again on every sync: 512 KiB
  // (review R2-8).
  static std::vector<char> names(static_cast<size_t>(MAX_TOPIC_NUM) * TOPIC_NAME_BUFFER_SIZE);
  static std::vector<uint32_t> domains(MAX_TOPIC_NUM);
  union ioctl_topic_list_args args = {};
  args.topic_name_buffer_addr = reinterpret_cast<uint64_t>(names.data());
  args.domain_id_buffer_addr = reinterpret_cast<uint64_t>(domains.data());
  args.topic_name_buffer_size = MAX_TOPIC_NUM;
  std::vector<ListedTopic> topics;
  if (ioctl(agnocast_fd, AGNOCAST_GET_TOPIC_LIST_CMD, &args) < 0) {
    if (ok != nullptr) {
      *ok = false;
    }
    return topics;
  }
  topics.reserve(args.ret_topic_num);
  for (uint32_t i = 0; i < args.ret_topic_num; i++) {
    const char * name = names.data() + static_cast<size_t>(i) * TOPIC_NAME_BUFFER_SIZE;
    topics.push_back({std::string(name, strnlen(name, TOPIC_NAME_BUFFER_SIZE)), domains[i]});
  }
  if (ok != nullptr) {
    *ok = true;
  }
  return topics;
}

// Called only from the worker thread. The buffer is kept and grown on -ENOBUFS, so the usual few
// endpoints per topic do not cost a buffer sized for the per-topic maximum.
std::vector<topic_endpoint_ret> get_topic_endpoints(
  const std::string & topic_name, uint32_t domain, bool * ok = nullptr,
  uint64_t * generation = nullptr)
{
  constexpr size_t MAX_ENDPOINT_NUM = MAX_PUBLISHER_NUM + MAX_SUBSCRIBER_NUM;
  static std::vector<topic_endpoint_ret> buffer(64);
  if (ok != nullptr) {
    *ok = true;
  }
  for (;;) {
    union ioctl_topic_endpoints_args args = {};
    args.topic_name = {topic_name.c_str(), topic_name.size()};
    args.endpoint_ret_buffer_addr = reinterpret_cast<uint64_t>(buffer.data());
    args.endpoint_ret_buffer_size = static_cast<uint32_t>(buffer.size());
    args.domain_id = domain;
    if (ioctl(agnocast_fd, AGNOCAST_GET_TOPIC_ENDPOINTS_CMD, &args) == 0) {
      if (generation != nullptr) {
        *generation = args.ret_topic_generation;
      }
      return {buffer.begin(), buffer.begin() + args.ret_endpoint_num};
    }
    if (errno != ENOBUFS || buffer.size() >= MAX_ENDPOINT_NUM) {
      // A topic that is gone is not an error (it has no endpoints); this is one.
      if (ok != nullptr) {
        *ok = false;
      }
      return {};
    }
    buffer.resize(std::min(buffer.size() * 4, MAX_ENDPOINT_NUM));
  }
}

int count_dir_entries(const char * path)
{
  DIR * dir = opendir(path);
  if (dir == nullptr) {
    return -1;
  }
  int num = 0;
  while (const struct dirent * entry = readdir(dir)) {
    if (entry->d_name[0] != '.') {
      num++;
    }
  }
  closedir(dir);
  return num;
}

long read_rss_kb()
{
  std::ifstream statm("/proc/self/statm");
  long size = 0;
  long resident = 0;
  statm >> size >> resident;
  return resident * (sysconf(_SC_PAGESIZE) / 1024);
}

// Routes a bridge endpoint to the Agnocast endpoints of its group's QoS.
bool set_bridge_group_route(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, uint32_t depth,
  bool transient_local, bool reliable, bool paused);

// The one SET_BRIDGE_ROUTE call: a group route (by_qos, with the group's QoS) or none, and paused
// or not (review R11-10).
bool write_bridge_route(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, bool by_qos,
  uint32_t depth, bool transient_local, bool reliable, bool paused)
{
  struct ioctl_set_bridge_route_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  args.id = id;
  args.is_publisher = is_publisher;
  args.paused = paused;
  args.by_qos = by_qos;
  args.qos_is_transient_local = transient_local;
  args.qos_is_reliable = reliable;
  args.qos_depth = depth;
  return ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_ROUTE_CMD, &args) == 0;
}

// Pauses or resumes a bridge subscriber that is not routed to a group (an A2R service's request
// subscriber). A resumed one takes what comes next, as the request topic is volatile.
bool set_bridge_paused(const std::string & topic_name, topic_local_id_t id, bool paused)
{
  return write_bridge_route(topic_name, id, false, false, 0, false, false, paused);
}

// The callback of a bridge's ROS 2 reader. Jazzy deep-copies the message for a callback that takes
// std::shared_ptr<SerializedMessage>, and not for one that takes a const reference; Humble takes
// only the former. The same split as the v2.4.1 bridge (BridgeLoader), here for the shown parts
// (review R2-9).
template <typename Relay>
auto r2a_reader_callback(Relay relay)
{
#if RCLCPP_VERSION_MAJOR >= 28
  return [relay](const rclcpp::SerializedMessage & msg) { relay(msg); };
#else
  return [relay](const std::shared_ptr<rclcpp::SerializedMessage> & msg) { relay(*msg); };
#endif
}

// A2R: the QoS of the group's Agnocast publishers, which its ROS 2 writers copy.
rclcpp::QoS a2r_writer_qos(const std::tuple<std::string, bool, uint32_t, bool, bool> & key)
{
  rclcpp::QoS qos{rclcpp::KeepLast(std::max<uint32_t>(std::get<2>(key), 1))};
  qos.reliable();
  if (std::get<3>(key)) {
    qos.transient_local();
  }
  return qos;
}

// A new bridge endpoint that is not routed would carry its whole topic (an unrouted bridge
// publisher reaches every subscriber, so the message arrives once per group), or a receiver made
// paused would stay so. The part is not made then (review R2-7).
void route_new_bridge_endpoint(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, uint32_t depth,
  bool transient_local, bool reliable)
{
  if (!set_bridge_group_route(
        topic_name, id, is_publisher, depth, transient_local, reliable, false)) {
    throw std::runtime_error(
      std::string("failed to route the bridge endpoint: ") + std::strerror(errno));
  }
}

bool set_bridge_group_route(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, uint32_t depth,
  bool transient_local, bool reliable, bool paused)
{
  return write_bridge_route(
    topic_name, id, is_publisher, true, depth, transient_local, reliable, paused);
}

bool set_bridge_qos(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, uint32_t depth,
  bool transient_local)
{
  struct ioctl_set_bridge_qos_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  args.id = id;
  args.is_publisher = is_publisher;
  args.qos_is_transient_local = transient_local;
  args.qos_depth = depth;
  return ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_QOS_CMD, &args) == 0;
}

bool write_external_ros2_nums(const std::string & topic_name, uint32_t subs, uint32_t pubs)
{
  struct ioctl_set_ros2_subscriber_num_args sub_num_args = {};
  sub_num_args.topic_name = {topic_name.c_str(), topic_name.size()};
  sub_num_args.ros2_subscriber_num = subs;
  const bool subs_ok = ioctl(agnocast_fd, AGNOCAST_SET_ROS2_SUBSCRIBER_NUM_CMD, &sub_num_args) == 0;
  struct ioctl_set_ros2_publisher_num_args pub_num_args = {};
  pub_num_args.topic_name = {topic_name.c_str(), topic_name.size()};
  pub_num_args.ros2_publisher_num = pubs;
  const bool pubs_ok = ioctl(agnocast_fd, AGNOCAST_SET_ROS2_PUBLISHER_NUM_CMD, &pub_num_args) == 0;
  return subs_ok && pubs_ok;
}

}  // namespace

void BridgeManager::profile_event(const std::string & ev, const std::string & fields)
{
  if (!bridge_profile_enabled()) {
    return;
  }
  bridge_profile_write(
    R"({"ev":")" + ev + R"(","t_ns":)" + std::to_string(bridge_profile_now_ns()) + "," + fields +
    "}");
}

// One group, and so one CIE thread, per part.
rclcpp::CallbackGroup::SharedPtr BridgeManager::create_shown_part_group(
  const std::shared_ptr<rclcpp::Node> & owner)
{
  auto group = owner->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  set_bridge_direction(group, true);
  return group;
}

// Called once the part's entity exists: CIE decides the executor kind from the group's contents.
void BridgeManager::attach_shown_part_group(const ShownPart & part)
{
  if (part.group) {
    executor_->add_callback_group(part.group, part.owner->get_node_base_interface());
  }
}

namespace
{
// The six services every node starts for its parameters, told apart by both name and type.
bool is_parameter_service(const std::string & service_name, const std::string & service_type)
{
  static const std::pair<const char *, const char *> kParameterServices[] = {
    {"/get_parameters", "rcl_interfaces/srv/GetParameters"},
    {"/get_parameter_types", "rcl_interfaces/srv/GetParameterTypes"},
    {"/set_parameters", "rcl_interfaces/srv/SetParameters"},
    {"/set_parameters_atomically", "rcl_interfaces/srv/SetParametersAtomically"},
    {"/describe_parameters", "rcl_interfaces/srv/DescribeParameters"},
    {"/list_parameters", "rcl_interfaces/srv/ListParameters"},
  };
  for (const auto & [suffix, type] : kParameterServices) {
    const std::string s = suffix;
    if (
      service_type == type && service_name.size() > s.size() &&
      service_name.compare(service_name.size() - s.size(), s.size(), s) == 0) {
      return true;
    }
  }
  return false;
}
}  // namespace

// As v2.4.1's service bridges do, an endpoint-less node of the agnocast::Node's name
// makes that node visible in the ROS 2 graph, for tools that look the node up before calling its
// services (ros2 param).
std::shared_ptr<rcl_node_t> BridgeManager::find_or_create_name_node(
  const std::pair<std::string, std::string> & identity)
{
  auto it = name_nodes_.find(identity);
  if (it != name_nodes_.end()) {
    if (auto node = it->second.lock()) {
      return node;
    }
  }

  rcl_context_t * rcl_ctx = rclcpp::contexts::get_global_default_context()->get_rcl_context().get();
  rcl_node_options_t options = rcl_node_get_default_options();
  options.enable_rosout = false;
  options.use_global_arguments = false;
  if (rcl_parse_arguments(0, nullptr, options.allocator, &(options.arguments)) != RCL_RET_OK) {
    rcl_reset_error();
    if (rcl_node_options_fini(&options) != RCL_RET_OK) {
      rcl_reset_error();
    }
    throw std::runtime_error("failed to parse arguments for the name node");
  }
  auto node = std::shared_ptr<rcl_node_t>(new rcl_node_t{}, [](rcl_node_t * n) {
    if (rcl_node_is_valid(n) && rcl_node_fini(n) != RCL_RET_OK) {
      rcl_reset_error();
    }
    delete n;  // NOLINT(cppcoreguidelines-owning-memory)
  });
  const rcl_ret_t ret =
    rcl_node_init(node.get(), identity.second.c_str(), identity.first.c_str(), rcl_ctx, &options);
  if (rcl_node_options_fini(&options) != RCL_RET_OK) {
    rcl_reset_error();
  }
  if (ret != RCL_RET_OK) {
    const std::string error = rcl_get_error_string().str;
    rcl_reset_error();
    throw std::runtime_error("failed to create the name node: " + error);
  }
  name_nodes_[identity] = node;
  return node;
}

bool BridgeManager::test_fail(const std::string & kind)
{
  const auto it = test_failures_.find(kind);
  if (it == test_failures_.end() || it->second.count == 0) {
    return false;
  }
  if (it->second.skip > 0) {
    it->second.skip--;
    return false;
  }
  it->second.count--;
  errno = EIO;
  return true;
}

void BridgeManager::inject_test_failure(const std::string & kind)
{
  if (test_fail(kind)) {
    throw std::runtime_error("injected " + kind + " failure (AGNOCAST_BRIDGE_TEST_FAIL)");
  }
}

// Called right after the failed ioctl, while errno is its. Logged once per error, until a list
// succeeds again.
void BridgeManager::warn_list_failure(const std::string & what)
{
  const std::string error = std::strerror(errno);
  if (error != last_list_error_) {
    RCLCPP_WARN(
      logger_, "Failed to get %s from the kernel module (%s); the parts stay as they are",
      what.c_str(), error.c_str());
    last_list_error_ = error;
  }
}

bool BridgeManager::retry_due(const RetryState & state)
{
  return state.failures == 0 || std::chrono::steady_clock::now() >= state.next_try;
}

bool BridgeManager::note_failure(RetryState & state, const std::string & error)
{
  constexpr uint32_t kMaxShift = 5;  // 1 s << 5 = 32 s, capped below.
  constexpr auto kMaxWait = std::chrono::seconds(30);
  state.failures++;
  const auto wait = std::min<std::chrono::seconds>(
    std::chrono::seconds(1U << std::min(state.failures - 1, kMaxShift)), kMaxWait);
  state.next_try = std::chrono::steady_clock::now() + wait;
  const bool warn = state.failures == 1 || error != state.error;
  state.error = error;
  return warn;
}

namespace
{
// What the kernel module lists on a service's request topic, read in one call (review R11-10).
struct RequestTopicView
{
  // Whether the kmod answered; the counts below are -1 if not.
  bool ok = false;
  // The Agnocast clients and servers other than the bridge's own. A client removed or exited but
  // kept for a held request is not counted, as the endpoint list leaves it out (review R12-1).
  int clients = -1;
  int servers = -1;
  // The strongest QoS of the Agnocast servers other than the bridge's own (its A2R server): the
  // deepest depth, reliable if any is. Counting the bridge's too, a real server arriving while the
  // A2R server is attached would read as dead (review R5-11).
  std::optional<rclcpp::QoS> server_qos;
  // The service types the Agnocast clients use; a client that does not give its type is left out
  // (review R9-2).
  std::set<std::string> client_types;
  // The sum of the depths of the Agnocast clients other than the bridge's own (0 if none), capped
  // as every depth the bridge writes. The ROS 2 client of an A2R service carries all of them, as an
  // R2A topic's sender carries all its ROS 2 publishers. An Agnocast client has no reliability (its
  // request publisher keeps none), so the ROS 2 client stays reliable.
  uint32_t client_depth_sum = 0;
  // The bridge's own subscriber, the A2R service's: the newest one, as ids only grow (review
  // R11-6).
  topic_local_id_t bridge_server_id = -1;
  // The bridge's own publisher, the R2A service's Agnocast client: the newest one, likewise.
  topic_local_id_t bridge_client_id = -1;
};

RequestTopicView view_request_topic(const std::string & service_name)
{
  RequestTopicView view;
  bool ok = true;
  const auto endpoints =
    get_topic_endpoints(create_service_request_topic_name(service_name), get_ros_domain_id(), &ok);
  if (!ok) {
    view.server_qos = rclcpp::ServicesQoS();  // Could not ask; treat it as alive.
    return view;
  }
  view.ok = true;
  view.clients = 0;
  view.servers = 0;
  uint32_t server_depth = 0;
  bool server_reliable = false;
  for (const auto & ep : endpoints) {
    if (ep.is_bridge) {
      if (!ep.is_publisher) {
        view.bridge_server_id = std::max(view.bridge_server_id, ep.id);
      } else {
        view.bridge_client_id = std::max(view.bridge_client_id, ep.id);
      }
      continue;
    }
    if (!ep.is_publisher) {
      view.servers++;
      server_depth = std::max(server_depth, ep.qos_depth);
      server_reliable |= ep.qos_is_reliable;
      continue;
    }
    view.clients++;
    view.client_depth_sum = static_cast<uint32_t>(std::min<uint64_t>(
      static_cast<uint64_t>(view.client_depth_sum) + ep.qos_depth, BRIDGE_QOS_DEPTH_MAX));
    std::string type(ep.type_name, strnlen(ep.type_name, TYPE_NAME_BUFFER_SIZE));
    if (!type.empty()) {
      view.client_types.insert(std::move(type));
    }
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

// Whether the service has an Agnocast server other than the bridge's own: the kernel module counts
// the bridge's subscribers apart. A failed ask reads as alive, keeping the part (review R7-14).
bool agnocast_service_alive(const std::string & service_name)
{
  return get_agnocast_subscriber_count(create_service_request_topic_name(service_name)) != 0;
}
}  // namespace

void BridgeManager::show_service(const BridgeMsgServicePayload & payload)
{
  const std::string service_name = static_cast<const char *>(payload.service_name);
  const std::string service_type = static_cast<const char *>(payload.service_type);
  if (const auto shown = shown_services_.find(service_name); shown != shown_services_.end()) {
    if (shown->second.type_name == service_type) {
      // Another Agnocast server of the name: the bridge's Agnocast client is deepened in the kmod
      // to the deepest server's depth, so that the bridge does not drop requests a server could
      // take. The ROS 2 service keeps the QoS it was made with (a DDS endpoint's QoS cannot
      // change).
      deepen_r2a_client(service_name, shown->second);
      return;
    }
    // The name came back with another type: its parts would relay with the old one (review R5-4).
    RCLCPP_INFO(
      logger_, "Service '%s' is now %s (was %s); showing it again", service_name.c_str(),
      service_type.c_str(), shown->second.type_name.c_str());
    bool param_groups_stopped = false;
    drop_shown_service(shown, param_groups_stopped);
    if (param_groups_stopped) {
      attach_param_groups();
    }
  }

  const int64_t start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
  // The groups added to the executor so far, taken off again if a later step throws (review R6-15).
  rclcpp::CallbackGroup::SharedPtr added_group;
  rclcpp::CallbackGroup::SharedPtr added_relay_group;
  // Outside the try, so that on a throw its groups are stopped (in the catch) before its entities
  // are dropped (review R7-4).
  ShownPart part;
  try {
    inject_test_failure("service");
    part.owner = container_node_;
    if (payload.create_shadow_node) {
      part.name_node = find_or_create_name_node(
        {static_cast<const char *>(payload.shadow_node_namespace),
         static_cast<const char *>(payload.shadow_node_name)});
    }
    const int64_t name_node_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
    // The service may already be gone; it is then removed on the next sync.
    const rclcpp::QoS qos =
      view_request_topic(service_name).server_qos.value_or(rclcpp::ServicesQoS());
    const int64_t qos_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
    // Stage 2: the shown ROS 2 service relays through a bridge-internal Agnocast client, created
    // together with it. The service is the DDS-side part, the client's group the kmod-side one.
    // Parameter services share one server group and one client group (see param_srv_group_).
    // Each of the two has its own thread.
    const bool shared_param_service = is_parameter_service(service_name, service_type);
    if (shared_param_service && !param_srv_group_) {
      param_srv_group_ =
        part.owner->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      param_client_group_ =
        part.owner->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      // Named, as their entities change with every Agnocast node that comes and goes and their
      // threads are made again when one goes (stop_param_groups / attach_param_groups).
      set_bridge_direction(param_srv_group_, true, "ParameterServices");
      set_bridge_direction(param_client_group_, true, "ParameterServiceClients");
    }
    ServiceBridgeEntity entity =
      shared_param_service
        ? BridgeLoader::create_r2a_service_bridge_in_groups(
            part.owner, service_name, service_type, qos, param_srv_group_, param_client_group_)
        : loader_->create_r2a_service_bridge(part.owner, service_name, service_type, qos);
    const int64_t created_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
    part.server = entity.entity_handle;
    part.type_name = service_type;
    part.service_client_depth = static_cast<uint32_t>(qos.depth());
    part.group = entity.srv_cb_group;
    part.relay_group = entity.client_cb_group;
    if (!shared_param_service) {
      set_bridge_direction(part.group, true);
      executor_->add_callback_group(part.group, part.owner->get_node_base_interface());
      added_group = part.group;
      set_bridge_direction(part.relay_group, true);
      inject_test_failure("service_relay_group");
      executor_->add_callback_group(part.relay_group, part.owner->get_node_base_interface());
      added_relay_group = part.relay_group;
    }
    shown_services_.emplace(service_name, std::move(part));
    // From here the groups are the shown part's, dropped with it.
    added_group.reset();
    added_relay_group.reset();
    if (shared_param_service) {
      // Attached once a part exists, so after it is in shown_services_ (review R1-2, R3-1): CIE
      // picks the executor kind from the contents.
      attach_param_groups();
    }
    if (const auto failed = failed_services_.find(service_name); failed != failed_services_.end()) {
      RCLCPP_INFO(
        logger_, "Showed service '%s' after %u failures", service_name.c_str(),
        failed->second.retry.failures);
      failed_services_.erase(failed);
    }
    if (bridge_profile_enabled()) {
      const int64_t end_ns = bridge_profile_now_ns();
      const auto & steps = last_service_create_profile();
      profile_event(
        "part", R"("kind":"server","dur_us":)" + std::to_string((end_ns - start_ns) / 1000) +
                  R"(,"name_node_us":)" + std::to_string((name_node_ns - start_ns) / 1000) +
                  R"(,"qos_us":)" + std::to_string((qos_ns - name_node_ns) / 1000) +
                  R"(,"create_us":)" + std::to_string((created_ns - qos_ns) / 1000) +
                  R"(,"client_us":)" + std::to_string(steps.client_us) + R"(,"copier_us":)" +
                  std::to_string(steps.copier_us) + R"(,"service_us":)" +
                  std::to_string(steps.service_us) + R"(,"attach_us":)" +
                  std::to_string((end_ns - created_ns) / 1000) + R"(,"param":)" +
                  (shared_param_service ? "true" : "false") + R"(,"plugin":)" +
                  (!shared_param_service && steps.plugin ? "true" : "false") + R"(,"name":")" +
                  service_name + "\"");
    }
  } catch (const std::exception & e) {
    stop_group(added_relay_group);
    stop_group(added_group);
    auto & failed = failed_services_[service_name];
    failed.payload = payload;
    if (note_failure(failed.retry, e.what())) {
      RCLCPP_WARN(logger_, "Failed to show service '%s': %s", service_name.c_str(), e.what());
    } else {
      RCLCPP_DEBUG(logger_, "Failed to show service '%s': %s", service_name.c_str(), e.what());
    }
  }
}

void BridgeManager::deepen_r2a_client(const std::string & service_name, ShownPart & part)
{
  const auto view = view_request_topic(service_name);
  if (!view.ok || !view.server_qos || view.bridge_client_id < 0) {
    return;
  }
  const auto want =
    std::min<uint32_t>(static_cast<uint32_t>(view.server_qos->depth()), BRIDGE_QOS_DEPTH_MAX);
  if (want <= part.service_client_depth) {
    return;
  }
  if (set_bridge_qos(
        create_service_request_topic_name(service_name), view.bridge_client_id, true, want,
        false)) {
    RCLCPP_INFO(
      logger_, "R2A shown: Agnocast client of '%s' deepened to %u (was %u)", service_name.c_str(),
      want, part.service_client_depth);
    part.service_client_depth = want;
  } else {
    RCLCPP_WARN(
      logger_, "Could not deepen the Agnocast client of '%s' to %u (%s)", service_name.c_str(),
      want, std::strerror(errno));
  }
}

void BridgeManager::retry_failed_services()
{
  std::vector<BridgeMsgServicePayload> due;
  for (auto it = failed_services_.begin(); it != failed_services_.end();) {
    if (shown_services_.count(it->first) > 0 || !agnocast_service_alive(it->first)) {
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

void BridgeManager::report_shown_parts(std::chrono::steady_clock::duration sync_time)
{
  // PoC statistics: only when asked for, as they read /proc and log at INFO (review R5-14).
  if (show_stats_path_.empty() && !bridge_profile_enabled()) {
    return;
  }
  size_t writers = 0;
  size_t readers = 0;
  for (const auto & [key, part] : shown_groups_) {
    if (part.pub_writers) {
      std::lock_guard<std::mutex> lock(part.pub_writers->mtx);
      writers += part.pub_writers->entries.size();
    } else {
      (part.writer ? writers : readers)++;
    }
  }
  size_t r2a_senders = 0;
  size_t idle_senders = 0;
  for (const auto & [key, part] : shown_groups_) {
    if (part.sender) {
      r2a_senders++;
      idle_senders += part.ever_had_ros2_pub ? 0 : 1;
    }
  }
  // Threads are logged too: CIE spawns a group's thread on its next monitoring pass, after the
  // part.
  const size_t part_num = shown_groups_.size() + shown_services_.size() + failed_groups_.size();
  const int thread_num = count_dir_entries("/proc/self/task");
  if (
    part_num == last_logged_part_num_ && thread_num == last_logged_thread_num_ &&
    idle_senders == last_logged_idle_senders_) {
    return;
  }
  last_logged_part_num_ = part_num;
  last_logged_thread_num_ = thread_num;
  last_logged_idle_senders_ = idle_senders;

  size_t name_nodes = 0;
  for (const auto & [identity, weak_node] : name_nodes_) {
    name_nodes += weak_node.expired() ? 0 : 1;
  }
  const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count();
  const auto sync_ms = std::chrono::duration_cast<std::chrono::milliseconds>(sync_time).count();
  char line[512];
  snprintf(
    line, sizeof(line),
    "{\"t_ns\":%lld,\"model\":\"%s\",\"unit\":\"%s\",\"writers\":%zu,\"readers\":%zu,"
    "\"servers\":%zu,"
    "\"failed\":%zu,\"threads\":%d,\"fds\":%d,\"rss_kb\":%ld,\"sync_ms\":%lld,"
    "\"reader_msgs\":%llu,\"server_reqs\":%llu,\"r2a_senders\":%zu,"
    "\"r2a_idle_senders\":%zu,\"name_nodes\":%zu}",
    static_cast<long long>(now_ns), "per_part", "group", writers, readers, shown_services_.size(),
    failed_groups_.size() + failed_services_.size() + failed_a2r_clients_.size(), thread_num,
    count_dir_entries("/proc/self/fd"), read_rss_kb(), static_cast<long long>(sync_ms),
    static_cast<unsigned long long>(shown_reader_msg_count_.load(std::memory_order_relaxed)),
    static_cast<unsigned long long>(shown_server_request_count_.load(std::memory_order_relaxed)),
    r2a_senders, idle_senders, name_nodes);
  RCLCPP_INFO(logger_, "show: %s", line);
  if (!show_stats_path_.empty()) {
    std::ofstream out(show_stats_path_, std::ios::app);
    out << line << '\n';
  }
}

// The kmod-side parts belong to the container node: they are not on the ROS 2 graph. One group,
// and so one CIE thread, per receiver.
rclcpp::CallbackGroup::SharedPtr BridgeManager::create_relay_group()
{
  auto group =
    container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  set_bridge_direction(group, false);
  return group;
}

void BridgeManager::attach_relay_group(const rclcpp::CallbackGroup::SharedPtr & group)
{
  executor_->add_callback_group(group, container_node_->get_node_base_interface());
}

// Takes a part's group off the executor and stops its thread, before the parts in it are dropped.
// The shared parameter groups are left alone: stop_param_groups() stops them for all their parts.
// The one place that does this, as CIE exits the process for a group it does not have (review
// R6-14).
void BridgeManager::stop_group(const rclcpp::CallbackGroup::SharedPtr & group)
{
  if (!group || group == param_srv_group_ || group == param_client_group_) {
    return;
  }
  executor_->remove_callback_group(group);
  executor_->stop_callback_group(group);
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
  if (const auto shown = shown_a2r_services_.find(service_name);
      shown != shown_a2r_services_.end()) {
    // The shown type is kept while any client still uses it; sync_a2r_services() makes the part
    // again once none does (review R7-3, R8-8, R9-2). Agnocast does not check a client's type
    // against a service's, so meanwhile the requests of a client of another type reach the
    // bridge's service and are read as the shown type, as between two Agnocast endpoints; hence
    // the warning.
    if (shown->second.type != service_type) {
      RCLCPP_WARN(
        logger_, "An Agnocast client of '%s' uses %s, but the service is shown as %s",
        service_name.c_str(), service_type.c_str(), shown->second.type.c_str());
    }
    return;
  }
  const auto failed = failed_a2r_clients_.find(service_name);
  if (failed != failed_a2r_clients_.end() && !retry_due(failed->second)) {
    return;
  }
  // With an Agnocast service the name is served inside Agnocast (and shown to ROS 2 as R2A).
  const auto servers =
    get_agnocast_subscriber_count(create_service_request_topic_name(service_name));
  if (servers != 0) {
    return;
  }
  try {
    inject_test_failure("a2r_client");
    ShownA2RService part;
    part.type = service_type;
    part.client_group =
      container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    set_bridge_direction(part.client_group, false);
    rclcpp::QoS client_qos = rclcpp::ServicesQoS();
    if (const auto depth = view_request_topic(service_name).client_depth_sum; depth > 0) {
      client_qos.keep_last(depth);
    }
    part.client_depth = static_cast<uint32_t>(client_qos.depth());
    part.client_slot = std::make_shared<A2RClientSlot>();
    part.client_slot->current = BridgeLoader::create_a2r_service_ros2_client(
      container_node_, service_name, part.type, client_qos, part.client_group);
    executor_->add_callback_group(part.client_group, container_node_->get_node_base_interface());
    shown_a2r_services_.emplace(service_name, std::move(part));
    RCLCPP_INFO(logger_, "A2R shown: ROS 2 client of '%s'", service_name.c_str());
    if (failed != failed_a2r_clients_.end()) {
      failed_a2r_clients_.erase(failed);
    }
  } catch (const std::exception & e) {
    if (note_failure(failed_a2r_clients_[service_name], e.what())) {
      RCLCPP_WARN(
        logger_, "Failed to show the ROS 2 client of '%s': %s", service_name.c_str(), e.what());
    }
  }
}

// Each tick: add the Agnocast service while a ROS 2 service exists and pause it while that is gone
// (resumed when it comes back), and drop the whole part when the Agnocast clients are gone or an
// Agnocast service took the name.
void BridgeManager::sync_a2r_services()
{
  // Names not shown: show those whose Agnocast service went away, forget those without clients.
  for (auto it = a2r_client_types_.begin(); it != a2r_client_types_.end();) {
    if (shown_a2r_services_.count(it->first) > 0) {
      ++it;
      continue;
    }
    const auto clients = view_request_topic(it->first).clients;
    if (clients == 0) {
      failed_a2r_clients_.erase(it->first);
      it = a2r_client_types_.erase(it);
      continue;
    }
    if (clients > 0) {
      show_a2r_client(it->first, it->second);  // Checks the Agnocast services itself.
    }
    ++it;
  }
  if (shown_a2r_services_.empty()) {
    return;
  }
  const auto ros2_services = collect_external_ros2_service_names(container_node_.get());
  for (auto it = shown_a2r_services_.begin(); it != shown_a2r_services_.end();) {
    const std::string & service_name = it->first;
    auto & part = it->second;
    const std::string request_topic = create_service_request_topic_name(service_name);
    const auto view = view_request_topic(service_name);
    const int clients = view.clients;
    const int servers = view.servers;
    if (!view.ok) {
      ++it;  // Could not ask the kmod; keep the part as it is until the next tick.
      continue;
    }
    if (clients == 0 || servers > 0) {
      RCLCPP_INFO(
        logger_, "A2R shown: dropping '%s' (Agnocast clients %d, Agnocast services %d)",
        service_name.c_str(), clients, servers);
      it = drop_shown_a2r_service(it);
      continue;
    }
    // No client uses the shown type any more: made again with theirs, on the next tick.
    const auto & client_types = view.client_types;
    if (!client_types.empty() && client_types.count(part.type) == 0) {
      const std::string & new_type = *client_types.begin();
      RCLCPP_INFO(
        logger_, "A2R service '%s' is now %s (was %s); showing it again", service_name.c_str(),
        new_type.c_str(), part.type.c_str());
      a2r_client_types_[service_name] = new_type;
      it = drop_shown_a2r_service(it);
      continue;
    }
    // More Agnocast clients came: a deeper ROS 2 client, which the Agnocast service takes once the
    // current one has no request waiting (see A2RClientSlot). Only raised.
    // A deeper client the Agnocast service has taken: its group becomes the current one, and the
    // old client's group is stopped.
    if (part.next_client_group) {
      bool taken = false;
      {
        std::lock_guard<std::mutex> lock(part.client_slot->mtx);
        taken = !part.client_slot->next;
      }
      if (taken) {
        stop_group(part.client_group);
        part.client_group = std::move(part.next_client_group);
        part.next_client_group.reset();
      }
    }
    if (view.client_depth_sum > part.client_depth && retry_due(part.client_retry)) {
      rclcpp::CallbackGroup::SharedPtr group;
      bool group_added = false;
      try {
        rclcpp::QoS client_qos = rclcpp::ServicesQoS();
        client_qos.keep_last(view.client_depth_sum);
        group = container_node_->create_callback_group(
          rclcpp::CallbackGroupType::MutuallyExclusive, false);
        set_bridge_direction(group, false);
        auto deeper = BridgeLoader::create_a2r_service_ros2_client(
          container_node_, service_name, part.type, client_qos, group);
        executor_->add_callback_group(group, container_node_->get_node_base_interface());
        group_added = true;
        std::shared_ptr<void> retired;  // Released after the lock.
        bool swap_now = false;
        {
          std::lock_guard<std::mutex> lock(part.client_slot->mtx);
          if (part.server) {
            retired = std::move(part.client_slot->next);  // A deeper one not taken yet.
            part.client_slot->next = std::move(deeper);
          } else {
            retired = std::move(part.client_slot->current);  // No service sends through it yet.
            part.client_slot->current = std::move(deeper);
            swap_now = true;
          }
        }
        if (swap_now) {
          stop_group(part.client_group);
          part.client_group = group;
        } else {
          stop_group(part.next_client_group);  // A deeper one not taken yet, if any.
          part.next_client_group = group;
        }
        RCLCPP_INFO(
          logger_, "A2R shown: ROS 2 client of '%s' made again with depth %u (was %u)",
          service_name.c_str(), view.client_depth_sum, part.client_depth);
        part.client_depth = view.client_depth_sum;
        part.client_retry = {};
      } catch (const std::exception & e) {
        if (group_added) {
          stop_group(group);
        }
        if (note_failure(part.client_retry, e.what())) {
          RCLCPP_WARN(
            logger_, "Failed to make the ROS 2 client of '%s' deeper: %s", service_name.c_str(),
            e.what());
        }
      }
    }
    const bool ros2_service = ros2_services.count(service_name) > 0;
    if (ros2_service && !part.server && retry_due(part.server_retry)) {
      try {
        inject_test_failure("a2r_server");
        part.server_group = container_node_->create_callback_group(
          rclcpp::CallbackGroupType::MutuallyExclusive, false);
        set_bridge_direction(part.server_group, false);
        part.server_drop_requests = std::make_shared<std::atomic<bool>>(false);
        rclcpp::QoS server_qos = rclcpp::ServicesQoS();
        if (view.client_depth_sum > 0) {
          server_qos.keep_last(view.client_depth_sum);
        }
        part.server = BridgeLoader::create_a2r_service_agnocast_server(
          container_node_, service_name, part.type, server_qos, part.client_slot, part.server_group,
          part.server_drop_requests);
        part.server_depth = static_cast<uint32_t>(server_qos.depth());
        part.server_depth_retry = {};
        executor_->add_callback_group(
          part.server_group, container_node_->get_node_base_interface());
        part.server_request_id = view_request_topic(service_name).bridge_server_id;
        part.server_paused = false;
        RCLCPP_INFO(logger_, "A2R shown: Agnocast service of '%s'", service_name.c_str());
        part.server_retry = {};
      } catch (const std::exception & e) {
        part.server.reset();
        part.server_group.reset();
        if (note_failure(part.server_retry, e.what())) {
          RCLCPP_WARN(
            logger_, "Failed to add the Agnocast service of '%s': %s", service_name.c_str(),
            e.what());
        }
      }
    } else if (!ros2_service) {
      part.server_retry = {};
    }
    // More Agnocast clients came: the Agnocast service's request subscriber is deepened in the
    // kmod, in place (no new topic-local id). Paused or not.
    if (
      part.server && part.server_request_id >= 0 && view.client_depth_sum > part.server_depth &&
      retry_due(part.server_depth_retry)) {
      if (set_bridge_qos(
            request_topic, part.server_request_id, false, view.client_depth_sum, false)) {
        RCLCPP_INFO(
          logger_, "A2R shown: Agnocast service of '%s' deepened to %u (was %u)",
          service_name.c_str(), view.client_depth_sum, part.server_depth);
        part.server_depth = view.client_depth_sum;
        part.server_depth_retry = {};
      } else {
        const std::string error = std::strerror(errno);
        if (note_failure(part.server_depth_retry, error)) {
          RCLCPP_WARN(
            logger_, "Could not deepen the Agnocast service of '%s' to %u (%s)",
            service_name.c_str(), view.client_depth_sum, error.c_str());
        }
      }
    }
    // While the ROS 2 service is gone the Agnocast service is paused, not dropped: a new one would
    // take new topic-local ids, which the kmod never reuses (review R10-4, hole 31). A paused
    // bridge subscriber is not counted, so the clients see no service meanwhile. The requests
    // waiting for the gone service, held by the Agnocast service or in the ROS 2 client, get no
    // response, as when the service was dropped: the service drops them on its own thread, where
    // it sends them (review R11-2, R12-2, R12-3).
    if (!ros2_service && part.server && !part.server_paused) {
      RCLCPP_INFO(logger_, "A2R shown: ROS 2 service of '%s' gone", service_name.c_str());
      if (part.server_drop_requests) {
        part.server_drop_requests->store(true);
      }
      if (part.server_request_id < 0) {
        part.server_request_id = view.bridge_server_id;  // Not found when made (review R12-7).
      }
      if (
        part.server_request_id >= 0 &&
        set_bridge_paused(request_topic, part.server_request_id, true)) {
        part.server_paused = true;
      } else {
        stop_group(part.server_group);
        part.server_group.reset();
        drop_a2r_server(part);
      }
    } else if (ros2_service && part.server && part.server_paused) {
      if (set_bridge_paused(request_topic, part.server_request_id, false)) {
        part.server_paused = false;
        RCLCPP_INFO(
          logger_, "A2R shown: ROS 2 service of '%s' back; Agnocast service resumed",
          service_name.c_str());
      } else {
        // Dropped instead, as when a pause fails, and made again on a later tick (review R14-4).
        RCLCPP_WARN(
          logger_, "A2R shown: could not resume the Agnocast service of '%s' (%s); making it again",
          service_name.c_str(), std::strerror(errno));
        stop_group(part.server_group);
        part.server_group.reset();
        drop_a2r_server(part);
      }
    }
    ++it;
  }
}

std::map<std::string, BridgeManager::ShownA2RService>::iterator
BridgeManager::drop_shown_a2r_service(std::map<std::string, ShownA2RService>::iterator it)
{
  auto & part = it->second;
  stop_group(part.server_group);  // The Agnocast service holds the ROS 2 client.
  stop_group(part.client_group);
  stop_group(part.next_client_group);
  drop_a2r_server(part);
  part.client_slot.reset();
  return shown_a2r_services_.erase(it);
}

// A request the ROS 2 client still waits a response for holds the Agnocast service through its
// callback, and the Agnocast service holds the ROS 2 client, so the service would outlive the part
// and stay in the kernel module without a thread (review R1-4). Dropping those requests first
// breaks the cycle. Their callers get no response, as when a ROS 2 service goes away.
void BridgeManager::drop_a2r_server(ShownA2RService & part)
{
  prune_a2r_requests(part);
  part.server.reset();
  part.server_request_id = -1;
  part.server_paused = false;
}

void BridgeManager::prune_a2r_requests(ShownA2RService & part)
{
  if (!part.client_slot) {
    return;
  }
  // Both: a deeper client not taken yet has none waiting, but it costs nothing to be sure.
  std::lock_guard<std::mutex> lock(part.client_slot->mtx);
  size_t pruned = 0;
  for (const auto & handle : {part.client_slot->current, part.client_slot->next}) {
    if (handle) {
      pruned +=
        std::static_pointer_cast<vendor_rclcpp::GenericClient>(handle)->prune_pending_requests();
    }
  }
  if (pruned > 0) {
    RCLCPP_INFO(logger_, "A2R shown: dropped %zu requests waiting for a response", pruned);
  }
}

// The parameter-service groups' threads run every parameter service's part. A receive already
// queued there for a dropped client would fail in the kernel module, and its callback holds the
// client itself, so the threads are stopped before any part is dropped (review R1-1).
void BridgeManager::stop_param_groups()
{
  if (!param_groups_attached_) {
    return;
  }
  executor_->remove_callback_group(param_srv_group_);
  executor_->remove_callback_group(param_client_group_);
  executor_->stop_callback_group(param_srv_group_);
  executor_->stop_callback_group(param_client_group_);
  param_groups_attached_ = false;
}

void BridgeManager::attach_param_groups()
{
  if (param_groups_attached_ || !param_srv_group_) {
    return;
  }
  const bool has_part = std::any_of(
    shown_services_.begin(), shown_services_.end(),
    [this](const auto & entry) { return entry.second.group == param_srv_group_; });
  if (!has_part) {
    return;
  }
  // The new threads' executors register the remaining clients' receivers again, and receive once
  // in case the stopped thread had consumed a wakeup.
  rearm_callback_group(param_client_group_);
  executor_->add_callback_group(param_srv_group_, container_node_->get_node_base_interface());
  executor_->add_callback_group(param_client_group_, container_node_->get_node_base_interface());
  param_groups_attached_ = true;
}

// Drops one shown service's parts. The shared parameter groups are stopped (once, noted in
// param_groups_stopped) and left for the caller to attach again after its drops.
std::map<std::string, BridgeManager::ShownPart>::iterator BridgeManager::drop_shown_service(
  std::map<std::string, ShownPart>::iterator it, bool & param_groups_stopped)
{
  const auto & part = it->second;
  if (part.group && part.group == param_srv_group_) {
    if (!param_groups_stopped) {
      stop_param_groups();
      param_groups_stopped = true;
    }
    return shown_services_.erase(it);
  }
  stop_group(part.group);
  stop_group(part.relay_group);
  return shown_services_.erase(it);
}

void BridgeManager::retire_dead_services()
{
  bool param_groups_stopped = false;
  for (auto it = shown_services_.begin(); it != shown_services_.end();) {
    if (agnocast_service_alive(it->first)) {
      ++it;
      continue;
    }
    it = drop_shown_service(it, param_groups_stopped);
  }
  if (param_groups_stopped) {
    attach_param_groups();
  }
}

// One set of parts per topic and QoS of the Agnocast endpoints, owned by the bridge
// node. The DDS-side parts are created up front; the kmod-side ones follow the ROS 2 side.
void BridgeManager::sync_shown_groups()
{
  const auto start = std::chrono::steady_clock::now();
  // The domain the kmod tags this process's topics with, read as get_ros_domain_id() reads it; rcl
  // reads ROS_DOMAIN_ID its own way, and the two differ for spellings like "010" (review R5-1).
  const uint32_t own_domain = get_ros_domain_id();

  std::set<GroupKey> seen;
  // A list or an endpoint query the kernel module failed to answer keeps what it would have
  // listed, rather than dropping every part as if the topics were gone (review R2-5).
  const auto keep_parts_of = [this, &seen](const std::string * topic_name) {
    for (const auto & [key, part] : shown_groups_) {
      if (topic_name == nullptr || std::get<0>(key) == *topic_name) {
        seen.insert(key);
      }
    }
    for (const auto & [key, retry] : failed_groups_) {
      if (topic_name == nullptr || std::get<0>(key) == *topic_name) {
        seen.insert(key);
      }
    }
  };
  bool query_failed = false;
  std::set<std::string> new_topics;  // a part was made for it in this sync
  bool listed = !test_fail("topic_list");
  const auto topics = listed ? list_agnocast_topics(&listed) : std::vector<ListedTopic>{};
  if (!listed) {
    warn_list_failure("the topic list");
    keep_parts_of(nullptr);
    query_failed = true;
  }
  const auto listed_at = std::chrono::steady_clock::now();
  size_t created = 0;
  for (const auto & topic : topics) {
    if (topic.domain_id != own_domain || topic.name.rfind("/AGNOCAST_SRV_", 0) == 0) {
      continue;
    }

    const auto endpoints_listed_at = std::chrono::steady_clock::now();
    bool endpoints_ok = !test_fail("endpoints");
    uint64_t generation = 0;
    const auto endpoints =
      endpoints_ok ? get_topic_endpoints(topic.name, topic.domain_id, &endpoints_ok, &generation)
                   : std::vector<topic_endpoint_ret>{};
    if (!endpoints_ok) {
      warn_list_failure("the endpoints of '" + topic.name + "'");
      keep_parts_of(&topic.name);
      query_failed = true;
      continue;
    }
    std::vector<std::pair<topic_local_id_t, bool>> endpoint_ids;
    for (const auto & ep : endpoints) {
      if (!ep.is_bridge) {
        endpoint_ids.emplace_back(ep.id, ep.is_publisher);
      }
    }
    std::sort(endpoint_ids.begin(), endpoint_ids.end());
    auto & last_ids = topic_endpoint_ids_[topic.name];
    if (last_ids != endpoint_ids) {
      new_topics.insert(topic.name);
      last_ids = std::move(endpoint_ids);
    }
    std::map<GroupKey, std::string> groups;
    std::map<GroupKey, std::set<topic_local_id_t>> publisher_ids;
    for (const auto & ep : endpoints) {
      const std::string type_name(ep.type_name, strnlen(ep.type_name, TYPE_NAME_BUFFER_SIZE));
      if (ep.is_bridge || type_name.empty()) {
        continue;
      }
      const GroupKey key{
        topic.name, ep.is_publisher, ep.qos_depth, ep.qos_is_transient_local,
        !ep.is_publisher && ep.qos_is_reliable};
      groups.emplace(key, type_name);
      if (ep.is_publisher) {
        publisher_ids[key].insert(ep.id);
      }
    }

    for (const auto & [key, type_name] : groups) {
      if (const auto shown = shown_groups_.find(key); shown != shown_groups_.end()) {
        if (shown->second.type_name != type_name) {
          // The topic came back with another type (made again between two syncs): left unseen, its
          // parts are dropped below and made again with the new type next sync (review R5-4).
          RCLCPP_INFO(
            logger_, "'%s' is now %s (was %s); showing it again", std::get<0>(key).c_str(),
            type_name.c_str(), shown->second.type_name.c_str());
          continue;
        }
        seen.insert(key);
        continue;
      }
      seen.insert(key);
      const auto failed = failed_groups_.find(key);
      if (failed != failed_groups_.end() && !retry_due(failed->second)) {
        continue;
      }

      const auto & [topic_name, is_publisher, depth, transient_local, reliable] = key;
      const int64_t part_start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
      try {
        inject_test_failure("group");
        // Every step that can throw comes before the group is attached, except the emplace below
        // (review R8-12, R9-7).
        ShownPart part;
        part.owner = container_node_;
        part.type_name = type_name;
        part.qos_depth = depth;
        part.qos_is_transient_local = transient_local;
        const size_t dds_depth = std::max<uint32_t>(depth, 1);
        if (is_publisher && transient_local) {
          // The writers, one per publisher, are made just below with the publishers' ids.
          part.pub_writers = std::make_shared<PublisherWriterTable>();
        } else if (is_publisher) {
          part.writer = create_generic_publisher_cached(
            container_node_, topic_name, type_name, a2r_writer_qos(key));
        } else {
          rclcpp::QoS qos{rclcpp::KeepLast(dds_depth)};
          if (reliable) {
            qos.reliable();
          } else {
            qos.best_effort();
          }
          if (transient_local) {
            qos.transient_local();
          }
          // The sender first, routed to the group, so that the reader never receives what it
          // cannot pass on. Its QoS follows the ROS 2 publishers once they are known.
          // Capped as every depth the bridge writes later is (review R10-5, R11-5).
          const uint32_t sender_depth =
            std::min<uint32_t>(static_cast<uint32_t>(dds_depth), BRIDGE_QOS_DEPTH_MAX);
          rclcpp::QoS sender_qos{rclcpp::KeepLast(sender_depth)};
          if (transient_local) {
            sender_qos.transient_local();
          }
          auto sender = std::make_shared<agnocast::GenericPublisher>(
            container_node_.get(), topic_name, type_name, sender_qos, agnocast::PublisherOptions{},
            agnocast::PublisherRole::BridgeInternal);
          if (test_fail("route")) {
            throw std::runtime_error("injected route failure (AGNOCAST_BRIDGE_TEST_FAIL)");
          }
          route_new_bridge_endpoint(
            topic_name, sender->get_id(), true, depth, transient_local, reliable);
          part.sender = sender;
          part.applied_depth = sender_depth;
          part.applied_transient_local = transient_local;

          part.group = create_shown_part_group(container_node_);
          rclcpp::SubscriptionOptions options;
          options.callback_group = part.group;
          options.ignore_local_publications = true;
          part.reader = create_generic_subscription_cached(
            container_node_, topic_name, type_name, qos,
            r2a_reader_callback([this, sender](const rclcpp::SerializedMessage & msg) {
              shown_reader_msg_count_.fetch_add(1, std::memory_order_relaxed);
              sender->publish(msg);
            }),
            options);
          attach_shown_part_group(part);
        }
        const auto attached_group = part.group;
        try {
          shown_groups_.emplace(key, std::move(part));
        } catch (...) {
          stop_group(attached_group);  // Only on an allocation failure; the group is attached.
          throw;
        }
        new_topics.insert(topic_name);
        created++;
        if (failed != failed_groups_.end()) {
          RCLCPP_INFO(
            logger_, "Showed the %s group of '%s' (depth %u) after %u failures",
            is_publisher ? "publisher" : "subscriber", topic_name.c_str(), depth,
            failed->second.failures);
          failed_groups_.erase(failed);
        }
        if (bridge_profile_enabled()) {
          profile_event(
            "part", std::string(R"("kind":")") + (is_publisher ? "writer" : "reader") +
                      R"(","dur_us":)" +
                      std::to_string((bridge_profile_now_ns() - part_start_ns) / 1000) +
                      R"(,"name":")" + topic_name + R"(","type":")" + type_name + "\"");
        }
      } catch (const std::exception & e) {
        if (note_failure(failed_groups_[key], e.what())) {
          RCLCPP_WARN(
            logger_, "Failed to show the %s group of '%s' (type '%s', depth %u): %s",
            is_publisher ? "publisher" : "subscriber", topic_name.c_str(), type_name.c_str(), depth,
            e.what());
        }
      }
    }

    if (test_pub_writers_delay_ms_ > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(test_pub_writers_delay_ms_));
    }
    for (const auto & [key, ids] : publisher_ids) {
      // A group left out of `seen` (its type changed) is dropped below (review R6-7).
      if (seen.count(key) == 0) {
        continue;
      }
      const auto it = shown_groups_.find(key);
      if (it != shown_groups_.end() && it->second.pub_writers) {
        sync_pub_writers(key, it->second, ids, endpoints_listed_at, generation);
      }
    }
  }

  for (auto it = shown_groups_.begin(); it != shown_groups_.end();) {
    if (seen.count(it->first) > 0) {
      ++it;
      continue;
    }
    auto & part = it->second;
    stop_group(part.relay_group);
    stop_group(part.group);
    it = shown_groups_.erase(it);
  }

  const auto relay_start = std::chrono::steady_clock::now();
  constexpr auto kFullRelaySync = std::chrono::seconds(5);
  // check_and_clear() first: a change during this sync is then seen by the next one.
  const bool graph_changed = graph_event_ && graph_event_->check_and_clear();
  const bool full_relay_sync =
    graph_changed || relay_start - last_full_relay_sync_ >= kFullRelaySync;
  if (full_relay_sync) {
    last_full_relay_sync_ = relay_start;
  }
  size_t relayed_topics = 0;
  std::set<std::string> shown_topics;
  // A failed part is synced again only when its retry is due: until then the sync would find
  // nothing to do (review R4-7).
  const auto due = [this](const RetryState & state) {
    return state.failures > 0 && retry_due(state);
  };
  for (auto it = shown_groups_.begin(); it != shown_groups_.end();) {
    const std::string topic_name = std::get<0>(it->first);
    shown_topics.insert(topic_name);
    std::vector<GroupKey> keys;
    bool retrying = false;
    for (; it != shown_groups_.end() && std::get<0>(it->first) == topic_name; ++it) {
      keys.push_back(it->first);
      // The writers' retry is sync_pub_writers()'s, run every sync (review R6-11).
      retrying |= due(it->second.relay_retry);
    }
    const auto pending = relay_pending_topics_.find(topic_name);
    const bool pending_due = pending != relay_pending_topics_.end() && retry_due(pending->second);
    if (full_relay_sync || retrying || new_topics.count(topic_name) > 0 || pending_due) {
      // One topic whose ROS 2 side cannot be queried does not stop the others (review R5-10).
      bool synced = false;
      try {
        synced = sync_group_relays(topic_name, keys);
      } catch (const std::exception & e) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 10000, "Failed to sync the relays of '%s': %s", topic_name.c_str(),
          e.what());
      }
      if (synced) {
        relay_pending_topics_.erase(topic_name);
      } else {
        note_failure(relay_pending_topics_[topic_name], "kmod write");
      }
      relayed_topics++;
    }
  }
  for (auto it = relay_pending_topics_.begin(); it != relay_pending_topics_.end();) {
    it = shown_topics.count(it->first) > 0 ? std::next(it) : relay_pending_topics_.erase(it);
  }
  if (bridge_profile_enabled()) {
    profile_event(
      "relay_sync", R"("dur_us":)" +
                      std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(
                                       std::chrono::steady_clock::now() - relay_start)
                                       .count()) +
                      R"(,"topics":)" + std::to_string(relayed_topics) + R"(,"full":)" +
                      (full_relay_sync ? "true" : "false"));
  }
  for (auto it = failed_groups_.begin(); it != failed_groups_.end();) {
    it = (seen.count(it->first) > 0) ? std::next(it) : failed_groups_.erase(it);
  }
  if (!query_failed) {
    last_list_error_.clear();
  }
  if (listed) {
    std::set<std::string> listed_names;
    for (const auto & topic : topics) {
      listed_names.insert(topic.name);
    }
    for (auto it = topic_endpoint_ids_.begin(); it != topic_endpoint_ids_.end();) {
      it = listed_names.count(it->first) > 0 ? std::next(it) : topic_endpoint_ids_.erase(it);
    }
  }

  if (service_sync_due_) {
    retire_dead_services();
    retry_failed_services();
  }

  if (bridge_profile_enabled() && created > 0) {
    const auto to_us = [](std::chrono::steady_clock::duration d) {
      return std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(d).count());
    };
    profile_event(
      "show", R"("topics":)" + std::to_string(topics.size()) + R"(,"list_us":)" +
                to_us(listed_at - start) + R"(,"created":)" + std::to_string(created) +
                R"(,"total_us":)" + to_us(std::chrono::steady_clock::now() - start));
  }
  report_shown_parts(std::chrono::steady_clock::now() - start);
}

// One writer per publisher in the table: made for a new publisher, dropped with a gone one. The
// receiver also makes one for a message whose publisher came since the last sync, so that a
// publisher that publishes once right after it starts is not lost.
void BridgeManager::sync_pub_writers(
  const GroupKey & key, ShownPart & part, const std::set<topic_local_id_t> & publisher_ids,
  std::chrono::steady_clock::time_point listed_at, uint64_t generation)
{
  const auto & topic_name = std::get<0>(key);
  auto & table = *part.pub_writers;
  {
    // The writers of a topic made again are for publishers that are gone (review R4-1).
    std::lock_guard<std::mutex> lock(table.mtx);
    if (table.forget_other_generation(generation)) {
      RCLCPP_INFO(
        logger_, "'%s' was made again; dropped the writers of its old publishers",
        topic_name.c_str());
    }
  }
  // The wait between retries holds back only the making of writers: the writers of gone publishers
  // are dropped every sync (review R6-4).
  const bool make_due = retry_due(part.pub_writer_retry);
  std::vector<topic_local_id_t> missing;
  {
    std::lock_guard<std::mutex> lock(table.mtx);
    auto & entries = table.entries;
    for (auto it = entries.begin(); it != entries.end();) {
      if (publisher_ids.count(it->first) > 0) {
        ++it;
        continue;
      }
      // A writer the receiver made after the list was taken is for a publisher the list missed.
      if (it->second.made_at > listed_at) {
        if (test_pub_writers_delay_ms_ > 0) {
          RCLCPP_INFO(
            logger_, "Kept the writer of publisher %d on '%s', made after the endpoint list",
            it->first, topic_name.c_str());
        }
        ++it;
        continue;
      }
      it = entries.erase(it);
    }
    for (const auto id : publisher_ids) {
      if (make_due && entries.count(id) == 0) {
        missing.push_back(id);
      }
    }
  }
  if (!make_due) {
    return;
  }
  // Made outside the lock, which the relays take (review R3-4); one a relay made meanwhile stays.
  for (const auto id : missing) {
    std::shared_ptr<rclcpp::GenericPublisher> made;
    try {
      made = create_generic_publisher_cached(
        container_node_, topic_name, part.type_name, a2r_writer_qos(key));
    } catch (const std::exception & e) {
      if (note_failure(part.pub_writer_retry, e.what())) {
        RCLCPP_WARN(
          logger_, "Failed to show a publisher of '%s' (depth %u): %s", topic_name.c_str(),
          std::get<2>(key), e.what());
      }
      return;
    }
    std::lock_guard<std::mutex> lock(table.mtx);
    table.entries.try_emplace(
      id, PublisherWriterTable::Entry{std::move(made), -1, std::chrono::steady_clock::now()});
  }
  part.pub_writer_retry = {};
}

// Each kmod-side part stands in for the ROS 2 endpoints on the other side of its DDS-side part,
// which reach every group alike, so it takes the strongest of them: the receiver the deepest ROS 2
// subscriber, the sender the ROS 2 publishers' depths summed (one sender holds them all). Both
// start from the group's QoS and are only ever raised.
bool BridgeManager::sync_group_relays(
  const std::string & topic_name, const std::vector<GroupKey> & keys)
{
  bool written = true;
  // The bridge's own endpoints are all on the container node (review R2-10).
  const std::string self_name = container_node_->get_name();
  const std::string self_ns = container_node_->get_namespace();
  const auto is_external = [&self_name, &self_ns](const rclcpp::TopicEndpointInfo & info) {
    return info.node_name() != self_name || info.node_namespace() != self_ns;
  };
  // Depths are capped at what the kmod takes (review R10-5); the sum is taken in 64 bits.
  const auto capped = [](uint64_t depth) {
    return static_cast<uint32_t>(std::min<uint64_t>(depth, BRIDGE_QOS_DEPTH_MAX));
  };
  uint32_t external_subs = 0;
  uint32_t sub_depth_max = 0;
  for (const auto & info : container_node_->get_subscriptions_info_by_topic(topic_name)) {
    if (is_external(info)) {
      external_subs++;
      sub_depth_max =
        std::max(sub_depth_max, capped(info.qos_profile().get_rmw_qos_profile().depth));
    }
  }
  uint32_t external_pubs = 0;
  uint64_t pub_depth_total = 0;
  bool pub_transient_local = false;
  for (const auto & info : container_node_->get_publishers_info_by_topic(topic_name)) {
    if (is_external(info)) {
      external_pubs++;
      const auto & rmw_qos = info.qos_profile().get_rmw_qos_profile();
      pub_depth_total += rmw_qos.depth;
      pub_transient_local |= (rmw_qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
    }
  }
  const uint32_t pub_depth_sum = capped(pub_depth_total);
  if (test_fail("relay_write")) {
    RCLCPP_INFO(logger_, "Injected a kmod write failure on '%s'", topic_name.c_str());
    written = false;
  } else {
    written &= write_external_ros2_nums(topic_name, external_subs, external_pubs);
  }

  for (const auto & key : keys) {
    auto & part = shown_groups_.at(key);
    const auto & [unused_topic, is_publisher, depth, transient_local, reliable] = key;
    const uint32_t group_depth = std::max<uint32_t>(depth, 1);

    if (!is_publisher) {
      part.ever_had_ros2_pub |= (external_pubs > 0);
      // R2A: the sender always carries; only its QoS follows the ROS 2 publishers, and only upward:
      // the publishers become visible one by one, and lowering the depth to a partial sum would
      // drop what the ones not yet visible have already sent.
      const uint32_t want_depth = std::max(part.applied_depth, pub_depth_sum);
      const bool want_transient_local = part.applied_transient_local || pub_transient_local;
      if (
        want_depth != part.applied_depth || want_transient_local != part.applied_transient_local) {
        if (set_bridge_qos(
              topic_name, part.sender->get_id(), true, want_depth, want_transient_local)) {
          part.applied_depth = want_depth;
          part.applied_transient_local = want_transient_local;
        } else {
          written = false;
        }
      }
      continue;
    }

    // A2R: the receiver is made when the topic first has an external reader. A transient-local
    // group's receiver takes the latest messages when it starts or resumes: as many as the deepest
    // reader keeps, across all the group's publishers. A late reader of depth N so gets the newest
    // N, as from plain ROS 2 publishers: a depth-1 transient-local reader of three ROS 2 publishers
    // that each published once also keeps one (measured, review R5-2; review_tests/r5x).
    const uint32_t want_depth = std::min<uint32_t>(
      sub_depth_max > 0 ? sub_depth_max : group_depth, BRIDGE_QOS_DEPTH_MAX);  // review R13-2
    if (!part.receiver) {
      if (external_subs == 0) {
        part.relay_retry = {};
        continue;
      }
      if (!retry_due(part.relay_retry)) {
        continue;
      }
      const int64_t start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
      try {
        rclcpp::QoS qos{rclcpp::KeepLast(want_depth)};
        qos.reliable();
        if (transient_local) {
          qos.transient_local();
        }
        part.relay_group = create_relay_group();
        agnocast::SubscriptionOptions options;
        options.callback_group = part.relay_group;
        options.ignore_local_publications = true;
        std::function<void(const rclcpp::SerializedMessage &)> relay;
        if (part.pub_writers) {
          relay = [table = part.pub_writers, node = container_node_, topic_name,
                   type_name = part.type_name,
                   writer_qos = a2r_writer_qos(key)](const rclcpp::SerializedMessage & msg) {
            const topic_local_id_t publisher_id = agnocast::get_receiving_publisher_id();
            const int64_t entry_id = agnocast::get_receiving_entry_id();
            // A receiver made again takes the latest messages from the kmod once more; the ones
            // the writer already published are in its history. Called with the lock held.
            const auto take = [entry_id](PublisherWriterTable::Entry & entry) {
              if (entry_id >= 0 && entry_id <= entry.last_entry) {
                return std::shared_ptr<rclcpp::GenericPublisher>{};
              }
              entry.last_entry = entry_id;
              return entry.writer;
            };
            std::shared_ptr<rclcpp::GenericPublisher> writer;
            {
              std::lock_guard<std::mutex> lock(table->mtx);
              const auto it = table->entries.find(publisher_id);
              if (it != table->entries.end()) {
                writer = take(it->second);
                if (!writer) {
                  return;
                }
              }
            }
            if (!writer) {
              // A publisher the manager has not synced yet. Its first messages are often its only
              // ones, so the writer is made here rather than the message dropped. Made outside the
              // lock, which the other publishers' relays and the sync take (review R3-4); one made
              // meanwhile by the sync is used instead.
              std::shared_ptr<rclcpp::GenericPublisher> made;
              try {
                made = create_generic_publisher_cached(node, topic_name, type_name, writer_qos);
              } catch (const std::exception &) {
                return;
              }
              std::lock_guard<std::mutex> lock(table->mtx);
              auto & entry = table->entries
                               .try_emplace(
                                 publisher_id,
                                 PublisherWriterTable::Entry{
                                   std::move(made), -1, std::chrono::steady_clock::now()})
                               .first->second;
              writer = take(entry);
              if (!writer) {
                return;
              }
            }
            writer->publish(msg);
          };
        } else {
          relay = [writer = part.writer](const rclcpp::SerializedMessage & msg) {
            writer->publish(msg);
          };
        }
        set_next_bridge_subscription_paused(true);
        part.receiver = std::make_shared<agnocast::GenericSubscription>(
          container_node_.get(), topic_name, part.type_name, qos, relay, options,
          agnocast::SubscriptionRole::BridgeInternal);
        if (part.pub_writers) {
          // The receiver keeps the topic from being made again, so its generation is final now;
          // the endpoint list may have been of an earlier one. Before the first receive (review
          // R4-1).
          bool ok = true;
          uint64_t generation = 0;
          get_topic_endpoints(topic_name, get_ros_domain_id(), &ok, &generation);
          if (ok) {
            std::lock_guard<std::mutex> lock(part.pub_writers->mtx);
            if (part.pub_writers->forget_other_generation(generation)) {
              RCLCPP_INFO(
                logger_, "'%s' was made again before its receiver; dropped the old writers",
                topic_name.c_str());
            }
          }
        }
        // Routed before the group reaches the executor, so the first receive is already routed.
        if (test_fail("route")) {
          throw std::runtime_error("injected route failure (AGNOCAST_BRIDGE_TEST_FAIL)");
        }
        route_new_bridge_endpoint(
          topic_name, part.receiver->get_id(), false, depth, transient_local, reliable);
        attach_relay_group(part.relay_group);
        part.applied_depth = want_depth;
        part.applied_transient_local = transient_local;
        if (part.relay_retry.failures > 0) {
          RCLCPP_INFO(
            logger_, "Started relaying '%s' (depth %u group) after %u failures", topic_name.c_str(),
            depth, part.relay_retry.failures);
        }
        part.relay_retry = {};
        if (bridge_profile_enabled()) {
          profile_event(
            "part", R"("kind":"receiver","dur_us":)" +
                      std::to_string((bridge_profile_now_ns() - start_ns) / 1000) + R"(,"name":")" +
                      topic_name + "\"");
        }
      } catch (const std::exception & e) {
        set_next_bridge_subscription_paused(false);
        if (note_failure(part.relay_retry, e.what())) {
          RCLCPP_WARN(
            logger_, "Failed to start relaying '%s' (depth %u group): %s", topic_name.c_str(),
            depth, e.what());
        }
        part.receiver.reset();
        part.relay_group.reset();
      }
      continue;
    }

    // Paused in the kmod once the last external reader goes, and resumed when one comes, rather
    // than dropped and made again: every new receiver takes a topic-local id, which the kmod never
    // reuses (up to 4096 per topic), so a reader coming and going would use them all up (review
    // R9-1, hole 31). A transient-local receiver resumes after the last message it received and is
    // woken by the kmod, so a later reader also gets what was published meanwhile (review R10-9).
    // A volatile one resumes with what comes next.
    const bool want_paused = (external_subs == 0);
    // The depth first: a resumed transient-local receiver is woken at once and takes as many
    // messages as its depth allows then (review R10-1).
    if (!want_paused && want_depth > part.applied_depth) {
      // A failed raise is tried again at the receiver's growing intervals and warned once per
      // error, even when a full relay sync comes sooner (review R13-3, R14-5).
      if (!retry_due(part.relay_retry)) {
        continue;
      }
      if (set_bridge_qos(
            topic_name, part.receiver->get_id(), false, want_depth, part.applied_transient_local)) {
        part.applied_depth = want_depth;
        part.relay_retry = {};
      } else {
        const std::string error = std::strerror(errno);
        written = false;
        if (note_failure(part.relay_retry, error)) {
          RCLCPP_WARN(
            logger_, "Could not raise the depth of the receiver of '%s' to %u (%s); %s",
            topic_name.c_str(), want_depth, error.c_str(),
            part.relay_paused ? "it stays paused until it can be raised"
                              : "it keeps the old depth until it can be raised");
        }
        continue;  // Not resumed with the old depth (review R11-4).
      }
    }
    if (want_paused != part.relay_paused) {
      if (set_bridge_group_route(
            topic_name, part.receiver->get_id(), false, depth, transient_local, reliable,
            want_paused)) {
        part.relay_paused = want_paused;
        profile_event(
          "relay", std::string(R"("state":")") + (want_paused ? "paused" : "resumed") +
                     R"(","name":")" + topic_name + "\"");
      } else {
        written = false;
      }
    }
  }

  return written;
}

}  // namespace agnocast
