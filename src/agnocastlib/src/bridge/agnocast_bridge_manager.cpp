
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

  const char * show_env = std::getenv("AGNOCAST_BRIDGE_SHOW");
  const std::string show = show_env != nullptr ? show_env : "";
  demux_mode_ = (show == "group_demux");
  group_mode_ = (show == "group") || demux_mode_;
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
  const char * share_param_env = std::getenv("AGNOCAST_BRIDGE_SHARE_PARAM_SERVICES");
  share_param_services_ =
    group_mode_ && share_param_env != nullptr && std::string(share_param_env) == "1";
  wait_mode_ = (show == "wait");
  show_enabled_ = (show == "1") || group_mode_ || wait_mode_;
  if (wait_mode_) {
    const char * wait_env = std::getenv("AGNOCAST_BRIDGE_WAIT_SEC");
    const double wait_sec = wait_env != nullptr ? std::atof(wait_env) : 30.0;
    wait_until_ = std::chrono::steady_clock::now() +
                  std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                    std::chrono::duration<double>(wait_sec));
  }
  const char * model_env = std::getenv("AGNOCAST_BRIDGE_EXEC_MODEL");
  if (model_env != nullptr && std::string(model_env) == "grouped") {
    exec_model_ = ExecModel::Grouped;
  } else if (model_env != nullptr && std::string(model_env) == "per_topic") {
    exec_model_ = ExecModel::PerTopic;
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
  // sweep below must run periodically (bridge teardown, daemon lease expiry) even
  // while no message arrives. Do not drop it in favour of a plain wait().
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

    // Gate the creating steps and re-check between them: each can dlopen a plugin
    // and build DDS entities, so shutdown may arrive mid-sweep. The reclaiming
    // steps are left ungated; letting them finish keeps the state consistent.
    const auto shutting_down = [this]() {
      return shutdown_requested_.load(std::memory_order_relaxed);
    };

    // In show mode the shown parts carry the data, so the topic-level bridges are not created.
    if (shutting_down()) {
      break;
    }
    if (!show_enabled_) {
      check_and_create_pubsub_bridges();
    }
    step("create");

    if (shutting_down()) {
      break;
    }
    if (!show_enabled_) {
      create_daemon_forced_bridges();
    }

    check_and_remove_pubsub_bridges();
    step("remove");

    if (shutting_down()) {
      break;
    }
    check_and_update_service_bridges();
    step("service");

    if (shutting_down()) {
      break;
    }
    sync_shown_parts();
    step("show");

    check_and_remove_request_cache();
    check_and_request_shutdown();
    step("cache");

    if (profiling) {
      profile_event(
        "loop", R"("batch":)" + std::to_string(batch.size()) + R"(,"received":)" +
                  std::to_string(profile_received_msgs_.load()) + R"(,"pending_max":)" +
                  std::to_string(profile_pending_max_.exchange(0)) + R"(,"total_us":)" +
                  std::to_string((bridge_profile_now_ns() - loop_start_ns) / 1000) + step_fields +
                  R"(,"r2a":)" + std::to_string(active_pubsub_r2a_bridges_.size()) + R"(,"a2r":)" +
                  std::to_string(active_pubsub_a2r_bridges_.size()) + R"(,"services":)" +
                  std::to_string(active_service_bridges_.size()));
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
    case BridgeMsgType::PubSub:
      if (!validate_variant_size(bridge_msg_wire_size<BridgeMsgPubSubPayload>())) {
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
      std::string service_name = static_cast<const char *>(payload.service_name);
      ServiceBridgeItem sb_item;

      auto it = active_service_bridges_.find(service_name);
      if (it != active_service_bridges_.end()) {
        sb_item = std::move(it->second);
        active_service_bridges_.erase(it);
      }

      sb_item.handle_request(payload);
      active_service_bridges_.emplace(service_name, std::move(sb_item));

      if (show_enabled_ && payload.direction == BridgeDirection::ROS2_TO_AGNOCAST) {
        show_service(payload);
      }
      if (show_enabled_ && payload.direction == BridgeDirection::AGNOCAST_TO_ROS2) {
        show_a2r_client(payload);
      }
      break;
    }
    case BridgeMsgType::PubSub: {
      const auto & payload = msg.payload.pubsub;
      std::string topic_name = static_cast<const char *>(payload.topic_name);
      topic_local_id_t target_id = payload.target_id;
      std::string message_type = static_cast<const char *>(payload.message_type);

      if (show_enabled_) {
        break;
      }
      request_cache_[topic_name][target_id] = payload;

      create_pubsub_bridge_if_needed(
        topic_name, request_cache_[topic_name], message_type, payload.direction);
      break;
    }
    case BridgeMsgType::DaemonPubSub: {
      register_daemon_pubsub_request(msg.payload.daemon_pubsub);
      break;
    }
    case BridgeMsgType::DaemonService: {
      register_daemon_service_request(msg.payload.daemon_service);
      break;
    }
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

void BridgeManager::register_daemon_pubsub_request(const BridgeMsgDaemonPubSubPayload & req)
{
  const std::string topic_name = static_cast<const char *>(req.topic_name);
  const std::string message_type = static_cast<const char *>(req.type_name);

  const auto forced_until = daemon_force_deadline(std::chrono::steady_clock::now());
  auto & forced =
    (req.direction == BridgeDirection::ROS2_TO_AGNOCAST) ? daemon_forced_r2a_ : daemon_forced_a2r_;
  forced.insert_or_assign(
    topic_name, DaemonForcedRequest{message_type, daemon_request_qos(req), forced_until});
}

void BridgeManager::register_daemon_service_request(const BridgeMsgDaemonServicePayload & req)
{
  const std::string service_name = static_cast<const char *>(req.service_name);

  auto it = active_service_bridges_.find(service_name);
  if (it == active_service_bridges_.end()) {
    return;
  }
  it->second.handle_daemon_request();
}

bool BridgeManager::is_daemon_forced(
  const std::string & topic_name, BridgeDirection direction) const
{
  const auto & forced =
    (direction == BridgeDirection::ROS2_TO_AGNOCAST) ? daemon_forced_r2a_ : daemon_forced_a2r_;
  const auto it = forced.find(topic_name);
  return it != forced.end() &&
         is_daemon_force_active(it->second.forced_until, std::chrono::steady_clock::now());
}

void BridgeManager::create_daemon_forced_bridges()
{
  for (const bool is_r2a : {true, false}) {
    auto & forced = is_r2a ? daemon_forced_r2a_ : daemon_forced_a2r_;
    for (auto it = forced.begin(); it != forced.end();) {
      const std::string & topic_name = it->first;

      // Lease expired: drop the force and let the normal on-demand lifecycle resume.
      if (std::chrono::steady_clock::now() >= it->second.forced_until) {
        it = forced.erase(it);
        continue;
      }

      const bool already_active = is_r2a ? active_pubsub_r2a_bridges_.count(topic_name) > 0
                                         : active_pubsub_a2r_bridges_.count(topic_name) > 0;
      // The same-graph DDS counterpart check is skipped while forced, but a live
      // local Agnocast endpoint is still required for the bridge to carry traffic.
      const auto count = is_r2a ? get_agnocast_subscriber_count(topic_name).count
                                : get_agnocast_publisher_count(topic_name).count;
      if (!already_active && count > 0) {
        activate_daemon_forced_bridge(topic_name, it->second.message_type, it->second.qos, is_r2a);
      }
      ++it;
    }
  }
}

void BridgeManager::activate_daemon_forced_bridge(
  const std::string & topic_name, const std::string & message_type, const rclcpp::QoS & qos,
  bool is_r2a)
{
  try {
    PubsubBridgeResult result =
      is_r2a ? loader_->create_r2a_pubsub_bridge(container_node_, topic_name, message_type, qos)
             : loader_->create_a2r_pubsub_bridge(container_node_, topic_name, message_type, qos);
    if (!result.entity_handle) {
      return;
    }
    set_bridge_direction(result.callback_group, is_r2a);

    if (is_r2a) {
      if (!update_ros2_publisher_num(container_node_.get(), topic_name)) {
        RCLCPP_ERROR(
          logger_, "Failed to update ROS 2 publisher count for topic '%s'.", topic_name.c_str());
      }
      if (result.callback_group) {
        executor_->add_callback_group(
          result.callback_group, container_node_->get_node_base_interface());
      }
      active_pubsub_r2a_bridges_[topic_name] = result;
    } else {
      if (!update_ros2_subscriber_num(container_node_.get(), topic_name)) {
        RCLCPP_ERROR(
          logger_, "Failed to update ROS 2 subscriber count for topic '%s'.", topic_name.c_str());
      }
      if (result.callback_group) {
        executor_->add_callback_group(
          result.callback_group, container_node_->get_node_base_interface());
      }
      active_pubsub_a2r_bridges_[topic_name] = result;
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(
      logger_, "Failed to create daemon-forced bridge for '%s': %s", topic_name.c_str(), e.what());
  } catch (...) {
    RCLCPP_WARN(
      logger_, "Unknown error creating daemon-forced bridge for '%s'", topic_name.c_str());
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

void BridgeManager::check_and_create_pubsub_bridges()
{
  for (auto cache_it = request_cache_.begin(); cache_it != request_cache_.end();) {
    const auto & topic_name = cache_it->first;
    auto & requests = cache_it->second;

    if (requests.empty()) {
      cache_it = request_cache_.erase(cache_it);
      continue;
    }

    const std::string message_type =
      static_cast<const char *>(requests.begin()->second.message_type);

    create_pubsub_bridge_if_needed(
      topic_name, requests, message_type, BridgeDirection::ROS2_TO_AGNOCAST);
    create_pubsub_bridge_if_needed(
      topic_name, requests, message_type, BridgeDirection::AGNOCAST_TO_ROS2);

    if (requests.empty()) {
      cache_it = request_cache_.erase(cache_it);
    } else {
      ++cache_it;
    }
  }
}

void BridgeManager::check_and_remove_pubsub_bridges()
{
  auto r2a_it = active_pubsub_r2a_bridges_.begin();
  while (r2a_it != active_pubsub_r2a_bridges_.end()) {
    const std::string & topic_name = r2a_it->first;
    auto result = get_agnocast_subscriber_count(topic_name);
    bool is_demanded_by_ros2 = has_external_ros2_publisher(container_node_.get(), topic_name);
    if (result.count == -1) {
      RCLCPP_ERROR(
        logger_, "Failed to get subscriber count for topic '%s'. Requesting shutdown.",
        topic_name.c_str());
      if (ioctl(agnocast_fd, AGNOCAST_NOTIFY_BRIDGE_SHUTDOWN_CMD) < 0) {
        RCLCPP_ERROR(logger_, "Failed to notify bridge shutdown: %s", strerror(errno));
      }
      request_shutdown();
      return;
    }

    // A daemon-forced cross-NS bridge is kept alive without a same-graph DDS
    // counterpart; only a vanished local Agnocast endpoint (count <= 0) removes it.
    const bool keep_forced = is_daemon_forced(topic_name, BridgeDirection::ROS2_TO_AGNOCAST);
    if (result.count <= 0 || (!is_demanded_by_ros2 && !keep_forced)) {
      if (r2a_it->second.callback_group) {
        // Mirror the add at creation. Remove before stop so the monitoring loop cannot re-spawn
        // the group mid-teardown.
        executor_->remove_callback_group(r2a_it->second.callback_group);
        executor_->stop_callback_group(r2a_it->second.callback_group);
      }
      r2a_it = active_pubsub_r2a_bridges_.erase(r2a_it);
    } else {
      if (!update_ros2_publisher_num(container_node_.get(), topic_name)) {
        RCLCPP_ERROR(
          logger_, "Failed to update ROS 2 publisher count for topic '%s'.", topic_name.c_str());
      }
      ++r2a_it;
    }
  }

  auto a2r_it = active_pubsub_a2r_bridges_.begin();
  while (a2r_it != active_pubsub_a2r_bridges_.end()) {
    const std::string & topic_name = a2r_it->first;
    auto result = get_agnocast_publisher_count(topic_name);
    bool is_demanded_by_ros2 = has_external_ros2_subscriber(container_node_.get(), topic_name);
    if (result.count == -1) {
      RCLCPP_ERROR(
        logger_, "Failed to get publisher count for topic '%s'. Requesting shutdown.",
        topic_name.c_str());
      if (ioctl(agnocast_fd, AGNOCAST_NOTIFY_BRIDGE_SHUTDOWN_CMD) < 0) {
        RCLCPP_ERROR(logger_, "Failed to notify bridge shutdown: %s", strerror(errno));
      }
      request_shutdown();
      return;
    }

    const bool keep_forced = is_daemon_forced(topic_name, BridgeDirection::AGNOCAST_TO_ROS2);
    if (result.count <= 0 || (!is_demanded_by_ros2 && !keep_forced)) {
      if (a2r_it->second.callback_group) {
        // Mirror the add at creation. Remove before stop so the monitoring loop cannot re-spawn
        // the group mid-teardown.
        executor_->remove_callback_group(a2r_it->second.callback_group);
        executor_->stop_callback_group(a2r_it->second.callback_group);
      }
      a2r_it = active_pubsub_a2r_bridges_.erase(a2r_it);
    } else {
      if (!update_ros2_subscriber_num(container_node_.get(), topic_name)) {
        RCLCPP_ERROR(
          logger_, "Failed to update ROS 2 subscriber count for topic '%s'.", topic_name.c_str());
      }
      ++a2r_it;
    }
  }
}

void BridgeManager::check_and_update_service_bridges()
{
  ServiceBridgeDeps deps{container_node_, executor_, logger_, loader_};
  deps.r2a_shown = show_enabled_;
  deps.a2r_shown = show_enabled_;
#if RCLCPP_VERSION_MAJOR < 28
  const int64_t scan_start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
  deps.ros2_client_service_names =
    collect_external_ros2_client_service_names(container_node_.get());
  if (bridge_profile_enabled()) {
    profile_event(
      "graph_scan",
      R"("dur_us":)" + std::to_string((bridge_profile_now_ns() - scan_start_ns) / 1000) +
        R"(,"client_services":)" + std::to_string(deps.ros2_client_service_names.size()));
  }
#endif

  auto it = active_service_bridges_.begin();
  while (it != active_service_bridges_.end()) {
    it->second.check_and_update(deps);

    if (it->second.state() != ServiceBridgeState::NONE) {
      ++it;
      continue;
    }

    it = active_service_bridges_.erase(it);
  }

  if (show_enabled_) {
    sync_a2r_services();
  }
}

void BridgeManager::check_and_remove_request_cache()
{
  for (auto cache_it = request_cache_.begin(); cache_it != request_cache_.end();) {
    const auto & topic_name = cache_it->first;
    auto & requests = cache_it->second;

    remove_invalid_requests(topic_name, requests);

    if (requests.empty()) {
      cache_it = request_cache_.erase(cache_it);
    } else {
      ++cache_it;
    }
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

bool BridgeManager::should_create_pubsub_bridge(
  const std::string & topic_name, BridgeDirection direction) const
{
  if (direction == BridgeDirection::ROS2_TO_AGNOCAST) {
    if (active_pubsub_r2a_bridges_.count(topic_name) > 0) {
      return false;
    }

    const auto stats = get_agnocast_subscriber_count(topic_name);
    if (stats.count <= 0) {
      return false;
    }

    return has_external_ros2_publisher(container_node_.get(), topic_name);
  }
  if (active_pubsub_a2r_bridges_.count(topic_name) > 0) {
    return false;
  }

  const auto stats = get_agnocast_publisher_count(topic_name);
  if (stats.count <= 0) {
    return false;
  }

  return has_external_ros2_subscriber(container_node_.get(), topic_name);
}

void BridgeManager::create_pubsub_bridge_if_needed(
  const std::string & topic_name, RequestMap & requests, const std::string & message_type,
  BridgeDirection direction)
{
  if (!should_create_pubsub_bridge(topic_name, direction)) {
    return;
  }

  topic_local_id_t qos_source_id = -1;
  for (const auto & [id, req] : requests) {
    if (req.direction == direction) {
      qos_source_id = id;
      break;
    }
  }
  if (qos_source_id == -1) {
    return;
  }

  const int64_t create_start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
  try {
    const bool is_r2a = (direction == BridgeDirection::ROS2_TO_AGNOCAST);

    // Startup profiling: the time of each step, so that the slow one shows.
    int64_t step_ns = create_start_ns;
    const auto step_us = [&step_ns]() {
      const int64_t now = bridge_profile_now_ns();
      const int64_t us = (now - step_ns) / 1000;
      step_ns = now;
      return us;
    };
    int64_t qos_us = 0;
    int64_t create_us = 0;
    int64_t count_us = 0;
    int64_t add_us = 0;
    PubsubBridgeResult result;
    if (is_r2a) {
      auto qos = get_subscriber_qos(topic_name, qos_source_id);
      qos_us = step_us();
      result = loader_->create_r2a_pubsub_bridge(container_node_, topic_name, message_type, qos);
    } else {
      auto qos = get_publisher_qos(topic_name, qos_source_id);
      qos_us = step_us();
      result = loader_->create_a2r_pubsub_bridge(container_node_, topic_name, message_type, qos);
    }
    create_us = step_us();

    if (result.entity_handle) {
      set_bridge_direction(result.callback_group, is_r2a);
      if (is_r2a) {
        if (!update_ros2_publisher_num(container_node_.get(), topic_name)) {
          RCLCPP_ERROR(
            logger_, "Failed to update ROS 2 publisher count for topic '%s'.", topic_name.c_str());
        }
        count_us = step_us();
        if (result.callback_group) {
          executor_->add_callback_group(
            result.callback_group, container_node_->get_node_base_interface());
        }
        add_us = step_us();
        active_pubsub_r2a_bridges_[topic_name] = result;
      } else {
        if (!update_ros2_subscriber_num(container_node_.get(), topic_name)) {
          RCLCPP_ERROR(
            logger_, "Failed to update ROS 2 subscriber count for topic '%s'.", topic_name.c_str());
        }
        count_us = step_us();
        if (result.callback_group) {
          executor_->add_callback_group(
            result.callback_group, container_node_->get_node_base_interface());
        }
        add_us = step_us();
        active_pubsub_a2r_bridges_[topic_name] = result;
      }
    }
    if (bridge_profile_enabled()) {
      profile_event(
        "bridge",
        std::string(R"("dir":")") + (is_r2a ? "r2a" : "a2r") + R"(","dur_us":)" +
          std::to_string((bridge_profile_now_ns() - create_start_ns) / 1000) + R"(,"qos_us":)" +
          std::to_string(qos_us) + R"(,"create_us":)" + std::to_string(create_us) +
          R"(,"lookup_us":)" + std::to_string(last_bridge_create_profile().lookup_us) +
          R"(,"agno_us":)" + std::to_string(last_bridge_create_profile().agno_us) +
          R"(,"ros_us":)" + std::to_string(last_bridge_create_profile().ros_us) +
          R"(,"agno_init_us":)" + std::to_string(last_bridge_create_profile().agno_init_us) +
          R"(,"agno_ts_cpp_us":)" + std::to_string(last_bridge_create_profile().agno_ts_cpp_us) +
          R"(,"agno_ts_intro_us":)" +
          std::to_string(last_bridge_create_profile().agno_ts_intro_us) + R"(,"plugin":)" +
          (last_bridge_create_profile().plugin ? "true" : "false") + R"(,"count_us":)" +
          std::to_string(count_us) + R"(,"add_us":)" + std::to_string(add_us) + R"(,"name":")" +
          topic_name + "\"");
    }

  } catch (const std::exception & e) {
    RCLCPP_WARN(
      logger_, "Failed to create bridge for '%s': %s. Removing invalid request ID %d.",
      topic_name.c_str(), e.what(), qos_source_id);
    requests.erase(qos_source_id);
  } catch (...) {
    RCLCPP_WARN(
      logger_, "Unknown error creating bridge for '%s'. Removing invalid request ID %d.",
      topic_name.c_str(), qos_source_id);
    requests.erase(qos_source_id);
  }
}

void BridgeManager::remove_invalid_requests(
  const std::string & topic_name, RequestMap & request_map)
{
  for (auto req_it = request_map.begin(); req_it != request_map.end();) {
    const auto target_id = req_it->first;
    const auto & msg = req_it->second;

    // Verify liveness by attempting to retrieve QoS.
    // If the target no longer exists, an exception is thrown.
    try {
      if (msg.direction == BridgeDirection::ROS2_TO_AGNOCAST) {
        get_subscriber_qos(topic_name, target_id);
      } else {
        get_publisher_qos(topic_name, target_id);
      }
      ++req_it;
    } catch (...) {
      req_it = request_map.erase(req_it);
    }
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

bool set_bridge_route(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, topic_local_id_t peer_id,
  bool paused, bool resume_from_next = false)
{
  struct ioctl_set_bridge_route_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  args.id = id;
  args.peer_id = peer_id;
  args.is_publisher = is_publisher;
  args.paused = paused;
  args.resume_from_next = resume_from_next;
  return ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_ROUTE_CMD, &args) == 0;
}

// Group mode: routes a bridge endpoint to the Agnocast endpoints of its group's QoS.
bool set_bridge_group_route(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, uint32_t depth,
  bool transient_local, bool reliable, bool paused, bool resume_from_next);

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

// Group mode, A2R: the QoS of the group's Agnocast publishers, which its ROS 2 writers copy.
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
        topic_name, id, is_publisher, depth, transient_local, reliable, false, false)) {
    throw std::runtime_error(
      std::string("failed to route the bridge endpoint: ") + std::strerror(errno));
  }
}

bool set_bridge_group_route(
  const std::string & topic_name, topic_local_id_t id, bool is_publisher, uint32_t depth,
  bool transient_local, bool reliable, bool paused, bool resume_from_next)
{
  struct ioctl_set_bridge_route_args args = {};
  args.topic_name = {topic_name.c_str(), topic_name.size()};
  args.id = id;
  args.peer_id = -1;
  args.is_publisher = is_publisher;
  args.paused = paused;
  args.resume_from_next = resume_from_next;
  args.by_qos = true;
  args.qos_is_transient_local = transient_local;
  args.qos_is_reliable = reliable;
  args.qos_depth = depth;
  return ioctl(agnocast_fd, AGNOCAST_SET_BRIDGE_ROUTE_CMD, &args) == 0;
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

std::shared_ptr<rclcpp::Node> BridgeManager::find_or_create_shadow_node(
  const std::string & full_node_name)
{
  auto identity = split_full_node_name(full_node_name);
  auto it = shadow_nodes_.find(identity);
  if (it != shadow_nodes_.end()) {
    if (auto node = it->second.lock()) {
      return node;
    }
  }

  const int64_t start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
  rclcpp::NodeOptions options;
  options.start_parameter_services(false);
  options.start_parameter_event_publisher(false);
  options.enable_rosout(false);
  options.use_global_arguments(false);
  auto node = std::make_shared<rclcpp::Node>(identity.second, identity.first, options);
  shadow_nodes_[identity] = node;
  register_shadow_rcl_node(identity, node->get_node_base_interface()->get_shared_rcl_node_handle());
  if (bridge_profile_enabled()) {
    profile_event(
      "part", R"("kind":"shadow","dur_us":)" +
                std::to_string((bridge_profile_now_ns() - start_ns) / 1000) + R"(,"name":")" +
                full_node_name + "\"");
  }
  return node;
}

// PerPart: one group, and so one CIE thread, per part.
// Grouped: the owner's one group, which every owner's group shares a CIE thread with.
// PerTopic: one group per part, sharing a CIE thread with the topic's other R2A parts.
rclcpp::CallbackGroup::SharedPtr BridgeManager::create_shown_part_group(
  const std::shared_ptr<rclcpp::Node> & owner, const std::string & topic_name)
{
  if (exec_model_ == ExecModel::PerTopic && !topic_name.empty()) {
    auto group = owner->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    set_shared_executor_key(group, "agnocast_bridge_topic:" + topic_name + "@R2A");
    return group;
  }
  if (exec_model_ == ExecModel::Grouped) {
    auto & owner_group = owner_groups_[owner.get()];
    if (!owner_group.group) {
      owner_group.group =
        owner->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      set_shared_executor_key(owner_group.group, "agnocast_bridge_dds_default");
    }
    return owner_group.group;
  }

  auto group = owner->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  set_bridge_direction(group, true);
  return group;
}

// Called once the part's entity exists: CIE decides the executor kind from the group's contents.
void BridgeManager::attach_shown_part_group(const ShownPart & part)
{
  if (!part.group) {
    return;
  }
  if (exec_model_ == ExecModel::Grouped) {
    auto & owner_group = owner_groups_[part.owner.get()];
    if (owner_group.part_num++ > 0) {
      return;
    }
  }
  executor_->add_callback_group(part.group, part.owner->get_node_base_interface());
}

void BridgeManager::detach_shown_part_group(const ShownPart & part)
{
  if (!part.group) {
    return;
  }
  if (exec_model_ == ExecModel::Grouped) {
    auto it = owner_groups_.find(part.owner.get());
    if (it == owner_groups_.end() || --it->second.part_num > 0) {
      return;
    }
    executor_->remove_callback_group(part.group);
    executor_->detach_shared_callback_group(part.group);
    owner_groups_.erase(it);
    return;
  }
  executor_->remove_callback_group(part.group);
  if (get_shared_executor_key(part.group)) {
    executor_->detach_shared_callback_group(part.group);
  } else {
    executor_->stop_callback_group(part.group);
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

// Group mode: as v2.4.1's service bridges do, an endpoint-less node of the agnocast::Node's name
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
  register_shadow_rcl_node(identity, node);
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

void BridgeManager::show_service(const BridgeMsgServicePayload & payload)
{
  const std::string service_name = static_cast<const char *>(payload.service_name);
  const std::string service_type = static_cast<const char *>(payload.service_type);
  if (shown_services_.count(service_name) > 0) {
    return;
  }

  const int64_t start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
  try {
    inject_test_failure("service");
    ShownPart part;
    if (payload.create_shadow_node && !group_mode_ && !wait_mode_) {
      const std::string ns = static_cast<const char *>(payload.shadow_node_namespace);
      const std::string name = static_cast<const char *>(payload.shadow_node_name);
      part.owner = find_or_create_shadow_node((ns == "/" ? "" : ns) + "/" + name);
    } else {
      part.owner = container_node_;
    }
    if (payload.create_shadow_node && group_mode_) {
      part.name_node = find_or_create_name_node(
        {static_cast<const char *>(payload.shadow_node_namespace),
         static_cast<const char *>(payload.shadow_node_name)});
    }
    const int64_t name_node_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
    rclcpp::QoS qos = rclcpp::ServicesQoS();
    try {
      qos = get_service_qos(service_name);
    } catch (const std::exception &) {
      // The service may already be gone; it is then removed on the next sync.
    }
    const int64_t qos_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
    // Stage 2: the shown ROS 2 service relays through a bridge-internal Agnocast client, created
    // together with it. The service is the DDS-side part, the client's group the kmod-side one.
    // Parameter services share one server group and one client group (see param_srv_group_).
    // They are not shared-key groups, which could not be removed: removing a group from a shared
    // executor leaves its guard condition in the wait set (rclcpp Humble). Each has its own thread.
    const bool shared_param_service = share_param_services_ && exec_model_ != ExecModel::Grouped &&
                                      is_parameter_service(service_name, service_type);
    if (shared_param_service && !param_srv_group_) {
      param_srv_group_ =
        part.owner->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      param_client_group_ =
        part.owner->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      set_bridge_direction(param_srv_group_, true);
      set_bridge_direction(param_client_group_, true);
    }
    ServiceBridgeEntity entity =
      shared_param_service
        ? BridgeLoader::create_r2a_service_bridge_in_groups(
            part.owner, service_name, service_type, qos, param_srv_group_, param_client_group_)
        : loader_->create_r2a_service_bridge(part.owner, service_name, service_type, qos);
    const int64_t created_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
    part.server = entity.entity_handle;
    part.group = entity.srv_cb_group;
    part.relay_group = entity.client_cb_group;
    if (!shared_param_service) {
      if (exec_model_ == ExecModel::Grouped) {
        set_shared_executor_key(part.group, "agnocast_bridge_dds_default");
      } else {
        set_bridge_direction(part.group, true);
      }
      executor_->add_callback_group(part.group, part.owner->get_node_base_interface());
      if (exec_model_ == ExecModel::Grouped) {
        set_shared_executor_key(part.relay_group, "agnocast_bridge_agnocast_default", true);
      } else {
        set_bridge_direction(part.relay_group, true);
      }
      executor_->add_callback_group(part.relay_group, part.owner->get_node_base_interface());
    }
    shown_services_.emplace(service_name, std::move(part));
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
                  (shared_param_service ? "true" : "false") + R"(,"name":")" + service_name + "\"");
    }
  } catch (const std::exception & e) {
    auto & failed = failed_services_[service_name];
    failed.payload = payload;
    if (note_failure(failed.retry, e.what())) {
      RCLCPP_WARN(logger_, "Failed to show service '%s': %s", service_name.c_str(), e.what());
    } else {
      RCLCPP_DEBUG(logger_, "Failed to show service '%s': %s", service_name.c_str(), e.what());
    }
  }
}

void BridgeManager::retry_failed_services()
{
  std::vector<BridgeMsgServicePayload> due;
  for (auto it = failed_services_.begin(); it != failed_services_.end();) {
    std::string reason;
    if (shown_services_.count(it->first) > 0 || !is_agnocast_service_alive(it->first, reason)) {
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

void BridgeManager::sync_shown_parts()
{
  if (!show_enabled_) {
    return;
  }
  if (wait_mode_) {
    sync_wait_mode();
    return;
  }
  if (group_mode_) {
    sync_shown_groups();
    return;
  }
  const auto start = std::chrono::steady_clock::now();
  retiring_receivers_.clear();
  const uint32_t own_domain = static_cast<uint32_t>(
    container_node_->get_node_base_interface()->get_context()->get_domain_id());

  std::set<ShownKey> seen;
  const auto topics = list_agnocast_topics();
  const auto listed_at = std::chrono::steady_clock::now();
  size_t created = 0;
  for (const auto & topic : topics) {
    if (topic.domain_id != own_domain || topic.name.rfind("/AGNOCAST_SRV_", 0) == 0) {
      continue;
    }

    for (const auto & ep : get_topic_endpoints(topic.name, topic.domain_id)) {
      const std::string type_name(ep.type_name, strnlen(ep.type_name, TYPE_NAME_BUFFER_SIZE));
      if (ep.is_bridge || type_name.empty()) {
        continue;
      }

      ShownKey key{topic.name, ep.id, ep.is_publisher};
      seen.insert(key);
      if (shown_pubsub_.count(key) > 0 || failed_pubsub_.count(key) > 0) {
        continue;
      }

      const std::string node_name(ep.node_name, strnlen(ep.node_name, NODE_NAME_BUFFER_SIZE));
      const int64_t part_start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
      try {
        ShownPart part;
        part.owner = ep.is_rclcpp_node ? container_node_ : find_or_create_shadow_node(node_name);
        const size_t depth = std::max<uint32_t>(ep.qos_depth, 1);
        part.type_name = type_name;
        part.qos_depth = static_cast<uint32_t>(depth);
        part.qos_is_transient_local = ep.qos_is_transient_local;
        if (ep.is_publisher) {
          rclcpp::QoS qos{rclcpp::KeepLast(depth)};
          qos.reliable();
          if (ep.qos_is_transient_local) {
            qos.transient_local();
          }
          part.writer = create_generic_publisher_cached(part.owner, topic.name, type_name, qos);
        } else {
          rclcpp::QoS qos{rclcpp::KeepLast(depth)};
          if (ep.qos_is_reliable) {
            qos.reliable();
          } else {
            qos.best_effort();
          }
          if (ep.qos_is_transient_local) {
            qos.transient_local();
          }
          // T first, routed to this subscriber only, so that R never receives what it cannot pass
          // on.
          rclcpp::QoS sender_qos{rclcpp::KeepLast(depth)};
          if (ep.qos_is_transient_local) {
            sender_qos.transient_local();
          }
          auto sender = std::make_shared<agnocast::GenericPublisher>(
            container_node_.get(), topic.name, type_name, sender_qos, agnocast::PublisherOptions{},
            agnocast::PublisherRole::BridgeInternal);
          set_bridge_route(topic.name, sender->get_id(), true, ep.id, false);
          part.sender = sender;

          part.group = create_shown_part_group(part.owner);
          rclcpp::SubscriptionOptions options;
          options.callback_group = part.group;
          options.ignore_local_publications = true;
          part.reader = create_generic_subscription_cached(
            part.owner, topic.name, type_name, qos,
            r2a_reader_callback([this, sender](const rclcpp::SerializedMessage & msg) {
              shown_reader_msg_count_.fetch_add(1, std::memory_order_relaxed);
              sender->publish(msg);
            }),
            options);
          attach_shown_part_group(part);
        }
        shown_pubsub_.emplace(key, std::move(part));
        created++;
        if (bridge_profile_enabled()) {
          profile_event(
            "part", std::string(R"("kind":")") + (ep.is_publisher ? "writer" : "reader") +
                      R"(","dur_us":)" +
                      std::to_string((bridge_profile_now_ns() - part_start_ns) / 1000) +
                      R"(,"name":")" + topic.name + R"(","type":")" + type_name + "\"");
        }
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          logger_, "Failed to show %s of '%s' (type '%s', node '%s'): %s",
          ep.is_publisher ? "publisher" : "subscriber", topic.name.c_str(), type_name.c_str(),
          node_name.c_str(), e.what());
        failed_pubsub_.emplace(key, e.what());
      }
    }
  }

  for (auto it = shown_pubsub_.begin(); it != shown_pubsub_.end();) {
    if (seen.count(it->first) > 0) {
      ++it;
      continue;
    }
    auto & part = it->second;
    if (part.receiver && part.relay_group == relay_shared_group_) {
      set_bridge_route(
        std::get<0>(it->first), part.receiver->get_id(), false, std::get<1>(it->first), true);
      retiring_receivers_.push_back(part.receiver);
    }
    detach_relay_group(part.relay_group);
    detach_shown_part_group(part);
    it = shown_pubsub_.erase(it);
  }

  // Stage 2: start, pause and resume the carrying parts, topic by topic.
  const auto relay_start = std::chrono::steady_clock::now();
  for (auto it = shown_pubsub_.begin(); it != shown_pubsub_.end();) {
    const std::string topic_name = std::get<0>(it->first);
    std::vector<ShownKey> keys;
    for (; it != shown_pubsub_.end() && std::get<0>(it->first) == topic_name; ++it) {
      keys.push_back(it->first);
    }
    sync_relays(topic_name, keys);
  }
  if (bridge_profile_enabled()) {
    profile_event(
      "relay_sync",
      R"("dur_us":)" + std::to_string(std::chrono::duration_cast<std::chrono::microseconds>(
                                        std::chrono::steady_clock::now() - relay_start)
                                        .count()));
  }
  for (auto it = failed_pubsub_.begin(); it != failed_pubsub_.end();) {
    it = (seen.count(it->first) > 0) ? std::next(it) : failed_pubsub_.erase(it);
  }

  retire_dead_services();
  retry_failed_services();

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

void BridgeManager::report_shown_parts(std::chrono::steady_clock::duration sync_time)
{
  size_t writers = 0;
  size_t readers = 0;
  for (const auto & [key, part] : shown_pubsub_) {
    (part.writer ? writers : readers)++;
  }
  for (const auto & [key, part] : shown_groups_) {
    if (part.pub_writers) {
      std::lock_guard<std::mutex> lock(part.pub_writers->mtx);
      writers += part.pub_writers->writers.size();
    } else {
      (part.writer ? writers : readers)++;
    }
  }
  for (const auto & [key, part] : wait_parts_) {
    (part.writer ? writers : readers)++;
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
  const size_t part_num = shown_pubsub_.size() + shown_groups_.size() + shown_services_.size() +
                          failed_pubsub_.size() + failed_groups_.size() + wait_parts_.size() +
                          failed_wait_parts_.size() + demux_receivers_.size();
  const int thread_num = count_dir_entries("/proc/self/task");
  if (
    part_num == last_logged_part_num_ && thread_num == last_logged_thread_num_ &&
    idle_senders == last_logged_idle_senders_) {
    return;
  }
  last_logged_part_num_ = part_num;
  last_logged_thread_num_ = thread_num;
  last_logged_idle_senders_ = idle_senders;

  size_t shadows = 0;
  for (const auto & [identity, weak_node] : shadow_nodes_) {
    shadows += weak_node.expired() ? 0 : 1;
  }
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
    "\"failed\":%zu,\"shadows\":%zu,\"threads\":%d,\"fds\":%d,\"rss_kb\":%ld,\"sync_ms\":%lld,"
    "\"reader_msgs\":%llu,\"server_reqs\":%llu,\"demux_miss\":%llu,\"r2a_senders\":%zu,"
    "\"r2a_idle_senders\":%zu,\"name_nodes\":%zu}",
    static_cast<long long>(now_ns),
    exec_model_ == ExecModel::PerPart   ? "per_part"
    : exec_model_ == ExecModel::Grouped ? "grouped"
                                        : "per_topic",
    wait_mode_    ? "wait"
    : demux_mode_ ? "group_demux"
    : group_mode_ ? "group"
                  : "pubsub",
    writers, readers, shown_services_.size(),
    failed_pubsub_.size() + failed_groups_.size() + failed_wait_parts_.size() +
      failed_services_.size() + failed_a2r_clients_.size(),
    shadows, thread_num, count_dir_entries("/proc/self/fd"), read_rss_kb(),
    static_cast<long long>(sync_ms),
    static_cast<unsigned long long>(shown_reader_msg_count_.load(std::memory_order_relaxed)),
    static_cast<unsigned long long>(shown_server_request_count_.load(std::memory_order_relaxed)),
    static_cast<unsigned long long>(demux_miss_count_.load(std::memory_order_relaxed)), r2a_senders,
    idle_senders, name_nodes);
  RCLCPP_INFO(logger_, "show: %s", line);
  if (!show_stats_path_.empty()) {
    std::ofstream out(show_stats_path_, std::ios::app);
    out << line << '\n';
  }
}

std::set<std::string> BridgeManager::own_node_names() const
{
  std::set<std::string> names{container_node_->get_fully_qualified_name()};
  for (const auto & [identity, weak_node] : shadow_nodes_) {
    if (auto node = weak_node.lock()) {
      names.insert(node->get_fully_qualified_name());
    }
  }
  return names;
}

// The kmod-side parts belong to the container node: they are not on the ROS 2 graph.
// PerPart: one group (one CIE thread) per receiver. Grouped: the one shared group.
// PerTopic: one group per receiver, sharing a CIE thread with the topic's other A2R receivers.
rclcpp::CallbackGroup::SharedPtr BridgeManager::create_relay_group(const std::string & topic_name)
{
  if (exec_model_ == ExecModel::PerTopic && !topic_name.empty()) {
    auto group =
      container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    set_shared_executor_key(group, "agnocast_bridge_topic:" + topic_name + "@A2R", true);
    return group;
  }
  if (exec_model_ == ExecModel::Grouped) {
    if (!relay_shared_group_) {
      relay_shared_group_ =
        container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
      set_shared_executor_key(relay_shared_group_, "agnocast_bridge_agnocast_default", true);
      executor_->add_callback_group(
        relay_shared_group_, container_node_->get_node_base_interface());
    }
    return relay_shared_group_;
  }
  auto group =
    container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  set_bridge_direction(group, false);
  return group;
}

void BridgeManager::attach_relay_group(const rclcpp::CallbackGroup::SharedPtr & group)
{
  if (group == relay_shared_group_) {
    return;  // Attached once, when created.
  }
  executor_->add_callback_group(group, container_node_->get_node_base_interface());
}

// Stops the group's thread before the parts in it are dropped, as the topic-level bridges do.
void BridgeManager::detach_relay_group(const rclcpp::CallbackGroup::SharedPtr & group)
{
  if (!group || group == relay_shared_group_ || group == param_client_group_) {
    return;
  }
  executor_->remove_callback_group(group);
  if (get_shared_executor_key(group)) {
    executor_->detach_shared_callback_group(group);
  } else {
    executor_->stop_callback_group(group);
  }
}

void BridgeManager::sync_relays(const std::string & topic_name, const std::vector<ShownKey> & keys)
{
  const auto own = own_node_names();
  const auto is_external = [&own](const rclcpp::TopicEndpointInfo & info) {
    std::string ns = info.node_namespace();
    const std::string fqn = (ns == "/" ? "" : ns) + "/" + info.node_name();
    return own.count(fqn) == 0;
  };
  const auto subs = container_node_->get_subscriptions_info_by_topic(topic_name);
  const auto pubs = container_node_->get_publishers_info_by_topic(topic_name);
  const auto external_subs =
    static_cast<uint32_t>(std::count_if(subs.begin(), subs.end(), is_external));
  const auto external_pubs =
    static_cast<uint32_t>(std::count_if(pubs.begin(), pubs.end(), is_external));

  write_external_ros2_nums(topic_name, external_subs, external_pubs);

  for (const auto & key : keys) {
    auto & part = shown_pubsub_.at(key);
    if (!std::get<2>(key)) {
      continue;  // R2A: T is created with R and always carries.
    }
    const topic_local_id_t publisher_id = std::get<1>(key);

    // A2R: I exists only once W has had an external reader, and is paused while it has none.
    if (!part.receiver) {
      if (external_subs == 0) {
        continue;
      }
      const int64_t start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
      try {
        rclcpp::QoS qos{rclcpp::KeepLast(part.qos_depth)};
        qos.reliable();
        if (part.qos_is_transient_local) {
          qos.transient_local();
        }
        part.relay_group = create_relay_group();
        agnocast::SubscriptionOptions options;
        options.callback_group = part.relay_group;
        options.ignore_local_publications = true;
        auto writer = part.writer;
        set_next_bridge_subscription_paused(true);
        part.receiver = std::make_shared<agnocast::GenericSubscription>(
          container_node_.get(), topic_name, part.type_name, qos,
          [writer](const rclcpp::SerializedMessage & msg) { writer->publish(msg); }, options,
          agnocast::SubscriptionRole::BridgeInternal);
        // Routed before the group reaches the executor, so the first receive is already routed.
        set_bridge_route(topic_name, part.receiver->get_id(), false, publisher_id, false);
        attach_relay_group(part.relay_group);
        part.relay_paused = false;
        if (bridge_profile_enabled()) {
          profile_event(
            "part", R"("kind":"receiver","dur_us":)" +
                      std::to_string((bridge_profile_now_ns() - start_ns) / 1000) + R"(,"name":")" +
                      topic_name + "\"");
        }
      } catch (const std::exception & e) {
        set_next_bridge_subscription_paused(false);
        RCLCPP_WARN(
          logger_, "Failed to start relaying '%s' (publisher %d): %s", topic_name.c_str(),
          publisher_id, e.what());
        part.receiver.reset();
        part.relay_group.reset();
      }
      continue;
    }

    const bool want_paused = (external_subs == 0);
    if (want_paused != part.relay_paused) {
      if (set_bridge_route(topic_name, part.receiver->get_id(), false, publisher_id, want_paused)) {
        part.relay_paused = want_paused;
        profile_event(
          "relay", std::string(R"("state":")") + (want_paused ? "paused" : "resumed") +
                     R"(","name":")" + topic_name + "\"");
      }
    }
  }
}

namespace
{
// Services served in ROS 2 by nodes other than the bridge's own node.
std::set<std::string> collect_external_ros2_service_names(rclcpp::Node * node)
{
  std::set<std::string> service_names;
  const std::string self_name = node->get_name();
  const std::string self_ns = node->get_namespace();
  for (const auto & full_name : node->get_node_names()) {
    const auto [ns, name] = split_full_node_name(full_name);
    if (name == self_name && ns == self_ns) {
      continue;
    }
    // The node may have left the graph since get_node_names().
    try {
      for (const auto & entry : node->get_service_names_and_types_by_node(name, ns)) {
        service_names.insert(entry.first);
      }
    } catch (const std::exception &) {
      continue;
    }
  }
  return service_names;
}
}  // namespace

// Stops the group's own thread before the part in it is dropped (the parts here never share one).
void BridgeManager::drop_part_group(rclcpp::CallbackGroup::SharedPtr & group)
{
  if (!group) {
    return;
  }
  executor_->remove_callback_group(group);
  executor_->stop_callback_group(group);
  group.reset();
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
  if (shown_a2r_services_.count(service_name) > 0) {
    return;
  }
  const auto failed = failed_a2r_clients_.find(service_name);
  if (failed != failed_a2r_clients_.end() && !retry_due(failed->second)) {
    return;
  }
  // With an Agnocast service the name is served inside Agnocast (and shown to ROS 2 as R2A).
  const auto servers =
    get_agnocast_subscriber_count(create_service_request_topic_name(service_name));
  if (servers.count != 0) {
    return;
  }
  try {
    inject_test_failure("a2r_client");
    ShownA2RService part;
    part.type = service_type;
    part.client_group =
      container_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    set_bridge_direction(part.client_group, false);
    part.ros_client = BridgeLoader::create_a2r_service_ros2_client(
      container_node_, service_name, part.type, rclcpp::ServicesQoS(), part.client_group);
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

// Each tick: add the Agnocast service while a ROS 2 service exists, drop it when that goes, and
// drop the whole part when the Agnocast clients are gone or an Agnocast service took the name.
void BridgeManager::sync_a2r_services()
{
  // Names not shown: show those whose Agnocast service went away, forget those without clients.
  for (auto it = a2r_client_types_.begin(); it != a2r_client_types_.end();) {
    if (shown_a2r_services_.count(it->first) > 0) {
      ++it;
      continue;
    }
    const std::string request_topic = create_service_request_topic_name(it->first);
    const auto clients = get_agnocast_publisher_count(request_topic);
    if (clients.count == 0) {
      failed_a2r_clients_.erase(it->first);
      it = a2r_client_types_.erase(it);
      continue;
    }
    if (clients.count > 0) {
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
    const auto clients = get_agnocast_publisher_count(request_topic);
    const auto servers = get_agnocast_subscriber_count(request_topic);
    if (clients.count < 0 || servers.count < 0) {
      ++it;  // Could not ask the kmod; keep the part as it is until the next tick.
      continue;
    }
    if (clients.count == 0 || servers.count > 0) {
      RCLCPP_INFO(
        logger_, "A2R shown: dropping '%s' (Agnocast clients %d, Agnocast services %d)",
        service_name.c_str(), clients.count, servers.count);
      drop_part_group(part.server_group);  // The Agnocast service holds the ROS 2 client.
      drop_part_group(part.client_group);
      drop_a2r_server(part);
      part.ros_client.reset();
      it = shown_a2r_services_.erase(it);
      continue;
    }
    const bool ros2_service = ros2_services.count(service_name) > 0;
    if (ros2_service && !part.server && retry_due(part.server_retry)) {
      try {
        inject_test_failure("a2r_server");
        part.server_group = container_node_->create_callback_group(
          rclcpp::CallbackGroupType::MutuallyExclusive, false);
        set_bridge_direction(part.server_group, false);
        part.server = BridgeLoader::create_a2r_service_agnocast_server(
          container_node_, service_name, part.type, rclcpp::ServicesQoS(), part.ros_client,
          part.server_group);
        executor_->add_callback_group(
          part.server_group, container_node_->get_node_base_interface());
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
    if (!ros2_service && part.server) {
      RCLCPP_INFO(logger_, "A2R shown: ROS 2 service of '%s' gone", service_name.c_str());
      drop_part_group(part.server_group);
      drop_a2r_server(part);
    }
    ++it;
  }
}

// A request the ROS 2 client still waits a response for holds the Agnocast service through its
// callback, and the Agnocast service holds the ROS 2 client, so the service would outlive the part
// and stay in the kernel module without a thread (review R1-4). Dropping those requests first
// breaks the cycle. Their callers get no response, as when a ROS 2 service goes away.
void BridgeManager::drop_a2r_server(ShownA2RService & part)
{
  if (part.ros_client) {
    const auto ros_client = std::static_pointer_cast<vendor_rclcpp::GenericClient>(part.ros_client);
    const size_t pruned = ros_client->prune_pending_requests();
    if (pruned > 0) {
      RCLCPP_INFO(logger_, "A2R shown: dropped %zu requests waiting for a response", pruned);
    }
  }
  part.server.reset();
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

void BridgeManager::retire_dead_services()
{
  bool param_groups_stopped = false;
  for (auto it = shown_services_.begin(); it != shown_services_.end();) {
    std::string reason;
    if (is_agnocast_service_alive(it->first, reason)) {
      ++it;
      continue;
    }
    const auto & part = it->second;
    if (part.group && part.group == param_srv_group_) {
      // Stopped once for all the parts dropped in this sync, attached again below.
      stop_param_groups();
      param_groups_stopped = true;
      it = shown_services_.erase(it);
      continue;
    }
    executor_->remove_callback_group(part.group);
    if (get_shared_executor_key(part.group)) {
      executor_->detach_shared_callback_group(part.group);
    } else {
      executor_->stop_callback_group(part.group);
    }
    detach_relay_group(part.relay_group);
    it = shown_services_.erase(it);
  }
  if (param_groups_stopped) {
    attach_param_groups();
  }
}

// Group mode: one set of parts per topic and QoS of the Agnocast endpoints, owned by the bridge
// node. The DDS-side parts are created up front; the kmod-side ones follow the ROS 2 side.
void BridgeManager::sync_shown_groups()
{
  const auto start = std::chrono::steady_clock::now();
  retiring_receivers_.clear();
  const uint32_t own_domain = static_cast<uint32_t>(
    container_node_->get_node_base_interface()->get_context()->get_domain_id());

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
      seen.insert(key);
      if (shown_groups_.count(key) > 0) {
        continue;
      }
      const auto failed = failed_groups_.find(key);
      if (failed != failed_groups_.end() && !retry_due(failed->second)) {
        continue;
      }

      const auto & [topic_name, is_publisher, depth, transient_local, reliable] = key;
      const int64_t part_start_ns = bridge_profile_enabled() ? bridge_profile_now_ns() : 0;
      try {
        inject_test_failure("group");
        ShownPart part;
        part.owner = container_node_;
        part.type_name = type_name;
        part.qos_depth = depth;
        part.qos_is_transient_local = transient_local;
        const size_t dds_depth = std::max<uint32_t>(depth, 1);
        if (is_publisher && transient_local && !demux_mode_) {
          // The writers, one per publisher, are made just below with the publishers' ids.
          part.pub_writers = std::make_shared<DemuxTable>();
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
          rclcpp::QoS sender_qos{rclcpp::KeepLast(dds_depth)};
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
          part.applied_depth = static_cast<uint32_t>(dds_depth);
          part.applied_transient_local = transient_local;

          part.group = create_shown_part_group(container_node_, topic_name);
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
        shown_groups_.emplace(key, std::move(part));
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
    const auto & [topic_name, is_publisher, depth, transient_local, reliable] = it->first;
    auto & part = it->second;
    if (part.receiver && part.relay_group == relay_shared_group_) {
      set_bridge_group_route(
        topic_name, part.receiver->get_id(), false, depth, transient_local, reliable, true, true);
      retiring_receivers_.push_back(part.receiver);
    }
    detach_relay_group(part.relay_group);
    detach_shown_part_group(part);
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
  const auto own = own_node_names();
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
      retrying |= due(it->second.relay_retry) || due(it->second.pub_writer_retry);
    }
    const auto pending = relay_pending_topics_.find(topic_name);
    const bool pending_due = pending != relay_pending_topics_.end() && retry_due(pending->second);
    if (full_relay_sync || retrying || new_topics.count(topic_name) > 0 || pending_due) {
      if (sync_group_relays(topic_name, keys, own)) {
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
  if (demux_mode_) {
    std::set<std::string> a2r_topics;
    for (const auto & [key, part] : shown_groups_) {
      if (std::get<1>(key)) {
        a2r_topics.insert(std::get<0>(key));
      }
    }
    retire_demux_receivers(a2r_topics);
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

  retire_dead_services();
  retry_failed_services();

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
  if (!retry_due(part.pub_writer_retry)) {
    return;
  }
  std::vector<topic_local_id_t> missing;
  {
    std::lock_guard<std::mutex> lock(table.mtx);
    auto & writers = table.writers;
    for (auto it = writers.begin(); it != writers.end();) {
      if (publisher_ids.count(it->first) > 0) {
        ++it;
        continue;
      }
      // A writer the receiver made after the list was taken is for a publisher the list missed.
      const auto made = table.made_at.find(it->first);
      if (made != table.made_at.end() && made->second > listed_at) {
        if (test_pub_writers_delay_ms_ > 0) {
          RCLCPP_INFO(
            logger_, "Kept the writer of publisher %d on '%s', made after the endpoint list",
            it->first, topic_name.c_str());
        }
        ++it;
        continue;
      }
      table.last_entry.erase(it->first);
      table.made_at.erase(it->first);
      it = writers.erase(it);
    }
    for (const auto id : publisher_ids) {
      if (writers.count(id) == 0) {
        missing.push_back(id);
      }
    }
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
    if (table.writers.try_emplace(id, std::move(made)).second) {
      table.made_at[id] = std::chrono::steady_clock::now();
    }
  }
  part.pub_writer_retry = {};
}

// Each kmod-side part stands in for the ROS 2 endpoints on the other side of its DDS-side part,
// which reach every group alike, so it takes the strongest of them: the receiver the deepest ROS 2
// subscriber, the sender the ROS 2 publishers' depths summed (one sender holds them all). Both
// start from the group's QoS and are only ever raised.
bool BridgeManager::sync_group_relays(
  const std::string & topic_name, const std::vector<GroupKey> & keys,
  const std::set<std::string> & own)
{
  bool written = true;
  const auto is_external = [&own](const rclcpp::TopicEndpointInfo & info) {
    std::string ns = info.node_namespace();
    const std::string fqn = (ns == "/" ? "" : ns) + "/" + info.node_name();
    return own.count(fqn) == 0;
  };
  uint32_t external_subs = 0;
  uint32_t sub_depth_max = 0;
  for (const auto & info : container_node_->get_subscriptions_info_by_topic(topic_name)) {
    if (is_external(info)) {
      external_subs++;
      sub_depth_max = std::max<uint32_t>(
        sub_depth_max, static_cast<uint32_t>(info.qos_profile().get_rmw_qos_profile().depth));
    }
  }
  uint32_t external_pubs = 0;
  uint32_t pub_depth_sum = 0;
  bool pub_transient_local = false;
  for (const auto & info : container_node_->get_publishers_info_by_topic(topic_name)) {
    if (is_external(info)) {
      external_pubs++;
      const auto & rmw_qos = info.qos_profile().get_rmw_qos_profile();
      pub_depth_sum += static_cast<uint32_t>(rmw_qos.depth);
      pub_transient_local |= (rmw_qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
    }
  }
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

    if (demux_mode_) {
      continue;  // A2R: the topic's one receiver, below.
    }

    // A2R: the receiver exists only while the topic has an external reader (on a shared executor it
    // is paused instead). A transient-local group's receiver takes the latest messages when it
    // starts; a paused one resumes from the next message, so as not to replay them again.
    const uint32_t want_depth = sub_depth_max > 0 ? sub_depth_max : group_depth;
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
        part.relay_group = create_relay_group(topic_name);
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
            std::shared_ptr<rclcpp::GenericPublisher> writer;
            {
              std::lock_guard<std::mutex> lock(table->mtx);
              const auto it = table->writers.find(publisher_id);
              if (it != table->writers.end()) {
                writer = it->second;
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
              const auto [it, inserted] = table->writers.try_emplace(publisher_id, std::move(made));
              if (inserted) {
                table->made_at[publisher_id] = std::chrono::steady_clock::now();
              }
              writer = it->second;
            }
            {
              // A receiver made again takes the latest messages from the kmod once more; the ones
              // this writer already published are in its history.
              std::lock_guard<std::mutex> lock(table->mtx);
              auto & last = table->last_entry.try_emplace(publisher_id, -1).first->second;
              if (entry_id >= 0 && entry_id <= last) {
                return;
              }
              last = entry_id;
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
          get_topic_endpoints(
            topic_name,
            static_cast<uint32_t>(
              container_node_->get_node_base_interface()->get_context()->get_domain_id()),
            &ok, &generation);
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
        part.relay_paused = false;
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

    // A receiver on its own executor is dropped, thread first, once the last external reader goes,
    // and made again when one comes: the new one takes the latest messages, so a transient-local
    // reader that comes later also gets what was published meanwhile.
    if (
      external_subs == 0 && part.relay_group != relay_shared_group_ &&
      !get_shared_executor_key(part.relay_group)) {
      detach_relay_group(part.relay_group);
      part.relay_group.reset();
      part.receiver.reset();
      part.relay_paused = false;
      profile_event("relay", R"("state":"dropped","name":")" + topic_name + "\"");
      continue;
    }

    const bool want_paused = (external_subs == 0);
    if (want_paused != part.relay_paused) {
      if (set_bridge_group_route(
            topic_name, part.receiver->get_id(), false, depth, transient_local, reliable,
            want_paused, true)) {
        part.relay_paused = want_paused;
        profile_event(
          "relay", std::string(R"("state":")") + (want_paused ? "paused" : "resumed") +
                     R"(","name":")" + topic_name + "\"");
      } else {
        written = false;
      }
    }
    if (want_depth > part.applied_depth) {
      if (set_bridge_qos(
            topic_name, part.receiver->get_id(), false, want_depth, part.applied_transient_local)) {
        part.applied_depth = want_depth;
      } else {
        written = false;
      }
    }
  }

  if (demux_mode_) {
    sync_demux_receiver(topic_name, external_subs, sub_depth_max);
  }
  return written;
}

// Group demux mode, A2R: one receiver per topic. The kernel module reports each message's
// publisher, and the receiver hands the message to the writer of that publisher's group.
void BridgeManager::sync_demux_receiver(
  const std::string & topic_name, uint32_t external_subs, uint32_t sub_depth_max)
{
  uint32_t group_depth_max = 0;
  bool transient_local = false;
  std::string type_name;
  for (const auto & [key, part] : shown_groups_) {
    if (std::get<0>(key) != topic_name || !std::get<1>(key)) {
      continue;
    }
    group_depth_max = std::max<uint32_t>(group_depth_max, std::max<uint32_t>(std::get<2>(key), 1));
    transient_local |= std::get<3>(key);
    type_name = part.type_name;
  }
  if (type_name.empty()) {
    return;
  }

  auto & demux = demux_receivers_[topic_name];
  if (!demux.table) {
    demux.table = std::make_shared<DemuxTable>();
  }
  {
    const uint32_t own_domain = static_cast<uint32_t>(
      container_node_->get_node_base_interface()->get_context()->get_domain_id());
    std::map<topic_local_id_t, std::shared_ptr<rclcpp::GenericPublisher>> writers;
    for (const auto & ep : get_topic_endpoints(topic_name, own_domain)) {
      if (ep.is_bridge || !ep.is_publisher) {
        continue;
      }
      auto it = shown_groups_.find(
        GroupKey{topic_name, true, ep.qos_depth, ep.qos_is_transient_local, false});
      if (it != shown_groups_.end()) {
        writers.emplace(ep.id, it->second.writer);
      }
    }
    std::lock_guard<std::mutex> lock(demux.table->mtx);
    demux.table->writers.swap(writers);
  }

  const uint32_t want_depth = sub_depth_max > 0 ? sub_depth_max : group_depth_max;
  if (!demux.receiver) {
    if (external_subs == 0) {
      return;
    }
    try {
      rclcpp::QoS qos{rclcpp::KeepLast(want_depth)};
      qos.reliable();
      if (transient_local) {
        qos.transient_local();
      }
      demux.relay_group = create_relay_group(topic_name);
      agnocast::SubscriptionOptions options;
      options.callback_group = demux.relay_group;
      options.ignore_local_publications = true;
      auto table = demux.table;
      auto * miss_count = &demux_miss_count_;
      set_next_bridge_subscription_paused(true);
      demux.receiver = std::make_shared<agnocast::GenericSubscription>(
        container_node_.get(), topic_name, type_name, qos,
        [table, miss_count](const rclcpp::SerializedMessage & msg) {
          std::shared_ptr<rclcpp::GenericPublisher> writer;
          {
            std::lock_guard<std::mutex> lock(table->mtx);
            auto it = table->writers.find(agnocast::get_receiving_publisher_id());
            if (it != table->writers.end()) {
              writer = it->second;
            }
          }
          if (writer) {
            writer->publish(msg);
          } else {
            miss_count->fetch_add(1, std::memory_order_relaxed);
          }
        },
        options, agnocast::SubscriptionRole::BridgeInternal);
      // Resumed before the group reaches the executor; a transient-local receiver starts from the
      // latest messages.
      set_bridge_route(topic_name, demux.receiver->get_id(), false, -1, false);
      attach_relay_group(demux.relay_group);
      demux.paused = false;
      demux.applied_depth = want_depth;
    } catch (const std::exception & e) {
      set_next_bridge_subscription_paused(false);
      RCLCPP_WARN(logger_, "Failed to start relaying '%s': %s", topic_name.c_str(), e.what());
      demux.receiver.reset();
      demux.relay_group.reset();
    }
    return;
  }

  const bool want_paused = (external_subs == 0);
  if (
    want_paused != demux.paused &&
    set_bridge_route(topic_name, demux.receiver->get_id(), false, -1, want_paused, true)) {
    demux.paused = want_paused;
  }
  if (
    want_depth > demux.applied_depth &&
    set_bridge_qos(topic_name, demux.receiver->get_id(), false, want_depth, transient_local)) {
    demux.applied_depth = want_depth;
  }
}

void BridgeManager::retire_demux_receivers(const std::set<std::string> & topics)
{
  for (auto it = demux_receivers_.begin(); it != demux_receivers_.end();) {
    if (topics.count(it->first) > 0) {
      ++it;
      continue;
    }
    auto & demux = it->second;
    if (demux.receiver && demux.relay_group == relay_shared_group_) {
      set_bridge_route(it->first, demux.receiver->get_id(), false, -1, true);
      retiring_receivers_.push_back(demux.receiver);
    }
    detach_relay_group(demux.relay_group);
    it = demux_receivers_.erase(it);
  }
}

void BridgeManager::sync_wait_mode()
{
  const auto start = std::chrono::steady_clock::now();
  retire_dead_services();
  retry_failed_services();
  if (!wait_decided_) {
    if (start < wait_until_) {
      return;
    }
    wait_decided_ = true;
    decide_wait_bridges();
  }

  // Only the counts the Agnocast side reads follow the ROS 2 side; the parts never change.
  const auto own = own_node_names();
  const auto is_external = [&own](const rclcpp::TopicEndpointInfo & info) {
    std::string ns = info.node_namespace();
    const std::string fqn = (ns == "/" ? "" : ns) + "/" + info.node_name();
    return own.count(fqn) == 0;
  };
  std::set<std::string> topics;
  for (const auto & [key, part] : wait_parts_) {
    topics.insert(key.first);
  }
  for (const auto & topic_name : topics) {
    const auto subs = container_node_->get_subscriptions_info_by_topic(topic_name);
    const auto pubs = container_node_->get_publishers_info_by_topic(topic_name);
    write_external_ros2_nums(
      topic_name, static_cast<uint32_t>(std::count_if(subs.begin(), subs.end(), is_external)),
      static_cast<uint32_t>(std::count_if(pubs.begin(), pubs.end(), is_external)));
  }
  report_shown_parts(std::chrono::steady_clock::now() - start);
}

// One pair per topic and direction, from the endpoints there are now. A2R: the writer takes the
// strongest Agnocast publisher, the receiver the strongest ROS 2 subscriber (the publishers' when
// there is none). R2A: the sender takes the strongest ROS 2 publisher (the subscribers' when there
// is none); the reader the deepest Agnocast subscriber, and the weakest reliability and durability
// of the ROS 2 publishers so that it matches all of them (best effort and volatile when there is
// none).
void BridgeManager::decide_wait_bridges()
{
  const uint32_t own_domain = static_cast<uint32_t>(
    container_node_->get_node_base_interface()->get_context()->get_domain_id());
  const auto own = own_node_names();
  const auto is_external = [&own](const rclcpp::TopicEndpointInfo & info) {
    std::string ns = info.node_namespace();
    const std::string fqn = (ns == "/" ? "" : ns) + "/" + info.node_name();
    return own.count(fqn) == 0;
  };

  for (const auto & topic : list_agnocast_topics()) {
    if (topic.domain_id != own_domain || topic.name.rfind("/AGNOCAST_SRV_", 0) == 0) {
      continue;
    }

    std::string type_name;
    bool has_pub = false;
    bool has_sub = false;
    uint32_t pub_depth = 1;
    uint32_t sub_depth = 1;
    bool pub_transient_local = false;
    bool sub_transient_local = false;
    for (const auto & ep : get_topic_endpoints(topic.name, topic.domain_id)) {
      const std::string ep_type(ep.type_name, strnlen(ep.type_name, TYPE_NAME_BUFFER_SIZE));
      if (ep.is_bridge || ep_type.empty()) {
        continue;
      }
      type_name = ep_type;
      if (ep.is_publisher) {
        has_pub = true;
        pub_depth = std::max<uint32_t>(pub_depth, ep.qos_depth);
        pub_transient_local |= ep.qos_is_transient_local;
      } else {
        has_sub = true;
        sub_depth = std::max<uint32_t>(sub_depth, ep.qos_depth);
        sub_transient_local |= ep.qos_is_transient_local;
      }
    }
    if (type_name.empty()) {
      continue;
    }

    size_t ros2_subs = 0;
    uint32_t ros2_sub_depth = 1;
    bool ros2_sub_transient_local = false;
    for (const auto & info : container_node_->get_subscriptions_info_by_topic(topic.name)) {
      if (!is_external(info)) {
        continue;
      }
      const auto & rmw_qos = info.qos_profile().get_rmw_qos_profile();
      ros2_subs++;
      ros2_sub_depth = std::max<uint32_t>(ros2_sub_depth, static_cast<uint32_t>(rmw_qos.depth));
      ros2_sub_transient_local |= (rmw_qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
    }
    size_t ros2_pubs = 0;
    uint32_t ros2_pub_depth = 1;
    bool ros2_pub_transient_local = false;
    bool ros2_pubs_all_reliable = true;
    bool ros2_pubs_all_transient_local = true;
    for (const auto & info : container_node_->get_publishers_info_by_topic(topic.name)) {
      if (!is_external(info)) {
        continue;
      }
      const auto & rmw_qos = info.qos_profile().get_rmw_qos_profile();
      const bool reliable = (rmw_qos.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE);
      const bool transient_local =
        (rmw_qos.durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
      ros2_pubs++;
      ros2_pub_depth = std::max<uint32_t>(ros2_pub_depth, static_cast<uint32_t>(rmw_qos.depth));
      ros2_pub_transient_local |= transient_local;
      ros2_pubs_all_reliable &= reliable;
      ros2_pubs_all_transient_local &= transient_local;
    }

    if (has_pub) {
      const std::pair<std::string, bool> key{topic.name, true};
      try {
        ShownPart part;
        part.owner = container_node_;
        part.type_name = type_name;
        rclcpp::QoS writer_qos{rclcpp::KeepLast(pub_depth)};
        writer_qos.reliable();
        if (pub_transient_local) {
          writer_qos.transient_local();
        }
        part.writer =
          create_generic_publisher_cached(container_node_, topic.name, type_name, writer_qos);

        const uint32_t depth = ros2_subs > 0 ? ros2_sub_depth : pub_depth;
        const bool transient_local = ros2_subs > 0 ? ros2_sub_transient_local : pub_transient_local;
        rclcpp::QoS qos{rclcpp::KeepLast(depth)};
        qos.reliable();
        if (transient_local) {
          qos.transient_local();
        }
        part.relay_group = create_relay_group();
        agnocast::SubscriptionOptions options;
        options.callback_group = part.relay_group;
        options.ignore_local_publications = true;
        auto writer = part.writer;
        part.receiver = std::make_shared<agnocast::GenericSubscription>(
          container_node_.get(), topic.name, type_name, qos,
          [writer](const rclcpp::SerializedMessage & msg) { writer->publish(msg); }, options,
          agnocast::SubscriptionRole::BridgeInternal);
        attach_relay_group(part.relay_group);
        part.qos_depth = depth;
        part.qos_is_transient_local = transient_local;
        wait_parts_.emplace(key, std::move(part));
      } catch (const std::exception & e) {
        RCLCPP_WARN(logger_, "Failed to bridge '%s' (A2R): %s", topic.name.c_str(), e.what());
        failed_wait_parts_.emplace(key, e.what());
      }
    }

    if (has_sub) {
      const std::pair<std::string, bool> key{topic.name, false};
      try {
        ShownPart part;
        part.owner = container_node_;
        part.type_name = type_name;
        const uint32_t sender_depth = ros2_pubs > 0 ? ros2_pub_depth : sub_depth;
        const bool sender_transient_local =
          ros2_pubs > 0 ? ros2_pub_transient_local : sub_transient_local;
        rclcpp::QoS sender_qos{rclcpp::KeepLast(sender_depth)};
        if (sender_transient_local) {
          sender_qos.transient_local();
        }
        auto sender = std::make_shared<agnocast::GenericPublisher>(
          container_node_.get(), topic.name, type_name, sender_qos, agnocast::PublisherOptions{},
          agnocast::PublisherRole::BridgeInternal);
        part.sender = sender;

        rclcpp::QoS qos{rclcpp::KeepLast(sub_depth)};
        if (ros2_pubs > 0 && ros2_pubs_all_reliable) {
          qos.reliable();
        } else {
          qos.best_effort();
        }
        if (ros2_pubs > 0 && ros2_pubs_all_transient_local) {
          qos.transient_local();
        } else {
          qos.durability_volatile();
        }
        part.group = create_shown_part_group(container_node_);
        rclcpp::SubscriptionOptions options;
        options.callback_group = part.group;
        options.ignore_local_publications = true;
        part.reader = create_generic_subscription_cached(
          container_node_, topic.name, type_name, qos,
          r2a_reader_callback([this, sender](const rclcpp::SerializedMessage & msg) {
            shown_reader_msg_count_.fetch_add(1, std::memory_order_relaxed);
            sender->publish(msg);
          }),
          options);
        attach_shown_part_group(part);
        part.qos_depth = sub_depth;
        wait_parts_.emplace(key, std::move(part));
      } catch (const std::exception & e) {
        RCLCPP_WARN(logger_, "Failed to bridge '%s' (R2A): %s", topic.name.c_str(), e.what());
        failed_wait_parts_.emplace(key, e.what());
      }
    }
  }
  RCLCPP_INFO(
    logger_, "wait: bridged %zu (failed %zu) after the wait", wait_parts_.size(),
    failed_wait_parts_.size());
}

}  // namespace agnocast
