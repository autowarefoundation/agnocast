#pragma once

#include "agnocast/agnocast_callback_isolated_executor.hpp"
#include "agnocast/agnocast_publisher.hpp"
#include "agnocast/agnocast_subscription.hpp"
#include "agnocast/bridge/agnocast_bridge_ipc_event_loop.hpp"
#include "agnocast/bridge/agnocast_bridge_loader.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"
#include "agnocast/bridge/agnocast_service_bridge.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace agnocast
{

class BridgeManager
{
public:
  BridgeManager();
  ~BridgeManager();

  void run();

private:
  using RequestMap = std::unordered_map<topic_local_id_t, BridgeMsgPubSubPayload>;

  // A cross-NS bridge request from the per-NS daemon. Unlike an intra-NS request,
  // there is no local endpoint to resolve the plugin / QoS from, so the type and
  // QoS travel in the request itself. While unexpired, the bridge is created
  // without a same-graph DDS counterpart (the peer NS's bridge creates it) and is
  // shielded from demand-based teardown.
  struct DaemonForcedRequest
  {
    std::string message_type;
    rclcpp::QoS qos;
    std::chrono::steady_clock::time_point forced_until;
  };

  rclcpp::Logger logger_;
  // Steady clock for throttled logging. Owned here rather than taken from
  // container_node_, since throttled logging happens on the event loop thread.
  std::shared_ptr<rclcpp::Clock> clock_;
  uint64_t self_ipc_ns_inode_;
  BridgeIpcEventLoop event_loop_;
  std::shared_ptr<BridgeLoader> loader_;

  std::shared_ptr<rclcpp::Node> container_node_;
  std::shared_ptr<agnocast::CallbackIsolatedAgnocastExecutor> executor_;
  std::thread executor_thread_;
  std::thread worker_thread_;

  std::mutex pending_msgs_mtx_;
  std::condition_variable pending_msgs_cv_;
  std::deque<BridgeMsg> pending_msgs_;

  std::atomic_bool shutdown_requested_ = false;

  std::unordered_map<std::string, PubsubBridgeResult> active_pubsub_r2a_bridges_;
  std::unordered_map<std::string, PubsubBridgeResult> active_pubsub_a2r_bridges_;
  std::unordered_map<std::string, RequestMap> request_cache_;

  // Daemon-forced cross-NS requests, keyed by topic, split by direction.
  std::unordered_map<std::string, DaemonForcedRequest> daemon_forced_r2a_;
  std::unordered_map<std::string, DaemonForcedRequest> daemon_forced_a2r_;

  std::unordered_map<std::string, ServiceBridgeItem> active_service_bridges_;

  // PoC (stage 1): advertise every Agnocast endpoint on the ROS 2 graph up front, reading the
  // endpoints from the kernel module. Enabled by AGNOCAST_BRIDGE_SHOW=1. Nothing is relayed by
  // these parts; the existing on-demand bridges above keep carrying the data.
  enum class ExecModel { PerPart, Grouped, PerTopic };

  // A part that could not be made is tried again while its counterpart lives, after a wait that
  // doubles from 1 s up to 30 s (review R2-6). The WARN is logged on the first failure and whenever
  // the error changes, so a part that never works does not fill the log.
  struct RetryState
  {
    std::string error;
    std::chrono::steady_clock::time_point next_try;
    uint32_t failures = 0;
  };

  // ROS 2 publishers by the Agnocast publisher whose messages they carry.
  struct DemuxTable
  {
    std::mutex mtx;
    std::map<topic_local_id_t, std::shared_ptr<rclcpp::GenericPublisher>> writers;
    // Group mode, transient-local A2R (pub_writers), per writer: the last kmod entry it published,
    // so that a receiver made again does not publish what the writer's history already holds
    // (review R3-3); and when it was made, so that the sync does not drop a writer made after the
    // endpoint list it compares with (review R3-2).
    std::map<topic_local_id_t, int64_t> last_entry;
    std::map<topic_local_id_t, std::chrono::steady_clock::time_point> made_at;
    // The kmod's generation of the topic these belong to. A topic made again (all its endpoints
    // left in between) restarts its publisher and entry ids from 0, so the maps are cleared
    // (review R4-1).
    uint64_t generation = 0;

    // Called with mtx held. Generation 0 (the query did not say) changes nothing. Returns whether
    // writers of an earlier generation were dropped.
    bool forget_other_generation(uint64_t new_generation)
    {
      if (new_generation == 0 || generation == new_generation) {
        return false;
      }
      const bool dropped = generation != 0 && !writers.empty();
      writers.clear();
      last_entry.clear();
      made_at.clear();
      generation = new_generation;
      return dropped;
    }
  };

  struct ShownPart
  {
    std::shared_ptr<rclcpp::Node> owner;
    std::shared_ptr<rclcpp::GenericPublisher> writer;
    rclcpp::SubscriptionBase::SharedPtr reader;
    std::shared_ptr<void> server;
    rclcpp::CallbackGroup::SharedPtr group;
    // Stage 2: the kmod-side parts that carry the data.
    std::string type_name;
    uint32_t qos_depth = 1;
    bool qos_is_transient_local = false;
    std::shared_ptr<agnocast::GenericSubscription> receiver;  // I, routed from the publisher
    std::shared_ptr<agnocast::GenericPublisher> sender;       // T, routed to the subscriber
    rclcpp::CallbackGroup::SharedPtr relay_group;
    bool relay_paused = false;
    // Group mode: the QoS last written to the kmod-side part, which follows the ROS 2 side.
    uint32_t applied_depth = 0;
    bool applied_transient_local = false;
    // Group mode, R2A: whether any external ROS 2 publisher has been seen, to count the senders
    // that stand ready but never carry.
    bool ever_had_ros2_pub = false;
    // Group mode, services: the empty node that shows the agnocast::Node's name, shared by its
    // services.
    std::shared_ptr<rcl_node_t> name_node;
    // Group mode, A2R: retries of the receiver, made while the topic has an external reader.
    RetryState relay_retry;
    // Group mode, A2R, transient local: one ROS 2 publisher per external Agnocast publisher instead
    // of writer, so that each keeps its own latest messages for a late ROS 2 subscriber, as with
    // ROS 2 (review R2-3). The receiver picks the writer by the publisher the kmod reports.
    std::shared_ptr<DemuxTable> pub_writers;
    RetryState pub_writer_retry;
  };

  // (topic name, endpoint id, is_publisher)
  using ShownKey = std::tuple<std::string, topic_local_id_t, bool>;
  // Group mode (AGNOCAST_BRIDGE_SHOW=group): one set of parts per topic and QoS of the Agnocast
  // endpoints. (topic name, is_publisher, depth, transient local, reliable); a publisher has no
  // reliability, so it is always false for publisher groups.
  using GroupKey = std::tuple<std::string, bool, uint32_t, bool, bool>;

  static bool retry_due(const RetryState & state);
  // Returns whether the failure is worth a WARN.
  static bool note_failure(RetryState & state, const std::string & error);
  // PoC test hook, AGNOCAST_BRIDGE_TEST_FAIL=<kind>:<count>[@<skip>][,...]: after <skip> attempts,
  // the next <count> attempts to make a part of <kind> (group, service, a2r_client, a2r_server)
  // throw. Also topic_list and endpoints: the kernel module's list or endpoint query fails (EIO);
  // route: routing a new sender (R2A) or receiver (A2R) fails.
  struct TestFailure
  {
    uint32_t skip = 0;
    uint32_t count = 0;
  };
  std::map<std::string, TestFailure> test_failures_;
  // PoC test hook, AGNOCAST_BRIDGE_TEST_PUB_WRITERS_DELAY_MS: wait this long between a topic's
  // endpoint list and its writer sync, to widen the window of review R3-2.
  int test_pub_writers_delay_ms_ = 0;
  bool test_fail(const std::string & kind);
  void inject_test_failure(const std::string & kind);
  // The last error of a list or endpoint query, so that a lasting failure is logged once. Cleared
  // after a sync without one.
  std::string last_list_error_;
  void warn_list_failure(const std::string & what);

  bool show_enabled_ = false;
  bool group_mode_ = false;
  // AGNOCAST_BRIDGE_SHOW=group_demux: group mode, but A2R has one receiver per topic, which hands
  // each message to its group's writer by the publisher the kernel module reports.
  bool demux_mode_ = false;
  // AGNOCAST_BRIDGE_SHARE_PARAM_SERVICES=1, group mode: the parameter services' servers share one
  // CIE thread and their clients another; the other services keep one thread per part.
  bool share_param_services_ = false;
  // share_param_services_: every parameter service's ROS 2 server goes in one group and its
  // Agnocast client in another, kept for the manager's lifetime. They are attached only while they
  // hold a part; dropping parts stops both groups' threads first and attaches them again after
  // (review R1-1, R1-2).
  rclcpp::CallbackGroup::SharedPtr param_srv_group_;
  rclcpp::CallbackGroup::SharedPtr param_client_group_;
  bool param_groups_attached_ = false;
  // AGNOCAST_BRIDGE_SHOW=wait: nothing until AGNOCAST_BRIDGE_WAIT_SEC (default 30) after start,
  // then one pair per topic and direction from the endpoints there are, with the strongest QoS, and
  // no change afterwards.
  bool wait_mode_ = false;
  std::chrono::steady_clock::time_point wait_until_;
  bool wait_decided_ = false;
  // (topic name, is A2R)
  std::map<std::pair<std::string, bool>, ShownPart> wait_parts_;
  std::map<std::pair<std::string, bool>, std::string> failed_wait_parts_;

  struct DemuxReceiver
  {
    std::shared_ptr<agnocast::GenericSubscription> receiver;
    rclcpp::CallbackGroup::SharedPtr relay_group;
    std::shared_ptr<DemuxTable> table;
    bool paused = false;
    uint32_t applied_depth = 0;
  };
  std::map<std::string, DemuxReceiver> demux_receivers_;
  std::atomic<uint64_t> demux_miss_count_ = 0;
  ExecModel exec_model_ = ExecModel::PerPart;
  std::string show_stats_path_;
  std::map<ShownKey, ShownPart> shown_pubsub_;
  std::map<ShownKey, std::string> failed_pubsub_;
  std::map<GroupKey, ShownPart> shown_groups_;
  // Group mode: the ROS 2 side of every topic is asked again only when the ROS 2 graph changed, and
  // at least every kFullRelaySync; a topic whose parts were just made or wait for a retry is asked
  // every sync (review R2-8). Asking each topic's ROS 2 endpoints made most of a sync's time.
  rclcpp::Event::SharedPtr graph_event_;
  std::chrono::steady_clock::time_point last_full_relay_sync_;
  // Also asked again: a topic whose Agnocast endpoints changed since the last sync (the kmod may
  // have made the topic anew, losing what was written to it), and one whose kmod writes failed
  // (review R3-5), tried again at growing intervals while the writes keep failing (review R4-7).
  std::map<std::string, std::vector<std::pair<topic_local_id_t, bool>>> topic_endpoint_ids_;
  std::map<std::string, RetryState> relay_pending_topics_;
  std::map<GroupKey, RetryState> failed_groups_;
  std::map<std::string, ShownPart> shown_services_;
  // R2A services whose parts could not be made, with the request to make them from.
  struct FailedService
  {
    BridgeMsgServicePayload payload;
    RetryState retry;
  };
  std::map<std::string, FailedService> failed_services_;
  // Show mode, A2R services (an Agnocast client, no Agnocast service): the ROS 2 client is shown as
  // soon as the Agnocast client exists; the bridge-internal Agnocast service is added only while a
  // ROS 2 service exists, so the Agnocast client never sees a service nobody answers.
  struct ShownA2RService
  {
    std::string type;
    std::shared_ptr<void> ros_client;
    rclcpp::CallbackGroup::SharedPtr client_group;
    std::shared_ptr<void> server;
    rclcpp::CallbackGroup::SharedPtr server_group;
    RetryState server_retry;
  };
  std::map<std::string, ShownA2RService> shown_a2r_services_;
  // A2R service names whose ROS 2 client could not be made.
  std::map<std::string, RetryState> failed_a2r_clients_;
  // Every A2R service name an Agnocast client asked for, with its type, kept while Agnocast clients
  // exist. A name not shown because of an Agnocast service is shown once that service goes away,
  // without a new request (review R1-3).
  std::map<std::string, std::string> a2r_client_types_;
  std::map<std::pair<std::string, std::string>, std::weak_ptr<rclcpp::Node>> shadow_nodes_;
  // (namespace, name)
  std::map<std::pair<std::string, std::string>, std::weak_ptr<rcl_node_t>> name_nodes_;
  std::atomic<uint64_t> shown_reader_msg_count_ = 0;
  std::atomic<uint64_t> shown_server_request_count_ = 0;
  // Grouped: a group belongs to its node, so each owner gets one group, shared by all its parts and
  // run, together with every other owner's group, by one CIE thread.
  struct OwnerGroup
  {
    rclcpp::CallbackGroup::SharedPtr group;
    size_t part_num = 0;
  };
  std::map<const rclcpp::Node *, OwnerGroup> owner_groups_;
  // Grouped, kmod side: every receiver is in this one group of the container node, run by one CIE
  // thread. A receiver leaving it is paused first and dropped on the next sync, so that a receive
  // already queued on that thread finds it paused rather than gone (review high-3).
  rclcpp::CallbackGroup::SharedPtr relay_shared_group_;
  std::vector<std::shared_ptr<agnocast::GenericSubscription>> retiring_receivers_;
  size_t last_logged_part_num_ = 0;
  size_t last_logged_idle_senders_ = 0;
  int last_logged_thread_num_ = -1;

  // PoC startup profiling (AGNOCAST_BRIDGE_PROFILE).
  std::atomic<uint64_t> profile_received_msgs_ = 0;
  std::atomic<uint64_t> profile_pending_max_ = 0;
  int64_t profile_show_create_us_ = 0;
  void profile_event(const std::string & ev, const std::string & fields);

  void sync_shown_parts();
  void sync_relays(const std::string & topic_name, const std::vector<ShownKey> & keys);
  void sync_shown_groups();
  // Returns false when a write to the kernel module failed, to be tried again next sync.
  bool sync_group_relays(
    const std::string & topic_name, const std::vector<GroupKey> & keys,
    const std::set<std::string> & own);
  void sync_pub_writers(
    const GroupKey & key, ShownPart & part, const std::set<topic_local_id_t> & publisher_ids,
    std::chrono::steady_clock::time_point listed_at, uint64_t generation);
  void sync_demux_receiver(
    const std::string & topic_name, uint32_t external_subs, uint32_t sub_depth_max);
  void retire_demux_receivers(const std::set<std::string> & topics);
  void sync_wait_mode();
  void decide_wait_bridges();
  void retire_dead_services();
  void retry_failed_services();
  void attach_param_groups();
  void stop_param_groups();
  rclcpp::CallbackGroup::SharedPtr create_relay_group(const std::string & topic_name = {});
  void attach_relay_group(const rclcpp::CallbackGroup::SharedPtr & group);
  void detach_relay_group(const rclcpp::CallbackGroup::SharedPtr & group);
  std::set<std::string> own_node_names() const;
  void show_service(const BridgeMsgServicePayload & payload);
  void show_a2r_client(const BridgeMsgServicePayload & payload);
  void show_a2r_client(const std::string & service_name, const std::string & service_type);
  void sync_a2r_services();
  void drop_part_group(rclcpp::CallbackGroup::SharedPtr & group);
  void drop_a2r_server(ShownA2RService & part);
  std::shared_ptr<rclcpp::Node> find_or_create_shadow_node(const std::string & full_node_name);
  std::shared_ptr<rcl_node_t> find_or_create_name_node(
    const std::pair<std::string, std::string> & identity);
  rclcpp::CallbackGroup::SharedPtr create_shown_part_group(
    const std::shared_ptr<rclcpp::Node> & owner, const std::string & topic_name = {});
  void attach_shown_part_group(const ShownPart & part);
  void detach_shown_part_group(const ShownPart & part);
  void report_shown_parts(std::chrono::steady_clock::duration sync_time);

  void start_ros_execution();
  void start_worker_thread();

  void worker_loop();

  void parse_and_enqueue(const void * data, std::size_t size);
  void dispatch_bridge_message(const BridgeMsg & msg);

  // Signals every background thread to exit: raises shutdown_requested_ (which
  // the run() and worker_loop() poll), wakes the worker sleeping on the CV,
  // and cancels the ROS 2 executor so its thread can leave spin().
  void request_shutdown();

  void on_signal();
  std::string on_socket_request() const;

  void register_daemon_pubsub_request(const BridgeMsgDaemonPubSubPayload & req);
  void register_daemon_service_request(const BridgeMsgDaemonServicePayload & req);
  bool is_daemon_forced(const std::string & topic_name, BridgeDirection direction) const;
  void create_daemon_forced_bridges();
  void activate_daemon_forced_bridge(
    const std::string & topic_name, const std::string & message_type, const rclcpp::QoS & qos,
    bool is_r2a);

  void check_and_create_pubsub_bridges();
  void check_and_remove_pubsub_bridges();
  void check_and_update_service_bridges();
  void check_and_remove_request_cache();
  void check_and_request_shutdown();

  bool should_create_pubsub_bridge(const std::string & topic_name, BridgeDirection direction) const;
  void create_pubsub_bridge_if_needed(
    const std::string & topic_name, RequestMap & requests, const std::string & message_type,
    BridgeDirection direction);
  static void remove_invalid_requests(const std::string & topic_name, RequestMap & request_map);
};

}  // namespace agnocast
