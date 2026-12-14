#pragma once

#include "agnocast/agnocast_callback_isolated_executor.hpp"
#include "agnocast/agnocast_publisher.hpp"
#include "agnocast/agnocast_subscription.hpp"
#include "agnocast/bridge/agnocast_bridge_ipc_event_loop.hpp"
#include "agnocast/bridge/agnocast_bridge_loader.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"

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

  // Every Agnocast endpoint is shown on the ROS 2 graph up front, read from the kernel module, and
  // the shown parts carry the data.

  // A part that could not be made is tried again while its counterpart lives, after a wait that
  // doubles from 1 s up to 30 s (review R2-6). The WARN is logged on the first failure and whenever
  // the error changes, so a part that never works does not fill the log.
  struct RetryState
  {
    std::string error;
    std::chrono::steady_clock::time_point next_try;
    uint32_t failures = 0;
  };

  // Transient-local A2R: the ROS 2 publishers by the Agnocast publisher whose messages they carry.
  struct PublisherWriterTable
  {
    struct Entry
    {
      std::shared_ptr<rclcpp::GenericPublisher> writer;
      // The last kmod entry it published, so that a receiver made again does not publish what the
      // writer's history already holds (review R3-3).
      int64_t last_entry = -1;
      // So that the sync does not drop a writer made after the endpoint list it compares with
      // (review R3-2).
      std::chrono::steady_clock::time_point made_at;
    };
    std::mutex mtx;
    std::map<topic_local_id_t, Entry> entries;
    // The kmod's generation of the topic these belong to. A topic made again (all its endpoints
    // left in between) restarts its publisher and entry ids from 0, so the entries are cleared
    // (review R4-1).
    uint64_t generation = 0;

    // Called with mtx held. Generation 0 (the query did not say) changes nothing. Returns whether
    // writers of an earlier generation were dropped.
    bool forget_other_generation(uint64_t new_generation)
    {
      if (new_generation == 0 || generation == new_generation) {
        return false;
      }
      const bool dropped = generation != 0 && !entries.empty();
      entries.clear();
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
    // R2A service: the depth of the bridge's Agnocast client, the deepest Agnocast server's, raised
    // in the kmod when a deeper server of the name comes (only up).
    uint32_t service_client_depth = 0;
    uint32_t qos_depth = 1;
    bool qos_is_transient_local = false;
    std::shared_ptr<agnocast::GenericSubscription> receiver;  // I, routed from the publisher
    std::shared_ptr<agnocast::GenericPublisher> sender;       // T, routed to the subscriber
    rclcpp::CallbackGroup::SharedPtr relay_group;
    // The QoS last written to the kmod-side part, which follows the ROS 2 side.
    uint32_t applied_depth = 0;
    bool applied_transient_local = false;
    // R2A: whether any external ROS 2 publisher has been seen, to count the senders
    // that stand ready but never carry.
    bool ever_had_ros2_pub = false;
    // Services: the empty node that shows the agnocast::Node's name, shared by its
    // services.
    std::shared_ptr<rcl_node_t> name_node;
    // A2R: retries of the receiver, made while the topic has an external reader.
    RetryState relay_retry;
    // A2R: the receiver is paused in the kmod while the topic has no external reader.
    bool relay_paused = false;
    // A2R, transient local: one ROS 2 publisher per external Agnocast publisher instead
    // of writer, so that each keeps its own latest messages for a late ROS 2 subscriber, as with
    // ROS 2 (review R2-3). The receiver picks the writer by the publisher the kmod reports.
    std::shared_ptr<PublisherWriterTable> pub_writers;
    RetryState pub_writer_retry;
  };

  // One set of parts per topic and QoS of the Agnocast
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

  // The parameter services' servers share one CIE thread and their clients another; the other
  // services keep one thread per part. Every parameter service's ROS 2 server goes in one group and
  // its Agnocast client in another, kept for the manager's lifetime. They are attached only while
  // they hold a part; dropping parts stops both groups' threads first and attaches them again after
  // (review R1-1, R1-2).
  rclcpp::CallbackGroup::SharedPtr param_srv_group_;
  rclcpp::CallbackGroup::SharedPtr param_client_group_;
  bool param_groups_attached_ = false;

  std::string show_stats_path_;
  std::map<GroupKey, ShownPart> shown_groups_;
  // The ROS 2 side of every topic is asked again only when the ROS 2 graph changed, and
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
  // A2R services (an Agnocast client, no Agnocast service): the ROS 2 client is shown as
  // soon as the Agnocast client exists; the bridge-internal Agnocast service is added only while a
  // ROS 2 service exists, so the Agnocast client never sees a service nobody answers.
  struct ShownA2RService
  {
    std::string type;
    // The ROS 2 client, swapped for a deeper one as Agnocast clients come (see A2RClientSlot).
    std::shared_ptr<A2RClientSlot> client_slot;
    // The depth of the newest ROS 2 client: the sum of the Agnocast clients' depths, only raised,
    // as an R2A topic's sender sums its ROS 2 publishers' (one ROS 2 client carries them all).
    uint32_t client_depth = 0;
    RetryState client_retry;
    // The current ROS 2 client's group. A deeper client gets a group of its own (next_client_group
    // until the Agnocast service takes it), and the old group is stopped once its client is
    // retired: a client dropped from a running group can stay held by the group's thread, still
    // seen on DDS.
    rclcpp::CallbackGroup::SharedPtr client_group;
    rclcpp::CallbackGroup::SharedPtr next_client_group;
    std::shared_ptr<void> server;
    rclcpp::CallbackGroup::SharedPtr server_group;
    RetryState server_retry;
    // The Agnocast service's subscriber of the request topic, paused in the kmod while the ROS 2
    // service is gone rather than the service dropped (review R10-4). -1 if it could not be found.
    topic_local_id_t server_request_id = -1;
    bool server_paused = false;
    // The depth of the Agnocast service's request subscriber: the sum of the Agnocast clients'
    // depths, as it takes the requests of them all, raised in the kmod as they come (only up), so
    // that the bridge does not drop requests the ROS 2 service could take.
    uint32_t server_depth = 0;
    RetryState server_depth_retry;
    // Raised on pause: the service drops the requests it holds (review R11-2).
    std::shared_ptr<std::atomic<bool>> server_drop_requests;
  };
  std::map<std::string, ShownA2RService> shown_a2r_services_;
  // A2R service names whose ROS 2 client could not be made.
  std::map<std::string, RetryState> failed_a2r_clients_;
  // Every A2R service name an Agnocast client asked for, with its type, kept while Agnocast clients
  // exist. A name not shown because of an Agnocast service is shown once that service goes away,
  // without a new request (review R1-3).
  std::map<std::string, std::string> a2r_client_types_;
  // (namespace, name)
  std::map<std::pair<std::string, std::string>, std::weak_ptr<rcl_node_t>> name_nodes_;
  std::atomic<uint64_t> shown_reader_msg_count_ = 0;
  std::atomic<uint64_t> shown_server_request_count_ = 0;
  size_t last_logged_part_num_ = 0;
  size_t last_logged_idle_senders_ = 0;
  int last_logged_thread_num_ = -1;

  // PoC startup profiling (AGNOCAST_BRIDGE_PROFILE).
  std::atomic<uint64_t> profile_received_msgs_ = 0;
  std::atomic<uint64_t> profile_pending_max_ = 0;
  int64_t profile_show_create_us_ = 0;
  void profile_event(const std::string & ev, const std::string & fields);

  void sync_shown_groups();
  // Returns false when a write to the kernel module failed, to be tried again next sync.
  bool sync_group_relays(const std::string & topic_name, const std::vector<GroupKey> & keys);
  void sync_pub_writers(
    const GroupKey & key, ShownPart & part, const std::set<topic_local_id_t> & publisher_ids,
    std::chrono::steady_clock::time_point listed_at, uint64_t generation);
  std::map<std::string, ShownPart>::iterator drop_shown_service(
    std::map<std::string, ShownPart>::iterator it, bool & param_groups_stopped);
  void retire_dead_services();
  void retry_failed_services();
  void attach_param_groups();
  void stop_param_groups();
  rclcpp::CallbackGroup::SharedPtr create_relay_group();
  void attach_relay_group(const rclcpp::CallbackGroup::SharedPtr & group);
  void stop_group(const rclcpp::CallbackGroup::SharedPtr & group);
  void show_service(const BridgeMsgServicePayload & payload);
  void deepen_r2a_client(const std::string & service_name, ShownPart & part);
  void show_a2r_client(const BridgeMsgServicePayload & payload);
  void show_a2r_client(const std::string & service_name, const std::string & service_type);
  void sync_a2r_services();
  void drop_a2r_server(ShownA2RService & part);
  void prune_a2r_requests(ShownA2RService & part);
  std::map<std::string, ShownA2RService>::iterator drop_shown_a2r_service(
    std::map<std::string, ShownA2RService>::iterator it);
  std::shared_ptr<rcl_node_t> find_or_create_name_node(
    const std::pair<std::string, std::string> & identity);
  rclcpp::CallbackGroup::SharedPtr create_shown_part_group(
    const std::shared_ptr<rclcpp::Node> & owner);
  void attach_shown_part_group(const ShownPart & part);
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
  static std::string on_socket_request();

  void check_and_request_shutdown();

  // See worker_loop(): whether this loop runs the services' maintenance (review R5-9).
  bool service_sync_due_ = true;
  std::chrono::steady_clock::time_point last_service_sync_{};
};

}  // namespace agnocast
