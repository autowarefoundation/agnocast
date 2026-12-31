#pragma once

#include "agnocast/agnocast_callback_isolated_executor.hpp"
#include "agnocast/agnocast_publisher.hpp"
#include "agnocast/agnocast_subscription.hpp"
#include "agnocast/bridge/agnocast_bridge_config.hpp"
#include "agnocast/bridge/agnocast_bridge_ipc_event_loop.hpp"
#include "agnocast/bridge/agnocast_bridge_loader.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"
#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace agnocast
{

// A service's request topic as the bridge manager sees it: the Agnocast services subscribe to it,
// the Agnocast clients publish to it. The counts, QoS and depths leave the bridges' own endpoints
// out.
struct RequestTopicView
{
  bool ok = false;  // false if the kernel module could not be asked.
  int clients = 0;
  int servers = 0;
  // The QoS of the strongest Agnocast service: the deepest depth, and reliable if any is.
  rclcpp::QoS server_qos = rclcpp::ServicesQoS();
  // The sum of the Agnocast clients' depths (0 if none), capped as every depth the bridge writes:
  // the Agnocast service of an A2R bridge takes the requests of all of them.
  uint32_t client_depth_sum = 0;
  // The bridge's own request subscriber (an A2R bridge's Agnocast service) and request publisher
  // (an R2A bridge's Agnocast client): the newest, as ids only grow. -1 if none.
  topic_local_id_t bridge_server_id = -1;
  topic_local_id_t bridge_client_id = -1;
};

class BridgeManager
{
public:
  BridgeManager();
  ~BridgeManager();

  void run();

private:
  // Something that failed is tried again after a wait that doubles from 1 s up to 30 s. The WARN is
  // logged on the first failure and whenever the error changes, so a failure that repeats does not
  // fill the log. A bridge part is given up after PART_RETRY_PERIOD of failures (see
  // give_up_if_too_long()).
  struct RetryState
  {
    std::string error;
    std::chrono::steady_clock::time_point first_failure;
    std::chrono::steady_clock::time_point next_try;
    uint32_t failures = 0;
    bool gave_up = false;
  };

  // The parts of a group that could not be made, for the topic's generation they were tried for: a
  // topic made again is tried afresh.
  struct FailedPart
  {
    RetryState retry;
    uint64_t topic_generation = 0;
  };

  // The parts of a topic are made by group: one for each QoS of its Agnocast subscribers (R2A) and
  // one for each QoS of its Agnocast publishers (A2R). A direction with its ROS 2 QoS in the static
  // config has one group for all its Agnocast endpoints instead, keyed by STATIC_GROUP_DEPTH.
  using PartKey = std::pair<std::string, BridgeGroup>;
  static constexpr uint32_t STATIC_GROUP_DEPTH = UINT32_MAX;
  // How often the bridges the static config makes wait look at the ROS 2 graph.
  static constexpr auto WAITING_CHECK_INTERVAL = std::chrono::seconds(1);
  using PartQos = BridgePartQos;

  // The R2A parts of a group, made once the topic has Agnocast subscribers of the application of
  // the group's QoS, without waiting for a ROS 2 publisher. The ROS 2 reader takes the group's QoS,
  // and the sender, the bridge's Agnocast publisher, reaches only the group's subscribers.
  // The sender keeps the group's depth of messages of all the ROS 2 publishers together, not of
  // each as in ROS 2: a transient-local subscriber that comes later gets the latest of them all,
  // including those of a publisher that is gone.
  struct R2APart
  {
    std::string message_type;
    std::shared_ptr<agnocast::GenericPublisher> sender;
    std::shared_ptr<rclcpp::GenericSubscription> reader;
    rclcpp::CallbackGroup::SharedPtr reader_group;
    PartQos qos;
    // The kernel module's generation of the topic the parts were made for: a topic made again may
    // carry another type.
    uint64_t topic_generation = 0;
    // The ROS 2 publishers outside the bridge that match the reader's QoS, as last given to the
    // kernel module with the sender's route: the group's subscribers count them.
    uint32_t ros2_peer_num = 0;
    // The retries of raising a static-QoS group's sender to a deeper subscriber that came later.
    RetryState sender_depth_retry;
  };

  // A transient-local group's ROS 2 writers, one for each of its Agnocast publishers, by publisher.
  // A ROS 2 subscriber that comes later gets the history of each publisher, as it would in ROS 2,
  // and not only the group's depth of messages of them all.
  struct PublisherWriterTable
  {
    struct Entry
    {
      std::shared_ptr<rclcpp::GenericPublisher> writer;
      // So that the sync does not drop a writer the receiver made after the endpoint list it
      // compares with.
      std::chrono::steady_clock::time_point made_at;
      // Whether the kernel module was told that the writer has matched the ROS 2 subscribers the
      // receiver counts (see mark_matched_writers()).
      bool marked_matched = false;
    };
    // Taken by the receiver's thread as well.
    std::mutex mtx;
    std::map<topic_local_id_t, Entry> entries;
    // The failures of the receiver to make a writer for a publisher not synced yet, so that it
    // waits between tries as the sync does.
    RetryState relay_retry;
  };

  // The A2R parts of a group, made once the topic has Agnocast publishers of the application of the
  // group's QoS. The ROS 2 writer, of the group's QoS, is made at once, so that ROS 2 subscribers
  // find the topic (for a transient-local group, one writer per Agnocast publisher). The receiver,
  // which takes the messages of the group's publishers only, is made when a ROS 2 subscriber
  // outside the bridge first matches the writer's QoS, and is paused in the kernel module while
  // none does (a transient-local receiver, once made, keeps running).
  struct A2RPart
  {
    std::string message_type;
    uint64_t topic_generation = 0;
    PartQos qos;
    std::shared_ptr<rclcpp::GenericPublisher> writer;
    std::shared_ptr<PublisherWriterTable> pub_writers;
    RetryState pub_writer_retry;
    std::shared_ptr<agnocast::GenericSubscription> receiver;
    rclcpp::CallbackGroup::SharedPtr receiver_group;
    RetryState receiver_retry;
    bool receiver_paused = false;
    // The failures to mark a writer as matched in the kernel module.
    RetryState writer_matched_retry;
    // The receiver's depth in the kernel module: the group's, raised to the deepest ROS 2
    // subscriber's that matches the writer's QoS. A transient-local receiver keeps it per
    // publisher.
    uint32_t receiver_depth = 0;
    // The ROS 2 subscribers outside the bridge that match the writer's QoS, as last given to the
    // kernel module with the receiver's route: the group's publishers count them.
    uint32_t ros2_peer_num = 0;
  };

  // An R2A service bridge, made as soon as an Agnocast service of the name registers, without
  // waiting for a ROS 2 client: a ROS 2 service that relays each request to the Agnocast service
  // through a bridge-internal Agnocast client.
  struct R2AService
  {
    std::string type;
    ServiceBridgeEntity entity;
    // The node that shows the agnocast::Node's name in the ROS 2 graph, if the service is one's.
    std::shared_ptr<rcl_node_t> shadow_node;
    std::pair<std::string, std::string> shadow_node_identity;
    // The depth of the bridge's Agnocast client in the kernel module, of both its request publisher
    // and its response subscriber: the strongest Agnocast service's when made, raised when a deeper
    // one comes.
    uint32_t client_depth = 0;
    RetryState client_depth_retry;
  };

  // An R2A service bridge that could not be made, with the request to make it from.
  struct FailedService
  {
    BridgeMsgServicePayload payload;
    RetryState retry;
  };

  // An A2R service bridge, for a name with Agnocast clients and no Agnocast service. The ROS 2
  // client is made as soon as an Agnocast client registers; the bridge-internal Agnocast service,
  // which takes the requests and forwards them through it, only while a ROS 2 service of the name
  // exists, so that the Agnocast clients never see a service nobody answers.
  struct A2RService
  {
    std::string type;
    // The ROS 2 client (vendor_rclcpp::GenericClient), made once at BRIDGE_QOS_DEPTH_MAX: it
    // carries the requests of all the Agnocast clients, and a DDS client's depth cannot change.
    std::shared_ptr<void> client;
    rclcpp::CallbackGroup::SharedPtr client_group;
    std::shared_ptr<void> server;  // Holds `client`.
    rclcpp::CallbackGroup::SharedPtr server_group;
    RetryState server_retry;
    // The depth of the Agnocast service's request subscriber in the kernel module.
    uint32_t server_depth = 0;
    RetryState server_depth_retry;
    // The Agnocast service's request subscriber, to deepen and pause it in place; -1 if not found.
    topic_local_id_t server_request_id = -1;
    // Paused while the ROS 2 service is gone; see sync_a2r_services().
    bool server_paused = false;
    std::shared_ptr<std::atomic<bool>> server_drop_requests;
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

  std::map<PartKey, R2APart> r2a_parts_;
  std::map<PartKey, A2RPart> a2r_parts_;
  std::map<PartKey, FailedPart> failed_parts_;

  BridgeConfig config_;
  // The groups of a topic not made at startup wait for a ROS 2 endpoint outside the bridges on the
  // other side: a plain ROS 2 node's, or an Agnocast endpoint of another IPC namespace, which the
  // discovery agent tells of (DaemonPubSub, see BridgeGossipPeers). The ROS 2 graph is looked at
  // once per WAITING_CHECK_INTERVAL, on a change of the graph, and for a topic just told of.
  BridgeGossipPeers gossip_peers_;
  std::set<std::string> new_gossip_topics_;
  std::chrono::steady_clock::time_point last_waiting_check_{};
  // The ROS 2 side (the A2R receivers and the ROS 2 counts written to the kernel module) is synced
  // for every topic on a change of the ROS 2 graph and every ROS2_FULL_SYNC_INTERVAL, otherwise
  // only for a topic whose parts were just made or whose sync is to be tried again.
  rclcpp::Event::SharedPtr graph_event_;
  std::chrono::steady_clock::time_point last_full_ros2_sync_{};
  std::unordered_map<std::string, RetryState> failed_ros2_syncs_;
  // Whether another ROS 2 node had the container node's name at the last full sync.
  bool node_name_shared_ = false;

  std::map<std::string, R2AService> r2a_services_;
  std::map<std::string, FailedService> failed_services_;
  std::map<std::string, A2RService> a2r_services_;
  // A2R service names whose ROS 2 client could not be made.
  std::map<std::string, RetryState> failed_a2r_clients_;
  // Every A2R service name an Agnocast client asked for, with its type, kept while Agnocast clients
  // exist: a name not bridged because of an Agnocast service is bridged once that service goes.
  std::map<std::string, std::string> a2r_client_types_;
  // The A2R services are synced on a service request, and otherwise at most every
  // A2R_SERVICE_SYNC_INTERVAL, as each sync asks the kernel module about every A2R service name.
  bool a2r_service_sync_due_ = false;
  std::chrono::steady_clock::time_point last_a2r_service_sync_{};
  // The service bridges the static config makes wait (see BridgeConfig::creates_service_up_front).
  // An R2A one waits for a ROS 2 client outside the bridges, or an Agnocast client in another IPC
  // namespace, which the discovery agent tells of (DaemonService); an A2R one waits for any ROS 2
  // service but the bridge's own, which takes in the R2A bridge of another namespace. Each is
  // checked once per WAITING_CHECK_INTERVAL, and an R2A one also when just told of.
  std::map<std::string, BridgeMsgServicePayload> waiting_r2a_services_;
  BridgeGossipPeers service_gossip_peers_;
  bool service_gossip_due_ = false;
  std::chrono::steady_clock::time_point last_r2a_service_waiting_check_{};

  // The R2A bridges of the parameter services, six for every agnocast::Node, share one server group
  // and one client group, so that they take two threads in all instead of two each. Their parts
  // come and go with the Agnocast nodes, so the threads are stopped before any of them is dropped
  // and made again after (stop_param_groups / attach_param_groups).
  rclcpp::CallbackGroup::SharedPtr param_srv_group_;
  rclcpp::CallbackGroup::SharedPtr param_client_group_;
  bool param_groups_attached_ = false;

  // The nodes that show the agnocast::Nodes' names in the ROS 2 graph, by (namespace, name), each
  // held by the R2A service bridges of its node's services.
  std::map<std::pair<std::string, std::string>, std::weak_ptr<rcl_node_t>> shadow_nodes_;

  void start_ros_execution();
  // Warns once each time another ROS 2 node starts to share the container node's name.
  void warn_if_node_name_shared();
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

  // Makes the parts of every group of Agnocast endpoints of the application of every topic of the
  // domain that the static config creates up front or that has seen the other side, drops the parts
  // of the groups that are gone, then syncs the ROS 2 side.
  void sync_pubsub_bridges();
  // Returns whether the parts were made.
  bool create_pubsub_parts(
    const PartKey & key, const std::string & message_type, uint64_t topic_generation,
    const PartQos & qos);
  // Makes or drops the A2R receivers of the topic, raises the depths of its bridge endpoints to
  // follow the ROS 2 endpoints outside the bridge, and writes their numbers to the kernel module.
  // Throws if a depth cannot be raised or the numbers cannot be written. `parts_made`: this sync
  // made parts of the topic, whose ROS 2 endpoints the ROS 2 graph may not have yet.
  void sync_ros2_side(const std::string & topic_name, bool parts_made);
  // Makes a writer for each of the group's publishers that has none, and drops those of the
  // publishers that are gone. `listed_at` is when the endpoints were listed.
  void sync_pub_writers(
    const PartKey & key, A2RPart & part, const std::set<topic_local_id_t> & publisher_ids,
    std::chrono::steady_clock::time_point listed_at);
  // Tells the kernel module of each writer of a transient-local group that has matched as many
  // ROS 2 subscribers as the receiver counts, so that its publisher counts them from then on.
  void mark_matched_writers(const PartKey & key, A2RPart & part);
  void start_a2r_receiver(
    const PartKey & key, A2RPart & part, uint32_t depth, uint32_t ros2_peer_num);
  void stop_group(const rclcpp::CallbackGroup::SharedPtr & group);
  void check_and_request_shutdown();

  // Raises a static-QoS R2A group's sender to the deepest of the group's Agnocast subscribers.
  void deepen_static_r2a_sender(
    const PartKey & key, R2APart & part, const StaticGroupPeers & peers);
  // Raises a static-QoS A2R group's depth to the deepest of the group's Agnocast publishers.
  // Returns whether it was raised: the ROS 2 sync of the topic then raises the receiver.
  static bool deepen_static_a2r_group(A2RPart & part, const StaticGroupPeers & peers);
  void deepen_r2a_client(
    const std::string & service_name, R2AService & part, const RequestTopicView & view);
  // Makes the R2A bridge of an Agnocast service, or leaves it waiting if the static config makes it
  // wait and `peer_seen` is false.
  void show_service(const BridgeMsgServicePayload & payload, bool peer_seen = false);
  // Whether the ROS 2 peer that a waiting service bridge waits for is there: for R2A a client
  // outside the bridges, for A2R a service but the bridge's own. A failed ask is logged and taken
  // as none. `ros2_topics` holds the ROS 2 topics by their DDS names: listed by the first call and
  // shared by the calls of one check, so that only the services with an endpoint are asked about
  // one by one.
  bool has_ros2_service_peer(
    const std::string & service_name, bool is_r2a,
    std::optional<std::map<std::string, std::vector<std::string>>> & ros2_topics);
  // Drops the R2A services whose Agnocast service is gone, tries the failed ones again, and makes
  // the waiting ones that have seen a peer.
  void sync_r2a_services();
  // Drops one R2A service bridge. The parameter services' groups are stopped if it is one of
  // theirs, and left for the caller to attach again after its drops.
  std::map<std::string, R2AService>::iterator drop_r2a_service(
    std::map<std::string, R2AService>::iterator it);
  void stop_param_groups();
  // Adds the parameter services' groups to the executor again, if stopped and any part is left.
  void attach_param_groups();
  // nullptr, with the reason in `error`, if the node cannot be made.
  std::shared_ptr<rcl_node_t> find_or_create_shadow_node(
    const std::pair<std::string, std::string> & identity, std::string & error);
  // Forgets the node of `identity` once nothing holds it any more.
  void erase_expired_shadow_node(const std::pair<std::string, std::string> & identity);
  void show_a2r_client(const BridgeMsgServicePayload & payload);
  // Makes the ROS 2 client of an A2R bridge, or leaves it waiting if the static config makes it
  // wait and `peer_seen` is false.
  void show_a2r_client(
    const std::string & service_name, const std::string & service_type, bool peer_seen = false);
  // Adds the Agnocast service of each A2R service once a ROS 2 service of the name exists and
  // pauses it while none does, and drops the whole bridge once the Agnocast clients are gone or an
  // Agnocast service took the name.
  void learn_services_from_kmod();
  void sync_a2r_services();
  void drop_a2r_server(A2RService & part);
  std::map<std::string, A2RService>::iterator drop_a2r_service(
    std::map<std::string, A2RService>::iterator it);

  static bool retry_due(const RetryState & state);
  // Returns whether the failure is worth a WARN.
  static bool note_failure(RetryState & state, const std::string & error);
  // Gives up a bridge part that has kept failing for PART_RETRY_PERIOD, and returns whether it was
  // given up just now. Each try of a part registers an endpoint with the kernel module, which
  // numbers the endpoints of a topic up to MAX_TOPIC_LOCAL_ID and does not reuse the numbers, so
  // the tries must end.
  static bool give_up_if_too_long(RetryState & state);
};

}  // namespace agnocast
