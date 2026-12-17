#pragma once

#include "agnocast/agnocast_callback_isolated_executor.hpp"
#include "agnocast/agnocast_publisher.hpp"
#include "agnocast/agnocast_subscription.hpp"
#include "agnocast/bridge/agnocast_bridge_ipc_event_loop.hpp"
#include "agnocast/bridge/agnocast_bridge_loader.hpp"
#include "agnocast/bridge/agnocast_bridge_msg.hpp"
#include "agnocast/bridge/agnocast_bridge_utils.hpp"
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
  // one for each QoS of its Agnocast publishers (A2R).
  using PartKey = std::pair<std::string, BridgeGroup>;

  // The R2A parts of a group, made once the topic has Agnocast subscribers of the application of
  // the group's QoS, without waiting for a ROS 2 publisher. The ROS 2 reader takes the group's QoS,
  // and the sender, the bridge's Agnocast publisher, reaches only the group's subscribers.
  struct R2APart
  {
    std::string message_type;
    std::shared_ptr<agnocast::GenericPublisher> sender;
    std::shared_ptr<rclcpp::GenericSubscription> reader;
    rclcpp::CallbackGroup::SharedPtr reader_group;
    // The kernel module's generation of the topic the parts were made for: a topic made again may
    // carry another type.
    uint64_t topic_generation = 0;
    // The ROS 2 publishers outside the bridge that match the reader's QoS, as last given to the
    // kernel module with the sender's route: the group's subscribers count them.
    uint32_t ros2_peer_num = 0;
  };

  // The A2R parts of a group, made once the topic has Agnocast publishers of the application of the
  // group's QoS. The ROS 2 writer, of the group's QoS, is made at once, so that ROS 2 subscribers
  // find the topic; the receiver, which takes the messages of the group's publishers only, while
  // a ROS 2 subscriber outside the bridge matches the writer's QoS.
  struct A2RPart
  {
    std::string message_type;
    uint64_t topic_generation = 0;
    std::shared_ptr<rclcpp::GenericPublisher> writer;
    std::shared_ptr<agnocast::GenericSubscription> receiver;
    rclcpp::CallbackGroup::SharedPtr receiver_group;
    RetryState receiver_retry;
    // The ROS 2 subscribers outside the bridge that match the writer's QoS, as last given to the
    // kernel module with the receiver's route: the group's publishers count them.
    uint32_t ros2_peer_num = 0;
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
  // The ROS 2 side (the A2R receivers and the ROS 2 counts written to the kernel module) is synced
  // for every topic on a change of the ROS 2 graph and every ROS2_FULL_SYNC_INTERVAL, otherwise
  // only for a topic whose parts were just made or whose sync is to be tried again.
  rclcpp::Event::SharedPtr graph_event_;
  std::chrono::steady_clock::time_point last_full_ros2_sync_{};
  std::unordered_map<std::string, RetryState> failed_ros2_syncs_;
  // Whether another ROS 2 node had the container node's name at the last full sync.
  bool node_name_shared_ = false;

  std::unordered_map<std::string, ServiceBridgeItem> active_service_bridges_;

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

  void register_daemon_service_request(const BridgeMsgDaemonServicePayload & req);

  // Makes the parts of every group of Agnocast endpoints of the application of every topic of the
  // domain, drops the parts of the groups that are gone, then syncs the ROS 2 side.
  void sync_pubsub_bridges();
  // Returns whether the parts were made.
  bool create_pubsub_parts(
    const PartKey & key, const std::string & message_type, uint64_t topic_generation);
  // Makes or drops the A2R receivers of the topic, and writes the topic's ROS 2 publishers and
  // subscribers outside the bridge to the kernel module. Throws if they cannot be written.
  void sync_ros2_side(const std::string & topic_name);
  void start_a2r_receiver(const PartKey & key, A2RPart & part, uint32_t ros2_peer_num);
  void stop_group(const rclcpp::CallbackGroup::SharedPtr & group);
  void check_and_update_service_bridges();
  void check_and_request_shutdown();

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
