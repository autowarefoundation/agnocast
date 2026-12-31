#pragma once
#include "agnocast/agnocast_executor.hpp"
#include "agnocast/agnocast_public_api.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"

#include <atomic>
#include <future>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace agnocast
{

/** @brief Callback-isolated executor for Stage 1. Assigns a dedicated thread to each callback
 * group, ensuring that callbacks in different groups never run concurrently on the same thread.
 * Handles both ROS 2 and Agnocast callbacks. */
AGNOCAST_PUBLIC
class CallbackIsolatedAgnocastExecutor : public rclcpp::Executor
{
  RCLCPP_DISABLE_COPY(CallbackIsolatedAgnocastExecutor)

public:
  // rclcpp 31 takes the shared pointers of the Executor API by const reference.
#if RCLCPP_VERSION_MAJOR >= 31
  using CallbackGroupArg = const rclcpp::CallbackGroup::SharedPtr &;
  using NodeBaseArg = const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr &;
  using NodeArg = const rclcpp::Node::SharedPtr &;
#else
  using CallbackGroupArg = rclcpp::CallbackGroup::SharedPtr;
  using NodeBaseArg = rclcpp::node_interfaces::NodeBaseInterface::SharedPtr;
  using NodeArg = rclcpp::Node::SharedPtr;
#endif

private:
  const int next_exec_timeout_ms_;
  const int monitor_polling_interval_ms_;

  // cancel() sets this flag, so a cancel() that comes before spin() is not lost when spin() sets
  // `spinning`. spin() clears the flag before `spinning` when it returns, so a cancel() after that
  // point stops the next spin().
  std::atomic_bool cancel_requested_{false};

  // Nodes associated with this AgnocastCallbackIsolatedExecutor, appended by add_node() and removed
  // by remove_node()
  std::set<
    rclcpp::node_interfaces::NodeBaseInterface::WeakPtr,
    std::owner_less<rclcpp::node_interfaces::NodeBaseInterface::WeakPtr>>
    weak_nodes_ RCPPUTILS_TSA_GUARDED_BY(mutex_);

  // CallbackGroups (and their belonging nodes) associated with this
  // AgnocastCallbackIsolatedExecutor, appended by add_callback_group() and removed by
  // remove_callback_group()
  std::map<
    rclcpp::CallbackGroup::WeakPtr, rclcpp::node_interfaces::NodeBaseInterface::WeakPtr,
    std::owner_less<rclcpp::CallbackGroup::WeakPtr>>
    weak_groups_to_nodes_ RCPPUTILS_TSA_GUARDED_BY(mutex_);

  // Mutex to protect the aligned child resource vectors below and retiring_children_.
  mutable std::mutex child_resources_mutex_;

  // Callback groups corresponding to each child executor, used by stop_callback_group()
  std::vector<rclcpp::CallbackGroup::WeakPtr> child_callback_groups_
    RCPPUTILS_TSA_GUARDED_BY(child_resources_mutex_);

  // Child executors created during spin()
  std::vector<rclcpp::Executor::WeakPtr> weak_child_executors_
    RCPPUTILS_TSA_GUARDED_BY(child_resources_mutex_);

  // Child threads created during spin()
  std::vector<std::thread> child_threads_ RCPPUTILS_TSA_GUARDED_BY(child_resources_mutex_);

  // Completion is independent of is_spinning(): a child may not have started or may have
  // already finished when shutdown requests cancellation.
  std::vector<std::shared_future<void>> child_finished_
    RCPPUTILS_TSA_GUARDED_BY(child_resources_mutex_);

  // The children spin() stops on its way out, which a stop_callback_group() meanwhile waits for.
  // Each is taken out as soon as spin() has joined it.
  struct RetiringChild
  {
    rclcpp::CallbackGroup::WeakPtr group;
    // Ready once spin() has joined the thread, so that the executor is gone too.
    std::shared_future<void> joined;
    // Identifies the entry to the spin() that added it, which may not be the only spin() still
    // stopping children: cancel() lets the executor be spun again before the first spin() returns.
    const void * owner;
  };
  std::vector<RetiringChild> retiring_children_ RCPPUTILS_TSA_GUARDED_BY(child_resources_mutex_);

  std::vector<rclcpp::CallbackGroup::WeakPtr> get_manually_added_callback_groups_internal() const
    RCPPUTILS_TSA_REQUIRES(mutex_);

  std::vector<rclcpp::CallbackGroup::WeakPtr>
  get_automatically_added_callback_groups_from_nodes_internal() const
    RCPPUTILS_TSA_REQUIRES(mutex_);

public:
  /// Construct the executor.
  /// @param options Executor options.
  /// @param next_exec_timeout_ms Timeout in ms for waiting on the next executable.
  /// @param monitor_polling_interval_ms Polling interval in ms for monitoring new callback groups.
  AGNOCAST_PUBLIC
  explicit CallbackIsolatedAgnocastExecutor(
    const rclcpp::ExecutorOptions & options = rclcpp::ExecutorOptions(),
    int next_exec_timeout_ms = 50, int monitor_polling_interval_ms = 100);

  /// Block the calling thread and process callbacks in a loop until rclcpp::shutdown() is called or
  /// the executor is cancelled. A callback group whose child thread cannot be made (the thread
  /// limit is reached, for instance) is tried again every monitoring round until one can, rather
  /// than ending spin() for every group, for availability; the error is logged for each group at
  /// most every 10 s.
  AGNOCAST_PUBLIC
  void spin() override;

  /// Request the executor to stop spinning. Causes the current or next spin() call to return.
  /// On Humble, rclcpp::Executor::cancel() is not virtual, so a call through an rclcpp::Executor
  /// pointer only stops a spin() that is already running.
  AGNOCAST_PUBLIC
  void cancel();

  /// Stop the child executor running the given callback group, join its thread, and remove it.
  /// If spin() is already stopping that child on its way out, wait until spin() has joined it.
  /// If group_ptr is nullptr or not found, this is a no-op.
  void stop_callback_group(const rclcpp::CallbackGroup::SharedPtr & group_ptr);

  /// Add a callback group to this executor.
  /// @param group_ptr Callback group to add.
  /// @param node_ptr Node the group belongs to.
  /// @param notify If true, wake the executor so it picks up the change immediately.
  AGNOCAST_PUBLIC
  void add_callback_group(
    CallbackGroupArg group_ptr, NodeBaseArg node_ptr, bool notify = true) override;

  /// Return all callback groups known to this executor.
  /// @return Vector of weak pointers to callback groups.
  AGNOCAST_PUBLIC
  std::vector<rclcpp::CallbackGroup::WeakPtr> get_all_callback_groups() override;

  /// Return callback groups that were manually added.
  /// @return Vector of weak pointers to callback groups.
  AGNOCAST_PUBLIC
  std::vector<rclcpp::CallbackGroup::WeakPtr> get_manually_added_callback_groups() override;

  /// Return callback groups automatically discovered from added nodes.
  /// @return Vector of weak pointers to callback groups.
  AGNOCAST_PUBLIC
  std::vector<rclcpp::CallbackGroup::WeakPtr> get_automatically_added_callback_groups_from_nodes()
    override;

  /// Remove a callback group from this executor. If spin() is running, also stop the group's child
  /// executor and wait for its running callback to finish, so that none of the group's callbacks
  /// runs once this returns. The caller must not hold a lock that the callback needs. Called from
  /// the group's own callback, this returns without waiting.
  /// @param group_ptr Callback group to remove.
  /// @param notify If true, wake the executor so it picks up the change immediately.
  AGNOCAST_PUBLIC
  void remove_callback_group(CallbackGroupArg group_ptr, bool notify = true) override;

  /// Add a node to this executor.
  /// @param node_ptr Node to add.
  /// @param notify If true, wake the executor so it picks up the change immediately.
  AGNOCAST_PUBLIC
  void add_node(NodeBaseArg node_ptr, bool notify = true) override;

  /// Add a node to this executor.
  /// @param node_ptr Node to add.
  /// @param notify If true, wake the executor so it picks up the change immediately.
  AGNOCAST_PUBLIC
  void add_node(NodeArg node_ptr, bool notify = true) override;

  /// Remove a node from this executor. If spin() is running, also stop the child executors of the
  /// callback groups that were added with the node, under the same conditions as
  /// remove_callback_group(). Groups added by add_callback_group() are kept.
  /// @param node_ptr Node to remove.
  /// @param notify If true, wake the executor so it picks up the change immediately.
  AGNOCAST_PUBLIC
  void remove_node(NodeBaseArg node_ptr, bool notify = true) override;

  /// Remove a node from this executor. If spin() is running, also stop the child executors of the
  /// callback groups that were added with the node, under the same conditions as
  /// remove_callback_group(). Groups added by add_callback_group() are kept.
  /// @param node_ptr Node to remove.
  /// @param notify If true, wake the executor so it picks up the change immediately.
  AGNOCAST_PUBLIC
  void remove_node(NodeArg node_ptr, bool notify = true) override;
};

}  // namespace agnocast
