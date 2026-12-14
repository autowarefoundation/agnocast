#include <agnocast/agnocast.hpp>
#include <agnocast/agnocast_callback_isolated_executor.hpp>
#include <agnocast/agnocast_epoll_update_dispatcher.hpp>
#include <agnocast/agnocast_single_threaded_executor.hpp>
#include <agnocast/agnocast_utils.hpp>
#include <agnocast/bridge/agnocast_bridge_utils.hpp>
#include <agnocast/cie_client_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sys/eventfd.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <future>
#include <mutex>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

namespace agnocast
{
namespace
{

// PoC: the bridge's Agnocast child for one group. The base class wakes every next_exec_timeout_ms
// to look for ROS 2 work (which does not wake its epoll), new Agnocast entities (an update request
// only sets a flag) and a stop (cancel() only clears a flag). While the group has no ROS 2 entity
// this waits without a timeout instead, and update requests and cancel_child() write an eventfd
// that wakes it. An idle part then costs no wakeups instead of 20 a second.
class BlockingDedicatedAgnocastExecutor : public SingleThreadedAgnocastExecutor
{
  const int timeout_ms_;
  // -1 when it could not be made: then this child wakes every timeout_ms_, as the base class does.
  const int wake_fd_;
  rclcpp::CallbackGroup::SharedPtr group_;

  static int make_wake_fd(EpollManager & epoll_manager)
  {
    // The wake eventfd is this executor's only event of the Shutdown type, whose handler here reads
    // it; other executors keep the default handler (review R10-12).
    epoll_manager.replace_source(std::make_unique<WakeEventHandler>());
    // Test only: AGNOCAST_BRIDGE_TEST_FAIL naming wake_fd makes every one fail, as at EMFILE.
    static const bool test_fail = [] {
      const char * env = std::getenv("AGNOCAST_BRIDGE_TEST_FAIL");
      return env != nullptr && std::strstr(env, "wake_fd") != nullptr;
    }();
    if (test_fail) {
      errno = EMFILE;
      return -1;
    }
    const int fd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (fd == -1) {
      return -1;
    }
    if (!epoll_manager.add_event(
          fd, EpollEventType::Shutdown, static_cast<EpollEventLocalID>(fd))) {
      const int saved = errno;
      close(fd);
      errno = saved;
      return -1;
    }
    return fd;
  }

  bool group_has_ros2_entity() const
  {
    bool found = false;
    group_->collect_all_ptrs(
      [&found](const rclcpp::SubscriptionBase::SharedPtr &) { found = true; },
      [&found](const rclcpp::ServiceBase::SharedPtr &) { found = true; },
      [&found](const rclcpp::ClientBase::SharedPtr &) { found = true; },
      [&found](const rclcpp::TimerBase::SharedPtr &) { found = true; },
      [&found](const rclcpp::Waitable::SharedPtr &) { found = true; });
    return found;
  }

public:
  explicit BlockingDedicatedAgnocastExecutor(int next_exec_timeout_ms)
  : SingleThreadedAgnocastExecutor(rclcpp::ExecutorOptions{}, next_exec_timeout_ms),
    timeout_ms_(next_exec_timeout_ms),
    wake_fd_(make_wake_fd(*epoll_manager_))
  {
    if (wake_fd_ == -1) {
      // Not fatal (review R4-4): only this child's idle wakeups come back.
      RCLCPP_WARN(
        logger, "Could not set up a wake eventfd (%s); this bridge thread wakes every %d ms",
        strerror(errno), timeout_ms_);
      return;
    }
    epoll_update_tracker_.set_wake_fd(wake_fd_);
  }

  ~BlockingDedicatedAgnocastExecutor() override
  {
    if (wake_fd_ != -1) {
      epoll_update_tracker_.set_wake_fd(-1);
      close(wake_fd_);
    }
  }

  BlockingDedicatedAgnocastExecutor(const BlockingDedicatedAgnocastExecutor &) = delete;
  BlockingDedicatedAgnocastExecutor & operator=(const BlockingDedicatedAgnocastExecutor &) = delete;
  BlockingDedicatedAgnocastExecutor(BlockingDedicatedAgnocastExecutor &&) = delete;
  BlockingDedicatedAgnocastExecutor & operator=(BlockingDedicatedAgnocastExecutor &&) = delete;

  void dedicate(
    const rclcpp::CallbackGroup::SharedPtr & group,
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
  {
    group_ = group;
    dedicate_to_callback_group(group, node);
  }

  void wake() const
  {
    if (wake_fd_ == -1) {
      return;
    }
    const uint64_t one = 1;
    const ssize_t ret = write(wake_fd_, &one, sizeof(one));
    (void)ret;
  }

  // The base class's loop, with the wait made untimed while the group has no ROS 2 entity. A ROS 2
  // entity added to the group while it waits is noticed at the next wake; the bridge adds a group
  // only after making its entities. The base class's mixed-group warning is not given.
  void spin() override
  {
    if (spinning.exchange(true)) {
      RCLCPP_ERROR(logger, "spin() called while already spinning");
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }

    RCPPUTILS_SCOPE_EXIT(this->cancel_requested_.store(false); this->spinning.store(false););

    if (cancel_requested_.load()) {
      return;
    }

    while (rclcpp::ok(this->context_) && spinning.load()) {
      if (epoll_update_tracker_.take_update_request()) {
        prepare_epoll();
      }

      const int timeout_ms = (wake_fd_ == -1 || group_has_ros2_entity()) ? timeout_ms_ : -1;
      agnocast::AgnocastExecutable agnocast_executable;
      if (get_next_agnocast_executable(agnocast_executable, timeout_ms)) {
        execute_agnocast_executable(agnocast_executable);
      }

      rclcpp::AnyExecutable any_executable;
      if (get_next_executable(any_executable, std::chrono::nanoseconds(0))) {
        execute_any_executable(any_executable);
      }
    }
  }
};

// rclcpp::Executor::cancel() is not virtual, so a blocking child is woken here.
// Its own cancel() also sets the flag that keeps a cancel() made before spin() from being lost.
void cancel_child(const std::shared_ptr<rclcpp::Executor> & executor)
{
  if (auto blocking = std::dynamic_pointer_cast<BlockingDedicatedAgnocastExecutor>(executor)) {
    blocking->cancel();
    blocking->wake();
    return;
  }
  executor->cancel();
}


// rclcpp::Executor::cancel() only stops an active spin. A cancellation before the worker enters
// spin() is overwritten by spinning.exchange(true). Retry until the worker reports completion;
// polling is_spinning() alone would miss a worker that has already exited. The caller must not hold
// a mutex needed by the worker's callbacks.
template <typename Cancel>
void cancel_until_finished(const std::shared_future<void> & finished, Cancel cancel)
{
  while (finished.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
    cancel();
    finished.wait_for(std::chrono::milliseconds(1));
  }
}

// The caller must own the thread, must not call from that thread, and must not hold a mutex
// needed by its callbacks. The worker must make finished ready when it exits.
template <typename Cancel>
void cancel_and_join(std::thread & thread, const std::shared_future<void> & finished, Cancel cancel)
{
  if (!thread.joinable()) {
    return;
  }
  cancel_until_finished(finished, cancel);
  thread.join();
}

// AGNOCAST_BRIDGE_TEST_NO_IDLE_BLOCK=1 gives the bridge the timed child back, for comparison.
bool bridge_blocks_when_idle()
{
  static const bool blocks = [] {
    const char * env = std::getenv("AGNOCAST_BRIDGE_TEST_NO_IDLE_BLOCK");
    return !(env && std::string(env) == "1");
  }();
  return blocks;
}

}  // namespace

CallbackIsolatedAgnocastExecutor::CallbackIsolatedAgnocastExecutor(
  const rclcpp::ExecutorOptions & options, int next_exec_timeout_ms,
  int monitor_polling_interval_ms)
: rclcpp::Executor(options),
  next_exec_timeout_ms_(next_exec_timeout_ms),
  monitor_polling_interval_ms_(monitor_polling_interval_ms)
{
}

void CallbackIsolatedAgnocastExecutor::spin()
{
  if (spinning.exchange(true)) {
    RCLCPP_ERROR(logger, "spin() called while already spinning");
    if (agnocast_fd != -1) {
      close(agnocast_fd);
    }
    exit(EXIT_FAILURE);
  }

  RCPPUTILS_SCOPE_EXIT(this->cancel_requested_.store(false); this->spinning.store(false););

  if (cancel_requested_.load()) {
    return;
  }

  std::vector<std::pair<
    rclcpp::CallbackGroup::SharedPtr, rclcpp::node_interfaces::NodeBaseInterface::SharedPtr>>
    groups_and_nodes;

  {
    std::lock_guard<std::mutex> guard{mutex_};

    for (const auto & weak_group_to_node : weak_groups_to_nodes_) {
      auto group = weak_group_to_node.first.lock();
      if (!group) {
        continue;
      }

      auto node = weak_group_to_node.second.lock();
      if (!node) {
        continue;
      }

      groups_and_nodes.emplace_back(group, node);
    }

    for (const auto & weak_node : weak_nodes_) {
      auto node = weak_node.lock();
      if (!node) {
        continue;
      }

      node->for_each_callback_group(
        [&groups_and_nodes, node](const rclcpp::CallbackGroup::SharedPtr & group) {
          if (group && group->automatically_add_to_executor_with_node()) {
            groups_and_nodes.emplace_back(group, node);
          }
        });
    }
  }  // guard mutex_

  std::mutex client_publisher_mutex;
  auto client_publisher = agnocast::create_rclcpp_client_publisher();

  // Note: spawn_child_executor must be called while holding child_resources_mutex_.
  auto spawn_child_executor =
    [this, &client_publisher, &client_publisher_mutex](
      const rclcpp::CallbackGroup::SharedPtr & group,
      const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node) {
      std::shared_ptr<rclcpp::Executor> executor;
      auto agnocast_topics = agnocast::get_agnocast_topics_by_group(group);
      auto callback_group_id = agnocast::create_callback_group_id(group, node, agnocast_topics);

      // A group needs an agnocast-capable executor if it owns any agnocast entity: subscription
      // or timer.
      const bool needs_agnocast_executor =
        !agnocast_topics.empty() || agnocast::group_has_agnocast_timer(group);

      if (!needs_agnocast_executor) {
        executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
        std::static_pointer_cast<rclcpp::executors::SingleThreadedExecutor>(executor)
          ->add_callback_group(group, node);
      } else if (agnocast::is_bridge_process && bridge_blocks_when_idle()) {
        auto blocking = std::make_shared<BlockingDedicatedAgnocastExecutor>(next_exec_timeout_ms_);
        blocking->dedicate(group, node);
        executor = std::move(blocking);
      } else {
        executor = std::make_shared<SingleThreadedAgnocastExecutor>(
          rclcpp::ExecutorOptions{}, next_exec_timeout_ms_);
        std::static_pointer_cast<SingleThreadedAgnocastExecutor>(executor)
          ->dedicate_to_callback_group(group, node);
      }

      std::promise<void> completion;
      auto finished = completion.get_future().share();
      // The thread first: if it cannot be made, nothing is recorded and the executor, dropped here,
      // releases the group, which a later round spawns again.
      std::thread thread;
      try {
        thread = std::thread([executor, callback_group_id = std::move(callback_group_id),
                              &client_publisher, &client_publisher_mutex,
                              completion = std::move(completion)]() mutable {
          RCPPUTILS_SCOPE_EXIT(completion.set_value(););
          auto tid = static_cast<pid_t>(syscall(SYS_gettid));
          if (agnocast::is_bridge_process && agnocast::bridge_profile_enabled()) {
            agnocast::bridge_profile_write(
              R"({"ev":"cie_spawn","t_ns":)" + std::to_string(agnocast::bridge_profile_now_ns()) +
              R"(,"tid":)" + std::to_string(tid) + "}");
          }

          {
            std::lock_guard<std::mutex> lock{client_publisher_mutex};
            agnocast::publish_callback_group_info(client_publisher, tid, callback_group_id);
          }

          executor->spin();
        });
      } catch (const std::system_error & e) {
        // Tried again every monitor round until threads free up, so reported at most every 10 s.
        // The state is shared by every CIE in the process, so it has its own mutex.
        static std::mutex report_mutex;
        static std::chrono::steady_clock::time_point last_report{};
        static size_t unreported = 0;
        std::lock_guard<std::mutex> report_lock{report_mutex};
        const auto now = std::chrono::steady_clock::now();
        if (now - last_report >= std::chrono::seconds(10)) {
          RCLCPP_ERROR(
            logger,
            "Could not start a child thread for a callback group: %s (%zu more since the last "
            "report)",
            e.what(), unreported);
          last_report = now;
          unreported = 0;
        } else {
          ++unreported;
        }
        return;
      }

      child_callback_groups_.push_back(group);
      weak_child_executors_.push_back(executor);
      child_finished_.push_back(std::move(finished));
      child_threads_.push_back(std::move(thread));
    };

  // A group collected above may be removed before its child is spawned: remove_callback_group()
  // and then stop_callback_group() can run in between, the latter finding no child to stop. It is
  // checked again while child_resources_mutex_ (which stop_callback_group() takes) is held, so a
  // group is spawned only if still added, and a stop that comes after the spawn finds the child.
  // Lock order: child_resources_mutex_, then mutex_.
  const auto still_added = [this](const rclcpp::CallbackGroup::SharedPtr & group) {
    std::lock_guard<std::mutex> guard{mutex_};
    if (weak_groups_to_nodes_.count(group) > 0) {
      return true;
    }
    if (!group->automatically_add_to_executor_with_node()) {
      return false;
    }
    for (const auto & weak_node : weak_nodes_) {
      auto node = weak_node.lock();
      if (node && node->callback_group_in_node(group)) {
        return true;
      }
    }
    return false;
  };

  {
    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    if (!spinning.load()) {
      return;
    }
    for (auto & [group, node] : groups_and_nodes) {
      if (!still_added(group)) {
        continue;
      }
      spawn_child_executor(group, node);
    }
  }  // guard child_resources_mutex_

  // Monitoring loop: periodically scan for new callback groups from nodes
  while (spinning.load() && rclcpp::ok()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(monitor_polling_interval_ms_));

    if (!spinning.load() || !rclcpp::ok()) {
      break;
    }

    std::vector<std::pair<
      rclcpp::CallbackGroup::SharedPtr, rclcpp::node_interfaces::NodeBaseInterface::SharedPtr>>
      new_groups;

    {
      std::lock_guard<std::mutex> guard{mutex_};

      // Manually added groups have automatically_add_to_executor_with_node()==false, so the node
      // scan below skips them; pick them up here or they never spawn.
      for (const auto & weak_group_to_node : weak_groups_to_nodes_) {
        auto group = weak_group_to_node.first.lock();
        if (!group || group->get_associated_with_executor_atomic().load()) {
          continue;
        }
        auto node = weak_group_to_node.second.lock();
        if (!node) {
          continue;
        }
        new_groups.emplace_back(group, node);
      }

      for (const auto & weak_node : weak_nodes_) {
        auto node = weak_node.lock();
        if (!node) {
          continue;
        }

        node->for_each_callback_group(
          [&new_groups, &node](const rclcpp::CallbackGroup::SharedPtr & group) {
            if (
              group && group->automatically_add_to_executor_with_node() &&
              !group->get_associated_with_executor_atomic().load()) {
              new_groups.emplace_back(group, node);
            }
          });
      }
    }

    if (new_groups.empty()) {
      continue;
    }

    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    if (!spinning.load() || !rclcpp::ok()) {
      break;
    }
    for (auto & [group, node] : new_groups) {
      if (group->get_associated_with_executor_atomic().load() || !still_added(group)) {
        continue;
      }
      spawn_child_executor(group, node);
    }
  }

  // Join all child threads after monitoring loop exits.
  // Move child resources out under the lock, then cancel and join OUTSIDE the lock.
  // A child thread's callback may call cancel() which acquires child_resources_mutex_,
  // so holding it during thread.join() would deadlock.
  // The children are kept findable in retiring_children_ until joined, so that a
  // stop_callback_group() meanwhile waits for its child instead of returning at once.
  std::vector<std::thread> threads_to_join;
  std::vector<rclcpp::Executor::WeakPtr> executors_to_cancel;
  std::vector<std::shared_future<void>> finished;
  std::vector<std::promise<void>> joined;
  {
    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    joined.resize(child_threads_.size());
    for (size_t i = 0; i < child_threads_.size(); ++i) {
      retiring_children_.push_back(
        {child_callback_groups_[i], weak_child_executors_[i], child_finished_[i],
         joined[i].get_future().share(), child_threads_[i].get_id()});
    }
    threads_to_join = std::move(child_threads_);
    executors_to_cancel = std::move(weak_child_executors_);
    finished = std::move(child_finished_);
    child_threads_.clear();
    weak_child_executors_.clear();
    child_finished_.clear();
    child_callback_groups_.clear();
  }

  // A callback may wait for another child to stop. Retry cancellation for every unfinished
  // child while joining any one of them, including children that have not entered spin yet.
  auto cancel_children = [&executors_to_cancel, &finished]() {
    for (size_t i = 0; i < executors_to_cancel.size(); ++i) {
      if (finished[i].wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        continue;
      }
      if (auto executor = executors_to_cancel[i].lock()) {
        cancel_child(executor);
      }
    }
  };
  for (size_t i = 0; i < threads_to_join.size(); ++i) {
    cancel_and_join(threads_to_join[i], finished[i], cancel_children);
    joined[i].set_value();
  }
  std::lock_guard<std::mutex> guard{child_resources_mutex_};
  retiring_children_.clear();
}

void CallbackIsolatedAgnocastExecutor::add_callback_group(
  CallbackGroupArg group_ptr, NodeBaseArg node_ptr, bool notify)
{
  (void)notify;

  std::weak_ptr<rclcpp::CallbackGroup> weak_group_ptr = group_ptr;
  std::weak_ptr<rclcpp::node_interfaces::NodeBaseInterface> weak_node_ptr = node_ptr;

  std::lock_guard<std::mutex> guard{mutex_};

  // A group with automatically_add_to_executor_with_node()==false is never picked up by add_node()
  // (the node scans filter on that flag), so manually adding it is the only way to attach it, even
  // when its owning node is already in weak_nodes_. Only reject a manually added group that its
  // node would also add automatically, which would be a genuine double-add.
  if (group_ptr->automatically_add_to_executor_with_node()) {
    for (const auto & weak_node : weak_nodes_) {
      auto n = weak_node.lock();

      if (!n) {
        continue;
      }

      if (n->callback_group_in_node(group_ptr)) {
        RCLCPP_ERROR(
          logger, "Callback group already exists in node: %s", n->get_fully_qualified_name());
        if (agnocast_fd != -1) {
          close(agnocast_fd);
        }
        exit(EXIT_FAILURE);
      }
    }
  }

  auto insert_info = weak_groups_to_nodes_.insert(std::make_pair(weak_group_ptr, weak_node_ptr));

  if (!insert_info.second) {
    RCLCPP_ERROR(logger, "Callback group already exists in the executor");
    if (agnocast_fd != -1) {
      close(agnocast_fd);
    }
    exit(EXIT_FAILURE);
  }
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
CallbackIsolatedAgnocastExecutor::get_all_callback_groups()
{
  std::lock_guard<std::mutex> guard{mutex_};
  std::vector<rclcpp::CallbackGroup::WeakPtr> groups;

  auto manually_added_groups = get_manually_added_callback_groups_internal();
  auto automatically_added_groups = get_automatically_added_callback_groups_from_nodes_internal();

  groups.reserve(manually_added_groups.size() + automatically_added_groups.size());
  groups.insert(groups.end(), manually_added_groups.begin(), manually_added_groups.end());
  groups.insert(groups.end(), automatically_added_groups.begin(), automatically_added_groups.end());

  return groups;
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
CallbackIsolatedAgnocastExecutor::get_manually_added_callback_groups()
{
  std::lock_guard<std::mutex> guard{mutex_};
  return get_manually_added_callback_groups_internal();
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
CallbackIsolatedAgnocastExecutor::get_manually_added_callback_groups_internal() const
{
  std::vector<rclcpp::CallbackGroup::WeakPtr> groups;

  for (const auto & weak_group_to_node : weak_groups_to_nodes_) {
    auto group = weak_group_to_node.first.lock();
    if (group) {
      groups.push_back(group);
    }
  }

  return groups;
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
CallbackIsolatedAgnocastExecutor::get_automatically_added_callback_groups_from_nodes()
{
  std::lock_guard<std::mutex> guard{mutex_};
  return get_automatically_added_callback_groups_from_nodes_internal();
}

std::vector<rclcpp::CallbackGroup::WeakPtr>
CallbackIsolatedAgnocastExecutor::get_automatically_added_callback_groups_from_nodes_internal()
  const
{
  std::vector<rclcpp::CallbackGroup::WeakPtr> groups;

  for (const auto & weak_node : weak_nodes_) {
    auto node = weak_node.lock();

    if (!node) {
      continue;
    }

    node->for_each_callback_group([&groups](const rclcpp::CallbackGroup::SharedPtr & group) {
      if (group && group->automatically_add_to_executor_with_node()) {
        groups.push_back(group);
      }
    });
  }

  return groups;
}

void CallbackIsolatedAgnocastExecutor::remove_callback_group(
  CallbackGroupArg group_ptr, bool notify)
{
  (void)notify;

  std::lock_guard<std::mutex> guard{mutex_};

  auto it = weak_groups_to_nodes_.find(group_ptr);

  if (it != weak_groups_to_nodes_.end()) {
    weak_groups_to_nodes_.erase(it);
  } else {
    RCLCPP_ERROR(logger, "Callback group not found in the executor");
    if (agnocast_fd != -1) {
      close(agnocast_fd);
    }
    exit(EXIT_FAILURE);
  }
}

void CallbackIsolatedAgnocastExecutor::add_node(NodeBaseArg node_ptr, bool notify)
{
  (void)notify;

  std::lock_guard<std::mutex> guard{mutex_};

  // Only auto_add==true groups are a real double-add here; auto_add==false groups are never picked
  // up by the node scan, so their owning node being added later is fine. Mirrors
  // add_callback_group().
  for (const auto & weak_group_to_node : weak_groups_to_nodes_) {
    auto group = weak_group_to_node.first.lock();

    if (!group || !group->automatically_add_to_executor_with_node()) {
      continue;
    }

    if (node_ptr->callback_group_in_node(group)) {
      RCLCPP_ERROR(
        logger, "One of the callback groups in node %s already exists in the executor.",
        node_ptr->get_fully_qualified_name());
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }
  }

  std::weak_ptr<rclcpp::node_interfaces::NodeBaseInterface> weak_node_ptr = node_ptr;

  auto insert_info = weak_nodes_.insert(weak_node_ptr);
  if (!insert_info.second) {
    RCLCPP_ERROR(
      logger, "Node already exists in the executor: %s", node_ptr->get_fully_qualified_name());
    if (agnocast_fd != -1) {
      close(agnocast_fd);
    }
    exit(EXIT_FAILURE);
  }
}

void CallbackIsolatedAgnocastExecutor::add_node(NodeArg node_ptr, bool notify)
{
  (void)notify;
  add_node(node_ptr->get_node_base_interface(), notify);
}

void CallbackIsolatedAgnocastExecutor::remove_node(NodeBaseArg node_ptr, bool notify)
{
  (void)notify;

  std::weak_ptr<rclcpp::node_interfaces::NodeBaseInterface> weak_node_ptr = node_ptr;
  std::lock_guard<std::mutex> guard{mutex_};

  auto it = weak_nodes_.find(weak_node_ptr);

  if (it != weak_nodes_.end()) {
    weak_nodes_.erase(it);
  } else {
    RCLCPP_ERROR(
      logger, "Node not found in the executor: %s", node_ptr->get_fully_qualified_name());
    if (agnocast_fd != -1) {
      close(agnocast_fd);
    }
    exit(EXIT_FAILURE);
  }
}

void CallbackIsolatedAgnocastExecutor::remove_node(NodeArg node_ptr, bool notify)
{
  remove_node(node_ptr->get_node_base_interface(), notify);
}

void CallbackIsolatedAgnocastExecutor::cancel()
{
  // Set the flag before clearing `spinning`. A spin() that misses the flag then sees `spinning`
  // cleared.
  cancel_requested_.store(true);
  spinning.store(false);
  std::lock_guard<std::mutex> guard{child_resources_mutex_};
  for (auto & weak_child_executor : weak_child_executors_) {
    if (auto child_executor = weak_child_executor.lock()) {
      cancel_child(child_executor);
    }
  }
}

void CallbackIsolatedAgnocastExecutor::stop_callback_group(
  const rclcpp::CallbackGroup::SharedPtr & group_ptr)
{
  if (!group_ptr) {
    return;
  }

  std::thread thread_to_join;
  rclcpp::Executor::SharedPtr executor_to_cancel;
  std::shared_future<void> finished;
  bool found = false;
  rclcpp::Executor::WeakPtr retiring_executor;
  std::shared_future<void> retiring_finished;
  std::shared_future<void> retiring_joined;
  bool called_from_a_child = false;

  {
    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    if (
      child_callback_groups_.size() != weak_child_executors_.size() ||
      child_callback_groups_.size() != child_threads_.size() ||
      child_callback_groups_.size() != child_finished_.size()) {
      RCLCPP_ERROR(
        logger, "Child executor vectors are misaligned. Skipping stop_callback_group().");
      return;
    }
    for (size_t i = 0; i < child_callback_groups_.size(); ++i) {
      auto grp = child_callback_groups_[i].lock();
      if (grp && grp == group_ptr) {
        executor_to_cancel = weak_child_executors_[i].lock();
        thread_to_join = std::move(child_threads_[i]);
        finished = std::move(child_finished_[i]);
        auto idx = static_cast<std::ptrdiff_t>(i);
        child_callback_groups_.erase(child_callback_groups_.begin() + idx);
        weak_child_executors_.erase(weak_child_executors_.begin() + idx);
        child_threads_.erase(child_threads_.begin() + idx);
        child_finished_.erase(child_finished_.begin() + idx);
        found = true;
        break;
      }
    }
    if (!found) {
      for (const auto & retiring : retiring_children_) {
        called_from_a_child |= (retiring.thread_id == std::this_thread::get_id());
      }
      for (const auto & retiring : retiring_children_) {
        if (
          retiring.group.lock() == group_ptr && retiring.thread_id != std::this_thread::get_id()) {
          retiring_executor = retiring.executor;
          retiring_finished = retiring.finished;
          retiring_joined = retiring.joined;
          break;
        }
      }
    }
  }

  if (retiring_finished.valid()) {
    // spin() is stopping it, but one at a time: cancelled here too, so that a caller spin() waits
    // for does not wait on a child whose cancel was undone.
    cancel_until_finished(retiring_finished, [&retiring_executor]() {
      if (auto executor = retiring_executor.lock()) {
        cancel_child(executor);
      }
    });
    // Then until spin() has joined it, so that its executor is gone before the caller drops what
    // the group runs. Not from a child thread: spin() joins the children in turn, so a child
    // waiting for a later one's join would never be joined itself. Only in the bridge, whose worker
    // holds no lock here: an application thread holding one that an earlier child waits for would
    // never see its child joined either.
    if (!called_from_a_child && agnocast::is_bridge_process) {
      retiring_joined.wait();
    }
    return;
  }

  if (found && thread_to_join.joinable()) {
    if (thread_to_join.get_id() == std::this_thread::get_id()) {
      if (executor_to_cancel) {
        cancel_child(executor_to_cancel);
      }
      RCLCPP_ERROR(
        logger,
        "stop_callback_group() called from its own child thread. Detaching to avoid self-join UB.");
      thread_to_join.detach();
    } else {
      cancel_and_join(thread_to_join, finished, [&executor_to_cancel]() {
        if (executor_to_cancel) {
          cancel_child(executor_to_cancel);
        }
      });
    }
  }
}

}  // namespace agnocast
