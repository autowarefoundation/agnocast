#include <agnocast/agnocast.hpp>
#include <agnocast/agnocast_callback_isolated_executor.hpp>
#include <agnocast/agnocast_epoll.hpp>
#include <agnocast/agnocast_single_threaded_executor.hpp>
#include <agnocast/agnocast_utils.hpp>
#include <agnocast/cie_client_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sys/eventfd.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <future>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <system_error>
#include <thread>

namespace agnocast
{
namespace
{

// How often the error of a callback group whose child thread cannot be made is reported.
constexpr auto SPAWN_REPORT_INTERVAL = std::chrono::seconds(10);

// The executor whose child the current thread runs, set as the child thread starts.
thread_local const void * child_thread_owner = nullptr;

// Whether the group holds a ROS 2 entity, whose work does not wake an Agnocast executor's epoll.
bool group_has_ros2_entity(const rclcpp::CallbackGroup::SharedPtr & group)
{
  bool found = false;
  group->collect_all_ptrs(
    [&found](const rclcpp::SubscriptionBase::SharedPtr &) { found = true; },
    [&found](const rclcpp::ServiceBase::SharedPtr &) { found = true; },
    [&found](const rclcpp::ClientBase::SharedPtr &) { found = true; },
    [&found](const rclcpp::TimerBase::SharedPtr &) { found = true; },
    [&found](const rclcpp::Waitable::SharedPtr &) { found = true; });
  return found;
}

// The bridge's Agnocast child for a group with no ROS 2 entity. The base class wakes every
// next_exec_timeout_ms to look for ROS 2 work, new Agnocast entities (an update request only sets a
// flag) and a stop (cancel() only clears a flag). This one waits without a timeout instead, and a
// new Agnocast entity of its group and cancel_child() write an eventfd that wakes it. A new entity
// of another group is not its work, so that request waits for its next wake. An idle bridge thread
// then costs no wakeups instead of 20 a second. Whether a group has a ROS 2 entity is decided once,
// when its child is made: the bridge adds a group to the executor only after making its entities.
class BlockingDedicatedAgnocastExecutor : public SingleThreadedAgnocastExecutor
{
  // -1 when it could not be made: then this executor must not be used.
  const int wake_fd_;

  static int make_wake_fd(EpollManager & epoll_manager)
  {
    // The wake eventfd is this executor's only event of the Shutdown type, whose WakeEventHandler
    // drains it.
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

public:
  explicit BlockingDedicatedAgnocastExecutor(const rclcpp::CallbackGroup::SharedPtr & group)
  : SingleThreadedAgnocastExecutor(rclcpp::ExecutorOptions{}, -1 /*untimed*/),
    wake_fd_(make_wake_fd(*epoll_manager_))
  {
    if (wake_fd_ == -1) {
      RCLCPP_WARN(
        logger,
        "Could not set up a wake eventfd (%s); this bridge thread falls back to a timed wait",
        strerror(errno));
      return;
    }
    epoll_update_tracker_.set_wake_fd(wake_fd_, group.get());
  }

  ~BlockingDedicatedAgnocastExecutor() override
  {
    if (wake_fd_ != -1) {
      epoll_update_tracker_.set_wake_fd(-1, nullptr);
      close(wake_fd_);
    }
  }

  BlockingDedicatedAgnocastExecutor(const BlockingDedicatedAgnocastExecutor &) = delete;
  BlockingDedicatedAgnocastExecutor & operator=(const BlockingDedicatedAgnocastExecutor &) = delete;
  BlockingDedicatedAgnocastExecutor(BlockingDedicatedAgnocastExecutor &&) = delete;
  BlockingDedicatedAgnocastExecutor & operator=(BlockingDedicatedAgnocastExecutor &&) = delete;

  bool can_wake() const { return wake_fd_ != -1; }

  // An update request writes the wake eventfd. The loop sees a stop before it would update.
  void wake() const
  {
    EpollUpdateDispatcher::get_instance().request_update(epoll_update_tracker_.id());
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

// The caller must own the thread, must not call from that thread, and must not hold a mutex
// needed by its callbacks. The worker must make finished ready when it exits.
template <typename Cancel>
void cancel_and_join(std::thread & thread, const std::shared_future<void> & finished, Cancel cancel)
{
  if (!thread.joinable()) {
    return;
  }
  // rclcpp::Executor::cancel() only stops an active spin. A cancellation before the worker
  // enters spin() is overwritten by spinning.exchange(true). Retry until the worker reports
  // completion; polling is_spinning() alone would miss a worker that has already exited.
  while (finished.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
    cancel();
    finished.wait_for(std::chrono::milliseconds(1));
  }
  thread.join();
}

// Makes room for one more element, growing the capacity as push_back() would, so that the next
// push_back() or emplace_back() does not allocate.
template <typename T>
void reserve_one_more(std::vector<T> & records)
{
  if (records.size() == records.capacity()) {
    records.reserve(std::max<size_t>(1, records.capacity() * 2));
  }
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

  std::mutex client_publisher_mutex;
  auto client_publisher = agnocast::create_rclcpp_client_publisher();

  // A child thread that cannot be made is retried every monitoring round, for availability: one
  // group waits for a thread instead of spin() ending for every group. The error is reported for
  // each group at most every 10 s, with the failures of that group counted so far, so that every
  // group without a thread is named. A group's entry goes once its thread is made.
  // spawn_child_executor runs only on this thread.
  // Keyed by the group itself, as the bridge directions are: the group's id string can be shared
  // by groups of one node and changes as a group gains entities, and owner_less never lets a new
  // group at a dropped group's address inherit its entry. The entries of groups gone are dropped at
  // the next failure.
  struct SpawnFailures
  {
    std::chrono::steady_clock::time_point last_report;
    size_t count = 0;
  };
  std::map<std::weak_ptr<rclcpp::CallbackGroup>, SpawnFailures, std::owner_less<>> spawn_failures;

  // Note: spawn_child_executor must be called while holding child_resources_mutex_.
  auto spawn_child_executor =
    [this, &client_publisher, &client_publisher_mutex, &spawn_failures](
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
      } else {
        std::shared_ptr<SingleThreadedAgnocastExecutor> agnocast_executor;
        if (agnocast::is_bridge_process && !group_has_ros2_entity(group)) {
          auto blocking = std::make_shared<BlockingDedicatedAgnocastExecutor>(group);
          // Not fatal when it cannot wake: only this child's idle wakeups come back.
          if (blocking->can_wake()) {
            agnocast_executor = std::move(blocking);
          }
        }
        if (!agnocast_executor) {
          agnocast_executor = std::make_shared<SingleThreadedAgnocastExecutor>(
            rclcpp::ExecutorOptions{}, next_exec_timeout_ms_);
        }
        agnocast_executor->dedicate_to_callback_group(group, node);
        executor = std::move(agnocast_executor);
      }

      std::promise<void> completion;
      auto finished = completion.get_future().share();
      // Room in every record first: once the thread runs, nothing below may throw, as a thread
      // dropped unjoined ends the process.
      reserve_one_more(child_callback_groups_);
      reserve_one_more(weak_child_executors_);
      reserve_one_more(child_finished_);
      reserve_one_more(child_threads_);
      // The thread next: if it cannot be made, nothing is recorded and the executor, dropped here,
      // releases the group, which a later monitoring round spawns again.
      try {
        child_threads_.emplace_back([this, executor, callback_group_id, &client_publisher,
                                     &client_publisher_mutex,
                                     completion = std::move(completion)]() mutable {
          child_thread_owner = this;
          RCPPUTILS_SCOPE_EXIT(completion.set_value(););
          auto tid = static_cast<pid_t>(syscall(SYS_gettid));

          {
            std::lock_guard<std::mutex> lock{client_publisher_mutex};
            agnocast::publish_callback_group_info(client_publisher, tid, callback_group_id);
          }

          executor->spin();
        });
      } catch (const std::system_error & e) {
        for (auto stale = spawn_failures.begin(); stale != spawn_failures.end();) {
          stale = stale->first.expired() ? spawn_failures.erase(stale) : std::next(stale);
        }
        const auto now = std::chrono::steady_clock::now();
        auto [entry, first] = spawn_failures.try_emplace(group);
        auto & failures = entry->second;
        ++failures.count;
        if (first || now - failures.last_report >= SPAWN_REPORT_INTERVAL) {
          failures.last_report = now;
          RCLCPP_ERROR(
            logger,
            "Could not start a child thread for callback group %s: %s (%zu failures so far)",
            callback_group_id.c_str(), e.what(), failures.count);
        }
        return;
      }

      child_callback_groups_.push_back(group);
      weak_child_executors_.push_back(executor);
      child_finished_.push_back(std::move(finished));
      spawn_failures.erase(group);
    };

  // The groups are collected and spawned under child_resources_mutex_, which stop_callback_group()
  // takes, so that a remove_callback_group() and then a stop_callback_group() either complete
  // before the collection or find the spawned child. Lock order: child_resources_mutex_, then
  // mutex_.
  {
    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    if (!spinning.load()) {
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

    for (auto & [group, node] : groups_and_nodes) {
      spawn_child_executor(group, node);
    }
  }  // guard child_resources_mutex_

  // Monitoring loop: periodically scan for new callback groups from nodes
  while (spinning.load() && rclcpp::ok()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(monitor_polling_interval_ms_));

    if (!spinning.load() || !rclcpp::ok()) {
      break;
    }

    // Collected and spawned under child_resources_mutex_, as above.
    std::lock_guard<std::mutex> child_guard{child_resources_mutex_};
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

    for (auto & [group, node] : new_groups) {
      if (group->get_associated_with_executor_atomic().load()) {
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
  // stop_callback_group() meanwhile waits for its child instead of returning at once. Each entry is
  // taken out right after its join.
  std::vector<std::thread> threads_to_join;
  std::vector<rclcpp::Executor::WeakPtr> executors_to_cancel;
  std::vector<std::shared_future<void>> finished;
  std::vector<std::promise<void>> joined;
  {
    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    joined.resize(child_threads_.size());
    for (size_t i = 0; i < child_threads_.size(); ++i) {
      retiring_children_.push_back(
        {child_callback_groups_[i], joined[i].get_future().share(), &joined[i]});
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
    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    const void * const owner = &joined[i];
    retiring_children_.erase(
      std::remove_if(
        retiring_children_.begin(), retiring_children_.end(),
        [owner](const RetiringChild & retiring) { return retiring.owner == owner; }),
      retiring_children_.end());
  }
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

  {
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

  // Erased first so that the monitoring loop cannot spawn the group again. Outside mutex_, which
  // comes after child_resources_mutex_ in the lock order and which the group's callbacks may need.
  stop_callback_group(group_ptr);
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

  {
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

  // Erased first and stopped outside mutex_, as in remove_callback_group(). Only the groups the
  // node scan picks up: one added by add_callback_group() stays until remove_callback_group().
  std::vector<rclcpp::CallbackGroup::SharedPtr> groups;
  node_ptr->for_each_callback_group([&groups](const rclcpp::CallbackGroup::SharedPtr & group) {
    if (group && group->automatically_add_to_executor_with_node()) {
      groups.push_back(group);
    }
  });
  for (const auto & group : groups) {
    stop_callback_group(group);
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
  std::shared_future<void> retiring_joined;
  const bool called_from_a_child = (child_thread_owner == this);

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
        if (retiring.group.lock() == group_ptr) {
          retiring_joined = retiring.joined;
          break;
        }
      }
    }
  }

  if (retiring_joined.valid()) {
    // spin() is stopping it, cancelling it until it finishes, so this only waits until spin() has
    // joined it, as for a child found above, so that its executor is gone before the caller drops
    // what the group runs. spin() joins the children in turn, so this waits for the children joined
    // before it too: their callbacks must not wait for the caller. Not from a child thread of this
    // executor, which returns as before spin() kept its children findable: a child waiting for one
    // that spin() joins later, or for one that waits for it, would never finish.
    if (!called_from_a_child) {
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
