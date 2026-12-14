#include <agnocast/agnocast.hpp>
#include <agnocast/agnocast_callback_isolated_executor.hpp>
#include <agnocast/agnocast_single_threaded_executor.hpp>
#include <agnocast/cie_client_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <future>
#include <system_error>
#include <thread>

namespace agnocast
{
namespace
{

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
      } else {
        executor = std::make_shared<SingleThreadedAgnocastExecutor>(
          rclcpp::ExecutorOptions{}, next_exec_timeout_ms_);
        std::static_pointer_cast<SingleThreadedAgnocastExecutor>(executor)
          ->dedicate_to_callback_group(group, node);
      }

      std::promise<void> completion;
      auto finished = completion.get_future().share();
      // The thread first: if it cannot be made, nothing is recorded and the executor, dropped here,
      // releases the group, which a later monitoring round spawns again.
      std::thread thread;
      try {
        thread = std::thread([executor, callback_group_id = std::move(callback_group_id),
                              &client_publisher, &client_publisher_mutex,
                              completion = std::move(completion)]() mutable {
          RCPPUTILS_SCOPE_EXIT(completion.set_value(););
          auto tid = static_cast<pid_t>(syscall(SYS_gettid));

          {
            std::lock_guard<std::mutex> lock{client_publisher_mutex};
            agnocast::publish_callback_group_info(client_publisher, tid, callback_group_id);
          }

          executor->spin();
        });
      } catch (const std::system_error & e) {
        // Tried again every monitoring round until threads free up, so reported at most every 10 s.
        // The state is shared by every executor in the process, so it has its own mutex.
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
  // stop_callback_group() meanwhile waits for its child instead of returning at once. Each entry is
  // taken out right after its join, so that no joined thread's id (which a new thread may reuse) is
  // left to compare.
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
         joined[i].get_future().share(), child_threads_[i].get_id(), &joined[i]});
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
        executor->cancel();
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
      child_executor->cancel();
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
    // From a child that spin() is stopping too, only cancelled, as before spin() kept its children
    // findable: spin() stops and joins them all anyway, and two such children waiting for each
    // other would never finish.
    if (called_from_a_child) {
      if (auto executor = retiring_executor.lock()) {
        executor->cancel();
      }
      return;
    }
    // spin() is stopping it, but one at a time: cancelled here too, so that a caller spin() waits
    // for does not wait on a child whose cancel was undone.
    cancel_until_finished(retiring_finished, [&retiring_executor]() {
      if (auto executor = retiring_executor.lock()) {
        executor->cancel();
      }
    });
    // Then until spin() has joined it, as for a child found above, so that its executor is gone
    // before the caller drops what the group runs. spin() joins the children in turn, so this waits
    // for the children joined before it too: their callbacks must not wait for the caller.
    retiring_joined.wait();
    return;
  }

  if (found && thread_to_join.joinable()) {
    if (thread_to_join.get_id() == std::this_thread::get_id()) {
      if (executor_to_cancel) {
        executor_to_cancel->cancel();
      }
      RCLCPP_ERROR(
        logger,
        "stop_callback_group() called from its own child thread. Detaching to avoid self-join UB.");
      thread_to_join.detach();
    } else {
      cancel_and_join(thread_to_join, finished, [&executor_to_cancel]() {
        if (executor_to_cancel) {
          executor_to_cancel->cancel();
        }
      });
    }
  }
}

}  // namespace agnocast
