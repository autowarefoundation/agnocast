#include "agnocast/node/agnocast_only_callback_isolated_executor.hpp"

#include "agnocast/agnocast.hpp"
#include "agnocast/cie_client_utils.hpp"
#include "agnocast/node/agnocast_node.hpp"
#include "agnocast/node/agnocast_only_single_threaded_executor.hpp"
#include "agnocast/node/node_interfaces/node_base.hpp"

#include <sys/syscall.h>
#include <unistd.h>

#include <chrono>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <system_error>

namespace agnocast
{

constexpr int CV_TIMEOUT_MS = 100;
// How often the error of a callback group whose child thread cannot be made is reported.
constexpr auto SPAWN_REPORT_INTERVAL = std::chrono::seconds(10);

AgnocastOnlyCallbackIsolatedExecutor::AgnocastOnlyCallbackIsolatedExecutor(int next_exec_timeout_ms)
: next_exec_timeout_ms_(next_exec_timeout_ms)
{
}

AgnocastOnlyCallbackIsolatedExecutor::~AgnocastOnlyCallbackIsolatedExecutor()
{
  std::lock_guard<std::mutex> guard{mutex_};
  for (auto & weak_node : registered_agnocast_nodes_) {
    if (auto node = weak_node.lock()) {
      node->set_on_callback_group_created({});
    }
  }
}

void AgnocastOnlyCallbackIsolatedExecutor::spin()
{
  if (spinning_.exchange(true)) {
    RCLCPP_ERROR(logger, "spin() called while already spinning");
    close(agnocast_fd);
    exit(EXIT_FAILURE);
  }

  // cancel_requested_ stays set, so this executor is one-shot. Each spin() creates new child
  // executors, and they skip the entities whose need_epoll_update an earlier child cleared.
  RCPPUTILS_SCOPE_EXIT(this->spinning_.store(false););

  if (cancel_requested_.load()) {
    return;
  }

  std::vector<std::pair<
    rclcpp::CallbackGroup::SharedPtr, rclcpp::node_interfaces::NodeBaseInterface::SharedPtr>>
    groups_and_nodes;

  {
    std::lock_guard<std::mutex> guard{mutex_};

    // Traverse manually-added callback groups
    for (const auto & weak_group_to_node : weak_groups_associated_with_executor_to_nodes_) {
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

    // Traverse auto-added callback groups from nodes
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
  auto client_publisher = agnocast::create_agnocast_client_publisher();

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
      auto agnocast_topics = agnocast::get_agnocast_topics_by_group(group);
      auto callback_group_id = agnocast::create_callback_group_id(group, node, agnocast_topics);

      auto agnocast_executor =
        std::make_shared<AgnocastOnlySingleThreadedExecutor>(next_exec_timeout_ms_);
      agnocast_executor->add_callback_group(group, node);

      weak_child_executors_.push_back(agnocast_executor);

      // The thread last, so that nothing allocates once it runs. If it cannot be made,
      // child_threads_ is left as it was, the record above is taken out again, and the executor,
      // dropped here, releases the group, which a later monitoring round spawns again.
      try {
        child_threads_.emplace_back([executor = std::move(agnocast_executor), callback_group_id,
                                     &client_publisher, &client_publisher_mutex]() {
          auto tid = static_cast<pid_t>(syscall(SYS_gettid));

          {
            std::lock_guard<std::mutex> lock{client_publisher_mutex};
            agnocast::publish_callback_group_info(client_publisher, tid, callback_group_id);
          }

          executor->spin();
        });
      } catch (const std::system_error & e) {
        weak_child_executors_.pop_back();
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
      spawn_failures.erase(group);
    };

  {
    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    if (!spinning_.load() || cancel_requested_.load()) {
      return;
    }
    for (auto & [group, node] : groups_and_nodes) {
      spawn_child_executor(group, node);
    }
  }  // guard child_resources_mutex_

  // Monitoring loop: wait for notification when new callback groups are created
  while (agnocast::ok() && spinning_.load() && !cancel_requested_.load()) {
    {
      std::unique_lock<std::mutex> lock(callback_group_created_cv_mutex_);
      callback_group_created_cv_.wait_for(lock, std::chrono::milliseconds(CV_TIMEOUT_MS), [this] {
        return callback_group_created_ || !spinning_.load() || cancel_requested_.load() ||
               !agnocast::ok();
      });
      callback_group_created_ = false;
    }

    if (!spinning_.load() || cancel_requested_.load() || !agnocast::ok()) {
      break;
    }

    std::vector<std::pair<
      rclcpp::CallbackGroup::SharedPtr, rclcpp::node_interfaces::NodeBaseInterface::SharedPtr>>
      new_groups;

    {
      std::lock_guard<std::mutex> guard{mutex_};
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
    if (!spinning_.load() || cancel_requested_.load() || !agnocast::ok()) {
      break;
    }
    for (auto & [group, node] : new_groups) {
      if (group->get_associated_with_executor_atomic().load()) {
        continue;
      }
      spawn_child_executor(group, node);
    }
  }

  // Join all child threads after monitoring loop exits.
  // Cancel child executors and move threads out under the lock, then join OUTSIDE the lock.
  // A child thread's callback may call cancel() which acquires child_resources_mutex_,
  // so holding it during thread.join() would deadlock.
  std::vector<std::thread> threads_to_join;
  {
    std::lock_guard<std::mutex> guard{child_resources_mutex_};
    for (auto & weak_child_executor : weak_child_executors_) {
      if (auto child_executor = weak_child_executor.lock()) {
        child_executor->cancel();
      }
    }
    threads_to_join = std::move(child_threads_);
    child_threads_.clear();
    weak_child_executors_.clear();
  }
  for (auto & thread : threads_to_join) {
    if (thread.joinable()) {
      thread.join();
    }
  }
}

void AgnocastOnlyCallbackIsolatedExecutor::cancel()
{
  cancel_requested_.store(true);
  {
    std::lock_guard<std::mutex> lock(callback_group_created_cv_mutex_);
    spinning_.store(false);
  }
  callback_group_created_cv_.notify_one();
  std::lock_guard<std::mutex> guard{child_resources_mutex_};
  for (auto & weak_child_executor : weak_child_executors_) {
    if (auto child_executor = weak_child_executor.lock()) {
      child_executor->cancel();
    }
  }
}

void AgnocastOnlyCallbackIsolatedExecutor::add_node(
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node_ptr, bool notify)
{
  (void)notify;

  std::lock_guard<std::mutex> guard{mutex_};

  // Confirm that any callback group in weak_groups_associated_with_executor_to_nodes_ does not
  // refer to any of the callback groups held by node_ptr.
  for (const auto & weak_group_to_node : weak_groups_associated_with_executor_to_nodes_) {
    auto group = weak_group_to_node.first.lock();

    if (!group) {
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

  for (const auto & weak_node : weak_nodes_) {
    if (weak_node.lock() == node_ptr) {
      RCLCPP_ERROR(
        logger, "Node already exists in the executor: %s", node_ptr->get_fully_qualified_name());
      close(agnocast_fd);
      exit(EXIT_FAILURE);
    }
  }

  weak_nodes_.push_back(node_ptr);

  auto agnocast_node_base =
    std::dynamic_pointer_cast<agnocast::node_interfaces::NodeBase>(node_ptr);
  if (agnocast_node_base) {
    agnocast_node_base->set_on_callback_group_created([this]() {
      {
        std::lock_guard<std::mutex> lock(callback_group_created_cv_mutex_);
        callback_group_created_ = true;
      }
      callback_group_created_cv_.notify_one();
    });
    registered_agnocast_nodes_.push_back(agnocast_node_base);
  }
}

void AgnocastOnlyCallbackIsolatedExecutor::add_node(
  const agnocast::Node::SharedPtr & node_ptr, bool notify)
{
  add_node(node_ptr->get_node_base_interface(), notify);
}

}  // namespace agnocast
