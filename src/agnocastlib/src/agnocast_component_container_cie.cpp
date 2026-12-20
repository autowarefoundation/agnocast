#include "agnocast/agnocast_single_threaded_executor.hpp"
#include "agnocast/agnocast_timer_info.hpp"
#include "agnocast/cie_client_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/component_manager.hpp"

#include <glog/logging.h>
#include <sys/syscall.h>

#include <chrono>
#include <iostream>
#include <iterator>
#include <list>
#include <map>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <utility>

namespace rclcpp_components
{

class ComponentManagerCallbackIsolated : public rclcpp_components::ComponentManager
{
  struct ExecutorWrapper
  {
    explicit ExecutorWrapper(std::shared_ptr<rclcpp::Executor> executor)
    : executor_(std::move(executor))
    {
    }

    ~ExecutorWrapper() = default;

    ExecutorWrapper(const ExecutorWrapper &) = delete;
    ExecutorWrapper & operator=(const ExecutorWrapper &) = delete;
    ExecutorWrapper(ExecutorWrapper &&) = default;
    ExecutorWrapper & operator=(ExecutorWrapper &&) = default;

  private:
    friend class ComponentManagerCallbackIsolated;

    std::shared_ptr<rclcpp::Executor> executor_;
    std::thread thread_;
  };

public:
  static constexpr int DEFAULT_GET_NEXT = 50;
  static constexpr int DEFAULT_MONITOR_POLLING_INTERVAL_MS = 100;

  template <typename... Args>
  explicit ComponentManagerCallbackIsolated(Args &&... args)
  // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-array-to-pointer-decay,hicpp-no-array-decay)
  : rclcpp_components::ComponentManager(std::forward<Args>(args)...)
  {
    get_next_timeout_ms_ = this->get_parameter_or("get_next_timeout_ms", DEFAULT_GET_NEXT);
    monitor_polling_interval_ms_ =
      this->get_parameter_or("monitor_polling_interval_ms", DEFAULT_MONITOR_POLLING_INTERVAL_MS);
    client_publisher_ = agnocast::create_rclcpp_client_publisher();

    monitor_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    // NOLINTNEXTLINE(cppcoreguidelines-prefer-member-initializer)
    monitor_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(monitor_polling_interval_ms_),
      [this]() { check_for_new_callback_groups(); }, monitor_callback_group_);
  }

  ~ComponentManagerCallbackIsolated() override;

  ComponentManagerCallbackIsolated(const ComponentManagerCallbackIsolated &) = delete;
  ComponentManagerCallbackIsolated & operator=(const ComponentManagerCallbackIsolated &) = delete;
  ComponentManagerCallbackIsolated(ComponentManagerCallbackIsolated &&) = delete;
  ComponentManagerCallbackIsolated & operator=(ComponentManagerCallbackIsolated &&) = delete;

protected:
  void add_node_to_executor(uint64_t node_id) override;
  void remove_node_from_executor(uint64_t node_id) override;

private:
  void cancel_executor(ExecutorWrapper & executor_wrapper);
  static bool is_clock_callback_group(const rclcpp::CallbackGroup::SharedPtr & group);
  void start_executor_for_callback_group(
    uint64_t node_id, const rclcpp::CallbackGroup::SharedPtr & callback_group,
    const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node);
  void check_for_new_callback_groups();

  // A loaded node and the executors started for its callback groups.
  struct NodeEntry
  {
    rclcpp::node_interfaces::NodeBaseInterface::WeakPtr node;
    std::list<ExecutorWrapper> executor_wrappers;
  };

  std::mutex executor_wrappers_mutex_;
  // Guarded by executor_wrappers_mutex_. Every loaded node is registered here, even if no
  // executor is started for it at load time, so that check_for_new_callback_groups() can find
  // callback groups created later. check_for_new_callback_groups() must read this map instead of
  // node_wrappers_: node_wrappers_ is written by the load/unload services, which run in a
  // different callback group from the monitor timer.
  std::unordered_map<uint64_t, NodeEntry> node_entries_;
  rclcpp::Publisher<agnocast_cie_config_msgs::msg::CallbackGroupInfo>::SharedPtr client_publisher_;
  std::mutex client_publisher_mutex_;
  int get_next_timeout_ms_;
  int monitor_polling_interval_ms_;
  // A child thread that cannot be made is retried every monitoring round, for availability: one
  // group waits for a thread instead of the container failing. The error is reported for each
  // group at most every 10 s, with the failures of that group counted so far, so that every group
  // without a thread is named. A group's entry goes once its thread is made. Guarded by
  // executor_wrappers_mutex_.
  // Keyed by the group itself, as the bridge directions are: the group's id string can be shared
  // by groups of one node and changes as a group gains entities, and owner_less never lets a new
  // group at a dropped group's address inherit its entry. The entries of groups gone are dropped at
  // the next failure.
  struct SpawnFailures
  {
    std::chrono::steady_clock::time_point last_report;
    size_t count = 0;
  };
  static constexpr auto SPAWN_REPORT_INTERVAL = std::chrono::seconds(10);
  std::map<std::weak_ptr<rclcpp::CallbackGroup>, SpawnFailures, std::owner_less<>> spawn_failures_;
  rclcpp::CallbackGroup::SharedPtr monitor_callback_group_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;
};

ComponentManagerCallbackIsolated::~ComponentManagerCallbackIsolated()
{
  monitor_timer_->cancel();

  if (node_wrappers_.empty()) {
    return;
  }

  std::lock_guard<std::mutex> lock{executor_wrappers_mutex_};
  for (auto & p : node_entries_) {
    auto & executor_wrappers = p.second.executor_wrappers;

    for (auto & executor_wrapper : executor_wrappers) {
      cancel_executor(executor_wrapper);
    }
  }

  node_wrappers_.clear();
}

bool ComponentManagerCallbackIsolated::is_clock_callback_group(
  const rclcpp::CallbackGroup::SharedPtr & group)
{
  int sub_num = 0;
  int service_num = 0;
  int client_num = 0;
  int timer_num = 0;

  bool clock_sub_exists = false;

  auto sub_func = [&](const rclcpp::SubscriptionBase::SharedPtr & sub) {
    sub_num++;
    if (strcmp(sub->get_topic_name(), "/clock") == 0) {
      clock_sub_exists = true;
    }
  };

  auto service_func = [&](const rclcpp::ServiceBase::SharedPtr & service) {
    (void)service;
    service_num++;
  };

  auto client_func = [&](const rclcpp::ClientBase::SharedPtr & client) {
    (void)client;
    client_num++;
  };

  auto timer_func = [&](const rclcpp::TimerBase::SharedPtr & timer) {
    (void)timer;
    timer_num++;
  };

  auto waitable_func = [](const rclcpp::Waitable::SharedPtr & waitable) { (void)waitable; };

  group->collect_all_ptrs(sub_func, service_func, client_func, timer_func, waitable_func);

  return sub_num == 1 && clock_sub_exists && service_num == 0 && client_num == 0 && timer_num == 0;
}

void ComponentManagerCallbackIsolated::start_executor_for_callback_group(
  uint64_t node_id, const rclcpp::CallbackGroup::SharedPtr & callback_group,
  const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr & node)
{
  auto agnocast_topics = agnocast::get_agnocast_topics_by_group(callback_group);
  std::string group_id = agnocast::create_callback_group_id(callback_group, node, agnocast_topics);

  // A group needs an agnocast-capable executor if it owns any agnocast entity: subscription or
  // timer.
  const bool needs_agnocast_executor =
    !agnocast_topics.empty() || agnocast::group_has_agnocast_timer(callback_group);

  std::shared_ptr<rclcpp::Executor> executor;

  if (!needs_agnocast_executor) {
    auto rclcpp_executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    rclcpp_executor->add_callback_group(callback_group, node);
    executor = std::move(rclcpp_executor);
  } else {
    auto agnocast_executor = std::make_shared<agnocast::SingleThreadedAgnocastExecutor>(
      rclcpp::ExecutorOptions{}, get_next_timeout_ms_);
    agnocast_executor->dedicate_to_callback_group(callback_group, node);
    executor = std::move(agnocast_executor);
  }

  // at(), not operator[]: the monitor calls this while iterating node_entries_, so an insertion
  // here could rehash the map. The entry is always created in add_node_to_executor().
  auto & executor_wrappers = node_entries_.at(node_id).executor_wrappers;
  auto it = executor_wrappers.emplace(executor_wrappers.begin(), executor);
  auto & executor_wrapper = *it;

  // If the thread cannot be made, the wrapper is taken out again and the executor, dropped here,
  // releases the group, which a later monitoring round starts again.
  try {
    executor_wrapper.thread_ = std::thread([&executor_wrapper, group_id, this]() {
      auto tid = syscall(SYS_gettid);

      {
        std::lock_guard<std::mutex> lock{this->client_publisher_mutex_};
        agnocast::publish_callback_group_info(this->client_publisher_, tid, group_id);
      }

      executor_wrapper.executor_->spin();
    });
  } catch (const std::system_error & e) {
    for (auto stale = spawn_failures_.begin(); stale != spawn_failures_.end();) {
      stale = stale->first.expired() ? spawn_failures_.erase(stale) : std::next(stale);
    }
    const auto now = std::chrono::steady_clock::now();
    auto [entry, first] = spawn_failures_.try_emplace(callback_group);
    auto & failures = entry->second;
    ++failures.count;
    if (first || now - failures.last_report >= SPAWN_REPORT_INTERVAL) {
      failures.last_report = now;
      RCLCPP_ERROR(
        this->get_logger(),
        "Could not start a child thread for callback group %s: %s (%zu failures so far)",
        group_id.c_str(), e.what(), failures.count);
    }
    executor_wrappers.erase(it);
    return;
  }
  spawn_failures_.erase(callback_group);
}

void ComponentManagerCallbackIsolated::add_node_to_executor(uint64_t node_id)
{
  auto node = node_wrappers_[node_id].get_node_base_interface();

  std::lock_guard<std::mutex> lock{executor_wrappers_mutex_};
  node_entries_[node_id].node = node;
  node->for_each_callback_group(
    [nid = node_id, &node, this](const rclcpp::CallbackGroup::SharedPtr & callback_group) {
      if (!callback_group->automatically_add_to_executor_with_node()) {
        return;
      }

      std::atomic_bool & has_executor = callback_group->get_associated_with_executor_atomic();

      if (is_clock_callback_group(callback_group) /* workaround */ || has_executor.load()) {
        auto agnocast_topics = agnocast::get_agnocast_topics_by_group(callback_group);
        auto group_id = agnocast::create_callback_group_id(callback_group, node, agnocast_topics);
        RCLCPP_WARN(
          this->get_logger(), "A callback group (%s) has already been added to an executor. skip.",
          group_id.c_str());
        return;
      }

      start_executor_for_callback_group(nid, callback_group, node);
    });
}

void ComponentManagerCallbackIsolated::check_for_new_callback_groups()
{
  std::lock_guard<std::mutex> lock{executor_wrappers_mutex_};
  for (auto & [node_id, node_entry] : node_entries_) {
    auto node = node_entry.node.lock();
    if (!node) {
      continue;
    }

    node->for_each_callback_group(
      [nid = node_id, &node, this](const rclcpp::CallbackGroup::SharedPtr & callback_group) {
        if (!callback_group->automatically_add_to_executor_with_node()) {
          return;
        }

        // Check has_executor first: it is a single atomic load, while is_clock_callback_group()
        // walks all entities of the group. Most groups already have an executor on each tick.
        std::atomic_bool & has_executor = callback_group->get_associated_with_executor_atomic();
        if (has_executor.load()) {
          return;
        }

        if (is_clock_callback_group(callback_group) /* workaround */) {
          return;
        }

        start_executor_for_callback_group(nid, callback_group, node);
      });
  }
}

void ComponentManagerCallbackIsolated::remove_node_from_executor(uint64_t node_id)
{
  std::lock_guard<std::mutex> lock{executor_wrappers_mutex_};
  auto it = node_entries_.find(node_id);
  if (it == node_entries_.end()) {
    return;
  }

  for (ExecutorWrapper & executor_wrapper : it->second.executor_wrappers) {
    cancel_executor(executor_wrapper);
  }

  node_entries_.erase(it);
}

void ComponentManagerCallbackIsolated::cancel_executor(ExecutorWrapper & executor_wrapper)
{
  auto context = this->get_node_base_interface()->get_context();

  while (!executor_wrapper.executor_->is_spinning() && rclcpp::ok(context)) {
    rclcpp::sleep_for(std::chrono::milliseconds(1));
  }

  executor_wrapper.executor_->cancel();
  executor_wrapper.thread_.join();
}

}  // namespace rclcpp_components

int main(int argc, char * argv[])
{
  google::InitGoogleLogging(argv[0]);  // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
  google::InstallFailureSignalHandler();

  try {
    rclcpp::init(argc, argv);

    RCLCPP_WARN(
      rclcpp::get_logger("agnocast_component_container_cie"),
      "agnocastlib::agnocast_component_container_cie is deprecated. "
      "Please use agnocast_components::agnocast_component_container_cie instead.");

    rclcpp::NodeOptions options;
    options.allow_undeclared_parameters(true);
    options.automatically_declare_parameters_from_overrides(true);

    auto node = std::make_shared<rclcpp_components::ComponentManagerCallbackIsolated>(
      std::weak_ptr<rclcpp::Executor>(), "ComponentManager", options);

    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();

    executor->add_node(node);
    executor->spin();

    rclcpp::shutdown();
  } catch (const std::exception & e) {
    std::cerr << "Exception in main: " << e.what() << std::endl;
    return 1;
  } catch (...) {
    std::cerr << "Unknown exception in main" << std::endl;
    return 1;
  }
  return 0;
}
