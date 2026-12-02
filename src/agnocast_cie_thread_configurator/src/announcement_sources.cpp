#include "agnocast_cie_thread_configurator/announcement_sources.hpp"

#include "agnocast_cie_thread_configurator/cie_thread_configurator.hpp"

#include <cstddef>
#include <exception>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include <utility>
#include <vector>

namespace agnocast_cie_thread_configurator
{

AnnouncementSources::AnnouncementSources(
  rclcpp::Node & node, size_t default_domain_id, const std::set<size_t> & domain_ids,
  CallbackGroupCallback on_callback_group, NonRosThreadInfoListener::Callback on_non_ros_thread)
: non_ros_thread_listener_(std::move(on_non_ros_thread), node.get_logger())
{
  // Must stay compatible with the client publishers in agnocastlib
  // (cie_client_utils.cpp). reliable + transient_local so announcements made
  // before the daemon starts are still delivered.
  const auto qos = rclcpp::QoS(rclcpp::KeepAll()).reliable().transient_local();
  const auto subscribe = [&](rclcpp::Node & target, size_t domain_id) {
    return target.create_subscription<CallbackGroupInfo>(
      k_callback_group_info_topic, qos,
      [on_callback_group, domain_id](CallbackGroupInfo::SharedPtr msg) {
        on_callback_group(domain_id, std::move(msg));
      });
  };

  subscriptions_.push_back(subscribe(node, default_domain_id));

  for (const size_t domain_id : domain_ids) {
    if (domain_id == default_domain_id) {
      continue;
    }
    domain_nodes_.push_back(create_node_for_domain(domain_id));
    subscriptions_.push_back(subscribe(*domain_nodes_.back(), domain_id));
    RCLCPP_INFO(node.get_logger(), "Created subscription for domain ID: %zu", domain_id);
  }
}

void spin_with_domain_nodes(
  const rclcpp::Node::SharedPtr & main_node,
  const std::vector<rclcpp::Node::SharedPtr> & domain_nodes)
{
  const auto make_executor = [](const rclcpp::Node::SharedPtr & node) {
    rclcpp::ExecutorOptions options;
    options.context = node->get_node_base_interface()->get_context();
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(options);
    executor->add_node(node);
    return executor;
  };

  // On every exit path, including an exception on this thread, the domain threads must stop
  // before their std::thread objects are destroyed. Shutting down a context ends spin() on it.
  // contexts holds the main context too. If the rclcpp signal handler is shutting it down,
  // shutdown() waits for that call to finish (Context::shutdown() holds init_mutex_), and that
  // call ends with rcl_logging_fini(). rcl_logging_fini() destroys the rosout publisher of every
  // node and so edits the type cache of each node, which has no lock. The caller destroys the
  // nodes after this function returns, so the two must not overlap.
  struct DomainThreads
  {
    std::vector<rclcpp::Context::SharedPtr> contexts;
    std::vector<std::thread> threads;

    ~DomainThreads()
    {
      for (const auto & context : contexts) {
        context->shutdown("spin_with_domain_nodes() returns");
      }
      for (auto & thread : threads) {
        thread.join();
      }
    }
  };

  const auto main_context = main_node->get_node_base_interface()->get_context();
  const auto main_executor = make_executor(main_node);
  std::exception_ptr domain_error;
  std::mutex domain_error_mutex;
  {
    DomainThreads domain_threads;
    domain_threads.contexts.push_back(main_context);
    for (const auto & domain_node : domain_nodes) {
      const auto executor = make_executor(domain_node);
      domain_threads.contexts.push_back(domain_node->get_node_base_interface()->get_context());
      domain_threads.threads.emplace_back(
        [executor, main_context, &domain_error, &domain_error_mutex]() {
          try {
            executor->spin();
          } catch (...) {
            {
              std::lock_guard<std::mutex> lock(domain_error_mutex);
              if (!domain_error) {
                domain_error = std::current_exception();
              }
            }
            // Ends spin() of the main executor, so that the error reaches the caller.
            main_context->shutdown("exception in a domain thread");
          }
        });
    }
    main_executor->spin();
  }
  if (domain_error) {
    std::rethrow_exception(domain_error);
  }
}

}  // namespace agnocast_cie_thread_configurator
