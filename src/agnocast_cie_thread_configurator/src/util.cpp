#include "agnocast_cie_thread_configurator/cie_thread_configurator.hpp"
#include "rcl/domain_id.h"
#include "rcl/error_handling.h"
#include "rclcpp/rclcpp.hpp"

#include <cstdlib>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace agnocast_cie_thread_configurator
{

size_t get_default_domain_id()
{
  // Seed with 0 so unset/empty ROS_DOMAIN_ID (rcl leaves the out-param
  // unchanged) yields the same default domain rcl ultimately uses.
  size_t domain_id = 0;
  const rcl_ret_t ret = rcl_get_default_domain_id(&domain_id);
  if (ret != RCL_RET_OK) {
    rcl_reset_error();
    const char * env_value = std::getenv("ROS_DOMAIN_ID");
    RCLCPP_WARN(
      rclcpp::get_logger("cie_thread_configurator"),
      "Invalid ROS_DOMAIN_ID '%s'; falling back to default domain ID 0",
      env_value != nullptr ? env_value : "");
    return 0;
  }
  // rcl parses ROS_DOMAIN_ID with strtoul. A leading '-' becomes ULONG_MAX /
  // RCL_DEFAULT_DOMAIN_ID with RCL_RET_OK; rclcpp then treats that sentinel as
  // the default domain (0). Normalize so callers see the same domain id.
  if (domain_id == RCL_DEFAULT_DOMAIN_ID) {
    const char * env_value = std::getenv("ROS_DOMAIN_ID");
    RCLCPP_WARN(
      rclcpp::get_logger("cie_thread_configurator"),
      "Invalid ROS_DOMAIN_ID '%s'; falling back to default domain ID 0",
      env_value != nullptr ? env_value : "");
    return 0;
  }
  return domain_id;
}

rclcpp::Node::SharedPtr create_node_for_domain(size_t domain_id)
{
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init_options;
  init_options.set_domain_id(domain_id);
  init_options.auto_initialize_logging(false);  // logging is already initialized
  context->init(0, nullptr, init_options);

  rclcpp::NodeOptions node_options;
  node_options.context(context);

  return std::make_shared<rclcpp::Node>(
    "agnocast_cie_thread_configurator_domain_" + std::to_string(domain_id), node_options);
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
