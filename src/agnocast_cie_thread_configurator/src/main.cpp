#include "agnocast_cie_thread_configurator/announcement_sources.hpp"
#include "agnocast_cie_thread_configurator/thread_configurator_node.hpp"
#include "rclcpp/rclcpp.hpp"

#include <exception>
#include <iostream>
#include <memory>

int main(int argc, char * argv[])
{
  try {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;

    auto node = std::make_shared<ThreadConfiguratorNode>(options);
    agnocast_cie_thread_configurator::spin_with_domain_nodes(node, node->get_domain_nodes());

    node->stop();
    node->print_all_unapplied();
  } catch (const std::exception & e) {
    std::cerr << "[ERROR] " << e.what() << std::endl;
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}
