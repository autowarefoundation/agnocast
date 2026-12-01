#include "agnocast_cie_thread_configurator/cie_thread_configurator.hpp"
#include "agnocast_cie_thread_configurator/prerun_node.hpp"
#include "rclcpp/rclcpp.hpp"

#include <filesystem>
#include <iostream>
#include <memory>

int main(int argc, char * argv[])
{
  try {
    rclcpp::init(argc, argv);

    auto node = std::make_shared<PrerunNode>();
    agnocast_cie_thread_configurator::spin_with_domain_nodes(node, node->get_domain_nodes());

    node->stop();
    node->dump_yaml_config(std::filesystem::current_path());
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
