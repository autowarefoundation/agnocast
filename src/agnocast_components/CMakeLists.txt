cmake_minimum_required(VERSION 3.14)
project(agnocast_components)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(class_loader REQUIRED)
find_package(agnocastlib REQUIRED)
find_package(agnocast_cie_thread_configurator REQUIRED)
find_package(agnocast_cie_config_msgs REQUIRED)
find_package(glog REQUIRED)

add_executable(agnocast_component_container src/agnocast_component_container.cpp)
target_link_libraries(agnocast_component_container glog::glog)
target_link_libraries(agnocast_component_container
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
)

add_executable(agnocast_component_container_mt src/agnocast_component_container_mt.cpp)
target_link_libraries(agnocast_component_container_mt glog::glog)
target_link_libraries(agnocast_component_container_mt
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
)

add_executable(agnocast_component_container_cie src/agnocast_component_container_cie.cpp)
target_link_libraries(agnocast_component_container_cie glog::glog)
target_link_libraries(agnocast_component_container_cie
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_cie_thread_configurator_TARGETS}
  ${agnocast_cie_config_msgs_TARGETS}
)

install(
  TARGETS agnocast_component_container agnocast_component_container_mt agnocast_component_container_cie
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY cmake/
  DESTINATION share/${PROJECT_NAME}/cmake
)

install(
  FILES src/node_main.cpp.in src/node_main_agnocast_only.cpp.in
  DESTINATION share/${PROJECT_NAME}/src
)

ament_export_dependencies(
  rclcpp
  rclcpp_components
  class_loader
  agnocastlib
)

ament_package(
  CONFIG_EXTRAS
    "agnocast_components-extras.cmake.in"
)
