cmake_minimum_required(VERSION 3.14)
project(agnocast_e2e_test)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(agnocastlib REQUIRED)
find_package(agnocast_sample_interfaces REQUIRED)
find_package(agnocast_components REQUIRED)
find_package(agnocast_cie_thread_configurator REQUIRED)

add_library(agnocast_test_talker_component SHARED src/test_publisher.cpp)
target_link_libraries(agnocast_test_talker_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${std_msgs_TARGETS}
  ${agnocastlib_TARGETS}
)
target_include_directories(agnocast_test_talker_component PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)
rclcpp_components_register_node(
  agnocast_test_talker_component
  PLUGIN "TestPublisher"
  EXECUTABLE test_talker
)

add_library(agnocast_test_listener_component SHARED src/test_subscriber.cpp)
target_link_libraries(agnocast_test_listener_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${std_msgs_TARGETS}
  ${agnocastlib_TARGETS}
)
target_include_directories(agnocast_test_listener_component PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)
rclcpp_components_register_node(
  agnocast_test_listener_component
  PLUGIN "TestSubscriber"
  EXECUTABLE test_listener
)

add_library(agnocast_test_taker_component SHARED src/test_take_subscriber.cpp)
target_link_libraries(agnocast_test_taker_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${std_msgs_TARGETS}
  ${agnocastlib_TARGETS}
)
target_include_directories(agnocast_test_taker_component PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)
rclcpp_components_register_node(
  agnocast_test_taker_component
  PLUGIN "TestTakeSubscriber"
  EXECUTABLE test_taker
)

add_library(agnocast_test_ros2_listener_component SHARED src/test_ros2_subscriber.cpp)
target_link_libraries(agnocast_test_ros2_listener_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${std_msgs_TARGETS}
)
rclcpp_components_register_node(
  agnocast_test_ros2_listener_component
  PLUGIN "TestROS2Subscriber"
  EXECUTABLE test_ros2_listener
)

add_library(agnocast_test_ros2_talker_component SHARED src/test_ros2_publisher.cpp)
target_link_libraries(agnocast_test_ros2_talker_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${std_msgs_TARGETS}
)
rclcpp_components_register_node(
  agnocast_test_ros2_talker_component
  PLUGIN "TestROS2Publisher"
  EXECUTABLE test_ros2_talker
)

add_library(agnocast_test_client_component SHARED src/test_client.cpp)
target_link_libraries(agnocast_test_client_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(agnocast_test_client_component PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)
rclcpp_components_register_node(
  agnocast_test_client_component
  PLUGIN "TestClient"
  EXECUTABLE test_client
)
rclcpp_components_register_node(
  agnocast_test_client_component
  PLUGIN "TestROS2Client"
  EXECUTABLE test_ros2_client
)

add_library(agnocast_test_server_component SHARED src/test_server.cpp)
target_link_libraries(agnocast_test_server_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(agnocast_test_server_component PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)
rclcpp_components_register_node(
  agnocast_test_server_component
  PLUGIN "TestServer"
  EXECUTABLE test_server
)
rclcpp_components_register_node(
  agnocast_test_server_component
  PLUGIN "TestROS2Server"
  EXECUTABLE test_ros2_server
)

add_library(agnocast_test_cie_publisher_component SHARED src/test_publisher_component.cpp)
target_link_libraries(agnocast_test_cie_publisher_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${std_msgs_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_cie_thread_configurator_TARGETS}
)

agnocast_components_register_node(agnocast_test_cie_publisher_component
  PLUGIN "agnocast_e2e_test::TestPublisherComponent"
  EXECUTABLE test_cie_publisher
  EXECUTOR CallbackIsolatedAgnocastExecutor)

add_library(agnocast_test_cie_subscription_component SHARED src/test_subscription_component.cpp)
target_link_libraries(agnocast_test_cie_subscription_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${std_msgs_TARGETS}
)

agnocast_components_register_node(agnocast_test_cie_subscription_component
  PLUGIN "agnocast_e2e_test::TestSubscriptionComponent"
  EXECUTABLE test_cie_subscriber
  EXECUTOR CallbackIsolatedAgnocastExecutor)

add_library(agnocast_test_cie_late_callback_group_component SHARED src/test_late_callback_group_component.cpp)
target_link_libraries(agnocast_test_cie_late_callback_group_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
)

agnocast_components_register_node(agnocast_test_cie_late_callback_group_component
  PLUGIN "agnocast_e2e_test::TestLateCallbackGroupComponent"
  EXECUTABLE test_cie_late_callback_group
  EXECUTOR CallbackIsolatedAgnocastExecutor)

add_library(agnocast_test_cie_named_callback_group_component SHARED src/test_named_callback_group_component.cpp)
target_link_libraries(agnocast_test_cie_named_callback_group_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
)

agnocast_components_register_node(agnocast_test_cie_named_callback_group_component
  PLUGIN "agnocast_e2e_test::TestNamedCallbackGroupComponent"
  EXECUTABLE test_cie_named_callback_group
  EXECUTOR CallbackIsolatedAgnocastExecutor)

ament_export_targets(export_agnocast_test_talker_component)
install(TARGETS agnocast_test_talker_component
        EXPORT export_agnocast_test_talker_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

ament_export_targets(export_agnocast_test_listener_component)
install(TARGETS agnocast_test_listener_component
        EXPORT export_agnocast_test_listener_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

ament_export_targets(export_agnocast_test_taker_component)
install(TARGETS agnocast_test_taker_component
        EXPORT export_agnocast_test_taker_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

ament_export_targets(export_agnocast_test_ros2_listener_component)
install(TARGETS agnocast_test_ros2_listener_component
        EXPORT export_agnocast_test_ros2_listener_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

ament_export_targets(export_agnocast_test_ros2_talker_component)
install(TARGETS agnocast_test_ros2_talker_component
        EXPORT export_agnocast_test_ros2_talker_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(TARGETS agnocast_test_client_component
                agnocast_test_server_component
                agnocast_test_cie_publisher_component
                agnocast_test_cie_subscription_component
                agnocast_test_cie_late_callback_group_component
                agnocast_test_cie_named_callback_group_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(DIRECTORY test
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/functional/test_agnocast_component_container_cie_launch.py TIMEOUT 120)
  add_launch_test(test/functional/test_agnocast_callback_isolated_executor_launch.py TIMEOUT 120)
  add_launch_test(test/functional/test_multi_domain_cie_talker_launch.py TIMEOUT 120)
  add_launch_test(test/functional/test_thread_configurator_restart_launch.py TIMEOUT 120)
  add_launch_test(test/functional/test_thread_configurator_reapply_launch.py TIMEOUT 120)
  add_launch_test(test/functional/test_thread_configurator_multi_domain_launch.py TIMEOUT 120)
  add_launch_test(test/functional/test_thread_configurator_wildcard_launch.py TIMEOUT 120)
  add_launch_test(test/functional/test_thread_configurator_precedence_launch.py TIMEOUT 120)
  add_launch_test(test/functional/test_thread_configurator_named_group_launch.py TIMEOUT 120)
endif()

ament_package()
