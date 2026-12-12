cmake_minimum_required(VERSION 3.14)
project(agnocast_sample_application)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

find_package(agnocastlib REQUIRED)
find_package(agnocast_sample_interfaces REQUIRED)
find_package(agnocast_components REQUIRED)

add_executable(talker src/minimal_publisher.cpp)
target_link_libraries(talker
  ${rclcpp_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(talker PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(generic_talker src/minimal_generic_publisher.cpp)
target_link_libraries(generic_talker
  ${rclcpp_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(generic_talker PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(cie_tutorial_node src/cie_tutorial_node.cpp)
target_link_libraries(cie_tutorial_node
  ${rclcpp_TARGETS}
  ${agnocastlib_TARGETS}
)

add_executable(cie_talker src/cie_publisher.cpp)
target_link_libraries(cie_talker
  ${rclcpp_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(cie_talker PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_library(agnocast_cie_listener_component SHARED src/cie_subscriber.cpp)
target_link_libraries(agnocast_cie_listener_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(agnocast_cie_listener_component PRIVATE ${agnocastlib_INCLUDE_DIRS})

agnocast_components_register_node(
  agnocast_cie_listener_component
  PLUGIN "CieSubscriber"
  EXECUTABLE cie_listener
)

add_library(agnocast_no_rclcpp_listener_component SHARED src/no_rclcpp_subscriber.cpp)
target_link_libraries(agnocast_no_rclcpp_listener_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(agnocast_no_rclcpp_listener_component PRIVATE ${agnocastlib_INCLUDE_DIRS})

agnocast_components_register_node(
  agnocast_no_rclcpp_listener_component
  PLUGIN "NoRclcppSubscriber"
  EXECUTABLE no_rclcpp_listener
  EXECUTOR AgnocastOnlySingleThreadedExecutor
)

add_executable(no_rclcpp_pubsub src/no_rclcpp_pubsub.cpp)
target_link_libraries(no_rclcpp_pubsub
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(no_rclcpp_pubsub PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(no_rclcpp_talker src/no_rclcpp_publisher.cpp)
target_link_libraries(no_rclcpp_talker
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(no_rclcpp_talker PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(no_rclcpp_take_listener src/no_rclcpp_take_subscriber.cpp)
target_link_libraries(no_rclcpp_take_listener
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(no_rclcpp_take_listener PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(client src/minimal_client.cpp)
target_link_libraries(client
  ${rclcpp_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(client PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(server src/minimal_server.cpp)
target_link_libraries(server
  ${rclcpp_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(server PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(no_rclcpp_server src/no_rclcpp_server.cpp)
target_link_libraries(no_rclcpp_server
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(no_rclcpp_server PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(no_rclcpp_client src/no_rclcpp_client.cpp)
target_link_libraries(no_rclcpp_client
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(no_rclcpp_client PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_executable(sim_time_timer src/sim_time_timer.cpp)
target_link_libraries(sim_time_timer
  ${rclcpp_TARGETS}
  ${agnocastlib_TARGETS}
)
target_include_directories(sim_time_timer PRIVATE
  ${agnocastlib_INCLUDE_DIRS}
)

add_library(agnocast_listener_component SHARED src/minimal_subscriber.cpp)
target_link_libraries(agnocast_listener_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(agnocast_listener_component PRIVATE ${agnocastlib_INCLUDE_DIRS})

agnocast_components_register_node(
  agnocast_listener_component
  PLUGIN "MinimalSubscriber"
  EXECUTABLE listener
)

ament_export_targets(export_agnocast_listener_component)
install(TARGETS agnocast_listener_component
        EXPORT export_agnocast_listener_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

add_library(agnocast_generic_listener_component SHARED src/minimal_generic_subscriber.cpp)
target_link_libraries(agnocast_generic_listener_component
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocastlib_TARGETS}
  ${agnocast_sample_interfaces_TARGETS}
)
target_include_directories(agnocast_generic_listener_component PRIVATE ${agnocastlib_INCLUDE_DIRS})

agnocast_components_register_node(
  agnocast_generic_listener_component
  PLUGIN "MinimalGenericSubscriber"
  EXECUTABLE generic_listener
)

ament_export_targets(export_agnocast_generic_listener_component)
install(TARGETS agnocast_generic_listener_component
        EXPORT export_agnocast_generic_listener_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

ament_export_targets(export_agnocast_cie_listener_component)
install(TARGETS agnocast_cie_listener_component
        EXPORT export_agnocast_cie_listener_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(TARGETS talker
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS generic_talker
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS cie_talker
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS cie_tutorial_node
  DESTINATION lib/${PROJECT_NAME})

ament_export_targets(export_agnocast_no_rclcpp_listener_component)
install(TARGETS agnocast_no_rclcpp_listener_component
        EXPORT export_agnocast_no_rclcpp_listener_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

install(TARGETS no_rclcpp_pubsub
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS no_rclcpp_talker
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS no_rclcpp_take_listener
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS client
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS server
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS no_rclcpp_server
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS no_rclcpp_client
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS sim_time_timer
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
