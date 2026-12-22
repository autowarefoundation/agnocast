cmake_minimum_required(VERSION 3.14)
project(agnocastlib)

# Clang requires explicit C++ standard setting to find standard library headers
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

option(COVERAGE "Enable coverage reporting for gcov" OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  if(COVERAGE)
    add_compile_options(--coverage -g)
    add_link_options(--coverage)
  endif()
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_yaml_param_parser REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rmw REQUIRED)
find_package(tracetools REQUIRED)
find_package(LTTngUST REQUIRED)

# service_msgs only exists from Iron on.
if(rclcpp_VERSION_MAJOR GREATER_EQUAL 21)
  find_package(service_msgs REQUIRED)
endif()
find_package(agnocast_cie_config_msgs REQUIRED)
find_package(agnocast_cie_thread_configurator REQUIRED)
find_package(agnocast_ioctl_wrapper REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(glog REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)

add_library(agnocast SHARED
  src/agnocast.cpp src/agnocast_utils.cpp src/agnocast_publisher.cpp src/agnocast_subscription.cpp
  src/agnocast_smart_pointer.cpp src/agnocast_callback_info.cpp src/agnocast_epoll.cpp src/agnocast_epoll_update_dispatcher.cpp src/agnocast_timer_info.cpp src/agnocast_timer.cpp src/agnocast_executor.cpp
  src/agnocast_single_threaded_executor.cpp src/agnocast_multi_threaded_executor.cpp
  src/agnocast_callback_isolated_executor.cpp
  src/agnocast_tracepoint_wrapper.c src/agnocast_client.cpp src/agnocast_service.cpp src/agnocast_service_event_publisher.cpp
  src/node/agnocast_node.cpp src/node/agnocast_arguments.cpp src/node/agnocast_context.cpp src/node/agnocast_signal_handler.cpp
  src/node/agnocast_only_executor.cpp src/node/agnocast_only_single_threaded_executor.cpp src/node/agnocast_only_multi_threaded_executor.cpp
  src/node/agnocast_only_callback_isolated_executor.cpp src/node/agnocast_parameter_service.cpp src/node/agnocast_parameter_client.cpp
  src/cie_client_utils.cpp
  src/internal/service_typesupport.cpp src/internal/type_registry_writer.cpp src/internal/qos_parameters.cpp
  src/node/node_interfaces/node_base.cpp src/node/node_interfaces/node_parameters.cpp src/node/node_interfaces/node_topics.cpp src/node/node_interfaces/node_clock.cpp src/node/node_interfaces/node_time_source.cpp src/node/node_interfaces/node_services.cpp src/node/node_interfaces/node_logging.cpp src/node/node_interfaces/node_graph.cpp
  src/bridge/agnocast_bridge_utils.cpp src/bridge/agnocast_bridge_config.cpp
  src/bridge/agnocast_bridge_ipc_event_loop.cpp src/bridge/agnocast_bridge_loader.cpp src/bridge/agnocast_bridge_manager.cpp
  src/bridge/agnocast_bridge_ros2_watcher.cpp
  src/node/tf2/buffer.cpp src/node/tf2/transform_broadcaster.cpp src/node/tf2/transform_listener.cpp src/node/tf2/static_transform_broadcaster.cpp
  src/node/diagnostic_updater/diagnostic_updater.cpp
  src/vendor/rclcpp/generic_service.cpp src/vendor/rclcpp/generic_client.cpp)

target_link_libraries(agnocast
  ${rclcpp_TARGETS}
  ${rcpputils_TARGETS}
  ${rmw_TARGETS}
  ${service_msgs_TARGETS}
  ${agnocast_cie_thread_configurator_TARGETS}
  ${rosgraph_msgs_TARGETS}
  ${agnocast_cie_config_msgs_TARGETS}
  ${ament_index_cpp_TARGETS}
  ${message_filters_TARGETS}
  ${tf2_TARGETS}
  ${tf2_ros_TARGETS}
  ${tf2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  ${diagnostic_updater_TARGETS}
  ${rosidl_typesupport_introspection_cpp_TARGETS}
)

# The bridge manager watches the ROS 2 endpoints through CycloneDDS where it is found; without it,
# it syncs every topic on a change of the ROS 2 graph.
find_package(CycloneDDS QUIET)
if(CycloneDDS_FOUND)
  # Loaded at run time, only where the RMW is CycloneDDS: libagnocast.so must not need CycloneDDS,
  # which may be missing where it runs.
  add_library(agnocast_cyclonedds_watcher SHARED src/bridge/agnocast_bridge_cyclonedds_watcher.cpp)
  target_include_directories(agnocast_cyclonedds_watcher PRIVATE include)
  target_link_libraries(agnocast_cyclonedds_watcher ${rclcpp_TARGETS} CycloneDDS::ddsc)
  install(TARGETS agnocast_cyclonedds_watcher LIBRARY DESTINATION lib)
  target_link_libraries(agnocast ${CMAKE_DL_LIBS})
  target_compile_definitions(agnocast PRIVATE AGNOCAST_BRIDGE_WITH_CYCLONEDDS)
  message(STATUS "agnocast: the bridge watches the ROS 2 endpoints through CycloneDDS")
else()
  message(STATUS "agnocast: CycloneDDS not found; the bridge syncs every topic on a graph change")
endif()

target_link_libraries(agnocast
  ${rcl_yaml_param_parser_LIBRARIES}
  yaml-cpp
  ${tracetools_LIBRARIES}
  ${LTTNGUST_LIBRARIES}
)

target_include_directories(agnocast PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${agnocast_ioctl_wrapper_INCLUDE_DIRS}
  ${rcl_yaml_param_parser_INCLUDE_DIRS}
  ${tracetools_INCLUDE_DIRS}
  ${LTTNGUST_INCLUDE_DIRS}
)

add_executable(agnocast_component_container src/agnocast_component_container.cpp)

target_link_libraries(agnocast_component_container
  agnocast
  glog::glog
)

target_link_libraries(agnocast_component_container
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
)

add_executable(agnocast_component_container_mt src/agnocast_component_container_mt.cpp)

target_link_libraries(agnocast_component_container_mt
  agnocast
  glog::glog
)

target_link_libraries(agnocast_component_container_mt
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
)

add_executable(agnocast_component_container_cie src/agnocast_component_container_cie.cpp)

target_link_libraries(agnocast_component_container_cie
  agnocast
  glog::glog
)

target_link_libraries(agnocast_component_container_cie
  ${rclcpp_TARGETS}
  ${rclcpp_components_TARGETS}
  ${agnocast_cie_thread_configurator_TARGETS}
)

install(
  TARGETS agnocast_component_container agnocast_component_container_mt agnocast_component_container_cie
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS agnocast
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

find_package(Python3 REQUIRED)

execute_process(
  COMMAND ${Python3_EXECUTABLE} -c "import xml.etree.ElementTree as ET; print(ET.parse('${CMAKE_CURRENT_SOURCE_DIR}/package.xml').getroot().find('version').text)"
  OUTPUT_VARIABLE PACKAGE_VERSION
  OUTPUT_STRIP_TRAILING_WHITESPACE
)

configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/include/agnocast/agnocast_version.hpp.in
  ${CMAKE_CURRENT_BINARY_DIR}/include/agnocast/agnocast_version.hpp
)

include_directories(${CMAKE_CURRENT_BINARY_DIR}/include)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)

  # Unit tests
  find_package(rosidl_typesupport_cpp REQUIRED)
  ament_add_gmock(test_unit_${PROJECT_NAME}
    test/unit/test_agnocast_utils.cpp
    test/unit/test_agnocast_subscription.cpp
    test/unit/test_agnocast_signal_handler.cpp
    test/unit/test_agnocast_timer.cpp
    test/unit/test_agnocast_timer_api.cpp
    test/unit/test_mocked_agnocast.cpp
    test/unit/test_agnocast_executors.cpp
    test/unit/test_agnocast_epoll_event.cpp
    test/unit/test_agnocast_epoll_update.cpp
    test/unit/test_agnocast_epoll_manager.cpp
    test/unit/test_node_topics.cpp
    test/unit/test_node_base.cpp
    test/unit/test_cie_client_utils.cpp
    test/unit/test_agnocast_context.cpp
    test/unit/test_diagnostic_updater.cpp
    test/unit/test_type_registry_writer.cpp
    test/unit/test_agnocast_generic_publisher.cpp
    test/unit/test_agnocast_publisher.cpp
    test/unit/test_qos_parameters.cpp
    test/unit/test_daemon_bridge_uds.cpp
    test/unit/test_agnocast_bridge_uds.cpp
    test/unit/test_discovery_agent_auto_fork.cpp
    test/unit/test_bridge_node_name.cpp
    test/unit/test_bridge_config.cpp
    test/unit/test_bridge_ros2_client_discovery.cpp
    test/unit/test_bridge_source_endpoint.cpp
    test/unit/test_agnocast_service_event_publisher.cpp)
  target_include_directories(test_unit_${PROJECT_NAME} PRIVATE include src)
  target_link_libraries(test_unit_${PROJECT_NAME} agnocast)
  target_link_libraries(test_unit_${PROJECT_NAME}
    ${std_msgs_TARGETS}
    ${diagnostic_msgs_TARGETS}
    ${diagnostic_updater_TARGETS}
    ${rosidl_typesupport_cpp_TARGETS}
  )
  set_tests_properties(test_unit_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe"
  )

  # The watcher of the ROS 2 endpoints, once for each RMW: the RMW is chosen for the whole process.
  set(ros2_watcher_test_rmws)
  if(CycloneDDS_FOUND)
    # Only then: rmw_cyclonedds_cpp's own CMake files require CycloneDDS.
    find_package(rmw_cyclonedds_cpp QUIET)
    if(rmw_cyclonedds_cpp_FOUND)
      list(APPEND ros2_watcher_test_rmws rmw_cyclonedds_cpp)
    endif()
  endif()
  find_package(rmw_fastrtps_cpp QUIET)
  if(rmw_fastrtps_cpp_FOUND)
    list(APPEND ros2_watcher_test_rmws rmw_fastrtps_cpp)
  endif()
  foreach(test_rmw ${ros2_watcher_test_rmws})
    ament_add_gmock(test_unit_bridge_ros2_watcher_${test_rmw}_${PROJECT_NAME}
      test/unit/test_bridge_ros2_watcher.cpp
      ENV RMW_IMPLEMENTATION=${test_rmw})
    target_include_directories(test_unit_bridge_ros2_watcher_${test_rmw}_${PROJECT_NAME} PRIVATE include)
    target_link_libraries(test_unit_bridge_ros2_watcher_${test_rmw}_${PROJECT_NAME} agnocast)
    target_link_libraries(test_unit_bridge_ros2_watcher_${test_rmw}_${PROJECT_NAME}
      ${std_msgs_TARGETS}
      ${std_srvs_TARGETS}
    )
  endforeach()

  # tf2 broadcaster unit tests (own kmod / publish_core mocks for TFMessage capture)
  ament_add_gmock(test_unit_tf2_broadcasters_${PROJECT_NAME}
    test/unit/tf2/test_broadcasters.cpp)
  target_include_directories(test_unit_tf2_broadcasters_${PROJECT_NAME} PRIVATE include)
  target_link_libraries(test_unit_tf2_broadcasters_${PROJECT_NAME} agnocast)
  target_link_libraries(test_unit_tf2_broadcasters_${PROJECT_NAME}
    ${geometry_msgs_TARGETS}
    ${tf2_TARGETS}
    ${tf2_msgs_TARGETS}
    ${tf2_ros_TARGETS}
  )
  set_tests_properties(test_unit_tf2_broadcasters_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe"
  )

  # tf2 buffer unit tests (no kmod / no publish path needed)
  ament_add_gmock(test_unit_tf2_buffer_${PROJECT_NAME}
    test/unit/tf2/test_buffer.cpp)
  target_include_directories(test_unit_tf2_buffer_${PROJECT_NAME} PRIVATE include)
  target_link_libraries(test_unit_tf2_buffer_${PROJECT_NAME} agnocast)
  target_link_libraries(test_unit_tf2_buffer_${PROJECT_NAME}
    ${geometry_msgs_TARGETS}
    ${rclcpp_TARGETS}
    ${tf2_TARGETS}
    ${tf2_ros_TARGETS}
  )
  set_tests_properties(test_unit_tf2_buffer_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe"
  )

  # tf2 transform listener unit tests (own subscription-side mocks for kmod / eventfd bypass)
  ament_add_gmock(test_unit_tf2_transform_listener_${PROJECT_NAME}
    test/unit/tf2/test_transform_listener.cpp)
  target_include_directories(test_unit_tf2_transform_listener_${PROJECT_NAME} PRIVATE include src)
  target_link_libraries(test_unit_tf2_transform_listener_${PROJECT_NAME} agnocast)
  target_link_libraries(test_unit_tf2_transform_listener_${PROJECT_NAME}
    ${geometry_msgs_TARGETS}
    ${rclcpp_TARGETS}
    ${tf2_TARGETS}
    ${tf2_msgs_TARGETS}
    ${tf2_ros_TARGETS}
  )
  set_tests_properties(test_unit_tf2_transform_listener_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe"
  )

  # Message filters unit tests (with ioctl mock)
  ament_add_gmock(test_unit_message_filters_${PROJECT_NAME}
    test/unit/message_filters/test_simple.cpp
    test/unit/message_filters/test_pass_through.cpp
    test/unit/message_filters/test_exact_time.cpp
    test/unit/message_filters/test_approximate_time.cpp
    test/unit/message_filters/test_synchronizer.cpp
    test/unit/message_filters/ioctl_mock_for_mf.cpp)
  target_include_directories(test_unit_message_filters_${PROJECT_NAME} PRIVATE include)
  target_link_libraries(test_unit_message_filters_${PROJECT_NAME} agnocast)
  target_link_libraries(test_unit_message_filters_${PROJECT_NAME} ${message_filters_TARGETS})
  set_tests_properties(test_unit_message_filters_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe"
  )

  # Message filters integration tests (requires kernel module, no mock)
  ament_add_gmock(test_integration_message_filters_${PROJECT_NAME}
    test/integration/message_filters/test_subscriber.cpp
    test/integration/message_filters/test_synchronizer.cpp)
  target_include_directories(test_integration_message_filters_${PROJECT_NAME} PRIVATE include)
  target_link_libraries(test_integration_message_filters_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_message_filters_${PROJECT_NAME}
    ${std_msgs_TARGETS}
    ${message_filters_TARGETS}
  )
  set_tests_properties(test_integration_message_filters_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # Integration tests (with ioctl mock, no kernel module required)
  ament_add_gmock(test_integration_${PROJECT_NAME}
    test/integration/test_agnocast_executor_cancel.cpp
    test/integration/test_agnocast_single_threaded_executor.cpp
    test/integration/test_agnocast_multi_threaded_executor.cpp
    test/integration/src/ioctl_mock.cpp
    test/integration/src/node_for_executor_test.cpp)
  target_include_directories(test_integration_${PROJECT_NAME} PRIVATE test/integration/include)
  target_link_libraries(test_integration_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_${PROJECT_NAME}
    ${agnocast_cie_config_msgs_TARGETS}
    ${std_msgs_TARGETS}
  )
  set_tests_properties(test_integration_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe"
    TIMEOUT 300
  )

  # AgnocastOnly callback isolated executor integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_agnocast_only_callback_isolated_executor_${PROJECT_NAME}
    test/integration/test_agnocast_only_callback_isolated_executor.cpp)
  target_link_libraries(test_integration_agnocast_only_callback_isolated_executor_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_agnocast_only_callback_isolated_executor_${PROJECT_NAME} ${agnocast_cie_config_msgs_TARGETS})
  set_tests_properties(test_integration_agnocast_only_callback_isolated_executor_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 120
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # agnocast::Node construction integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_agnocast_node_${PROJECT_NAME}
    test/integration/test_agnocast_node.cpp)
  target_link_libraries(test_integration_agnocast_node_${PROJECT_NAME} agnocast)
  set_tests_properties(test_integration_agnocast_node_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 60
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # NodeGraphInterface integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_node_graph_${PROJECT_NAME}
    test/integration/test_node_graph.cpp)
  target_link_libraries(test_integration_node_graph_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_node_graph_${PROJECT_NAME} ${std_msgs_TARGETS})
  set_tests_properties(test_integration_node_graph_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 60
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # Publisher subscriber-count integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_agnocast_publisher_counts_${PROJECT_NAME}
    test/integration/test_agnocast_publisher_counts.cpp)
  target_link_libraries(test_integration_agnocast_publisher_counts_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_agnocast_publisher_counts_${PROJECT_NAME} ${std_msgs_TARGETS})
  set_tests_properties(test_integration_agnocast_publisher_counts_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 60
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # Parameter service integration test (requires kernel module, no mock).
  ament_add_gmock(test_integration_agnocast_parameter_service_${PROJECT_NAME}
    test/integration/test_agnocast_parameter_service.cpp)
  target_link_libraries(test_integration_agnocast_parameter_service_${PROJECT_NAME} agnocast)
  set_tests_properties(test_integration_agnocast_parameter_service_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 120
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # diagnostic_updater integration test (requires kernel module, no mock).
  # Black-box test of agnocast::Updater observed via a real agnocast::Subscription
  # on /diagnostics.
  ament_add_gmock(test_integration_diagnostic_updater_${PROJECT_NAME}
    test/integration/test_diagnostic_updater.cpp)
  target_link_libraries(test_integration_diagnostic_updater_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_diagnostic_updater_${PROJECT_NAME}
    ${diagnostic_msgs_TARGETS}
    ${diagnostic_updater_TARGETS}
  )
  set_tests_properties(test_integration_diagnostic_updater_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 60
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # Epoll update integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_agnocast_epoll_update_${PROJECT_NAME}
    test/integration/test_agnocast_epoll_update.cpp)
  target_link_libraries(test_integration_agnocast_epoll_update_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_agnocast_epoll_update_${PROJECT_NAME} ${agnocast_cie_config_msgs_TARGETS})
  set_tests_properties(test_integration_agnocast_epoll_update_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 120
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # agnocast::init(),ok(),shutdown() integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_agnocast_init_ok_shutdown_${PROJECT_NAME}
    test/integration/test_agnocast_init_ok_shutdown.cpp)
  target_link_libraries(test_integration_agnocast_init_ok_shutdown_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_agnocast_init_ok_shutdown_${PROJECT_NAME} ${agnocast_cie_config_msgs_TARGETS})
  set_tests_properties(test_integration_agnocast_init_ok_shutdown_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 120
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # GenericSubscription integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_generic_subscription_${PROJECT_NAME}
    test/integration/test_agnocast_generic_subscription.cpp)
  target_include_directories(test_integration_generic_subscription_${PROJECT_NAME} PRIVATE include)
  target_link_libraries(test_integration_generic_subscription_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_generic_subscription_${PROJECT_NAME}
    ${std_msgs_TARGETS}
    ${rosidl_typesupport_cpp_TARGETS}
  )
  set_tests_properties(test_integration_generic_subscription_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 60
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # GenericPublisher integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_generic_publisher_${PROJECT_NAME}
    test/integration/test_agnocast_generic_publisher.cpp)
  target_include_directories(test_integration_generic_publisher_${PROJECT_NAME} PRIVATE include)
  target_link_libraries(test_integration_generic_publisher_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_generic_publisher_${PROJECT_NAME}
    ${std_msgs_TARGETS}
    ${rosidl_typesupport_cpp_TARGETS}
  )
  set_tests_properties(test_integration_generic_publisher_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 60
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # Client integration test (requires kernel module, no mock)
  ament_add_gmock(test_integration_client_${PROJECT_NAME}
    test/integration/test_agnocast_client.cpp)
  target_include_directories(test_integration_client_${PROJECT_NAME} PRIVATE include)
  target_link_libraries(test_integration_client_${PROJECT_NAME} agnocast)
  target_link_libraries(test_integration_client_${PROJECT_NAME} ${std_srvs_TARGETS})
  set_tests_properties(test_integration_client_${PROJECT_NAME} PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
    TIMEOUT 60
    LABELS "requires_kernel_module;requires_heaphook"
  )

  # Service introspection integration test (requires kernel module, no mock)
  if(rclcpp_VERSION_MAJOR GREATER_EQUAL 21)
    ament_add_gmock(test_integration_service_introspection_${PROJECT_NAME}
      test/integration/test_agnocast_service_introspection.cpp)
    target_include_directories(test_integration_service_introspection_${PROJECT_NAME} PRIVATE include)
    target_link_libraries(test_integration_service_introspection_${PROJECT_NAME} agnocast)
    target_link_libraries(test_integration_service_introspection_${PROJECT_NAME}
      ${std_srvs_TARGETS}
      ${service_msgs_TARGETS}
    )
    set_tests_properties(test_integration_service_introspection_${PROJECT_NAME} PROPERTIES
      ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:$ENV{LD_PRELOAD}"
      TIMEOUT 120
      LABELS "requires_kernel_module;requires_heaphook"
    )
  endif()

  # Integration tests for agnocast_heaphook
  add_library(initialize_shutdown_mock SHARED test/integration/src/initialize_shutdown_mock.cpp)
  set_target_properties(initialize_shutdown_mock PROPERTIES
      OUTPUT_NAME "initialize_shutdown_mock"
      LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib
  )
  install(TARGETS initialize_shutdown_mock
      LIBRARY DESTINATION lib
  )

  ament_add_gmock(test_integration_agnocast_heaphook
    test/integration/test_agnocast_heaphook.cpp)
  target_link_libraries(test_integration_agnocast_heaphook agnocast)
  set_tests_properties(test_integration_agnocast_heaphook PROPERTIES
    ENVIRONMENT "GTEST_DEATH_TEST_STYLE=threadsafe;LD_PRELOAD=${CMAKE_INSTALL_PREFIX}/lib/libinitialize_shutdown_mock.so:${CMAKE_INSTALL_PREFIX}/lib/libagnocast_heaphook.so:"
    LABELS "requires_heaphook")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_dependencies(agnocast_cie_thread_configurator agnocast_cie_config_msgs agnocast_ioctl_wrapper message_filters tf2 tf2_ros tf2_msgs geometry_msgs diagnostic_msgs diagnostic_updater)
ament_package()
