// The callbacks of the service bridges run in the bridge manager, where an exception that gets out
// ends every bridge. Each test makes the first message of one of them throw, and checks that the
// process stays and that the next one is answered.

#include "agnocast/agnocast.hpp"
#include "agnocast/bridge/agnocast_bridge_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/version.h"

#include "std_srvs/srv/set_bool.hpp"

#include <dlfcn.h>
#include <gtest/gtest.h>
#include <rcl/service.h>
#include <rcutils/error_handling.h>
#include <rmw/rmw.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

#if RCLCPP_VERSION_MAJOR >= 28
static const rclcpp::QoS ROS2_SERVICE_QOS = rclcpp::ServicesQoS();
#else
static const rmw_qos_profile_t ROS2_SERVICE_QOS = rmw_qos_profile_services_default;
#endif

// How many of the next calls fail, for the two functions below, which take the place of the ones in
// the libraries and pass the other calls on.
static std::atomic<int> g_serialize_throws{0};
static std::atomic<int> g_send_response_fails{0};
// Whether those calls throw something else than a std::exception.
static std::atomic<bool> g_throws_non_std{false};

static bool take_one(std::atomic<int> & count)
{
  int left = count.load();
  while (left > 0 && !count.compare_exchange_weak(left, left - 1)) {
  }
  return left > 0;
}

extern "C" rmw_ret_t rmw_serialize(
  const void * ros_message, const rosidl_message_type_support_t * type_support,
  rmw_serialized_message_t * serialized_message)
{
  if (take_one(g_serialize_throws)) {
    if (g_throws_non_std) {
      throw 1;
    }
    throw std::runtime_error("serialize failed on purpose");
  }
  static const auto original =
    reinterpret_cast<decltype(&rmw_serialize)>(dlsym(RTLD_NEXT, "rmw_serialize"));
  return original(ros_message, type_support, serialized_message);
}

extern "C" rcl_ret_t rcl_send_response(
  const rcl_service_t * service, rmw_request_id_t * response_header, void * ros_response)
{
  if (take_one(g_send_response_fails)) {
    if (g_throws_non_std) {
      throw 1;
    }
    RCUTILS_SET_ERROR_MSG("send_response failed on purpose");
    return RCL_RET_ERROR;
  }
  static const auto original =
    reinterpret_cast<decltype(&rcl_send_response)>(dlsym(RTLD_NEXT, "rcl_send_response"));
  return original(service, response_header, ros_response);
}

class BridgeServiceExceptionsTest : public ::testing::Test
{
protected:
  using SetBool = std_srvs::srv::SetBool;
  static constexpr const char * SERVICE_NAME = "/test_bridge_service_exceptions";
  static constexpr const char * SERVICE_TYPE = "std_srvs/srv/SetBool";

  std::shared_ptr<rclcpp::Node> bridge_node_;
  std::shared_ptr<rclcpp::Node> app_node_;
  std::shared_ptr<agnocast::MultiThreadedAgnocastExecutor> executor_;
  std::thread spin_thread_;
  std::vector<rclcpp::CallbackGroup::SharedPtr> callback_groups_;

  void SetUp() override
  {
    g_serialize_throws = 0;
    g_send_response_fails = 0;
    g_throws_non_std = false;
    rclcpp::init(0, nullptr);
    bridge_node_ = std::make_shared<rclcpp::Node>("test_bridge");
    app_node_ = std::make_shared<rclcpp::Node>("test_app");
    executor_ = std::make_shared<agnocast::MultiThreadedAgnocastExecutor>();
  }

  void TearDown() override
  {
    executor_->cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    callback_groups_.clear();
    rclcpp::shutdown();
  }

  rclcpp::CallbackGroup::SharedPtr create_group(
    const std::shared_ptr<rclcpp::Node> & node,
    rclcpp::CallbackGroupType type = rclcpp::CallbackGroupType::Reentrant)
  {
    callback_groups_.push_back(node->create_callback_group(type, false));
    return callback_groups_.back();
  }

  // Called once all the entities are made, as the bridge manager adds the groups after them.
  void spin()
  {
    for (const auto & group : callback_groups_) {
      executor_->add_callback_group(group, bridge_node_->get_node_base_interface());
    }
    spin_thread_ = std::thread([this]() { executor_->spin(); });
  }

  void expect_second_ros2_call_answered(std::atomic<int> & failures)
  {
    auto service = agnocast::create_service<SetBool>(
      app_node_.get(), SERVICE_NAME,
      [](
        agnocast::ipc_shared_ptr<SetBool::Request> && request,
        agnocast::ipc_shared_ptr<SetBool::Response> && response) {
        response->success = request->data;
      },
      rclcpp::ServicesQoS(), create_group(app_node_));
    const auto bridge = agnocast::BridgeLoader::create_r2a_service_bridge_in_groups(
      bridge_node_, SERVICE_NAME, SERVICE_TYPE, rclcpp::ServicesQoS(), create_group(bridge_node_),
      create_group(bridge_node_));
    auto client =
      app_node_->create_client<SetBool>(SERVICE_NAME, ROS2_SERVICE_QOS, create_group(app_node_));
    spin();
    ASSERT_TRUE(client->wait_for_service(5s));

    failures = 1;
    auto request = std::make_shared<SetBool::Request>();
    request->data = true;
    auto first = client->async_send_request(request);
    EXPECT_EQ(first.wait_for(1s), std::future_status::timeout);
    EXPECT_EQ(failures, 0);

    auto second = client->async_send_request(request);
    ASSERT_EQ(second.wait_for(5s), std::future_status::ready);
    EXPECT_TRUE(second.get()->success);
  }
};

TEST_F(BridgeServiceExceptionsTest, R2AKeepsRunningWhenCopyingTheRequestThrows)
{
  expect_second_ros2_call_answered(g_serialize_throws);
}

TEST_F(BridgeServiceExceptionsTest, R2AKeepsRunningWhenSendingTheResponseFails)
{
  expect_second_ros2_call_answered(g_send_response_fails);
}

TEST_F(BridgeServiceExceptionsTest, R2AKeepsRunningWhenCopyingTheRequestThrowsNonStdException)
{
  g_throws_non_std = true;
  expect_second_ros2_call_answered(g_serialize_throws);
}

TEST_F(BridgeServiceExceptionsTest, R2AKeepsRunningWhenSendingTheResponseThrowsNonStdException)
{
  g_throws_non_std = true;
  expect_second_ros2_call_answered(g_send_response_fails);
}

TEST_F(BridgeServiceExceptionsTest, A2RKeepsRunningWhenCopyingTheResponseThrows)
{
  auto service = app_node_->create_service<SetBool>(
    SERVICE_NAME,
    [](
      const std::shared_ptr<SetBool::Request>
        request,  // NOLINT(performance-unnecessary-value-param)
      std::shared_ptr<SetBool::Response> response) { response->success = request->data; },
    ROS2_SERVICE_QOS, create_group(app_node_));
  const auto ros2_client = agnocast::BridgeLoader::create_a2r_service_ros2_client(
    bridge_node_, SERVICE_NAME, SERVICE_TYPE, rclcpp::ServicesQoS(), create_group(bridge_node_));
  // Mutually exclusive, as in the bridge manager: the server's callback and its timer share a queue
  // without a lock.
  const auto bridge = agnocast::BridgeLoader::create_a2r_service_agnocast_server(
    bridge_node_, SERVICE_NAME, SERVICE_TYPE, rclcpp::ServicesQoS(), ros2_client,
    create_group(bridge_node_, rclcpp::CallbackGroupType::MutuallyExclusive));
  auto client = agnocast::create_client<SetBool>(
    app_node_.get(), SERVICE_NAME, rclcpp::ServicesQoS(), create_group(app_node_));
  spin();
  ASSERT_TRUE(client->wait_for_service(5s));

  g_serialize_throws = 1;
  auto request = client->borrow_loaned_request();
  request->data = true;
  auto first = client->async_send_request(std::move(request));
  EXPECT_EQ(first.future.wait_for(1s), std::future_status::timeout);
  EXPECT_EQ(g_serialize_throws, 0);

  request = client->borrow_loaned_request();
  request->data = true;
  auto second = client->async_send_request(std::move(request));
  ASSERT_EQ(second.future.wait_for(5s), std::future_status::ready);
  EXPECT_TRUE(second.future.get()->success);
}
