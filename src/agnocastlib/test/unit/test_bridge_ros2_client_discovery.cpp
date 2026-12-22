#include "agnocast/bridge/agnocast_bridge_utils.hpp"

#include <rclcpp/rclcpp.hpp>

#include <rclcpp/version.h>

#if RCLCPP_VERSION_MAJOR < 28

#include <rcl_interfaces/srv/get_parameters.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <thread>

namespace
{

using namespace std::chrono_literals;  // NOLINT(build/namespaces)

constexpr const char * PEER_SERVICE = "/agnocast_collect_test/peer_service";
constexpr const char * OWN_SERVICE = "/agnocast_collect_test/own_service";
constexpr const char * NAMESAKE_SERVICE = "/agnocast_collect_test/namesake_service";

// Graph updates are asynchronous. Other nodes may share the ROS domain, so the tests below only
// ever assert on the service names they own.
std::set<std::string> collect_until_visible(rclcpp::Node * container, const std::string & service)
{
  const auto deadline = std::chrono::steady_clock::now() + 10s;

  while (true) {
    auto names = agnocast::collect_external_ros2_client_service_names(container);
    if (names.count(service) > 0 || std::chrono::steady_clock::now() >= deadline) {
      return names;
    }
    std::this_thread::sleep_for(50ms);
  }
}

class CollectExternalRos2ClientServiceNamesTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    container_ = std::make_shared<rclcpp::Node>("agnocast_collect_test_container");
    peer_ = std::make_shared<rclcpp::Node>("agnocast_collect_test_peer");
  }

  void TearDown() override
  {
    peer_.reset();
    container_.reset();
    rclcpp::shutdown();
  }

  rclcpp::Node::SharedPtr container_;
  rclcpp::Node::SharedPtr peer_;
};

TEST_F(CollectExternalRos2ClientServiceNamesTest, skips_a_client_held_by_the_given_node)
{
  // The peer's client is the synchronization point: once it shows up, discovery has run, so the
  // container's own client being absent is a real exclusion rather than a not-yet-discovered one.
  auto peer_client = peer_->create_client<rcl_interfaces::srv::GetParameters>(PEER_SERVICE);
  auto own_client = container_->create_client<rcl_interfaces::srv::GetParameters>(OWN_SERVICE);

  const auto names = collect_until_visible(container_.get(), PEER_SERVICE);

  ASSERT_EQ(names.count(PEER_SERVICE), 1U);
  EXPECT_EQ(names.count(OWN_SERVICE), 0U);
}

TEST_F(
  CollectExternalRos2ClientServiceNamesTest,
  reports_a_client_held_by_a_namesake_in_another_namespace)
{
  auto namesake = std::make_shared<rclcpp::Node>(
    "agnocast_collect_test_container", "/agnocast_collect_test_other");
  auto namesake_client =
    namesake->create_client<rcl_interfaces::srv::GetParameters>(NAMESAKE_SERVICE);

  EXPECT_EQ(collect_until_visible(container_.get(), NAMESAKE_SERVICE).count(NAMESAKE_SERVICE), 1U);
}

TEST_F(CollectExternalRos2ClientServiceNamesTest, returns_empty_for_a_null_node)
{
  EXPECT_TRUE(agnocast::collect_external_ros2_client_service_names(nullptr).empty());
}

}  // namespace

#endif

#include <rcl_interfaces/srv/get_parameters.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <set>
#include <string>
#include <thread>

namespace
{

constexpr const char * PLAIN_CLIENT = "/agnocast_collect_services_test/plain_client";
constexpr const char * BRIDGE_CLIENT = "/agnocast_collect_services_test/bridge_client";
constexpr const char * OWN_CLIENT = "/agnocast_collect_services_test/own_client";
constexpr const char * PLAIN_SERVICE = "/agnocast_collect_services_test/plain_service";
constexpr const char * BRIDGE_SERVICE = "/agnocast_collect_services_test/bridge_service";
constexpr const char * OWN_SERVICE_OF_SELF = "/agnocast_collect_services_test/own_service";

class CollectRos2ServiceNamesTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    self_ = std::make_shared<rclcpp::Node>("agnocast_bridge_node_collect_services_test_self");
    plain_ = std::make_shared<rclcpp::Node>("agnocast_collect_services_test_plain");
    // The node of another bridge manager.
    bridge_ = std::make_shared<rclcpp::Node>("agnocast_bridge_node_collect_services_test_other");
  }

  void TearDown() override
  {
    bridge_.reset();
    plain_.reset();
    self_.reset();
    rclcpp::shutdown();
  }

  // Graph updates are asynchronous: waits until every name of `expected` shows up. Other nodes may
  // share the ROS domain, so only the names the tests own are asserted on.
  std::set<std::string> collect_until(
    const bool clients, const bool skip_bridges, const std::set<std::string> & expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (true) {
      auto names = agnocast::collect_ros2_service_names(self_.get(), clients, skip_bridges);
      const bool all = std::all_of(expected.begin(), expected.end(), [&names](const auto & name) {
        return names.count(name) > 0;
      });
      if (all || std::chrono::steady_clock::now() >= deadline) {
        return names;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }

  rclcpp::Node::SharedPtr self_;
  rclcpp::Node::SharedPtr plain_;
  rclcpp::Node::SharedPtr bridge_;
};

TEST_F(CollectRos2ServiceNamesTest, clients_without_the_bridges)
{
  using Srv = rcl_interfaces::srv::GetParameters;
  auto plain = plain_->create_client<Srv>(PLAIN_CLIENT);
  auto bridge = bridge_->create_client<Srv>(BRIDGE_CLIENT);
  auto own = self_->create_client<Srv>(OWN_CLIENT);

  // With the bridges first: once the other bridge's client shows up, discovery has run, so its
  // absence below is a real exclusion.
  const auto with_bridges = collect_until(true, false, {PLAIN_CLIENT, BRIDGE_CLIENT});
  ASSERT_EQ(with_bridges.count(BRIDGE_CLIENT), 1U);
  EXPECT_EQ(with_bridges.count(OWN_CLIENT), 0U);

  const auto names = agnocast::collect_ros2_service_names(self_.get(), true, true);
  EXPECT_EQ(names.count(PLAIN_CLIENT), 1U);
  EXPECT_EQ(names.count(BRIDGE_CLIENT), 0U);
  EXPECT_EQ(names.count(OWN_CLIENT), 0U);
}

TEST_F(CollectRos2ServiceNamesTest, services_of_every_node_but_self)
{
  using Srv = rcl_interfaces::srv::GetParameters;
  const auto handle = [](const std::shared_ptr<Srv::Request>, std::shared_ptr<Srv::Response>) {};
  auto plain = plain_->create_service<Srv>(PLAIN_SERVICE, handle);
  auto bridge = bridge_->create_service<Srv>(BRIDGE_SERVICE, handle);
  auto own = self_->create_service<Srv>(OWN_SERVICE_OF_SELF, handle);

  const auto names = collect_until(false, false, {PLAIN_SERVICE, BRIDGE_SERVICE});
  EXPECT_EQ(names.count(PLAIN_SERVICE), 1U);
  EXPECT_EQ(names.count(BRIDGE_SERVICE), 1U);
  EXPECT_EQ(names.count(OWN_SERVICE_OF_SELF), 0U);
}

TEST_F(CollectRos2ServiceNamesTest, returns_empty_for_a_null_node)
{
  EXPECT_TRUE(agnocast::collect_ros2_service_names(nullptr, true, true).empty());
}

}  // namespace
