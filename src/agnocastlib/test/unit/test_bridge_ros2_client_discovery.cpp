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

#include <chrono>
#include <memory>
#include <string>
#include <thread>

namespace
{

constexpr const char * PLAIN_CLIENT = "/agnocast_service_endpoint_test/plain_client";
constexpr const char * BRIDGE_CLIENT = "/agnocast_service_endpoint_test/bridge_client";
constexpr const char * OWN_CLIENT = "/agnocast_service_endpoint_test/own_client";
constexpr const char * PLAIN_SERVICE = "/agnocast_service_endpoint_test/plain_service";
constexpr const char * BRIDGE_SERVICE = "/agnocast_service_endpoint_test/bridge_service";
constexpr const char * OWN_SERVICE_OF_SELF = "/agnocast_service_endpoint_test/own_service";

class HasRos2ServiceEndpointTest : public ::testing::Test
{
protected:
  using Srv = rcl_interfaces::srv::GetParameters;

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    self_ = std::make_shared<rclcpp::Node>("agnocast_bridge_node_service_endpoint_test_self");
    plain_ = std::make_shared<rclcpp::Node>("agnocast_service_endpoint_test_plain");
    // The node of another bridge manager.
    bridge_ = std::make_shared<rclcpp::Node>("agnocast_bridge_node_service_endpoint_test_other");
  }

  void TearDown() override
  {
    bridge_.reset();
    plain_.reset();
    self_.reset();
    rclcpp::shutdown();
  }

  bool has(const std::string & service, const bool client, const bool skip_bridges) const
  {
    return agnocast::has_ros2_service_endpoint(*self_, service, client, skip_bridges);
  }

  // Graph updates are asynchronous: waits until the endpoint shows up.
  bool shows_up(const std::string & service, const bool client, const bool skip_bridges) const
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!has(service, client, skip_bridges)) {
      if (std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return true;
  }

  // Waits until the graph has the request topic's endpoint, whichever node holds it, so that its
  // absence from has_ros2_service_endpoint() is a real exclusion.
  bool in_graph(const std::string & service, const bool client) const
  {
    const std::string topic = agnocast::ros2_service_request_topic(service);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while ((client ? self_->get_publishers_info_by_topic(topic, true)
                   : self_->get_subscriptions_info_by_topic(topic, true))
             .empty()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return true;
  }

  rclcpp::Node::SharedPtr self_;
  rclcpp::Node::SharedPtr plain_;
  rclcpp::Node::SharedPtr bridge_;
};

TEST_F(HasRos2ServiceEndpointTest, clients_without_the_bridges)
{
  auto plain = plain_->create_client<Srv>(PLAIN_CLIENT);
  auto bridge = bridge_->create_client<Srv>(BRIDGE_CLIENT);
  auto own = self_->create_client<Srv>(OWN_CLIENT);

  EXPECT_TRUE(shows_up(PLAIN_CLIENT, true, true));
  EXPECT_TRUE(shows_up(BRIDGE_CLIENT, true, false));
  EXPECT_FALSE(has(BRIDGE_CLIENT, true, true));
  ASSERT_TRUE(in_graph(OWN_CLIENT, true));
  EXPECT_FALSE(has(OWN_CLIENT, true, false));
  // A client is not a service.
  EXPECT_FALSE(has(PLAIN_CLIENT, false, false));
}

TEST_F(HasRos2ServiceEndpointTest, services_of_every_node_but_self)
{
  const auto handle = [](const std::shared_ptr<Srv::Request>, std::shared_ptr<Srv::Response>) {};
  auto plain = plain_->create_service<Srv>(PLAIN_SERVICE, handle);
  auto bridge = bridge_->create_service<Srv>(BRIDGE_SERVICE, handle);
  auto own = self_->create_service<Srv>(OWN_SERVICE_OF_SELF, handle);

  EXPECT_TRUE(shows_up(PLAIN_SERVICE, false, false));
  EXPECT_TRUE(shows_up(BRIDGE_SERVICE, false, false));
  ASSERT_TRUE(in_graph(OWN_SERVICE_OF_SELF, false));
  EXPECT_FALSE(has(OWN_SERVICE_OF_SELF, false, false));
  // A service is not a client.
  EXPECT_FALSE(has(PLAIN_SERVICE, true, false));
}

// The bridge manager asks about a service only when its request topic is in the list of the topics.
TEST_F(HasRos2ServiceEndpointTest, request_topic_is_in_the_topic_list)
{
  const auto listed = [this](const std::string & service) {
    const auto topics = self_->get_node_graph_interface()->get_topic_names_and_types(true);
    return topics.count(agnocast::ros2_service_request_topic(service)) > 0;
  };
  const auto handle = [](const std::shared_ptr<Srv::Request>, std::shared_ptr<Srv::Response>) {};
  auto client = plain_->create_client<Srv>(PLAIN_CLIENT);
  auto service = plain_->create_service<Srv>(PLAIN_SERVICE, handle);

  ASSERT_TRUE(shows_up(PLAIN_CLIENT, true, true));
  ASSERT_TRUE(shows_up(PLAIN_SERVICE, false, false));
  EXPECT_TRUE(listed(PLAIN_CLIENT));
  EXPECT_TRUE(listed(PLAIN_SERVICE));
  EXPECT_FALSE(listed("/agnocast_service_endpoint_test/nobody"));
}

// ROS 2 allows two nodes of one name, and a query by node name answers for one of them only when
// they are in different processes. Each node has its own context here, which stands for its own
// process.
TEST_F(HasRos2ServiceEndpointTest, clients_of_both_nodes_that_share_a_name)
{
  const auto make_node = [](const rclcpp::Context::SharedPtr & context) {
    context->init(0, nullptr);
    return std::make_shared<rclcpp::Node>(
      "agnocast_service_endpoint_test_namesake", rclcpp::NodeOptions().context(context));
  };
  const auto first_context = std::make_shared<rclcpp::Context>();
  const auto second_context = std::make_shared<rclcpp::Context>();
  {
    const auto first = make_node(first_context);
    const auto second = make_node(second_context);
    const auto client_of_first = first->create_client<Srv>("/agnocast_service_endpoint_test/first");
    const auto client_of_second =
      second->create_client<Srv>("/agnocast_service_endpoint_test/second");

    EXPECT_TRUE(shows_up("/agnocast_service_endpoint_test/first", true, true));
    EXPECT_TRUE(shows_up("/agnocast_service_endpoint_test/second", true, true));
  }
  first_context->shutdown("the test is over");
  second_context->shutdown("the test is over");
}

}  // namespace
