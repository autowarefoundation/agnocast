#include "agnocast/agnocast.hpp"
#include "agnocast/node/agnocast_context.hpp"
#include "agnocast/node/agnocast_node.hpp"
#include "agnocast/node/agnocast_only_single_threaded_executor.hpp"
#include "agnocast/node/agnocast_rosout.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/parameter.hpp"

#include <rcl_interfaces/msg/log.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace
{
void reset_context_for_test()
{
  std::lock_guard<std::mutex> lock(agnocast::g_context_mtx);
  agnocast::g_context = agnocast::Context{};
}

// Initialize the agnocast context with a process-global `use_sim_time:=true` override.
void init_with_global_use_sim_time()
{
  const char * argv[] = {"test_agnocast_node", "--ros-args", "-p", "use_sim_time:=true"};
  agnocast::init(static_cast<int>(sizeof(argv) / sizeof(argv[0])), argv);
}

std::size_t count_callback_groups(const std::shared_ptr<agnocast::Node> & node)
{
  std::size_t count = 0;
  node->for_each_callback_group([&count](const rclcpp::CallbackGroup::SharedPtr &) { ++count; });
  return count;
}
}  // namespace

// SetUp/TearDown only manage the agnocast context lifecycle; each test calls agnocast::init()
// itself so that tests needing process-global arguments can supply their own argv.
class AgnocastNodeConstructionTest : public ::testing::Test
{
protected:
  void SetUp() override { reset_context_for_test(); }

  void TearDown() override
  {
    if (agnocast::ok()) {
      agnocast::shutdown();
    }
    reset_context_for_test();
  }
};

TEST_F(AgnocastNodeConstructionTest, construct_with_parameter_services_enabled)
{
  agnocast::init(0, nullptr);

  rclcpp::NodeOptions options;
  options.start_parameter_services(true);
  EXPECT_NO_THROW(
    { auto node = std::make_shared<agnocast::Node>("test_node_param_srv_on", options); });
}

TEST_F(AgnocastNodeConstructionTest, construct_with_parameter_services_disabled)
{
  agnocast::init(0, nullptr);

  rclcpp::NodeOptions options;
  options.start_parameter_services(false);
  EXPECT_NO_THROW(
    { auto node = std::make_shared<agnocast::Node>("test_node_param_srv_off", options); });
}

TEST_F(AgnocastNodeConstructionTest, construct_with_default_options)
{
  agnocast::init(0, nullptr);

  EXPECT_NO_THROW({ auto node = std::make_shared<agnocast::Node>("test_node_default"); });
}

// Verifies that agnocast::Node honors NodeOptions::use_global_arguments() when resolving
// parameter overrides. A process-global override (here use_sim_time, which the CIE client
// nodes must not inherit) should leak into the node only when use_global_arguments is true.
TEST_F(AgnocastNodeConstructionTest, use_global_arguments_true_inherits_global_use_sim_time)
{
  init_with_global_use_sim_time();

  rclcpp::NodeOptions options;
  options.use_global_arguments(true);
  auto node = std::make_shared<agnocast::Node>("test_node_global_args_on", options);

  EXPECT_TRUE(node->get_parameter("use_sim_time").as_bool());
}

TEST_F(AgnocastNodeConstructionTest, use_global_arguments_false_ignores_global_use_sim_time)
{
  init_with_global_use_sim_time();

  rclcpp::NodeOptions options;
  options.use_global_arguments(false);
  auto node = std::make_shared<agnocast::Node>("test_node_global_args_off", options);

  EXPECT_FALSE(node->get_parameter("use_sim_time").as_bool());
}

// Verifies that agnocast::Node forwards NodeOptions::allow_undeclared_parameters() to
// NodeParameters: getting an undeclared parameter throws only when the option is false.
TEST_F(AgnocastNodeConstructionTest, allow_undeclared_parameters_true_permits_undeclared_get)
{
  agnocast::init(0, nullptr);

  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(true);
  auto node = std::make_shared<agnocast::Node>("test_node_allow_undeclared_on", options);

  EXPECT_NO_THROW({ node->get_parameter("undeclared_param"); });
}

TEST_F(AgnocastNodeConstructionTest, allow_undeclared_parameters_false_rejects_undeclared_get)
{
  agnocast::init(0, nullptr);

  rclcpp::NodeOptions options;
  options.allow_undeclared_parameters(false);
  auto node = std::make_shared<agnocast::Node>("test_node_allow_undeclared_off", options);

  EXPECT_THROW(
    { node->get_parameter("undeclared_param"); },
    rclcpp::exceptions::ParameterNotDeclaredException);
}

// Verifies that agnocast::Node forwards
// NodeOptions::automatically_declare_parameters_from_overrides() to NodeParameters: overrides that
// no declare_parameter() call claimed become declared parameters, so prefix lookups find them.
TEST_F(AgnocastNodeConstructionTest, automatically_declare_parameters_from_overrides_declares_them)
{
  // Arrange
  agnocast::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.parameter_overrides(
    {rclcpp::Parameter("group.first", 1), rclcpp::Parameter("group.second", "two")});

  // Act
  auto node = std::make_shared<agnocast::Node>("test_node_auto_declare_on", options);

  // Assert: the overrides are declared and keep their values.
  EXPECT_EQ(node->get_parameter("group.first").as_int(), 1);
  EXPECT_EQ(node->get_parameter("group.second").as_string(), "two");

  // Assert: the point of the option is that a caller which does not know the names can still
  // enumerate them, with the prefix stripped from the keys.
  std::map<std::string, rclcpp::Parameter> values;
  ASSERT_TRUE(node->get_parameters("group", values));
  ASSERT_EQ(values.size(), 2u);
  EXPECT_EQ(values.at("first").as_int(), 1);
  EXPECT_EQ(values.at("second").as_string(), "two");
}

// Overrides are declared with a dynamically typed descriptor, so a later set() may change the type.
TEST_F(
  AgnocastNodeConstructionTest, automatically_declare_parameters_from_overrides_uses_dynamic_typing)
{
  // Arrange
  agnocast::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.parameter_overrides({rclcpp::Parameter("group.first", 1)});
  auto node = std::make_shared<agnocast::Node>("test_node_auto_declare_dynamic", options);

  // Act
  const auto descriptor = node->describe_parameter("group.first");

  // Assert
  EXPECT_TRUE(descriptor.dynamic_typing);
}

TEST_F(AgnocastNodeConstructionTest, automatically_declare_parameters_from_overrides_off_by_default)
{
  // Arrange
  agnocast::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("group.first", 1)});

  // Act
  auto node = std::make_shared<agnocast::Node>("test_node_auto_declare_off", options);

  // Assert: the override was resolved but never declared, so it is invisible to lookups.
  EXPECT_FALSE(node->has_parameter("group.first"));
  std::map<std::string, rclcpp::Parameter> values;
  EXPECT_FALSE(node->get_parameters("group", values));
  EXPECT_TRUE(values.empty());
}

// agnocast::Node must forward `options.use_clock_thread()` to NodeTimeSource, which creates
// a dedicated clock callback group only when it is true. These tests pin that by counting
// callback groups. `use_sim_time` is enabled to trigger the clock subscription setup.

TEST_F(AgnocastNodeConstructionTest, clock_thread_disabled_skips_clock_callback_group)
{
  agnocast::init(0, nullptr);

  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  options.use_clock_thread(false);

  auto node = std::make_shared<agnocast::Node>("test_node_clock_thread_off", options);

  // Only the default callback group exists; no dedicated clock callback group is created.
  EXPECT_EQ(count_callback_groups(node), 1u);
}

TEST_F(AgnocastNodeConstructionTest, clock_thread_enabled_creates_clock_callback_group)
{
  agnocast::init(0, nullptr);

  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  options.use_clock_thread(true);

  auto node = std::make_shared<agnocast::Node>("test_node_clock_thread_on", options);

  // The default callback group plus the dedicated clock callback group.
  EXPECT_EQ(count_callback_groups(node), 2u);
}

// The logger name must be the one rclcpp gives a node of the same name and namespace.
TEST_F(AgnocastNodeConstructionTest, logger_name_includes_the_namespace)
{
  agnocast::init(0, nullptr);

  const auto logger_name = [](const std::string & ns) {
    agnocast::Node node("foo", ns);
    EXPECT_STREQ(
      node.get_node_logging_interface()->get_logger_name(), node.get_logger().get_name());
    return std::string(node.get_logger().get_name());
  };
  EXPECT_EQ(logger_name(""), "foo");
  EXPECT_EQ(logger_name("/"), "foo");
  EXPECT_EQ(logger_name("a"), "a.foo");
  EXPECT_EQ(logger_name("/a/b"), "a.b.foo");
}

TEST_F(AgnocastNodeConstructionTest, logger_name_uses_the_remapped_name_and_namespace)
{
  const char * argv[] = {"test", "--ros-args", "-r", "__node:=bar", "-r", "__ns:=/x/y"};
  agnocast::init(6, argv);

  const agnocast::Node node("foo", "/a");
  EXPECT_STREQ(node.get_logger().get_name(), "x.y.bar");
}

// =========================================
// Per-node rosout publisher tests
// =========================================

class AgnocastNodeRosoutTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const char * argv[] = {"test", "--ros-args", "--enable-rosout-logs"};
    int argc = 3;
    agnocast::init(argc, const_cast<char **>(argv));
  }

  void TearDown() override { agnocast::shutdown(); }
};

TEST_F(AgnocastNodeRosoutTest, each_node_registers_its_own_publisher)
{
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 0u);

  auto node_a = std::make_shared<agnocast::Node>("rosout_node_a");
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 1u);

  auto node_b = std::make_shared<agnocast::Node>("rosout_node_b");
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 2u);
}

TEST_F(AgnocastNodeRosoutTest, destroying_node_removes_its_publisher)
{
  auto node_a = std::make_shared<agnocast::Node>("rosout_destroy_a");
  auto node_b = std::make_shared<agnocast::Node>("rosout_destroy_b");
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 2u);

  node_a.reset();
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 1u);

  node_b.reset();
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 0u);
}

TEST_F(AgnocastNodeRosoutTest, no_rosout_flag_registers_no_publisher)
{
  agnocast::shutdown();
  agnocast::init(0, nullptr);

  auto node = std::make_shared<agnocast::Node>("rosout_no_flag_node");
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 0u);
}

TEST_F(AgnocastNodeRosoutTest, enable_rosout_option_false_registers_no_publisher)
{
  auto node = std::make_shared<agnocast::Node>(
    "rosout_opt_out_node", rclcpp::NodeOptions().enable_rosout(false));
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 0u);
}

class AgnocastNodeRosoutReceiveTest : public AgnocastNodeRosoutTest
{
protected:
  using Log = rcl_interfaces::msg::Log;

  void SetUp() override
  {
    AgnocastNodeRosoutTest::SetUp();
    listener_ = std::make_shared<agnocast::Node>(
      "rosout_listener", rclcpp::NodeOptions().enable_rosout(false));
    subscription_ = listener_->create_subscription<Log>(
      "/rosout", rclcpp::RosoutQoS(), [this](const agnocast::ipc_shared_ptr<Log> & msg) {
        std::lock_guard<std::mutex> lock(mtx_);
        received_.push_back(*msg);
      });
    executor_ = std::make_unique<agnocast::AgnocastOnlySingleThreadedExecutor>();
    executor_->add_node(listener_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });
  }

  void TearDown() override
  {
    executor_->cancel();
    spin_thread_.join();
    executor_.reset();
    subscription_.reset();
    listener_.reset();
    AgnocastNodeRosoutTest::TearDown();
  }

  // Number of received logs of the logger. Waits until there are at least `expected` of them.
  size_t wait_for_logs(const std::string & logger_name, size_t expected)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    size_t count = 0;
    do {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      std::lock_guard<std::mutex> lock(mtx_);
      count = std::count_if(received_.begin(), received_.end(), [&](const Log & log) {
        return log.name == logger_name;
      });
    } while (count < expected && std::chrono::steady_clock::now() < deadline);
    return count;
  }

  std::mutex mtx_;
  std::vector<Log> received_;

private:
  std::shared_ptr<agnocast::Node> listener_;
  agnocast::Subscription<Log>::SharedPtr subscription_;
  std::unique_ptr<agnocast::AgnocastOnlySingleThreadedExecutor> executor_;
  std::thread spin_thread_;
};

TEST_F(AgnocastNodeRosoutReceiveTest, log_is_published_with_its_contents)
{
  auto node = std::make_shared<agnocast::Node>("rosout_talker");
  RCLCPP_WARN(node->get_logger(), "value=%d %s", 42, "text");

  ASSERT_EQ(wait_for_logs("rosout_talker", 1), 1u);
  std::lock_guard<std::mutex> lock(mtx_);
  const auto log = std::find_if(
    received_.begin(), received_.end(), [](const Log & l) { return l.name == "rosout_talker"; });
  EXPECT_EQ(log->msg, "value=42 text");
  EXPECT_EQ(static_cast<int>(log->level), static_cast<int>(Log::WARN));
  EXPECT_NE(log->file.find("test_agnocast_node.cpp"), std::string::npos);
  EXPECT_GT(log->line, 0u);
  EXPECT_GT(log->stamp.sec, 0);
}

TEST_F(AgnocastNodeRosoutReceiveTest, logs_of_concurrent_threads_are_all_published)
{
  constexpr size_t THREADS = 4;
  constexpr size_t LOGS_PER_THREAD = 50;
  auto node = std::make_shared<agnocast::Node>(
    "rosout_concurrent", rclcpp::NodeOptions().rosout_qos(rclcpp::RosoutQoS().keep_last(1000)));

  std::vector<std::thread> threads;
  for (size_t t = 0; t < THREADS; t++) {
    threads.emplace_back([&node]() {
      for (size_t i = 0; i < LOGS_PER_THREAD; i++) {
        RCLCPP_INFO(node->get_logger(), "log %zu", i);
      }
    });
  }
  for (auto & thread : threads) {
    thread.join();
  }

  EXPECT_EQ(
    wait_for_logs("rosout_concurrent", THREADS * LOGS_PER_THREAD), THREADS * LOGS_PER_THREAD);
}

TEST_F(AgnocastNodeRosoutReceiveTest, nodes_with_the_same_logger_name_do_not_affect_each_other)
{
  auto node_a = std::make_shared<agnocast::Node>("rosout_same", "/ns");
  auto node_b = std::make_shared<agnocast::Node>("rosout_same", "/ns");
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 2u);

  node_a.reset();
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 1u);
  RCLCPP_INFO(node_b->get_logger(), "still published");

  EXPECT_EQ(wait_for_logs("ns.rosout_same", 1), 1u);
}

TEST_F(AgnocastNodeRosoutReceiveTest, logs_of_nodes_in_different_namespaces_can_be_told_apart)
{
  auto node_a = std::make_shared<agnocast::Node>("rosout_ns", "/a");
  auto node_b = std::make_shared<agnocast::Node>("rosout_ns", "/a/b");
  RCLCPP_INFO(node_a->get_logger(), "log");
  RCLCPP_INFO(node_b->get_logger(), "log");

  EXPECT_EQ(wait_for_logs("a.rosout_ns", 1), 1u);
  EXPECT_EQ(wait_for_logs("a.b.rosout_ns", 1), 1u);
}

TEST_F(AgnocastNodeRosoutReceiveTest, child_logger_logs_are_published)
{
  auto node = std::make_shared<agnocast::Node>("rosout_parent", "/a");
  RCLCPP_INFO(node->get_logger().get_child("child"), "log");
  RCLCPP_INFO(node->get_logger().get_child("child").get_child("grandchild"), "log");
  // Not children: they only share the beginning of the name, or have no registered ancestor.
  RCLCPP_INFO(rclcpp::get_logger("a.rosout_parent_2"), "log");
  RCLCPP_INFO(rclcpp::get_logger("a"), "log");
  RCLCPP_INFO(node->get_logger(), "last");

  EXPECT_EQ(wait_for_logs("a.rosout_parent.child", 1), 1u);
  EXPECT_EQ(wait_for_logs("a.rosout_parent.child.grandchild", 1), 1u);
  EXPECT_EQ(wait_for_logs("a.rosout_parent", 1), 1u);
  EXPECT_EQ(wait_for_logs("a.rosout_parent_2", 0), 0u);
  EXPECT_EQ(wait_for_logs("a", 0), 0u);
}

TEST_F(AgnocastNodeRosoutReceiveTest, nodes_can_be_destroyed_while_logging)
{
  std::atomic<bool> stop{false};
  std::thread logging_thread([&stop]() {
    const auto logger = rclcpp::get_logger("rosout_churn");
    while (!stop.load()) {
      RCLCPP_INFO(logger, "log");
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  });
  for (int i = 0; i < 50; i++) {
    auto node = std::make_shared<agnocast::Node>("rosout_churn");
  }
  stop.store(true);
  logging_thread.join();
  EXPECT_EQ(agnocast::get_rosout_publisher_count(), 0u);
}
