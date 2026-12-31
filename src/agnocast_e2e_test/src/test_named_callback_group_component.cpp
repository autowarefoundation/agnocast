#include <agnocast/cie_client_utils.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <chrono>

namespace agnocast_e2e_test
{

// One node with every kind of callback group ID: two named groups, an unnamed group with a timer,
// and the default group.
class TestNamedCallbackGroupComponent : public rclcpp::Node
{
public:
  explicit TestNamedCallbackGroupComponent(const rclcpp::NodeOptions & options)
  : Node("test_named_callback_group_component", options)
  {
    exact_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    agnocast::set_callback_group_name(this, exact_group_, "exact");
    exact_timer_ = create_wall_timer(std::chrono::milliseconds(100), []() {}, exact_group_);

    wild_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    agnocast::set_callback_group_name(this, wild_group_, "wild");
    wild_timer_ = create_wall_timer(std::chrono::milliseconds(200), []() {}, wild_group_);

    unnamed_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    unnamed_timer_ = create_wall_timer(std::chrono::milliseconds(300), []() {}, unnamed_group_);

    RCLCPP_INFO(get_logger(), "TestNamedCallbackGroupComponent initialized");
  }

private:
  rclcpp::CallbackGroup::SharedPtr exact_group_;
  rclcpp::TimerBase::SharedPtr exact_timer_;
  rclcpp::CallbackGroup::SharedPtr wild_group_;
  rclcpp::TimerBase::SharedPtr wild_timer_;
  rclcpp::CallbackGroup::SharedPtr unnamed_group_;
  rclcpp::TimerBase::SharedPtr unnamed_timer_;
};

}  // namespace agnocast_e2e_test

RCLCPP_COMPONENTS_REGISTER_NODE(agnocast_e2e_test::TestNamedCallbackGroupComponent)
