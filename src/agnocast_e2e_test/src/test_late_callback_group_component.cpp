#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <chrono>

namespace agnocast_e2e_test
{

// Creates a callback group and a timer in it from a timer callback, i.e. after the component has
// been loaded, so that the container has to pick the group up in its periodic monitor.
class TestLateCallbackGroupComponent : public rclcpp::Node
{
public:
  explicit TestLateCallbackGroupComponent(const rclcpp::NodeOptions & options)
  : Node("test_late_callback_group_component", options)
  {
    creator_timer_ = this->create_wall_timer(std::chrono::milliseconds(500), [this]() {
      creator_timer_->cancel();

      late_callback_group_ =
        this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      late_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        [this]() {
          // Not RCLCPP_INFO_ONCE: its flag is per call site, so it would stay set after this
          // component is unloaded and loaded again.
          if (!late_timer_fired_) {
            late_timer_fired_ = true;
            RCLCPP_INFO(this->get_logger(), "Late callback group timer fired");
          }
        },
        late_callback_group_);
    });

    RCLCPP_INFO(this->get_logger(), "TestLateCallbackGroupComponent initialized");
  }

private:
  rclcpp::TimerBase::SharedPtr creator_timer_;
  rclcpp::CallbackGroup::SharedPtr late_callback_group_;
  rclcpp::TimerBase::SharedPtr late_timer_;
  bool late_timer_fired_{false};
};

}  // namespace agnocast_e2e_test

RCLCPP_COMPONENTS_REGISTER_NODE(agnocast_e2e_test::TestLateCallbackGroupComponent)
