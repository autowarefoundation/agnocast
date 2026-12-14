#pragma once

#include "rcl_interfaces/msg/list_parameters_result.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/node_interfaces/node_parameters.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/version.h"

#include <rcl/arguments.h>

#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace agnocast
{

class Node;
class ParameterService;

}  // namespace agnocast

namespace agnocast::node_interfaces
{

using rclcpp::node_interfaces::ParameterInfo;
using rclcpp::node_interfaces::ParameterMutationRecursionGuard;

class NodeParameters : public rclcpp::node_interfaces::NodeParametersInterface
{
public:
  using SharedPtr = std::shared_ptr<NodeParameters>;
  using WeakPtr = std::weak_ptr<NodeParameters>;
  using CallbacksContainerType =
    std::list<rclcpp::node_interfaces::OnSetParametersCallbackHandle::WeakPtr>;

  /// Constructor.
  /**
   * If using automatically_declare_parameters_from_overrides, overrides of
   * get_parameter_overrides(), has_parameter(), declare_parameter() will not be respected.
   * If this is an issue, pass false for automatically_declare_parameters_from_overrides and
   * invoke perform_automatically_declare_parameters_from_overrides() manually after construction.
   */
  explicit NodeParameters(
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base,
    const std::vector<rclcpp::Parameter> & parameter_overrides, const rcl_arguments_t * local_args,
    bool use_global_arguments = true, bool allow_undeclared_parameters = false,
    bool automatically_declare_parameters_from_overrides = false);

  virtual ~NodeParameters() = default;

  const rclcpp::ParameterValue & declare_parameter(
    const std::string & name, const rclcpp::ParameterValue & default_value,
    const rcl_interfaces::msg::ParameterDescriptor & parameter_descriptor =
      rcl_interfaces::msg::ParameterDescriptor(),
    bool ignore_override = false) override;

  const rclcpp::ParameterValue & declare_parameter(
    const std::string & name, rclcpp::ParameterType type,
    const rcl_interfaces::msg::ParameterDescriptor & parameter_descriptor =
      rcl_interfaces::msg::ParameterDescriptor(),
    bool ignore_override = false) override;

  void undeclare_parameter(const std::string & name) override;

  bool has_parameter(const std::string & name) const override;

  std::vector<rcl_interfaces::msg::SetParametersResult> set_parameters(
    const std::vector<rclcpp::Parameter> & parameters) override;

  rcl_interfaces::msg::SetParametersResult set_parameters_atomically(
    const std::vector<rclcpp::Parameter> & parameters) override;

  std::vector<rclcpp::Parameter> get_parameters(
    const std::vector<std::string> & names) const override;

  rclcpp::Parameter get_parameter(const std::string & name) const override;

  bool get_parameter(const std::string & name, rclcpp::Parameter & parameter) const override;

  bool get_parameters_by_prefix(
    const std::string & prefix,
    std::map<std::string, rclcpp::Parameter> & parameters) const override;

  std::vector<rcl_interfaces::msg::ParameterDescriptor> describe_parameters(
    const std::vector<std::string> & names) const override;

  std::vector<uint8_t> get_parameter_types(const std::vector<std::string> & names) const override;

  rcl_interfaces::msg::ListParametersResult list_parameters(
    const std::vector<std::string> & prefixes, uint64_t depth) const override;

  // rclcpp 28+ (Jazzy) renamed OnParametersSetCallbackType to OnSetParametersCallbackType
  // and removed the old name from NodeParametersInterface. Humble uses rclcpp 16.x.
#if RCLCPP_VERSION_MAJOR >= 28
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr add_on_set_parameters_callback(
    OnSetParametersCallbackType callback) override;
#else
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr add_on_set_parameters_callback(
    OnParametersSetCallbackType callback) override;
#endif

  void remove_on_set_parameters_callback(
    const rclcpp::node_interfaces::OnSetParametersCallbackHandle * const handler) override;

  // rclcpp 28+ (Jazzy) added pre/post set parameters callbacks to NodeParametersInterface.
#if RCLCPP_VERSION_MAJOR >= 28
  rclcpp::node_interfaces::PreSetParametersCallbackHandle::SharedPtr
  add_pre_set_parameters_callback(PreSetParametersCallbackType callback) override;

  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr
  add_post_set_parameters_callback(PostSetParametersCallbackType callback) override;

  void remove_pre_set_parameters_callback(
    const rclcpp::node_interfaces::PreSetParametersCallbackHandle * const handler) override;

  void remove_post_set_parameters_callback(
    const rclcpp::node_interfaces::PostSetParametersCallbackHandle * const handler) override;
#endif

  const std::map<std::string, rclcpp::ParameterValue> & get_parameter_overrides() const override;

  // rclcpp 29.5 added this method to NodeParametersInterface.
#if RCLCPP_VERSION_GTE(29, 5, 0)
  void enable_parameter_modification() override;
#endif

protected:
  void perform_automatically_declare_parameters_from_overrides();

private:
  friend class agnocast::Node;
  void start_parameter_services(agnocast::Node * node);

  rclcpp::node_interfaces::NodeBaseInterface::SharedPtr node_base_;

  mutable std::recursive_mutex parameters_mutex_;

  // There are times when we don't want to allow modifications to parameters
  // (particularly when a set_parameter callback tries to call set_parameter,
  // declare_parameter, etc).  In those cases, this will be set to false.
  bool parameter_modification_enabled_{true};

  std::map<std::string, rclcpp::ParameterValue> parameter_overrides_;
  std::map<std::string, ParameterInfo> parameters_;

  CallbacksContainerType on_parameters_set_callback_container_;

  bool allow_undeclared_ = false;

  std::shared_ptr<ParameterService> parameter_service_;
};

}  // namespace agnocast::node_interfaces
