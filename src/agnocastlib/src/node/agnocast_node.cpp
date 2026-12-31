#include "agnocast/node/agnocast_node.hpp"

#include "agnocast/agnocast_tracepoint_wrapper.h"
#include "agnocast/node/agnocast_arguments.hpp"
#include "agnocast/node/agnocast_context.hpp"
#include "agnocast/node/agnocast_rosout.hpp"

#include <rcl/time.h>

namespace agnocast
{

Node::Node(const std::string & node_name, const rclcpp::NodeOptions & options)
: Node(node_name, "", options)
{
}

Node::Node(
  const std::string & node_name, const std::string & namespace_,
  const rclcpp::NodeOptions & options)
: local_args_(parse_arguments(options.arguments())),
  node_base_(std::make_shared<node_interfaces::NodeBase>(
    node_name, namespace_, options.context(), local_args_.get(), options.use_global_arguments(),
    options.use_intra_process_comms(), options.enable_topic_statistics())),
  logger_(rclcpp::get_logger(node_base_->get_logger_name())),
  node_graph_(std::make_shared<node_interfaces::NodeGraph>(node_base_)),
  node_topics_(std::make_shared<node_interfaces::NodeTopics>(node_base_)),
  node_services_(std::make_shared<node_interfaces::NodeServices>(node_base_)),
  node_parameters_(std::make_shared<node_interfaces::NodeParameters>(
    node_base_, options.parameter_overrides(), local_args_.get(), options.use_global_arguments(),
    options.allow_undeclared_parameters(),
    options.automatically_declare_parameters_from_overrides())),
  node_clock_(std::make_shared<node_interfaces::NodeClock>(RCL_ROS_TIME)),
  node_time_source_(std::make_shared<node_interfaces::NodeTimeSource>(
    node_clock_, this, options.clock_qos(), options.use_clock_thread())),
  node_logging_(std::make_shared<node_interfaces::NodeLogging>(logger_))
{
  if (options.start_parameter_services()) {
    node_parameters_->start_parameter_services(this);
  }

  // Set up per-node /rosout publisher if --enable-rosout-logs was specified.
  // Must be after node_base_, node_topics_, and node_parameters_ are initialized
  // (required by the publisher constructor).
  if (g_context.is_rosout_enabled()) {
    setup_rosout_handler(this, options.rosout_qos());
  }

  TRACEPOINT(
    agnocast_node_init, static_cast<const void *>(node_base_.get()), this->get_name().c_str(),
    this->get_namespace().c_str());
}

Node::~Node()
{
  if (g_context.is_rosout_enabled()) {
    teardown_rosout_handler(this);
  }
}

}  // namespace agnocast
