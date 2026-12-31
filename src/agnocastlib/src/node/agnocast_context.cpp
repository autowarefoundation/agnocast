#include "agnocast/node/agnocast_context.hpp"

#include "agnocast/agnocast_tracepoint_wrapper.h"
#include "agnocast/node/agnocast_rosout.hpp"
#include "agnocast_signal_handler.hpp"

#include <rcl/arguments.h>
#include <rcl/error_handling.h>
#include <rcl/logging.h>
#include <rcutils/logging.h>
#include <rcutils/logging_macros.h>

namespace agnocast
{

Context g_context;
std::mutex g_context_mtx;

void Context::init(int argc, char const * const * argv)
{
  if (initialized_) {
    return;
  }

  // Copy argv into a safe container to avoid pointer arithmetic
  std::vector<std::string> args;
  args.reserve(static_cast<size_t>(argc));
  for (int i = 0; i < argc; ++i) {
    args.emplace_back(argv[i]);  // NOLINT(cppcoreguidelines-pro-bounds-pointer-arithmetic)
  }

  parsed_arguments_ = parse_arguments(args);

  // Detect --enable-rosout-logs / --disable-rosout-logs within the --ros-args scope. The last one
  // wins, as in rcl. There is no public rcl API to get this flag from rcl_arguments_t, so argv is
  // scanned directly.
  // Unlike in rclcpp, rosout is off by default. Reset here so that a later init() does not keep the
  // value of an earlier one.
  enable_rosout_logs_ = false;
  bool in_ros_args = false;
  for (const auto & arg : args) {
    if (arg == "--ros-args") {
      in_ros_args = true;
    } else if (arg == "--") {
      in_ros_args = false;
    } else if (in_ros_args && arg == "--enable-rosout-logs") {
      enable_rosout_logs_ = true;
    } else if (in_ros_args && arg == "--disable-rosout-logs") {
      enable_rosout_logs_ = false;
    }
  }

  // Initialize rcl logging so that RCLCPP_INFO/WARN/etc. are written to
  // ~/.ros/log/ files via rcl_logging_spdlog, matching rclcpp::init() behavior.
  // This also applies --log-level from parsed_arguments_ via
  // rcl_arguments_get_log_levels() internally.
  // rcl_logging_configure_with_output_handler reads --disable-stdout-logs and
  // --disable-external-lib-logs from parsed_arguments_ and registers only the
  // enabled sub-handlers inside rcl_logging_multiple_output_handler, so stdout
  // can be suppressed while file logging via spdlog is preserved.
  // rcl's own rosout sub-handler only publishes for rcl_node_t, which agnocast::Node does not have,
  // so with rosout enabled, rcl's handler is wrapped in one that publishes for agnocast::Node.
  rcl_allocator_t allocator = rcl_get_default_allocator();
  rcl_ret_t ret = rcl_logging_configure_with_output_handler(
    parsed_arguments_.get(), &allocator,
    enable_rosout_logs_ ? rosout_output_handler : rcl_logging_multiple_output_handler);
  if (ret != RCL_RET_OK) {
    RCUTILS_LOG_ERROR_NAMED(
      "agnocast", "Failed to configure logging: %s", rcl_get_error_string().str);
    rcl_reset_error();
  }

  initialized_ = true;
  TRACEPOINT(agnocast_init, static_cast<const void *>(this));
}

void Context::shutdown()
{
  if (!initialized_) {
    return;
  }
  initialized_ = false;
}

void init(int argc, char const * const * argv)
{
  {
    std::lock_guard<std::mutex> lock(g_context_mtx);
    g_context.init(argc, argv);
  }
  SignalHandler::install();
}

void shutdown()
{
  {
    std::lock_guard<std::mutex> lock(g_context_mtx);
    g_context.shutdown();
  }

  SignalHandler::notify_all_executors();
  SignalHandler::uninstall();
  clear_rosout_publishers();

  rcl_ret_t ret = rcl_logging_fini();
  if (ret != RCL_RET_OK) {
    RCUTILS_LOG_ERROR_NAMED(
      "agnocast", "Failed to finalize logging: %s", rcl_get_error_string().str);
    rcl_reset_error();
  }
}

bool ok()
{
  std::lock_guard<std::mutex> lock(g_context_mtx);
  return g_context.is_initialized();
}

}  // namespace agnocast
