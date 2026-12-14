#include "agnocast/agnocast_tracepoint_wrapper.h"

// clang-format off

#ifndef TRACETOOLS_DISABLED

// Humble's tracetools has no TRACETOOLS_TRACEPOINTS_EXCLUDED, so the condition below is always
// true on Humble. This is intended.
#ifndef TRACETOOLS_TRACEPOINTS_EXCLUDED
#define TRACEPOINT_CREATE_PROBES
#define TRACEPOINT_DEFINE
#include "agnocast/agnocast_tracepoint_call.h"
# define CONDITIONAL_TP(...) \
  tracepoint(TRACEPOINT_PROVIDER, __VA_ARGS__)
#else
# define CONDITIONAL_TP(...)
#endif

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
#else
# pragma warning(push)
# pragma warning(disable: 4100)
#endif

// Keep every wrapper a real out-of-line call. The build farm builds this library with LTO, and
// when a wrapper body is empty (tracepoints excluded, or 2.3.4 on Jazzy) GCC drops the calls to it
// from inside the library. With noipa each call stays and goes through the PLT whatever the body
// is, so a preloaded library can still interpose these functions.
#if defined(__GNUC__) && !defined(__clang__)
# define AGNOCAST_TRACEPOINT_KEEP __attribute__((noipa))
#elif defined(__clang__)
# define AGNOCAST_TRACEPOINT_KEEP __attribute__((noinline))
#else
# define AGNOCAST_TRACEPOINT_KEEP
#endif

// In Jazzy, TRACEPOINT macro is for calling tracepoints, not defining function names.
// We need to define the functions explicitly with ros_trace_ prefix.

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_init(
  const void * context_handle)
{
  CONDITIONAL_TP(
    agnocast_init,
    context_handle);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_node_init(
  const void * node_handle,
  const char * node_name,
  const char * namespace_arg)
{
  CONDITIONAL_TP(
    agnocast_node_init,
    node_handle,
    node_name,
    namespace_arg);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_publisher_init(
  const void * publisher_handle,
  const void * node_handle,
  const char * topic_name,
  const size_t queue_depth)
{
  CONDITIONAL_TP(
    agnocast_publisher_init,
    publisher_handle,
    node_handle,
    topic_name,
    queue_depth);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_subscription_init(
  const void * subscription_handle,
  const void * node_handle,
  const void * callback,
  const void * callback_group,
  const char * function_symbol,
  const char * topic_name,
  const size_t queue_depth,
  const uint64_t pid_callback_info_id)
{
  CONDITIONAL_TP(
    agnocast_subscription_init,
    subscription_handle,
    node_handle,
    callback,
    callback_group,
    function_symbol,
    topic_name,
    queue_depth,
    pid_callback_info_id);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_timer_init(
  const void * timer_handle,
  const void * node_handle,
  const void * callback,
  const void * callback_group,
  const char * function_symbol,
  int64_t period)
{
  CONDITIONAL_TP(
    agnocast_timer_init,
    timer_handle,
    node_handle,
    callback,
    callback_group,
    function_symbol,
    period);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_add_callback_group(
  const void * executor_addr,
  const void * node_handle,
  const void * callback_group_addr,
  const char * group_type_name)
{
  CONDITIONAL_TP(
    agnocast_add_callback_group,
    executor_addr,
    node_handle,
    callback_group_addr,
    group_type_name);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_publish(
  const void * publisher_handle,
  const int64_t entry_id)
{
  CONDITIONAL_TP(
    agnocast_publish,
    publisher_handle,
    entry_id);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_create_callable(
  const void * callable,
  const int64_t entry_id,
  const uint64_t pid_callback_info_id)
{
  CONDITIONAL_TP(
    agnocast_create_callable,
    callable,
    entry_id,
    pid_callback_info_id);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_create_timer_callable(
  const void * callable,
  const void * timer_handle)
{
  CONDITIONAL_TP(
    agnocast_create_timer_callable,
    callable,
    timer_handle);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_callable_start(
  const void * callable)
{
  CONDITIONAL_TP(
    agnocast_callable_start,
    callable);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_callable_end(
  const void * callable)
{
  CONDITIONAL_TP(
    agnocast_callable_end,
    callable);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_take(
  const void * subscription_handle,
  const void * message,
  const int64_t entry_id)
{
  CONDITIONAL_TP(
    agnocast_take,
    subscription_handle,
    message,
    entry_id);
}

AGNOCAST_TRACEPOINT_KEEP void ros_trace_agnocast_construct_executor(
  const void * executor_addr,
  const char * executor_type_name)
{
  CONDITIONAL_TP(
    agnocast_construct_executor,
    executor_addr,
    executor_type_name);
}

#ifndef _WIN32
# pragma GCC diagnostic pop
#else
# pragma warning(pop)
#endif

#endif  // TRACETOOLS_DISABLED

// clang-format on
