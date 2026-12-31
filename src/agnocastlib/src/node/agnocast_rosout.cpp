#include "agnocast/node/agnocast_rosout.hpp"

#include "agnocast/agnocast_publisher.hpp"
#include "agnocast/node/agnocast_node.hpp"

#include <rcl_interfaces/msg/log.hpp>
#include <rcpputils/scope_exit.hpp>

#include <rcutils/allocator.h>
#include <rcutils/error_handling.h>
#include <rcutils/logging.h>
#include <rcutils/types/char_array.h>

#include <algorithm>
#include <atomic>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace agnocast
{

namespace
{

using LogMsg = rcl_interfaces::msg::Log;
using LogPublisher = Publisher<LogMsg>;

struct RosoutEntry
{
  uint64_t registration_id;
  LogPublisher::SharedPtr publisher;
};

struct RosoutRegistry
{
  std::mutex mtx;
  // Keyed by logger name. Several nodes can have the same namespace and name, and so share one.
  std::unordered_map<std::string, std::vector<RosoutEntry>> entries;
  uint64_t next_registration_id = 0;
  bool handler_installed = false;
};

RosoutRegistry & get_registry()
{
  // Never destroyed on purpose: the output handler stays installed until agnocast::shutdown(), so
  // a log written during static destruction can still reach the registry.
  static auto * registry = new RosoutRegistry();  // NOLINT(cppcoreguidelines-owning-memory)
  return *registry;
}

std::atomic<rcutils_logging_output_handler_t> g_original_handler{nullptr};

// Per thread, so that a log written while another thread is publishing is not dropped.
thread_local bool t_in_handler = false;

uint8_t severity_to_log_level(int severity)
{
  switch (severity) {
    case RCUTILS_LOG_SEVERITY_DEBUG:
      return LogMsg::DEBUG;
    case RCUTILS_LOG_SEVERITY_INFO:
      return LogMsg::INFO;
    case RCUTILS_LOG_SEVERITY_WARN:
      return LogMsg::WARN;
    case RCUTILS_LOG_SEVERITY_ERROR:
      return LogMsg::ERROR;
    case RCUTILS_LOG_SEVERITY_FATAL:
      return LogMsg::FATAL;
    default:
      return LogMsg::INFO;
  }
}

// Returns the publisher of the logger or, for a child logger such as "node.child", of its closest
// registered ancestor. rclcpp does the latter from Jazzy on, by registering the name in
// Logger::get_child(), which only knows the nodes of rcl.
LogPublisher::SharedPtr find_publisher(std::string logger_name)
{
  auto & registry = get_registry();
  const std::lock_guard<std::mutex> lock(registry.mtx);
  while (true) {
    const auto it = registry.entries.find(logger_name);
    if (it != registry.entries.end()) {
      // Nodes sharing the logger name cannot be told apart here, so one publisher sends the
      // message.
      return it->second.front().publisher;
    }
    const auto separator = logger_name.rfind('.');
    if (separator == std::string::npos) {
      return nullptr;
    }
    logger_name.resize(separator);
  }
}

// The publisher is used without holding the registry's mutex: publishing, and destroying the
// publisher, can write logs themselves.
void publish_log(
  const rcutils_log_location_t * location, int severity, const char * name,
  rcutils_time_point_value_t timestamp, const char * format, va_list * args)
{
  const std::string logger_name = (name != nullptr) ? name : "";
  const auto publisher = find_publisher(logger_name);
  if (!publisher) {
    return;
  }

  rcutils_char_array_t text = rcutils_get_zero_initialized_char_array();
  const rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (rcutils_char_array_init(&text, 0, &allocator) != RCUTILS_RET_OK) {
    rcutils_reset_error();
    return;
  }
  RCPPUTILS_SCOPE_EXIT({
    if (rcutils_char_array_fini(&text) != RCUTILS_RET_OK) {
      rcutils_reset_error();
    }
  });
  // Formats from a copy of args, so the original handler can still use them.
  // va_list is an array type on x86-64.
  // NOLINTNEXTLINE(cppcoreguidelines-pro-bounds-array-to-pointer-decay,hicpp-no-array-decay)
  if (rcutils_char_array_vsprintf(&text, format, *args) != RCUTILS_RET_OK) {
    rcutils_reset_error();
    return;
  }

  constexpr int64_t NSEC_PER_SEC = 1000000000;
  auto message = publisher->borrow_loaned_message();
  message->stamp.sec = static_cast<int32_t>(timestamp / NSEC_PER_SEC);
  message->stamp.nanosec = static_cast<uint32_t>(timestamp % NSEC_PER_SEC);
  message->level = severity_to_log_level(severity);
  message->name = logger_name;
  message->msg = (text.buffer != nullptr) ? text.buffer : "";
  if (location != nullptr) {
    message->file = (location->file_name != nullptr) ? location->file_name : "";
    message->function = (location->function_name != nullptr) ? location->function_name : "";
    message->line = static_cast<uint32_t>(location->line_number);
  }
  publisher->publish(std::move(message));
}

void rosout_output_handler(
  const rcutils_log_location_t * location, int severity, const char * name,
  rcutils_time_point_value_t timestamp, const char * format, va_list * args) noexcept
{
  // Publishing can write logs itself. Those go to the original handler only.
  if (!t_in_handler) {
    t_in_handler = true;
    RCPPUTILS_SCOPE_EXIT(t_in_handler = false;);
    try {
      publish_log(location, severity, name, timestamp, format, args);
    } catch (...) {  // NOLINT(bugprone-empty-catch): must not throw across the C callback boundary
    }
  }

  // rcl's handler (console, file), depending on the --disable-*-logs flags. Called last because it
  // may consume args.
  const auto original_handler = g_original_handler.load();
  if (original_handler != nullptr) {
    original_handler(location, severity, name, timestamp, format, args);
  }
}

}  // namespace

class RosoutRegistration
{
public:
  RosoutRegistration(std::string logger_name, uint64_t id)
  : logger_name_(std::move(logger_name)), id_(id)
  {
  }

  ~RosoutRegistration()
  {
    // Declared before the lock, so that the publisher is destroyed after the mutex is released.
    LogPublisher::SharedPtr removed;
    auto & registry = get_registry();
    const std::lock_guard<std::mutex> lock(registry.mtx);
    const auto it = registry.entries.find(logger_name_);
    if (it == registry.entries.end()) {
      return;  // Already removed by shutdown_rosout_handler().
    }
    auto & entries = it->second;
    const auto entry = std::find_if(entries.begin(), entries.end(), [this](const RosoutEntry & e) {
      return e.registration_id == id_;
    });
    if (entry == entries.end()) {
      return;
    }
    removed = std::move(entry->publisher);
    entries.erase(entry);
    if (entries.empty()) {
      registry.entries.erase(it);
    }
  }

  RosoutRegistration(const RosoutRegistration &) = delete;
  RosoutRegistration & operator=(const RosoutRegistration &) = delete;
  RosoutRegistration(RosoutRegistration &&) = delete;
  RosoutRegistration & operator=(RosoutRegistration &&) = delete;

private:
  std::string logger_name_;
  uint64_t id_;
};

std::shared_ptr<RosoutRegistration> setup_rosout_handler(Node * node, const rclcpp::QoS & qos)
{
  auto publisher = node->create_publisher<LogMsg>("/rosout", qos);
  const std::string logger_name = node->get_logger().get_name();

  auto & registry = get_registry();
  const std::lock_guard<std::mutex> lock(registry.mtx);

  const uint64_t id = registry.next_registration_id++;
  auto registration = std::make_shared<RosoutRegistration>(logger_name, id);
  registry.entries[logger_name].push_back(RosoutEntry{id, std::move(publisher)});

  // Install the handler only once per init/shutdown cycle.
  if (!registry.handler_installed) {
    g_original_handler.store(rcutils_logging_get_output_handler());
    rcutils_logging_set_output_handler(rosout_output_handler);
    registry.handler_installed = true;
  }
  return registration;
}

void shutdown_rosout_handler()
{
  // Declared before the lock, so that the publishers are destroyed after the mutex is released.
  std::unordered_map<std::string, std::vector<RosoutEntry>> removed;
  auto & registry = get_registry();
  const std::lock_guard<std::mutex> lock(registry.mtx);
  removed.swap(registry.entries);

  if (registry.handler_installed) {
    // Leave a handler that someone else (e.g. rclcpp::init()) installed over ours. The original
    // handler is kept in g_original_handler for a thread that is still in our handler.
    if (rcutils_logging_get_output_handler() == rosout_output_handler) {
      rcutils_logging_set_output_handler(g_original_handler.load());
    }
    registry.handler_installed = false;
  }
}

size_t get_rosout_publisher_count()
{
  auto & registry = get_registry();
  const std::lock_guard<std::mutex> lock(registry.mtx);
  size_t count = 0;
  for (const auto & [logger_name, entries] : registry.entries) {
    count += entries.size();
  }
  return count;
}

}  // namespace agnocast
