#include "agnocast/bridge/agnocast_bridge_loader.hpp"

#include "agnocast/agnocast.hpp"
#include "agnocast/agnocast_client.hpp"
#include "agnocast/agnocast_service.hpp"
#include "agnocast/bridge/agnocast_bridge_node.hpp"
#include "agnocast/vendor/rclcpp/generic_client.hpp"
#include "agnocast/vendor/rclcpp/generic_service.hpp"
#include "rclcpp/version.h"

#include <ament_index_cpp/get_package_prefix.hpp>

#include <dlfcn.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <sstream>
#include <vector>

namespace agnocast
{

namespace
{

/// @brief Returns a function that copies a ROS 2 message into Agnocast shared memory via CDR
/// serialization/deserialization. The function returns a bool indicating whether the copy was
/// successful.
///
/// The caller must ensure that the destination memory block is initialized with the introspection
/// init function.
std::function<bool(const ipc_shared_ptr<void> &, const std::shared_ptr<void> &)> get_copier(
  const std::string & message_type)
{
  // --- typesupport setup ---
  static const std::string ts_identifier = "rosidl_typesupport_cpp";

  std::shared_ptr<rcpputils::SharedLibrary> ts_lib =
    get_typesupport_library_cached(message_type, ts_identifier);

#if RCLCPP_VERSION_MAJOR >= 28
  const rosidl_message_type_support_t * ts_handle =
    rclcpp::get_message_typesupport_handle(message_type, ts_identifier, *ts_lib);
#else
  const rosidl_message_type_support_t * ts_handle =
    rclcpp::get_typesupport_handle(message_type, ts_identifier, *ts_lib);
#endif
  // -------------------------

  return [ts_lib = std::move(ts_lib), ts_handle](
           const ipc_shared_ptr<void> & agno_msg, const std::shared_ptr<void> & ros_msg) {
    (void)ts_lib;

    rclcpp::SerializedMessage serialized;
    if (
      rmw_serialize(ros_msg.get(), ts_handle, &serialized.get_rcl_serialized_message()) !=
      RMW_RET_OK) {
      return false;
    }
    if (
      rmw_deserialize(&serialized.get_rcl_serialized_message(), ts_handle, agno_msg.get()) !=
      RMW_RET_OK) {
      return false;
    }
    return true;
  };
}

}  // namespace

BridgeCreateProfile & last_bridge_create_profile()
{
  static BridgeCreateProfile profile;
  return profile;
}

ServiceCreateProfile & last_service_create_profile()
{
  static ServiceCreateProfile profile;
  return profile;
}

namespace
{
int64_t elapsed_us(int64_t start_ns)
{
  return (bridge_profile_now_ns() - start_ns) / 1000;
}
}  // namespace

BridgeLoader::BridgeLoader(const rclcpp::Logger & logger) : logger_(logger)
{
}

BridgeLoader::~BridgeLoader()
{
  for (auto & pair : loaded_libraries_) {
    if (pair.second != nullptr) {
      dlclose(pair.second);
    }
  }
  loaded_libraries_.clear();
}

PubsubBridgeResult BridgeLoader::create_r2a_pubsub_bridge(
  rclcpp::Node::SharedPtr node, const std::string & topic_name, const std::string & message_type,
  const rclcpp::QoS & qos)
{
  auto & prof = last_bridge_create_profile();
  prof = BridgeCreateProfile{};
  const int64_t lookup_start = bridge_profile_now_ns();
  void * symbol = get_bridge_factory_symbol(message_type, "create_r2a_pubsub_bridge", false);
  prof.lookup_us = elapsed_us(lookup_start);
  prof.plugin = (symbol != nullptr);
  if (symbol == nullptr) {
    // Fall back to the generic bridge, which is independent of plugins.
    RCLCPP_DEBUG(
      logger_, "No plugin found for topic '%s' (type: %s). Using generic bridge.",
      topic_name.c_str(), message_type.c_str());
    return create_r2a_pubsub_bridge_generic(node, topic_name, message_type, qos);
  }

  auto factory = reinterpret_cast<R2APubsubBridgeFactory>(symbol);
  return factory(std::move(node), topic_name, qos);
}

PubsubBridgeResult BridgeLoader::create_a2r_pubsub_bridge(
  rclcpp::Node::SharedPtr node, const std::string & topic_name, const std::string & message_type,
  const rclcpp::QoS & qos)
{
  auto & prof = last_bridge_create_profile();
  prof = BridgeCreateProfile{};
  const int64_t lookup_start = bridge_profile_now_ns();
  void * symbol = get_bridge_factory_symbol(message_type, "create_a2r_pubsub_bridge", false);
  prof.lookup_us = elapsed_us(lookup_start);
  prof.plugin = (symbol != nullptr);
  if (symbol == nullptr) {
    // Fall back to the generic bridge, which is independent of plugins.
    RCLCPP_DEBUG(
      logger_, "No plugin found for topic '%s' (type: %s). Using generic bridge.",
      topic_name.c_str(), message_type.c_str());
    return create_a2r_pubsub_bridge_generic(node, topic_name, message_type, qos);
  }

  auto factory = reinterpret_cast<A2RPubsubBridgeFactory>(symbol);
  return factory(std::move(node), topic_name, qos);
}

ServiceBridgeEntity BridgeLoader::create_r2a_service_bridge(
  rclcpp::Node::SharedPtr node, const std::string & service_name, const std::string & service_type,
  const rclcpp::QoS & qos)
{
  void * symbol = get_bridge_factory_symbol(service_type, "create_r2a_service_bridge", true);
  if (symbol == nullptr) {
    // Fall back to generic bridge, which is independent of plugins.
    RCLCPP_DEBUG(
      logger_, "No plugin found for service '%s' (type: %s). Using generic bridge.",
      service_name.c_str(), service_type.c_str());
    return create_r2a_service_bridge_generic(node, service_name, service_type, qos);
  }

  auto factory = reinterpret_cast<R2AServiceBridgeFactory>(symbol);
  return factory(std::move(node), service_name, qos);
}

ServiceBridgeEntity BridgeLoader::create_a2r_service_bridge(
  rclcpp::Node::SharedPtr node, const std::string & service_name, const std::string & service_type,
  const rclcpp::QoS & qos)
{
  void * symbol = get_bridge_factory_symbol(service_type, "create_a2r_service_bridge", true);
  if (symbol == nullptr) {
    // Fall back to the generic bridge, which is independent of plugins.
    RCLCPP_DEBUG(
      logger_, "No plugin found for service '%s' (type: %s). Using generic bridge.",
      service_name.c_str(), service_type.c_str());
    return create_a2r_service_bridge_generic(node, service_name, service_type, qos);
  }

  auto factory = reinterpret_cast<A2RServiceBridgeFactory>(symbol);
  return factory(std::move(node), service_name, qos);
}

std::string BridgeLoader::convert_type_to_snake_case(const std::string & message_type)
{
  std::string result = message_type;
  std::replace(result.begin(), result.end(), '/', '_');
  return result;
}

std::vector<std::string> BridgeLoader::generate_library_paths()
{
  std::vector<std::string> paths;
  const std::string lib_name = "libagnocast_bridge_plugins.so";

  // 1. Check environment variable AGNOCAST_BRIDGE_PLUGINS_PATH (colon-separated)
  const char * env_path = std::getenv("AGNOCAST_BRIDGE_PLUGINS_PATH");
  if (env_path != nullptr) {
    std::string env_str(env_path);
    std::istringstream iss(env_str);
    std::string path;
    while (std::getline(iss, path, ':')) {
      if (!path.empty()) {
        std::string full_path;
        full_path.reserve(path.size() + 1 + lib_name.size());
        full_path += path;
        full_path += '/';
        full_path += lib_name;
        paths.push_back(std::move(full_path));
      }
    }
  }

  // 2. Check user-generated agnocast_bridge_plugins package
  try {
    const std::string user_prefix = ament_index_cpp::get_package_prefix("agnocast_bridge_plugins");
    paths.push_back(user_prefix + "/lib/agnocast_bridge_plugins/" + lib_name);
  } catch (const ament_index_cpp::PackageNotFoundError &) {
    // Package not found, continue
  }

  return paths;
}

void * BridgeLoader::load_library_from_paths(
  const std::vector<std::string> & paths, std::string & last_error)
{
  last_error.clear();

  if (paths.empty()) {
    return nullptr;
  }

  for (const auto & path : paths) {
    // Check cache first
    if (loaded_libraries_.find(path) != loaded_libraries_.end()) {
      return loaded_libraries_[path];
    }

    // Try to load
    void * handle = dlopen(path.c_str(), RTLD_LAZY);
    if (handle != nullptr) {
      loaded_libraries_[path] = handle;
      return handle;
    }
    // Capture error immediately before any subsequent call clears it.
    const char * err = dlerror();
    if (err != nullptr) {
      last_error = err;
    }
  }

  return nullptr;
}

void * BridgeLoader::get_bridge_factory_symbol(
  const std::string & type_name, const std::string & symbol_name_prefix, bool is_service)
{
  const char * type_label = is_service ? "service" : "message";
  std::string snake_type = convert_type_to_snake_case(type_name);
  if (!library_paths_) {
    library_paths_ = generate_library_paths();
  }
  const std::vector<std::string> & lib_paths = *library_paths_;

  std::string last_dlopen_error;
  void * handle = load_library_from_paths(lib_paths, last_dlopen_error);
  if (handle == nullptr) {
    if (!lib_paths.empty()) {
      std::string tried_paths;
      for (const auto & path : lib_paths) {
        tried_paths += "\n  - " + path;
      }
      RCLCPP_WARN(
        logger_,
        "Failed to load plugin for %s type '%s'. Falling back to generic bridge.\n"
        "Tried paths:%s\n"
        "Last error: %s",
        type_label, type_name.c_str(), tried_paths.c_str(), last_dlopen_error.c_str());
    }
    return nullptr;
  }

  const std::string symbol_name = symbol_name_prefix + "_" + snake_type;

  dlerror();
  void * symbol = dlsym(handle, symbol_name.c_str());

  const char * dlsym_error = dlerror();
  if (dlsym_error != nullptr) {
    return nullptr;
  }

  return symbol;
}

PubsubBridgeResult BridgeLoader::create_r2a_pubsub_bridge_generic(
  const rclcpp::Node::SharedPtr & node, const std::string & topic_name,
  const std::string & message_type, const rclcpp::QoS & qos)
{
  auto & prof = last_bridge_create_profile();
  last_endpoint_create_profile() = EndpointCreateProfile{};
  const int64_t agno_start = bridge_profile_now_ns();
  auto agno_pub = std::make_shared<agnocast::GenericPublisher>(
    node.get(), topic_name, message_type,
    rclcpp::QoS(agnocast::DEFAULT_QOS_DEPTH).transient_local(), agnocast::PublisherOptions{},
    agnocast::PublisherRole::BridgeInternal);
  prof.agno_us = elapsed_us(agno_start);
  prof.agno_init_us = last_endpoint_create_profile().init_us;
  prof.agno_ts_cpp_us = last_endpoint_create_profile().ts_cpp_us;
  prof.agno_ts_intro_us = last_endpoint_create_profile().ts_introspection_us;
  const int64_t ros_start = bridge_profile_now_ns();

  // auto_add=false: the bridge manager adds this group to the executor explicitly, after the
  // subscription is created, so it is never classified before its subscription exists. Do not drop
  // the false here; with the default (true) the manager's explicit add_callback_group would abort.
  auto cb_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions opts;
  opts.ignore_local_publications = true;
  opts.callback_group = cb_group;

  // Compatibility note:
  // - Humble expects the callback taking std::shared_ptr<SerializedMessage>.
  // - Jazzy treats the callback as AnySubscriptionCallback, but if we receive the message as
  //   std::shared_ptr<SerializedMessage>, rclcpp deep-copies the message.
  // Keep the Humble/Jazzy split here for performance optimization.
  auto sub = create_generic_subscription_cached(
    node, topic_name, message_type, qos,
#if RCLCPP_VERSION_MAJOR >= 28
    [agno_pub](const rclcpp::SerializedMessage & serialized_msg) {
      agno_pub->publish(serialized_msg);
    },
#else
    [agno_pub](const std::shared_ptr<rclcpp::SerializedMessage> & serialized_msg) {
      agno_pub->publish(*serialized_msg);
    },
#endif
    opts);
  prof.ros_us = elapsed_us(ros_start);

  PubsubBridgeResult result;
  result.entity_handle = sub;
  result.callback_group = cb_group;
  return result;
}

PubsubBridgeResult BridgeLoader::create_a2r_pubsub_bridge_generic(
  const rclcpp::Node::SharedPtr & node, const std::string & topic_name,
  const std::string & message_type, const rclcpp::QoS & qos)
{
  auto & prof = last_bridge_create_profile();
  const int64_t ros_start = bridge_profile_now_ns();
  auto ros_pub = create_generic_publisher_cached(
    node, topic_name, message_type,
    rclcpp::QoS(agnocast::DEFAULT_QOS_DEPTH).reliable().transient_local());
  prof.ros_us = elapsed_us(ros_start);
  last_endpoint_create_profile() = EndpointCreateProfile{};
  const int64_t agno_start = bridge_profile_now_ns();

  // auto_add=false: the bridge manager adds this group to the executor explicitly, after the
  // subscription is created, so it is never classified before its subscription exists. Do not drop
  // the false here; with the default (true) the manager's explicit add_callback_group would abort.
  auto cb_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  agnocast::SubscriptionOptions sub_opts;
  sub_opts.ignore_local_publications = true;
  sub_opts.callback_group = cb_group;

  auto agno_sub = std::make_shared<agnocast::GenericSubscription>(
    node.get(), topic_name, message_type, qos,
    [ros_pub](const rclcpp::SerializedMessage & serialized_msg) {
      ros_pub->publish(serialized_msg);
    },
    sub_opts, agnocast::SubscriptionRole::BridgeInternal);
  prof.agno_us = elapsed_us(agno_start);
  prof.agno_ts_cpp_us = last_endpoint_create_profile().ts_cpp_us;

  return {agno_sub, cb_group};
}

ServiceBridgeEntity BridgeLoader::create_r2a_service_bridge_in_groups(
  const rclcpp::Node::SharedPtr & node, const std::string & service_name,
  const std::string & service_type, const rclcpp::QoS & qos,
  const rclcpp::CallbackGroup::SharedPtr & srv_cb_group,
  const rclcpp::CallbackGroup::SharedPtr & client_cb_group)
{
  return create_r2a_service_bridge_generic(
    node, service_name, service_type, qos, srv_cb_group, client_cb_group);
}

ServiceBridgeEntity BridgeLoader::create_r2a_service_bridge_generic(
  const rclcpp::Node::SharedPtr & node, const std::string & service_name,
  const std::string & service_type, const rclcpp::QoS & qos,
  rclcpp::CallbackGroup::SharedPtr srv_cb_group, rclcpp::CallbackGroup::SharedPtr client_cb_group)
{
  const std::string request_type = service_type + "_Request";

  // auto_add=false: ServiceBridgeItem::start_r2a_bridge adds these groups to the executor
  // explicitly, after the entities are created. Do not drop the false here; with the default (true)
  // the node auto-registers them and that explicit add_callback_group would abort the process.
  if (!srv_cb_group) {
    srv_cb_group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant, false);
  }
  if (!client_cb_group) {
    client_cb_group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant, false);
  }

  auto & prof = last_service_create_profile();
  prof = ServiceCreateProfile{};
  const int64_t client_start = bridge_profile_now_ns();
  auto agno_client = std::make_shared<agnocast::GenericClient>(
    node.get(), service_name, service_type, qos, client_cb_group, ClientRole::BridgeInternal);
  prof.client_us = elapsed_us(client_start);
  const int64_t copier_start = bridge_profile_now_ns();
  auto copier = get_copier(request_type);
  prof.copier_us = elapsed_us(copier_start);
  const int64_t service_start = bridge_profile_now_ns();

  auto ros_srv = agnocast::vendor_rclcpp::GenericService::create_generic_service(
    node.get(), service_name, service_type,
    [agno_client = std::move(agno_client), request_copier = std::move(copier)](
      const std::shared_ptr<agnocast::vendor_rclcpp::GenericService> & service_handle,
      const std::shared_ptr<rmw_request_id_t> & request_header,
      const std::shared_ptr<void> & ros_req) {
      ipc_shared_ptr<void> agno_req = agno_client->borrow_loaned_request();

      // Copy the ROS 2 request into Agnocast shared memory (ipc_shared_ptr).
      if (!request_copier(agno_req, ros_req)) {
        RCLCPP_ERROR(
          logger,
          "Serialization error occurred in generic R2A service bridge for '%s'; dropping request",
          service_handle->get_service_name());
        agno_client->cancel_request(std::move(agno_req));
        return;
      }

      // The service only weakly: it holds the client through this callback, and the client holds
      // the pending ones, so a strong reference would keep both alive after the part is dropped
      // while a response is outstanding (review R3-8). A response for a dropped service is dropped.
      agno_client->async_send_request(
        std::move(agno_req), [weak_service = std::weak_ptr(service_handle), request_header](
                               const agnocast::GenericClient::SharedFuture & future) {
          const auto service = weak_service.lock();
          if (!service) {
            return;
          }
          const auto & agno_res = future.get();

          // Reuse Agnocast response payload directly as ROS response buffer.
          auto borrowed_ros_res = std::shared_ptr<void>(agno_res.get(), [](void *) { /* no-op */ });
          service->send_response(*request_header, borrowed_ros_res);
        });
    },
    qos, srv_cb_group);
  prof.service_us = elapsed_us(service_start);

  return {ros_srv, srv_cb_group, client_cb_group};
  // NOLINTNEXTLINE(clang-analyzer-cplusplus.NewDeleteLeaks)
}

ServiceBridgeEntity BridgeLoader::create_a2r_service_bridge_generic(
  const rclcpp::Node::SharedPtr & node, const std::string & service_name,
  const std::string & service_type, const rclcpp::QoS & qos)
{
  // auto_add=false: the bridge manager adds these groups to the executor explicitly, after the
  // agnocast entities below are created, so they are never classified before their agnocast
  // subscriptions (created internally by the client/service) exist.
  auto srv_cbg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  auto client_cbg =
    node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  auto ros_client =
    create_a2r_service_ros2_client(node, service_name, service_type, qos, client_cbg);
  auto handle =
    create_a2r_service_agnocast_server(node, service_name, service_type, qos, ros_client, srv_cbg);
  return {handle, srv_cbg, client_cbg};
}

std::shared_ptr<void> BridgeLoader::create_a2r_service_ros2_client(
  const rclcpp::Node::SharedPtr & node, const std::string & service_name,
  const std::string & service_type, const rclcpp::QoS & qos,
  const rclcpp::CallbackGroup::SharedPtr & client_cb_group)
{
  return agnocast::vendor_rclcpp::GenericClient::create_generic_client(
    node.get(), service_name, service_type, qos, client_cb_group);
}

std::shared_ptr<void> BridgeLoader::create_a2r_service_agnocast_server(
  const rclcpp::Node::SharedPtr & node, const std::string & service_name,
  const std::string & service_type, const rclcpp::QoS & qos,
  const std::shared_ptr<void> & ros_client_handle, const rclcpp::CallbackGroup::SharedPtr & srv_cbg)
{
  auto ros_client =
    std::static_pointer_cast<agnocast::vendor_rclcpp::GenericClient>(ros_client_handle);
  constexpr size_t kMaxPendingRequests = 10;
  constexpr auto kDrainInterval = std::chrono::milliseconds(200);

  auto add_request = [](
                       const std::shared_ptr<agnocast::GenericService> & service_handle,
                       const std::shared_ptr<std::deque<ipc_shared_ptr<void>>> & requests,
                       ipc_shared_ptr<void> && agno_req) {
    if (requests->size() < kMaxPendingRequests) {
      requests->push_back(std::move(agno_req));
      return;
    }
    requests->pop_front();
    requests->push_back(std::move(agno_req));
    RCLCPP_ERROR(
      logger,
      "Failed to forward request in A2R service bridge for '%s' probably because the ROS 2 service "
      "is not ready yet; dropping request (caller's future will not be resolved)",
      service_handle->get_service_name());
  };

  auto send_requests =
    [](
      const std::shared_ptr<agnocast::GenericService> & service_handle,
      const std::shared_ptr<agnocast::vendor_rclcpp::GenericClient> & ros_client,
      const std::function<bool(const ipc_shared_ptr<void> &, const std::shared_ptr<void> &)> &
        res_copier,
      const std::shared_ptr<std::deque<ipc_shared_ptr<void>>> & requests) {
      if (requests->empty()) {
        return;
      }

      try {
        if (!ros_client->service_is_ready()) {
          return;
        }
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          logger, "service_is_ready() failed in A2R service bridge for '%s': %s",
          service_handle->get_service_name(), e.what());
        return;
      }

      while (!requests->empty()) {
        ipc_shared_ptr<void> agno_req = std::move(requests->front());
        requests->pop_front();
        const void * ros_req_ptr = agno_req.get();

        // This try/catch prevents exceptions from async_send_request() from escaping the spin
        // thread and terminating the process.
        try {
          ros_client->async_send_request(
            ros_req_ptr, [service_handle, agno_req, res_copier](
                           const agnocast::vendor_rclcpp::GenericClient::SharedFuture & future) {
              const auto & ros_res = future.get();
              auto agno_res = service_handle->borrow_loaned_response(agno_req);

              if (!res_copier(agno_res, ros_res)) {
                RCLCPP_ERROR(
                  logger,
                  "Serialization error occurred in generic A2R service bridge for '%s'; dropping "
                  "response (caller's future will not be resolved)",
                  service_handle->get_service_name());
                auto agno_req_movable = agno_req;  // Resort to pointer copying to move from the
                                                   // const lambda capture.
                service_handle->cancel_response(std::move(agno_req_movable), std::move(agno_res));
                return;
              }

              auto agno_req_movable = agno_req;  // Resort to pointer copying to move from the const
                                                 // lambda capture.
              service_handle->send_response(std::move(agno_req_movable), std::move(agno_res));
            });
        } catch (const std::exception & e) {
          RCLCPP_WARN(
            logger, "async_send_request() failed in A2R service bridge for '%s': %s; retrying",
            service_handle->get_service_name(), e.what());
          requests->push_front(std::move(agno_req));
          break;
        }
      }
    };

  const std::string response_type = service_type + "_Response";

  auto response_copier = get_copier(response_type);

  // buffer to hold requests before the ROS 2 service becomes ready.
  auto pending_requests = std::make_shared<std::deque<ipc_shared_ptr<void>>>();

  auto agno_srv = std::make_shared<agnocast::GenericService>(
    node.get(), service_name, service_type,
    [add_request, send_requests, response_copier, ros_client, pending_requests](
      const std::shared_ptr<agnocast::GenericService> & service_handle,
      ipc_shared_ptr<void> && agno_req) {
      add_request(service_handle, pending_requests, std::move(agno_req));
      send_requests(service_handle, ros_client, response_copier, pending_requests);
    },
    qos, srv_cbg, agnocast::ServiceRole::BridgeInternal);

  auto drain_requests_timer = agnocast::create_timer(
    node, std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME), rclcpp::Duration(kDrainInterval),
    [send_requests, response_copier, agno_srv, ros_client, pending_requests]() {
      send_requests(agno_srv, ros_client, response_copier, pending_requests);
    },
    srv_cbg);

  // drain_requests_timer owns both the Agnocast service and the ROS 2 client,
  // so it represents this A2R service bridge entity.
  return drain_requests_timer;
  // NOLINTNEXTLINE(clang-analyzer-cplusplus.NewDeleteLeaks)
}

}  // namespace agnocast
