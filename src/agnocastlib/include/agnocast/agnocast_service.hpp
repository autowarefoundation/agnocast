#pragma once

#include "agnocast/agnocast_public_api.hpp"
#include "agnocast/agnocast_publisher.hpp"
#include "agnocast/agnocast_service_event_publisher.hpp"
#include "agnocast/agnocast_smart_pointer.hpp"
#include "agnocast/agnocast_subscription.hpp"
#include "agnocast/agnocast_utils.hpp"
#include "agnocast/bridge/agnocast_bridge_node.hpp"
#include "agnocast/internal/service_typesupport.hpp"
#include "agnocast/internal/service_wire_type.hpp"
#include "rclcpp/rclcpp.hpp"

#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <variant>

namespace agnocast
{

enum class ServiceRole : uint8_t {
  /// User-created service; issues an R2A bridge request.
  Default,
  /// Used by the bridge implementation itself; marks the endpoints it creates as bridges in kmod
  /// and issues no bridge request. A bridge service shares the request topic with a real one, so
  /// that mark is what tells them apart.
  /// Not intended for direct use by application code.
  BridgeInternal,
};

constexpr SubscriptionRole to_subscription_role(const ServiceRole role)
{
  return role == ServiceRole::BridgeInternal ? SubscriptionRole::BridgeInternal
                                             : SubscriptionRole::AgnocastOnly;
}

constexpr PublisherRole to_publisher_role(const ServiceRole role)
{
  return role == ServiceRole::BridgeInternal ? PublisherRole::BridgeInternal
                                             : PublisherRole::AgnocastOnly;
}

class ServiceBase
{
protected:
  const std::variant<rclcpp::Node *, agnocast::Node *> node_;
  std::string service_name_;
  const rclcpp::QoS qos_;
  const ServiceRole role_;
  ServiceIntrospection introspection_;

  template <typename NodeT>
  explicit ServiceBase(
    NodeT * node, const std::string & service_name,
    [[maybe_unused]] const std::string & service_type, const rclcpp::QoS & qos, ServiceRole role)
  : node_(node), qos_(rclcpp::QoS(qos).durability_volatile()), role_(role)
  {
    service_name_ = node->get_node_services_interface()->resolve_service_name(service_name);
    introspection_.init(node_, service_name_, service_type);
  }

  // Defined in the .cpp: agnocast::Node is only forward-declared here.
  rclcpp::Logger get_logger() const;

public:
  /// @brief Return the resolved service name.
  /// @return Null-terminated service name string.
  AGNOCAST_PUBLIC
  const char * get_service_name() const { return service_name_.c_str(); }

  virtual ~ServiceBase() = default;

#if AGNOCAST_HAS_SERVICE_INTROSPECTION
  /**
   * @brief Configure service introspection.
   * @param clock The clock to use to generate introspection timestamps.
   * @param qos_service_event_pub The QoS settings to use when creating the introspection publisher.
   * @param introspection_state The state to set introspection to.
   * @throws std::invalid_argument if @p clock is null, including when disabling, as in rcl, or if
   * @p qos_service_event_pub cannot be used by Agnocast. The QoS is only checked when a publisher
   * is about to be created, so disabling never rejects it.
   * @throws std::runtime_error if the typesupport libraries for the event message cannot be
   * loaded. Only the first transition out of OFF loads them.
   */
  AGNOCAST_PUBLIC
  void configure_introspection(
    const rclcpp::Clock::SharedPtr & clock, const rclcpp::QoS & qos_service_event_pub,
    rcl_service_introspection_state_t introspection_state)
  {
    introspection_.configure(clock, qos_service_event_pub, introspection_state);
  }
#endif
};

namespace detail
{

template <typename PublisherT>
class ResponsePublisherManager
{
  std::mutex mtx_;
  std::unordered_map<std::string, typename PublisherT::SharedPtr> pubs_;

  void erase_stale_publishers()
  {
    for (auto it = pubs_.begin(); it != pubs_.end();) {
      union ioctl_get_subscriber_num_args args = {};
      args.topic_name = {it->first.c_str(), it->first.size()};
      if (ioctl(agnocast_fd, AGNOCAST_GET_SUBSCRIBER_NUM_CMD, &args) < 0) {
        RCLCPP_ERROR(logger, "AGNOCAST_GET_SUBSCRIBER_NUM_CMD failed: %s", strerror(errno));
        close(agnocast_fd);
        exit(EXIT_FAILURE);
      }

      // A bridge subscriber on a response topic is the R2A bridge's client, which the kmod counts
      // apart from the others.
      if (
        args.ret_same_process_subscriber_num + args.ret_other_process_subscriber_num +
          args.ret_bridge_subscriber_num ==
        0) {
        it = pubs_.erase(it);
      } else {
        ++it;
      }
    }
  }

public:
  /**
   * @brief Returns the response publisher for a client, creating it if necessary.
   *
   * Publishers are keyed by the response topic name and cached. As a side effect, a publisher that
   * no longer has any corresponding subscribers is pruned when the map is about to grow. This
   * function is thread-safe.
   *
   * @throws rclcpp::exceptions::InvalidTopicNameException if @p response_topic_name is invalid.
   */
  typename PublisherT::SharedPtr get_or_create_publisher_for(
    const std::variant<rclcpp::Node *, agnocast::Node *> & node_variant, const rclcpp::QoS & qos,
    const ServiceRole role, const std::string & response_topic_name)
  {
    typename PublisherT::SharedPtr pub;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      auto it = pubs_.find(response_topic_name);
      if (it == pubs_.end()) {
        // Prune publishers with no clients only when the map is about to grow, amortizing the cost
        // and keeping the average overhead low.
        erase_stale_publishers();

        std::visit(
          [this, &pub, &qos, role, &response_topic_name](auto * node) {
            agnocast::PublisherOptions pub_options;
            if constexpr (std::is_same_v<PublisherT, agnocast::TypeErasedPublisher>) {
              pub = std::make_shared<PublisherT>(
                node, response_topic_name, "", qos, pub_options, to_publisher_role(role));
            } else {
              pub = std::make_shared<PublisherT>(
                node, response_topic_name, qos, pub_options, to_publisher_role(role));
            }
            pubs_.emplace(response_topic_name, pub);
          },
          node_variant);
      } else {
        pub = it->second;
      }
    }
    return pub;
  }
};

}  // namespace detail

/**
 * @brief Service server for zero-copy Agnocast service communication.
 * @tparam ServiceT The ROS service type (e.g., std_srvs::srv::SetBool).
 */
AGNOCAST_PUBLIC
template <typename ServiceT>
class Service : public ServiceBase, public std::enable_shared_from_this<Service<ServiceT>>
{
private:
  // TODO(bdm-k): Consider supporting callbacks that take lvalue references.
  template <typename Func>
  struct is_basic_cb : std::bool_constant<std::is_invocable_v<
                         std::decay_t<Func>, ipc_shared_ptr<typename ServiceT::Request> &&,
                         ipc_shared_ptr<typename ServiceT::Response> &&>>
  {
  };
  template <typename Func>
  struct is_deferred_cb : std::bool_constant<std::is_invocable_v<
                            std::decay_t<Func>, std::shared_ptr<Service<ServiceT>>,
                            ipc_shared_ptr<typename ServiceT::Request> &&>>
  {
  };

  using RequestT = ServiceRequestWrapper<ServiceT>;
  using ResponseT = ServiceResponseWrapper<ServiceT>;

  using ServiceResponsePublisher = Publisher<ResponseT>;
  using ServiceRequestSubscriber = Subscription<RequestT>;

  detail::ResponsePublisherManager<ServiceResponsePublisher> publisher_manager_;
  typename ServiceRequestSubscriber::SharedPtr subscriber_;

  template <typename Func>
  auto wrap_basic_service_callback_for_subscriber(Func && callback)
  {
    return [this, callback = std::forward<Func>(callback)](ipc_shared_ptr<RequestT> && request) {
      introspection_.publish_request_received_event(
        request.get(), request->RequestMeta::seqno, request->RequestMeta::client_gid);

      // The name comes from the request, so a bad one is the caller's fault.
      typename ServiceResponsePublisher::SharedPtr publisher;
      try {
        publisher = publisher_manager_.get_or_create_publisher_for(
          node_, qos_, role_, request->RequestMeta::response_topic_name);
      } catch (const std::exception & e) {
        RCLCPP_ERROR(
          this->get_logger(), "Dropping a request for service %s: response topic name %s: %s",
          service_name_.c_str(), request->RequestMeta::response_topic_name.c_str(), e.what());
        return;
      }

      // Allocate the response and set its metadata.
      ipc_shared_ptr<ResponseT> response = publisher->borrow_loaned_message();
      response->ResponseMeta::seqno = request->RequestMeta::seqno;

      // Invoke the user callback.
      ipc_shared_ptr<typename ServiceT::Request> request_double = request;
      ipc_shared_ptr<typename ServiceT::Response> response_double(response);
      callback(std::move(request_double), std::move(response_double));

      // publish() releases ownership of the response, so copy it before publish() (CONTENTS mode
      // only). If configure() switches the mode to CONTENTS after this check, this RESPONSE_SENT
      // event goes out without the payload; later responses include it.
      const std::optional<typename ServiceT::Response> sent_response =
        introspection_.want_contents()
          ? std::optional<typename ServiceT::Response>(
              static_cast<const typename ServiceT::Response &>(*response))
          : std::nullopt;

      publisher->publish(std::move(response));

      introspection_.publish_response_sent_event(
        sent_response ? &*sent_response : nullptr, request->RequestMeta::seqno,
        request->RequestMeta::client_gid);

      // Safety regarding response_double
      //   When `response` is published, all references that share its control block are
      //   invalidated. Since `response_double` shares its control block with `response`,
      //   dereferencing `response_double` after publication is disallowed, preventing accidental
      //   (and erroneous) writes to the response via `response_double`.
    };
  }

  template <typename Func>
  auto wrap_deferred_service_callback_for_subscriber(Func && callback)
  {
    return [this, callback = std::forward<Func>(callback)](ipc_shared_ptr<RequestT> && request) {
      introspection_.publish_request_received_event(
        request.get(), request->RequestMeta::seqno, request->RequestMeta::client_gid);

      callback(this->shared_from_this(), std::move(request));
    };
  }

  template <typename Func, typename NodeT>
  void constructor_impl(NodeT * node, Func && callback, rclcpp::CallbackGroup::SharedPtr group)
  {
    static_assert(
      is_basic_cb<Func>::value || is_deferred_cb<Func>::value,
      "Callback must be callable with one of the following argument pairs:\n"
      "1. basic: (ipc_shared_ptr<ServiceT::Request>, ipc_shared_ptr<ServiceT::Response>)\n"
      "2. deferred: (std::shared_ptr<Service>, ipc_shared_ptr<ServiceT::Request>)\n"
      "ipc_shared_ptr arguments can be received by const&, &&, or by value");

    std::optional<std::pair<std::string, std::string>> shadow_node_identity{std::nullopt};
    if constexpr (std::is_same_v<std::remove_cv_t<NodeT>, agnocast::Node>) {
      shadow_node_identity =
        std::make_pair(std::string(node->get_namespace()), std::string(node->get_name()));
    }

    SubscriptionOptions options{group};
    if (role_ == ServiceRole::Default && get_bridge_mode() == BridgeMode::On) {
      options.service_registration = encode_service_registration(
        rosidl_generator_traits::name<ServiceT>(), shadow_node_identity);
    }
    std::string topic_name = create_service_request_topic_name(service_name_);
    const SubscriptionRole subscriber_role = to_subscription_role(role_);
    if constexpr (is_basic_cb<Func>::value) {
      subscriber_ = std::make_shared<ServiceRequestSubscriber>(
        node, topic_name, qos_,
        wrap_basic_service_callback_for_subscriber(std::forward<Func>(callback)), options,
        subscriber_role);
    } else if constexpr (is_deferred_cb<Func>::value) {
      subscriber_ = std::make_shared<ServiceRequestSubscriber>(
        node, topic_name, qos_,
        wrap_deferred_service_callback_for_subscriber(std::forward<Func>(callback)), options,
        subscriber_role);
    }

    if (role_ == ServiceRole::Default) {
      register_service_bridge(
        rosidl_generator_traits::name<ServiceT>(), service_name_, BridgeDirection::ROS2_TO_AGNOCAST,
        shadow_node_identity);
    }
  }

public:
  using SharedPtr = std::shared_ptr<Service<ServiceT>>;

  template <typename Func>
  Service(
    rclcpp::Node * node, const std::string & service_name, Func && callback,
    const rclcpp::QoS & qos, rclcpp::CallbackGroup::SharedPtr group,
    ServiceRole role = ServiceRole::Default)
  : ServiceBase(node, service_name, rosidl_generator_traits::name<ServiceT>(), qos, role)
  {
    constructor_impl(node, std::forward<Func>(callback), group);
  }

  template <typename Func>
  Service(
    agnocast::Node * node, const std::string & service_name, Func && callback,
    const rclcpp::QoS & qos, rclcpp::CallbackGroup::SharedPtr group,
    ServiceRole role = ServiceRole::Default)
  : ServiceBase(node, service_name, rosidl_generator_traits::name<ServiceT>(), qos, role)
  {
    constructor_impl(node, std::forward<Func>(callback), group);
  }

  /**
   * @brief Sends a response to the client that initiated the service call. This function is
   * expected to be used in deferred response callbacks.
   *
   * `response` must be the object returned by `borrow_loaned_response()`. The entire
   * `borrow_loaned_response()` -> populate -> `send_response()` sequence must run on the same
   * thread (typically in a single callback).
   *
   * @param request The request that initiated the service call.
   * @param response The response to send. Must be acquired by calling borrow_loaned_response().
   */
  AGNOCAST_PUBLIC
  void send_response(
    ipc_shared_ptr<typename ServiceT::Request> && request,
    ipc_shared_ptr<typename ServiceT::Response> && response)
  {
    auto internal_request = static_ipc_shared_ptr_cast<RequestT>(std::move(request));
    auto internal_response = static_ipc_shared_ptr_cast<ResponseT>(std::move(response));
    auto publisher = publisher_manager_.get_or_create_publisher_for(
      node_, qos_, role_, internal_request->RequestMeta::response_topic_name);

    // publish() releases ownership of the response, so copy it before publish() (CONTENTS mode
    // only). If configure() switches the mode to CONTENTS after this check, this RESPONSE_SENT
    // event goes out without the payload; later responses include it.
    const std::optional<typename ServiceT::Response> sent_response =
      introspection_.want_contents()
        ? std::optional<typename ServiceT::Response>(
            static_cast<const typename ServiceT::Response &>(*internal_response))
        : std::nullopt;

    publisher->publish(std::move(internal_response));

    introspection_.publish_response_sent_event(
      sent_response ? &*sent_response : nullptr, internal_request->RequestMeta::seqno,
      internal_request->RequestMeta::client_gid);
  }

  /**
   * @brief Allocate a service response message in shared memory. This function is expected to be
   * used in deferred response callbacks.
   *
   * This function does not consume `request`. In deferred callbacks, keep `request` and pass it to
   * `send_response()` after populating the returned response.
   *
   * @param request The request that initiated the service call.
   * @return Owned pointer to the response message in shared memory.
   */
  AGNOCAST_PUBLIC
  ipc_shared_ptr<typename ServiceT::Response> borrow_loaned_response(
    const ipc_shared_ptr<typename ServiceT::Request> & request)
  {
    auto internal_request = static_ipc_shared_ptr_cast<RequestT>(request);
    auto publisher = publisher_manager_.get_or_create_publisher_for(
      node_, qos_, role_, internal_request->RequestMeta::response_topic_name);
    ipc_shared_ptr<ResponseT> response = publisher->borrow_loaned_message();
    response->ResponseMeta::seqno = internal_request->RequestMeta::seqno;
    return ipc_shared_ptr<typename ServiceT::Response>(std::move(response));
  }
};

/**
 * @brief Generic service server for zero-copy Agnocast service communication.
 *
 * The service type is supplied as a runtime string, rather than a compile-time template argument.
 * If the given service type is invalid, the constructor will throw an exception.
 *
 * The usage is mostly the same as agnocast::Service. One difference is cancel_response(), which
 * only exists in GenericService. This is relevant for deferred callbacks. The user must either call
 * send_response() or cancel_response() for every response borrowed via borrow_loaned_response().
 * Otherwise, the process will terminate.
 */
class GenericService : public ServiceBase, public std::enable_shared_from_this<GenericService>
{
  template <typename Func>
  struct is_basic_cb
  : std::bool_constant<
      std::is_invocable_v<std::decay_t<Func>, ipc_shared_ptr<void> &&, ipc_shared_ptr<void> &&>>
  {
  };
  template <typename Func>
  struct is_deferred_cb
  : std::bool_constant<std::is_invocable_v<
      std::decay_t<Func>, std::shared_ptr<GenericService>, ipc_shared_ptr<void> &&>>
  {
  };

  detail::ResponsePublisherManager<TypeErasedPublisher> publisher_manager_;
  typename Subscription<void>::SharedPtr subscriber_;

  ServiceTsBundle service_ts_bundle_;

  void send_response_impl(
    ipc_shared_ptr<void> && response, int64_t seqno,
    const uint8_t (&client_gid)[RMW_GID_STORAGE_SIZE],
    const typename TypeErasedPublisher::SharedPtr & publisher);

  template <typename Func>
  auto wrap_basic_service_callback_for_subscriber(Func && callback)
  {
    return [this, callback = std::forward<Func>(callback)](ipc_shared_ptr<void> && request) {
      auto req_wrapper =
        GenericRequestWrapper(service_ts_bundle_.request_members, std::move(request));

      introspection_.publish_request_received_event(
        req_wrapper.get(), req_wrapper.seqno(), req_wrapper.client_gid());

      // The name comes from the request, so a bad one is the caller's fault.
      typename TypeErasedPublisher::SharedPtr publisher;
      try {
        publisher = publisher_manager_.get_or_create_publisher_for(
          node_, qos_, role_, req_wrapper.response_topic_name());
      } catch (const std::exception & e) {
        RCLCPP_ERROR(
          this->get_logger(), "Dropping a request for service %s: response topic name %s: %s",
          service_name_.c_str(), req_wrapper.response_topic_name().c_str(), e.what());
        return;
      }

      const int64_t request_seqno = req_wrapper.seqno();
      uint8_t client_gid[RMW_GID_STORAGE_SIZE];
      std::memcpy(client_gid, req_wrapper.client_gid(), RMW_GID_STORAGE_SIZE);

      auto res_wrapper = GenericResponseWrapper::allocate(
        service_ts_bundle_.response_members,
        [&publisher](size_t size) { return publisher->borrow_loaned_message(size); });
      res_wrapper.seqno() = request_seqno;

      ipc_shared_ptr<void> response = std::move(res_wrapper).take_response();
      ipc_shared_ptr<void> response_double(response);

      // If the callback throws, we destroy the `response` (ipc_shared_ptr<void>) via
      // cancel_message() to prevent ipc_shared_ptr::reset() from calling std::terminate(), and then
      // rethrow. We only need to destroy `response`, not `response_double`:
      // (1) If `response_double` was moved from, it is empty and does not need to be destroyed.
      // (2) If `response_double` was not moved from, it will be invalidated when `response` is
      //     destroyed.
      try {
        callback(std::move(req_wrapper).take_request(), std::move(response_double));
      } catch (...) {
        publisher->cancel_message(std::move(response), [this](void * p) {
          GenericResponseWrapper::free(p, this->service_ts_bundle_.response_members);
        });
        throw;
      }

      send_response_impl(std::move(response), request_seqno, client_gid, publisher);

      // Safety regarding response_double
      //   When `response` is published, all references that share its control block are
      //   invalidated. Since `response_double` shares its control block with `response`,
      //   dereferencing `response_double` after publication is disallowed, preventing accidental
      //   (and erroneous) writes to the response via `response_double`.
    };
  }

  template <typename Func>
  auto wrap_deferred_service_callback_for_subscriber(Func && callback)
  {
    return [this, callback = std::forward<Func>(callback)](ipc_shared_ptr<void> && request) {
      auto req_wrapper =
        GenericRequestWrapper(service_ts_bundle_.request_members, std::move(request));

      introspection_.publish_request_received_event(
        req_wrapper.get(), req_wrapper.seqno(), req_wrapper.client_gid());

      callback(this->shared_from_this(), std::move(req_wrapper).take_request());
    };
  }

  template <typename Func, typename NodeT>
  void constructor_impl(
    NodeT * node, const std::string & service_type, Func && callback,
    const rclcpp::CallbackGroup::SharedPtr & group)
  {
    static_assert(
      is_basic_cb<Func>::value || is_deferred_cb<Func>::value,
      "Callback must be callable with one of the following argument pairs:\n"
      "1. basic: (ipc_shared_ptr<void>, ipc_shared_ptr<void>)\n"
      "2. deferred: (std::shared_ptr<GenericService>, ipc_shared_ptr<void>)\n"
      "ipc_shared_ptr arguments can be received by const&, &&, or by value");

    service_ts_bundle_ = load_service_typesupport(service_type);

    std::optional<std::pair<std::string, std::string>> shadow_node_identity{std::nullopt};
    if constexpr (std::is_same_v<std::remove_cv_t<NodeT>, agnocast::Node>) {
      shadow_node_identity =
        std::make_pair(std::string(node->get_namespace()), std::string(node->get_name()));
    }

    SubscriptionOptions sub_options{group};
    if (role_ == ServiceRole::Default && get_bridge_mode() == BridgeMode::On) {
      sub_options.service_registration =
        encode_service_registration(service_type, shadow_node_identity);
    }
    std::string req_topic_name = create_service_request_topic_name(service_name_);
    const SubscriptionRole subscriber_role = to_subscription_role(role_);
    if constexpr (is_basic_cb<Func>::value) {
      subscriber_ = std::make_shared<Subscription<void>>(
        node, req_topic_name, "", qos_,
        wrap_basic_service_callback_for_subscriber(std::forward<Func>(callback)), sub_options,
        subscriber_role);
    } else if constexpr (is_deferred_cb<Func>::value) {
      subscriber_ = std::make_shared<Subscription<void>>(
        node, req_topic_name, "", qos_,
        wrap_deferred_service_callback_for_subscriber(std::forward<Func>(callback)), sub_options,
        subscriber_role);
    }

    if (role_ == ServiceRole::Default) {
      register_service_bridge(
        service_type, service_name_, BridgeDirection::ROS2_TO_AGNOCAST, shadow_node_identity);
    }
  }

public:
  using SharedPtr = std::shared_ptr<GenericService>;

  template <typename Func>
  GenericService(
    rclcpp::Node * node, const std::string & service_name, const std::string & service_type,
    Func && callback, const rclcpp::QoS & qos, const rclcpp::CallbackGroup::SharedPtr & group,
    ServiceRole role = ServiceRole::Default)
  : ServiceBase(node, service_name, service_type, qos, role)
  {
    constructor_impl(node, service_type, std::forward<Func>(callback), group);
  }

  template <typename Func>
  GenericService(
    agnocast::Node * node, const std::string & service_name, const std::string & service_type,
    Func && callback, const rclcpp::QoS & qos, const rclcpp::CallbackGroup::SharedPtr & group,
    ServiceRole role = ServiceRole::Default)
  : ServiceBase(node, service_name, service_type, qos, role)
  {
    constructor_impl(node, service_type, std::forward<Func>(callback), group);
  }

  void send_response(ipc_shared_ptr<void> && request, ipc_shared_ptr<void> && response);

  void cancel_response(ipc_shared_ptr<void> && request, ipc_shared_ptr<void> && response);

  ipc_shared_ptr<void> borrow_loaned_response(const ipc_shared_ptr<void> & request);
};

}  // namespace agnocast
