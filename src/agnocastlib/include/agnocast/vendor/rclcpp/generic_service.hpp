// Copyright 2024 Sony Group Corporation.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// This file has been modified from the original.

// GenericService is not available in ROS 2 Humble/Jazzy, so it is vendored here to implement
// Agnocast's service bridging feature.

#pragma once

#include "agnocast/internal/service_typesupport.hpp"

#include <rclcpp/expand_topic_or_service_name.hpp>
#include <rclcpp/function_traits.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/service.hpp>

#include <rcl/node.h>
#include <rcl/service.h>
#include <rclcpp/version.h>
#include <rmw/types.h>

#include <memory>
#include <type_traits>
#include <variant>

namespace agnocast::vendor_rclcpp
{

// Adapted from rclcpp/include/rclcpp/any_service_callback.hpp.
template <typename T, typename = void>
struct can_be_nullptr : std::false_type
{
};

// Some lambdas define a comparison with nullptr, but we see a warning that they can never be null
// when using it. We also test if `T &` can be assigned to `nullptr` to avoid the issue.
template <typename T>
struct can_be_nullptr<
  T, std::void_t<decltype(std::declval<T>() == nullptr), decltype(std::declval<T &>() = nullptr)>>
: std::true_type
{
};

class GenericService;

class GenericServiceCallback
{
  using BasicCallback = std::function<void(std::shared_ptr<void>, std::shared_ptr<void>)>;
  using DeferredCallback = std::function<void(
    std::shared_ptr<GenericService>, std::shared_ptr<rmw_request_id_t>, std::shared_ptr<void>)>;

  std::variant<BasicCallback, DeferredCallback> callback_;

public:
  template <typename Func>
  GenericServiceCallback(Func && callback)
  {
    if constexpr (can_be_nullptr<std::decay_t<Func>>::value) {
      if (!callback) {
        throw std::invalid_argument("GenericServiceCallback cannot be initialized with nullptr");
      }
    }

    if constexpr (std::is_constructible_v<BasicCallback, Func &&>) {
      callback_.template emplace<BasicCallback>(std::forward<Func>(callback));
    } else if constexpr (std::is_constructible_v<DeferredCallback, Func &&>) {
      callback_.template emplace<DeferredCallback>(std::forward<Func>(callback));
    } else {
      // Here, we use `sizeof(Func) == 0` to make it dependent on the template parameter, so that
      // this assertion will only be evaluated at instantiation time.
      static_assert(sizeof(Func) == 0, "Invalid callback type for GenericServiceCallback");
    }
  }

  std::shared_ptr<void> dispatch(
    const std::shared_ptr<GenericService> & service_handle,
    const std::shared_ptr<rmw_request_id_t> & request_header, std::shared_ptr<void> request,
    const std::function<std::shared_ptr<void>()> & create_response)
  {
    if (std::holds_alternative<BasicCallback>(callback_)) {
      const auto & cb = std::get<BasicCallback>(callback_);
      std::shared_ptr<void> response = create_response();
      cb(std::move(request), response);
      return response;
    }

    // deferred callback
    const auto & cb = std::get<DeferredCallback>(callback_);
    cb(service_handle, request_header, std::move(request));
    return nullptr;
  }
};

class GenericService : public ::rclcpp::ServiceBase,
                       public std::enable_shared_from_this<GenericService>
{
public:
  template <typename Func>
  GenericService(
    ::rclcpp::Node * node, const std::string & service_name, const std::string & service_type,
    Func && callback, const ::rclcpp::QoS & qos = ::rclcpp::ServicesQoS())
  : ServiceBase(node->get_node_base_interface()->get_shared_rcl_node_handle()),
    any_callback_(std::forward<Func>(callback)),
    service_name_(node->get_node_services_interface()->resolve_service_name(service_name))
  {
    try {
      service_ts_bundle_ = agnocast::load_service_typesupport(service_type);
    } catch (std::runtime_error & err) {
      RCLCPP_ERROR(
        node_logger_.get_child("agnocast.rclcpp"), "Invalid service type: %s", err.what());
      throw;
    }

    service_handle_ = std::shared_ptr<rcl_service_t>(
      new rcl_service_t,
      [handle = node_handle_, service_name = service_name_](rcl_service_t * service) {
        if (rcl_service_fini(service, handle.get()) != RCL_RET_OK) {
          RCLCPP_ERROR(
            ::rclcpp::get_node_logger(handle.get()).get_child("agnocast.rclcpp"),
            "Error in destruction of rcl service handle '%s': %s", service_name.c_str(),
            rcl_get_error_string().str);
          rcl_reset_error();
        }
        delete service;
      });
    *service_handle_.get() = rcl_get_zero_initialized_service();

    rcl_service_options_t service_options = rcl_service_get_default_options();
    service_options.qos = qos.get_rmw_qos_profile();

    rcl_ret_t ret = rcl_service_init(
      service_handle_.get(), node_handle_.get(), service_ts_bundle_.service_ts,
      service_name.c_str(), &service_options);
    if (ret != RCL_RET_OK) {
      if (ret == RCL_RET_SERVICE_NAME_INVALID) {
        auto rcl_node_handle = get_rcl_node_handle();
        // this will throw on any validation problem
        rcl_reset_error();
        ::rclcpp::expand_topic_or_service_name(
          service_name, rcl_node_get_name(rcl_node_handle), rcl_node_get_namespace(rcl_node_handle),
          true);
      }

      ::rclcpp::exceptions::throw_from_rcl_error(ret, "could not create service");
    }
  }

  template <typename Func>
  static std::shared_ptr<GenericService> create_generic_service(
    ::rclcpp::Node * node, const std::string & service_name, const std::string & service_type,
    Func && callback, const ::rclcpp::QoS & qos = ::rclcpp::ServicesQoS(),
    const ::rclcpp::CallbackGroup::SharedPtr & group = nullptr)
  {
    auto service = std::make_shared<GenericService>(
      node, service_name, service_type, std::forward<Func>(callback), qos);

    std::shared_ptr<::rclcpp::ServiceBase> base_sp = service;
    node->get_node_services_interface()->add_service(std::move(base_sp), group);

    return service;
  }

  GenericService() = delete;
  virtual ~GenericService() = default;

  // --- rclcpp::ServiceBase overrides (driven by the executor) ---
  std::shared_ptr<void> create_request() override;
  std::shared_ptr<rmw_request_id_t> create_request_header() override;
  // rclcpp 31 takes the shared pointers by const reference.
#if RCLCPP_VERSION_MAJOR >= 31
  void handle_request(
    const std::shared_ptr<rmw_request_id_t> & request_header,
    const std::shared_ptr<void> & request) override;
#else
  void handle_request(
    std::shared_ptr<rmw_request_id_t> request_header, std::shared_ptr<void> request) override;
#endif

  std::shared_ptr<void> create_response();

  void send_response(rmw_request_id_t & req_id, std::shared_ptr<void> & response);

private:
  RCLCPP_DISABLE_COPY(GenericService)

  GenericServiceCallback any_callback_;

  std::string service_name_;

  agnocast::ServiceTsBundle service_ts_bundle_;
};

}  // namespace agnocast::vendor_rclcpp
