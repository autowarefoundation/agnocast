// Copyright 2023 Sony Group Corporation.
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

// GenericClient is not available in ROS 2 Humble, so it is vendored here to implement Agnocast's
// service bridging feature.

#pragma once

#include "agnocast/internal/future_and_request_id.hpp"
#include "agnocast/internal/service_typesupport.hpp"

#include <rclcpp/client.hpp>
#include <rclcpp/node.hpp>

#include <rclcpp/version.h>

#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace agnocast::vendor_rclcpp
{

class GenericClient : public rclcpp::ClientBase
{
public:
  using SharedPtr = std::shared_ptr<GenericClient>;

  using Promise = std::promise<std::shared_ptr<void>>;

  using Future = std::future<std::shared_ptr<void>>;
  using SharedFuture = std::shared_future<std::shared_ptr<void>>;

  using CallbackType = std::function<void(SharedFuture)>;

  struct FutureAndRequestId : agnocast::internal::FutureAndRequestId<Future>
  {
    using agnocast::internal::FutureAndRequestId<Future>::FutureAndRequestId;
    SharedFuture share() noexcept { return this->future.share(); }
  };
  struct SharedFutureAndRequestId : agnocast::internal::FutureAndRequestId<SharedFuture>
  {
    using agnocast::internal::FutureAndRequestId<SharedFuture>::FutureAndRequestId;
  };

  GenericClient(
    rclcpp::Node * node, const std::string & service_name, const std::string & service_type,
    const rclcpp::QoS & qos);

  static SharedPtr create_generic_client(
    rclcpp::Node * node, const std::string & service_name, const std::string & service_type,
    const rclcpp::QoS & qos = rclcpp::ServicesQoS(),
    const rclcpp::CallbackGroup::SharedPtr & group = nullptr);

  // --- rclcpp::ClientBase overrides (driven by the executor) ---
  std::shared_ptr<void> create_response() override;
  std::shared_ptr<rmw_request_id_t> create_request_header() override;
  // rclcpp 31 takes the shared pointers by const reference.
#if RCLCPP_VERSION_MAJOR >= 31
  void handle_response(
    const std::shared_ptr<rmw_request_id_t> & request_header,
    const std::shared_ptr<void> & response) override;
#else
  void handle_response(
    std::shared_ptr<rmw_request_id_t> request_header, std::shared_ptr<void> response) override;
#endif

  SharedFutureAndRequestId async_send_request(const void *& request, CallbackType && cb);

  // Drops every request still waiting for a response, as rclcpp::Client::prune_pending_requests().
  // The callbacks are destroyed outside the lock, so what they hold may be released from here.
  size_t prune_pending_requests();
  // The requests still waiting for a response.
  size_t pending_request_count();

protected:
  using PendingRequest = std::tuple<CallbackType, SharedFuture, Promise>;

  std::optional<PendingRequest> get_and_erase_pending_request(int64_t sequence_number);

  RCLCPP_DISABLE_COPY(GenericClient)

  std::map<int64_t, std::pair<std::chrono::time_point<std::chrono::system_clock>, PendingRequest>>
    pending_requests_;
  std::mutex pending_requests_mutex_;

private:
  agnocast::ServiceTsBundle service_ts_bundle_;
};

}  // namespace agnocast::vendor_rclcpp
