#include "agnocast/agnocast.hpp"
#include "rclcpp/rclcpp.hpp"

#include "std_srvs/srv/set_bool.hpp"

#include <gtest/gtest.h>

#if !defined(AGNOCAST_HAS_SERVICE_INTROSPECTION)
#error "agnocast/agnocast_service_event_publisher.hpp must be included before the gate is used"
#endif

#if AGNOCAST_HAS_SERVICE_INTROSPECTION

#include <service_msgs/msg/service_event_info.hpp>

#include <algorithm>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using ServiceEventInfo = service_msgs::msg::ServiceEventInfo;

namespace
{

using SetBool = std_srvs::srv::SetBool;
using Request = SetBool::Request;
using Response = SetBool::Response;
using Event = std_srvs::srv::SetBool_Event;

constexpr const char * kServiceName = "test_introspected_service";
constexpr const char * kEventTopicName = "/test_introspected_service/_service_event";

class ServiceIntrospectionTest : public ::testing::Test
{
protected:
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<agnocast::SingleThreadedAgnocastExecutor> executor_;
  std::thread spin_thread_;

  std::mutex events_mtx_;
  std::vector<Event> events_;

  agnocast::Subscription<Event>::SharedPtr event_subscriber_;

  // Keeps every callback group alive until TearDown() has joined the spin thread to avoid flaky
  // failures on Humble. Reference: <https://github.com/ros2/rclcpp/issues/2163>
  std::vector<rclcpp::CallbackGroup::SharedPtr> callback_groups_;

  // Keeps every client and service alive until TearDown() has joined the spin thread. A client's
  // internal response callback holds the response until it returns, after the future is ready, and
  // releasing it once the client's subscription is gone makes the process exit. Services are kept
  // for uniformity.
  std::vector<std::shared_ptr<void>> entities_;

  template <typename T>
  std::shared_ptr<T> keep(std::shared_ptr<T> entity)
  {
    entities_.push_back(entity);
    return entity;
  }

  rclcpp::CallbackGroup::SharedPtr new_group()
  {
    auto group = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    callback_groups_.push_back(group);
    return group;
  }

  void SetUp() override
  {
    rclcpp::init(0, nullptr);

    node_ = std::make_shared<rclcpp::Node>("test_service_introspection_node");

    executor_ = std::make_shared<agnocast::SingleThreadedAgnocastExecutor>();
    executor_->add_node(node_);

    spin_thread_ = std::thread([this] { executor_->spin(); });

    event_subscriber_ = agnocast::create_subscription<Event>(
      node_.get(), kEventTopicName, rclcpp::ServicesQoS(),
      [this](const agnocast::ipc_shared_ptr<const Event> & event) {
        std::lock_guard<std::mutex> lock(events_mtx_);
        events_.push_back(*event);
      },
      agnocast::SubscriptionOptions{new_group()});
  }

  void TearDown() override
  {
    executor_->cancel();
    if (spin_thread_.joinable()) {
      spin_thread_.join();
    }
    entities_.clear();
    callback_groups_.clear();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  agnocast::Client<SetBool>::SharedPtr create_client()
  {
    return keep(agnocast::create_client<SetBool>(
      node_.get(), kServiceName, rclcpp::ServicesQoS(), new_group()));
  }

  agnocast::GenericClient::SharedPtr create_generic_client()
  {
    return keep(std::make_shared<agnocast::GenericClient>(
      node_.get(), kServiceName, "std_srvs/srv/SetBool", rclcpp::ServicesQoS(), new_group()));
  }

  agnocast::Service<SetBool>::SharedPtr create_service(bool deferred = false)
  {
    if (deferred) {
      return keep(agnocast::create_service<SetBool>(
        node_.get(), kServiceName,
        [](
          agnocast::Service<SetBool>::SharedPtr service,
          agnocast::ipc_shared_ptr<Request> && request) {
          auto response = service->borrow_loaned_response(request);
          response->success = request->data;
          response->message = "ok";
          service->send_response(std::move(request), std::move(response));
        },
        rclcpp::ServicesQoS(), new_group()));
    }

    return keep(agnocast::create_service<SetBool>(
      node_.get(), kServiceName,
      [](
        agnocast::ipc_shared_ptr<Request> && request,
        agnocast::ipc_shared_ptr<Response> && response) {
        response->success = request->data;
        response->message = "ok";
      },
      rclcpp::ServicesQoS(), new_group()));
  }

  agnocast::GenericService::SharedPtr create_generic_service(bool deferred = false)
  {
    if (deferred) {
      return keep(agnocast::create_generic_service(
        node_.get(), kServiceName, "std_srvs/srv/SetBool",
        [](agnocast::GenericService::SharedPtr service, agnocast::ipc_shared_ptr<void> && request) {
          auto response = service->borrow_loaned_response(request);
          const auto * request_ptr = static_cast<const Request *>(request.get());
          auto * response_ptr = static_cast<Response *>(response.get());
          response_ptr->success = request_ptr->data;
          response_ptr->message = "ok";
          service->send_response(std::move(request), std::move(response));
        },
        rclcpp::ServicesQoS(), new_group()));
    }

    return keep(agnocast::create_generic_service(
      node_.get(), kServiceName, "std_srvs/srv/SetBool",
      [](agnocast::ipc_shared_ptr<void> && request, agnocast::ipc_shared_ptr<void> && response) {
        const auto * request_ptr = static_cast<const Request *>(request.get());
        auto * response_ptr = static_cast<Response *>(response.get());
        response_ptr->success = request_ptr->data;
        response_ptr->message = "ok";
      },
      rclcpp::ServicesQoS(), new_group()));
  }

  template <typename T>
  void set_introspection(std::shared_ptr<T> target, rcl_service_introspection_state_t state)
  {
    target->configure_introspection(node_->get_clock(), rclcpp::ServicesQoS(), state);
  }

  std::vector<Event> wait_for_events(size_t expected, std::chrono::milliseconds timeout = 2s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(events_mtx_);
        if (events_.size() >= expected) break;
      }
      std::this_thread::sleep_for(10ms);
    }
    std::lock_guard<std::mutex> lock(events_mtx_);
    return events_;
  }

  void forget_events()
  {
    std::lock_guard<std::mutex> lock(events_mtx_);
    events_.clear();
  }
};

[[nodiscard]] bool call_service(std::shared_ptr<agnocast::Client<SetBool>> client, bool data)
{
  auto request = client->borrow_loaned_request();
  request->data = data;
  auto future = client->async_send_request(std::move(request));
  return future.wait_for(5s) == std::future_status::ready;
}

[[nodiscard]] bool call_service(std::shared_ptr<agnocast::GenericClient> client, bool data)
{
  auto request = client->borrow_loaned_request();
  auto * request_ptr = static_cast<Request *>(request.get());
  request_ptr->data = data;
  auto future = client->async_send_request(std::move(request));
  return future.wait_for(5s) == std::future_status::ready;
}

void sort_events(std::vector<Event> & events)
{
  std::sort(events.begin(), events.end(), [](const Event & a, const Event & b) {
    return a.info.event_type < b.info.event_type;
  });
}

}  // namespace

// The checks include
// 1. each event type appears once and payload is included
//    (request.data = true, response.success = true, response.message = "ok")
// 2. all events share the same client GID
// 3. all events share the same sequence number
#define FULL_CHECK_WITH_PAYLOAD                                                \
  ASSERT_EQ(events.size(), 4u);                                                \
  EXPECT_EQ(events[0].info.event_type, ServiceEventInfo::REQUEST_SENT);        \
  ASSERT_EQ(events[0].request.size(), 1u);                                     \
  EXPECT_TRUE(events[0].request[0].data);                                      \
  EXPECT_EQ(events[1].info.event_type, ServiceEventInfo::REQUEST_RECEIVED);    \
  ASSERT_EQ(events[1].request.size(), 1u);                                     \
  EXPECT_TRUE(events[1].request[0].data);                                      \
  EXPECT_EQ(events[2].info.event_type, ServiceEventInfo::RESPONSE_SENT);       \
  ASSERT_EQ(events[2].response.size(), 1u);                                    \
  EXPECT_TRUE(events[2].response[0].success);                                  \
  EXPECT_EQ(events[2].response[0].message, "ok");                              \
  EXPECT_EQ(events[3].info.event_type, ServiceEventInfo::RESPONSE_RECEIVED);   \
  ASSERT_EQ(events[3].response.size(), 1u);                                    \
  EXPECT_TRUE(events[3].response[0].success);                                  \
  EXPECT_EQ(events[3].response[0].message, "ok");                              \
  for (size_t i = 1; i < events.size(); ++i) {                                 \
    EXPECT_EQ(events[0].info.sequence_number, events[i].info.sequence_number); \
    EXPECT_EQ(events[0].info.client_gid, events[i].info.client_gid);           \
  }

TEST_F(ServiceIntrospectionTest, PublishesNoEventsWhileIntrospectionIsOff)
{
  // Arrange
  auto service = create_service();
  auto client = create_client();

  // Act
  ASSERT_TRUE(call_service(client, true));

  // Assert
  EXPECT_TRUE(wait_for_events(1, 500ms).empty());
}

TEST_F(ServiceIntrospectionTest, MetadataPublishesEventsWithoutPayload)
{
  // Arrange
  auto service = create_service();
  auto client = create_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_METADATA);
  set_introspection(client, RCL_SERVICE_INTROSPECTION_METADATA);

  // Act
  ASSERT_TRUE(call_service(client, true));
  auto events = wait_for_events(4);
  sort_events(events);

  // Assert: each event type appears once and no payload is included
  ASSERT_EQ(events.size(), 4u);

  EXPECT_EQ(events[0].info.event_type, ServiceEventInfo::REQUEST_SENT);
  EXPECT_TRUE(events[0].request.empty());

  EXPECT_EQ(events[1].info.event_type, ServiceEventInfo::REQUEST_RECEIVED);
  EXPECT_TRUE(events[1].request.empty());

  EXPECT_EQ(events[2].info.event_type, ServiceEventInfo::RESPONSE_SENT);
  EXPECT_TRUE(events[2].response.empty());

  EXPECT_EQ(events[3].info.event_type, ServiceEventInfo::RESPONSE_RECEIVED);
  EXPECT_TRUE(events[3].response.empty());
}

TEST_F(ServiceIntrospectionTest, ContentsPublishesEventsWithPayload)
{
  // Arrange
  auto service = create_service();
  auto client = create_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  set_introspection(client, RCL_SERVICE_INTROSPECTION_CONTENTS);

  // Act
  ASSERT_TRUE(call_service(client, true));
  auto events = wait_for_events(4);
  sort_events(events);

  // Assert
  FULL_CHECK_WITH_PAYLOAD;
}

TEST_F(ServiceIntrospectionTest, ConsecutiveCallsHaveDifferentSequenceNumbers)
{
  // Arrange: do the first call to get a sequence number.
  auto service = create_service();
  auto client = create_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_METADATA);
  set_introspection(client, RCL_SERVICE_INTROSPECTION_METADATA);

  ASSERT_TRUE(call_service(client, true));
  auto events = wait_for_events(4);
  ASSERT_EQ(events.size(), 4u);
  const int64_t first_seqno = events[0].info.sequence_number;
  forget_events();

  // Act: do the second call to get another sequence number.
  ASSERT_TRUE(call_service(client, true));
  events = wait_for_events(4);
  ASSERT_EQ(events.size(), 4u);
  const int64_t second_seqno = events[0].info.sequence_number;

  // Assert: the sequence numbers from the first and second calls are different.
  EXPECT_NE(first_seqno, second_seqno);
}

TEST_F(ServiceIntrospectionTest, RaisingFromMetadataToContentsStartsIncludingThePayload)
{
  // Arrange
  auto service = create_service();
  auto client = create_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_METADATA);
  ASSERT_TRUE(call_service(client, true));
  ASSERT_EQ(wait_for_events(2).size(), 2u);
  forget_events();

  // Act
  set_introspection(service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  ASSERT_TRUE(call_service(client, true));
  const auto events = wait_for_events(2);

  // Assert
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0].request.size(), 1u);
  EXPECT_EQ(events[1].response.size(), 1u);
}

TEST_F(ServiceIntrospectionTest, LoweringFromContentsToMetadataStopsIncludingThePayload)
{
  // Arrange
  auto service = create_service();
  auto client = create_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  ASSERT_TRUE(call_service(client, true));
  ASSERT_EQ(wait_for_events(2).size(), 2u);
  forget_events();

  // Act
  set_introspection(service, RCL_SERVICE_INTROSPECTION_METADATA);
  ASSERT_TRUE(call_service(client, true));
  const auto events = wait_for_events(2);

  // Assert
  ASSERT_EQ(events.size(), 2u);
  EXPECT_TRUE(events[0].request.empty());
  EXPECT_TRUE(events[1].response.empty());
}

TEST_F(ServiceIntrospectionTest, SwitchingBackToOffStopsEvents)
{
  // Arrange
  auto service = create_service();
  auto client = create_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  ASSERT_TRUE(call_service(client, true));
  ASSERT_EQ(wait_for_events(2).size(), 2u);
  forget_events();

  // Act
  set_introspection(service, RCL_SERVICE_INTROSPECTION_OFF);
  ASSERT_TRUE(call_service(client, true));

  // Assert
  EXPECT_TRUE(wait_for_events(1, 500ms).empty());
}

TEST_F(ServiceIntrospectionTest, ChangingOnlyTheStateKeepsTheClockIntrospectionWasEnabledWith)
{
  // Arrange: steady time runs from boot, so its stamps cannot be mistaken for system time.
  auto service = create_service();
  auto client = create_client();
  auto steady_clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  service->configure_introspection(
    steady_clock, rclcpp::ServicesQoS(), RCL_SERVICE_INTROSPECTION_METADATA);

  // Act: this call only changes the state, so this clock must be ignored.
  service->configure_introspection(
    std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME), rclcpp::ServicesQoS(),
    RCL_SERVICE_INTROSPECTION_CONTENTS);

  const auto before = steady_clock->now();
  ASSERT_TRUE(call_service(client, true));
  const auto events = wait_for_events(2);
  const auto after = steady_clock->now();

  // Assert
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[0].request.size(), 1u) << "the state change still took effect";
  const rclcpp::Time stamp(events[0].info.stamp, RCL_STEADY_TIME);
  EXPECT_GE(stamp, before);
  EXPECT_LE(stamp, after);
}

TEST_F(ServiceIntrospectionTest, ReEnablingAfterOffPublishesEventsAgain)
{
  // Arrange
  auto service = create_service();
  auto client = create_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  set_introspection(service, RCL_SERVICE_INTROSPECTION_OFF);

  // Act
  set_introspection(service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  ASSERT_TRUE(call_service(client, true));

  // Assert
  EXPECT_EQ(wait_for_events(2).size(), 2u);
}

TEST_F(ServiceIntrospectionTest, DeferredServiceSupportsIntrospection)
{
  // Arrange
  auto service = create_service(true);
  auto client = create_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  set_introspection(client, RCL_SERVICE_INTROSPECTION_CONTENTS);

  // Act
  ASSERT_TRUE(call_service(client, true));
  auto events = wait_for_events(4);
  sort_events(events);

  // Assert
  FULL_CHECK_WITH_PAYLOAD;
}

TEST_F(ServiceIntrospectionTest, GenericClientSupportsIntrospection)
{
  // Arrange
  auto service = create_service(true);
  auto generic_client = create_generic_client();
  set_introspection(service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  set_introspection(generic_client, RCL_SERVICE_INTROSPECTION_CONTENTS);

  // Act
  ASSERT_TRUE(call_service(generic_client, true));
  auto events = wait_for_events(4);
  sort_events(events);

  // Assert
  FULL_CHECK_WITH_PAYLOAD;
}

TEST_F(ServiceIntrospectionTest, GenericServiceSupportsIntrospection)
{
  // Arrange
  auto generic_service = create_generic_service();
  auto client = create_client();
  set_introspection(generic_service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  set_introspection(client, RCL_SERVICE_INTROSPECTION_CONTENTS);

  // Act
  ASSERT_TRUE(call_service(client, true));
  auto events = wait_for_events(4);
  sort_events(events);

  // Assert
  FULL_CHECK_WITH_PAYLOAD;
}

TEST_F(ServiceIntrospectionTest, GenericDeferredServiceSupportsIntrospection)
{
  // Arrange
  auto deferred_generic_service = create_generic_service(true);
  auto client = create_client();
  set_introspection(deferred_generic_service, RCL_SERVICE_INTROSPECTION_CONTENTS);
  set_introspection(client, RCL_SERVICE_INTROSPECTION_CONTENTS);

  // Act
  ASSERT_TRUE(call_service(client, true));
  auto events = wait_for_events(4);
  sort_events(events);

  // Assert
  FULL_CHECK_WITH_PAYLOAD;
}

#endif  // AGNOCAST_HAS_SERVICE_INTROSPECTION
