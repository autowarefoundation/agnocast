#include "agnocast/bridge/agnocast_bridge_ros2_watcher.hpp"

#include <rclcpp/logging.hpp>

#ifdef AGNOCAST_BRIDGE_WITH_CYCLONEDDS
#include <dds/dds.h>
#include <rmw/rmw.h>

#include <array>
#include <cstring>
#include <map>
#include <mutex>
#include <string_view>
#include <utility>
#endif

namespace agnocast
{

#ifdef AGNOCAST_BRIDGE_WITH_CYCLONEDDS
namespace
{

// The DDS names of ROS 2 topics: "rt" and the ROS 2 name. The others (services, the ROS 2 graph's
// own topic) are not the bridge manager's topics.
constexpr std::string_view ROS2_TOPIC_PREFIX = "rt/";

class CycloneEndpointWatcher : public Ros2EndpointWatcher
{
public:
  explicit CycloneEndpointWatcher(const rclcpp::Logger & logger) : logger_(logger) {}
  // The listener holds this object's address.
  CycloneEndpointWatcher(const CycloneEndpointWatcher &) = delete;
  CycloneEndpointWatcher & operator=(const CycloneEndpointWatcher &) = delete;
  CycloneEndpointWatcher(CycloneEndpointWatcher &&) = delete;
  CycloneEndpointWatcher & operator=(CycloneEndpointWatcher &&) = delete;

  ~CycloneEndpointWatcher() override
  {
    // A reader is gone already if its participant is: dds_delete() then only fails.
    for (const auto reader : readers_) {
      if (reader > 0) {
        dds_delete(reader);
      }
    }
    if (listener_ != nullptr) {
      dds_delete_listener(listener_);
    }
  }

  // Watches the endpoints the participant discovers, its own included.
  bool start(dds_entity_t participant)
  {
    listener_ = dds_create_listener(this);
    if (listener_ == nullptr) {
      return false;
    }
    dds_lset_data_available(listener_, &CycloneEndpointWatcher::on_data_available);
    const std::array<dds_entity_t, 2> topics = {
      DDS_BUILTIN_TOPIC_DCPSPUBLICATION, DDS_BUILTIN_TOPIC_DCPSSUBSCRIPTION};
    for (size_t i = 0; i < topics.size(); ++i) {
      readers_[i] = dds_create_reader(participant, topics[i], nullptr, listener_);
      if (readers_[i] < 0) {
        RCLCPP_WARN(
          logger_, "Cannot read the DDS discovery (%s); syncing every topic on a graph change",
          dds_strretcode(readers_[i]));
        return false;
      }
    }
    // What was discovered before the listener was set.
    for (const auto reader : readers_) {
      take(reader);
    }
    return true;
  }

  std::set<std::string> take_changed_topics() override
  {
    std::lock_guard<std::mutex> lock(mtx_);
    std::set<std::string> changed;
    changed.swap(changed_);
    return changed;
  }

private:
  static void on_data_available(dds_entity_t reader, void * arg)
  {
    static_cast<CycloneEndpointWatcher *>(arg)->take(reader);
  }

  void take(dds_entity_t reader)
  {
    constexpr size_t BATCH = 64;
    while (true) {
      std::array<void *, BATCH> samples{};  // samples[0] == nullptr: the reader lends them.
      std::array<dds_sample_info_t, BATCH> infos{};
      const dds_return_t num = dds_take(reader, samples.data(), infos.data(), BATCH, BATCH);
      if (num <= 0) {
        return;
      }
      {
        std::lock_guard<std::mutex> lock(mtx_);
        for (dds_return_t i = 0; i < num; ++i) {
          note(reader, infos[i], static_cast<const dds_builtintopic_endpoint_t *>(samples[i]));
        }
      }
      dds_return_loan(reader, samples.data(), num);
      if (static_cast<size_t>(num) < BATCH) {
        return;
      }
    }
  }

  // Called with mtx_ held. An endpoint that goes away comes without its data, by its instance
  // handle only: its topic is kept from when it came.
  void note(
    dds_entity_t reader, const dds_sample_info_t & info, const dds_builtintopic_endpoint_t * sample)
  {
    const auto key = std::make_pair(reader, info.instance_handle);
    std::string topic;
    if (info.valid_data && sample != nullptr && sample->topic_name != nullptr) {
      const std::string_view name = sample->topic_name;
      if (name.substr(0, ROS2_TOPIC_PREFIX.size()) != ROS2_TOPIC_PREFIX) {
        return;
      }
      topic = "/" + std::string(name.substr(ROS2_TOPIC_PREFIX.size()));
      topic_of_[key] = topic;
    } else {
      const auto it = topic_of_.find(key);
      if (it == topic_of_.end()) {
        return;
      }
      topic = it->second;
    }
    if (info.instance_state != DDS_IST_ALIVE) {
      topic_of_.erase(key);
    }
    changed_.insert(topic);
  }

  rclcpp::Logger logger_;
  dds_listener_t * listener_ = nullptr;
  std::array<dds_entity_t, 2> readers_ = {0, 0};
  std::mutex mtx_;
  std::map<std::pair<dds_entity_t, dds_instance_handle_t>, std::string> topic_of_;
  std::set<std::string> changed_;
};

}  // namespace
#endif

std::unique_ptr<Ros2EndpointWatcher> Ros2EndpointWatcher::create(
  [[maybe_unused]] const rclcpp::Logger & logger, [[maybe_unused]] size_t domain_id)
{
#ifdef AGNOCAST_BRIDGE_WITH_CYCLONEDDS
  const char * rmw = rmw_get_implementation_identifier();
  if (rmw == nullptr || std::strcmp(rmw, "rmw_cyclonedds_cpp") != 0) {
    return nullptr;
  }
  // The RMW's participant: the only one of the domain in this process.
  std::array<dds_entity_t, 2> participants{};
  const dds_return_t num = dds_lookup_participant(
    static_cast<dds_domainid_t>(domain_id), participants.data(), participants.size());
  if (num != 1) {
    RCLCPP_WARN(
      logger,
      "Found %d DDS participants of domain %zu, not 1; syncing every topic on a graph change",
      static_cast<int>(num), domain_id);
    return nullptr;
  }
  auto watcher = std::make_unique<CycloneEndpointWatcher>(logger);
  if (!watcher->start(participants[0])) {
    return nullptr;
  }
  return watcher;
#else
  return nullptr;
#endif
}

}  // namespace agnocast
