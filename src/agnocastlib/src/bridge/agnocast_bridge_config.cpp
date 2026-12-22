#include "agnocast/bridge/agnocast_bridge_config.hpp"

#include <rclcpp/logging.hpp>

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <iterator>
#include <stdexcept>

namespace agnocast
{

namespace
{

constexpr const char * STATIC_CONFIG_ENV = "AGNOCAST_BRIDGE_STATIC_CONFIG";
constexpr const char * DOMAIN_BRIDGE_CONFIG_ENV = "AGNOCAST_DOMAIN_BRIDGE_CONFIG";
constexpr const char * DOMAIN_BRIDGE_DEFAULT_PATH = "/etc/agnocast/domain_bridge.yaml";
constexpr const char * DOMAIN_BRIDGE_DROP_IN_DIR = "/etc/agnocast/domain_bridge.d";

[[noreturn]] void fail(const std::string & path, const std::string & reason)
{
  throw std::runtime_error("'" + path + "': " + reason);
}

// Collects what is skipped; a value is skipped alone and the rest of the file stays in effect.
class Skipped
{
public:
  explicit Skipped(std::vector<std::string> & out) : out_(out) {}
  void add(const std::string & reason) { out_.push_back(reason); }

private:
  std::vector<std::string> & out_;
};

// The keys of `map` outside `allowed` are skipped.
void skip_unknown_keys(
  const YAML::Node & map, const std::set<std::string> & allowed, const std::string & where,
  Skipped & skipped)
{
  for (const auto & entry : map) {
    const auto key = entry.first.as<std::string>();
    if (allowed.count(key) == 0) {
      std::string reason = "unknown key '";
      reason += key;
      reason += "' in ";
      reason += where;
      skipped.add(reason);
    }
  }
}

std::optional<bool> as_bool(const YAML::Node & node)
{
  try {
    return node.as<bool>();
  } catch (const YAML::Exception &) {
    return std::nullopt;
  }
}

std::optional<std::string> as_scalar(const YAML::Node & node)
{
  if (!node.IsScalar()) {
    return std::nullopt;
  }
  return node.as<std::string>();
}

// A deadline or lifespan: an integer of nanoseconds or "auto", as domain_bridge reads them. A
// negative one means infinite, as in domain_bridge, and is left unset: the RMW default has no
// deadline and no lifespan.
void parse_duration(
  const YAML::Node & node, const std::string & what, std::optional<int64_t> & ns, bool & is_auto,
  Skipped & skipped)
{
  try {
    const auto value = node.as<int64_t>();
    if (value >= 0) {
      ns = value;
    }
    return;
  } catch (const YAML::Exception &) {
  }
  if (as_scalar(node) == std::optional<std::string>("auto")) {
    is_auto = true;
    return;
  }
  skipped.add(what + " must be an integer of nanoseconds or 'auto'");
}

// Every field is checked alone: a bad one is skipped, as if it were not written.
BridgeQosOverride parse_qos(const YAML::Node & node, const std::string & where, Skipped & skipped)
{
  BridgeQosOverride qos;
  skip_unknown_keys(
    node, {"reliability", "durability", "history", "depth", "deadline", "lifespan"}, where,
    skipped);
  if (const auto value = node["reliability"]) {
    const auto text = as_scalar(value);
    if (text == std::optional<std::string>("reliable")) {
      qos.reliability = rclcpp::ReliabilityPolicy::Reliable;
    } else if (text == std::optional<std::string>("best_effort")) {
      qos.reliability = rclcpp::ReliabilityPolicy::BestEffort;
    } else {
      skipped.add(where + ".reliability must be reliable or best_effort");
    }
  }
  if (const auto value = node["durability"]) {
    const auto text = as_scalar(value);
    if (text == std::optional<std::string>("volatile")) {
      qos.durability = rclcpp::DurabilityPolicy::Volatile;
    } else if (text == std::optional<std::string>("transient_local")) {
      qos.durability = rclcpp::DurabilityPolicy::TransientLocal;
    } else {
      skipped.add(where + ".durability must be volatile or transient_local");
    }
  }
  if (const auto value = node["history"]) {
    const auto text = as_scalar(value);
    if (text == std::optional<std::string>("keep_last")) {
      qos.history = rclcpp::HistoryPolicy::KeepLast;
    } else if (text == std::optional<std::string>("keep_all")) {
      qos.history = rclcpp::HistoryPolicy::KeepAll;
    } else {
      skipped.add(where + ".history must be keep_last or keep_all");
    }
  }
  if (const auto value = node["depth"]) {
    std::optional<int64_t> depth;
    try {
      depth = value.as<int64_t>();
    } catch (const YAML::Exception &) {
    }
    if (depth && *depth > 0) {
      qos.depth = static_cast<std::size_t>(*depth);
    } else {
      skipped.add(where + ".depth must be a positive integer");
    }
  }
  if (const auto value = node["deadline"]) {
    parse_duration(value, where + ".deadline", qos.deadline_ns, qos.deadline_auto, skipped);
  }
  if (const auto value = node["lifespan"]) {
    parse_duration(value, where + ".lifespan", qos.lifespan_ns, qos.lifespan_auto, skipped);
  }
  return qos;
}

// `wait_for_ros2` of `where`; a value that is not a boolean is skipped (false).
bool parse_wait(const YAML::Node & map, const std::string & where, Skipped & skipped)
{
  const auto value = map["wait_for_ros2"];
  if (!value) {
    return false;
  }
  const auto wait = as_bool(value);
  if (!wait) {
    skipped.add(where + ".wait_for_ros2 must be true or false");
  }
  return wait.value_or(false);
}

BridgeTopicConfig parse_topic(const YAML::Node & body, const std::string & where, Skipped & skipped)
{
  BridgeTopicConfig topic;
  if (body.IsNull()) {
    return topic;
  }
  if (!body.IsMap()) {
    // The topic stays, made at startup with no QoS of its own.
    skipped.add(where + " must be a map; taken as {}");
    return topic;
  }
  skip_unknown_keys(body, {"wait_for_ros2", "r2a_qos", "a2r_qos"}, where, skipped);
  topic.wait_for_ros2 = parse_wait(body, where, skipped);
  for (const auto & [key, qos] :
       {std::pair{"r2a_qos", &topic.r2a_qos}, std::pair{"a2r_qos", &topic.a2r_qos}}) {
    const auto node = body[key];
    if (!node) {
      continue;
    }
    if (!node.IsMap()) {
      skipped.add(where + "." + key + " must be a map");
      continue;
    }
    *qos = parse_qos(node, where + "." + key, skipped);
  }
  return topic;
}

// `wait_for_ros2` of a service written under `services`. A service has no QoS to write: the bridge
// makes its ROS 2 endpoints with the services' QoS.
bool parse_service(const YAML::Node & body, const std::string & where, Skipped & skipped)
{
  if (body.IsNull()) {
    return false;
  }
  if (!body.IsMap()) {
    // The service stays, made at startup.
    skipped.add(where + " must be a map; taken as {}");
    return false;
  }
  skip_unknown_keys(body, {"wait_for_ros2"}, where, skipped);
  return parse_wait(body, where, skipped);
}

std::string absolute_topic(const std::string & name)
{
  return (!name.empty() && name[0] == '/') ? name : "/" + name;
}

}  // namespace

const BridgeTopicConfig * BridgeConfig::find(const std::string & topic_name) const
{
  if (!in_effect) {
    return nullptr;
  }
  const auto it = topics.find(topic_name);
  return it == topics.end() ? nullptr : &it->second;
}

bool BridgeConfig::creates_up_front(const std::string & topic_name) const
{
  if (!in_effect) {
    return true;
  }
  // Before the topic's own entry: a cross-domain topic that waited would wait for domain_bridge
  // while domain_bridge waits for it, whether or not it is written.
  if (domain_bridge_topics.count(topic_name) > 0) {
    return true;
  }
  if (const auto * topic = find(topic_name)) {
    return !topic->wait_for_ros2;
  }
  return !unlisted_wait_for_ros2;
}

bool BridgeConfig::waits_for_any() const
{
  return in_effect && (unlisted_wait_for_ros2 ||
                       std::any_of(topics.begin(), topics.end(), [](const auto & entry) {
                         return entry.second.wait_for_ros2;
                       }));
}

bool BridgeConfig::creates_service_up_front(const std::string & service_name) const
{
  if (!in_effect) {
    return true;
  }
  if (const auto it = services.find(service_name); it != services.end()) {
    return !it->second;
  }
  return !unlisted_services_wait_for_ros2;
}

BridgeConfig parse_bridge_config_file(const std::string & path, std::vector<std::string> & reasons)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::BadFile &) {
    fail(path, "cannot open the file");
  } catch (const YAML::Exception & e) {
    fail(path, std::string("broken YAML: ") + e.what());
  }

  BridgeConfig config;
  config.path = path;
  config.in_effect = true;
  if (root.IsNull()) {
    return config;  // an empty file: in effect, with nothing written
  }
  if (!root.IsMap()) {
    fail(path, "the top level must be a map");
  }
  Skipped skipped(reasons);
  try {
    skip_unknown_keys(
      root, {"unlisted_topics", "topics", "unlisted_services", "services"}, "the top level",
      skipped);
    if (const auto unlisted = root["unlisted_topics"]) {
      if (unlisted.IsMap()) {
        skip_unknown_keys(unlisted, {"wait_for_ros2"}, "unlisted_topics", skipped);
        config.unlisted_wait_for_ros2 = parse_wait(unlisted, "unlisted_topics", skipped);
      } else if (!unlisted.IsNull()) {
        skipped.add("unlisted_topics must be a map");
      }
    }
    if (const auto topics = root["topics"]) {
      if (topics.IsMap()) {
        for (const auto & entry : topics) {
          const auto name = entry.first.as<std::string>();
          if (name.empty() || name[0] != '/') {
            skipped.add("topic '" + name + "' must be a full name starting with '/'");
            continue;
          }
          config.topics.emplace(name, parse_topic(entry.second, "topics." + name, skipped));
        }
      } else if (!topics.IsNull()) {
        skipped.add("topics must be a map of topic names");
      }
    }
    if (const auto unlisted = root["unlisted_services"]) {
      if (unlisted.IsMap()) {
        skip_unknown_keys(unlisted, {"wait_for_ros2"}, "unlisted_services", skipped);
        config.unlisted_services_wait_for_ros2 = parse_wait(unlisted, "unlisted_services", skipped);
      } else if (!unlisted.IsNull()) {
        skipped.add("unlisted_services must be a map");
      }
    }
    if (const auto services = root["services"]) {
      if (services.IsMap()) {
        for (const auto & entry : services) {
          const auto name = entry.first.as<std::string>();
          if (name.empty() || name[0] != '/') {
            skipped.add("service '" + name + "' must be a full name starting with '/'");
            continue;
          }
          config.services.emplace(name, parse_service(entry.second, "services." + name, skipped));
        }
      } else if (!services.IsNull()) {
        skipped.add("services must be a map of service names");
      }
    }
  } catch (const YAML::Exception & e) {
    fail(path, std::string("bad value: ") + e.what());
  }
  return config;
}

std::set<std::string> parse_domain_bridge_topics(const std::string & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::BadFile &) {
    fail(path, "cannot open the file");
  } catch (const YAML::Exception & e) {
    fail(path, std::string("broken YAML: ") + e.what());
  }
  std::set<std::string> names;
  if (root.IsNull()) {
    return names;
  }
  try {
    if (!root.IsMap()) {
      fail(path, "the top level must be a map");
    }
    const auto topics = root["topics"];
    if (!topics || topics.IsNull()) {
      return names;
    }
    if (!topics.IsMap()) {
      fail(path, "topics must be a map");
    }
    for (const auto & entry : topics) {
      const auto name = entry.first.as<std::string>();
      const auto & spec = entry.second;
      if (!spec.IsNull() && !spec.IsMap()) {
        fail(path, "the spec of topic '" + name + "' must be a map");
      }
      // A topic's domains default to the file's, as domain_bridge and the agent take them.
      const auto has = [&](const char * key) {
        return (spec.IsMap() && spec[key]) || static_cast<bool>(root[key]);
      };
      if (!has("from_domain") || !has("to_domain")) {
        continue;  // the agent skips a topic without a domain pair too
      }
      names.insert(absolute_topic(name));
      if (spec.IsMap() && spec["remap"]) {
        names.insert(absolute_topic(spec["remap"].as<std::string>()));
      }
    }
  } catch (const YAML::Exception & e) {
    fail(path, std::string("bad value: ") + e.what());
  }
  return names;
}

std::vector<std::string> domain_bridge_config_paths()
{
  std::vector<std::string> paths;
  if (const char * env = std::getenv(DOMAIN_BRIDGE_CONFIG_ENV); env != nullptr) {
    std::string list(env);
    std::size_t start = 0;
    while (start <= list.size()) {
      const auto end = std::min(list.find(':', start), list.size());
      if (end > start) {
        paths.push_back(list.substr(start, end - start));
      }
      start = end + 1;
    }
    if (!paths.empty()) {
      return paths;
    }
  }
  std::error_code ec;
  if (std::filesystem::is_regular_file(DOMAIN_BRIDGE_DEFAULT_PATH, ec)) {
    paths.emplace_back(DOMAIN_BRIDGE_DEFAULT_PATH);
  }
  std::vector<std::string> drop_ins;
  for (std::filesystem::directory_iterator it(DOMAIN_BRIDGE_DROP_IN_DIR, ec), end; !ec && it != end;
       it.increment(ec)) {
    if (it->path().extension() == ".yaml") {
      drop_ins.push_back(it->path().string());
    }
  }
  std::sort(drop_ins.begin(), drop_ins.end());
  paths.insert(paths.end(), drop_ins.begin(), drop_ins.end());
  return paths;
}

void StaticGroupPeers::add(const BridgeGroup & group)
{
  depth_max = std::max(depth_max, group.qos_depth);
  any_transient_local |= group.qos_is_transient_local;
  any_volatile |= !group.qos_is_transient_local;
  any_best_effort |= group.is_r2a && !group.qos_is_reliable;
}

BridgePartQos static_part_qos(
  const BridgeQosOverride & written, bool is_r2a, const StaticGroupPeers & peers)
{
  const uint32_t agnocast_depth = std::max<uint32_t>(peers.depth_max, 1);
  rclcpp::QoS ros2{
    rclcpp::KeepLast(std::max<std::size_t>(written.depth.value_or(agnocast_depth), 1))};
  if (written.history && *written.history == rclcpp::HistoryPolicy::KeepAll) {
    ros2.keep_all();
  }
  const bool reliable = !is_r2a || !peers.any_best_effort;
  ros2.reliability(written.reliability.value_or(
    reliable ? rclcpp::ReliabilityPolicy::Reliable : rclcpp::ReliabilityPolicy::BestEffort));
  const bool transient_local = is_r2a ? !peers.any_volatile : peers.any_transient_local;
  ros2.durability(written.durability.value_or(
    transient_local ? rclcpp::DurabilityPolicy::TransientLocal
                    : rclcpp::DurabilityPolicy::Volatile));
  if (written.deadline_ns) {
    ros2.deadline(rclcpp::Duration::from_nanoseconds(*written.deadline_ns));
  }
  if (written.lifespan_ns) {
    ros2.lifespan(rclcpp::Duration::from_nanoseconds(*written.lifespan_ns));
  }
  const bool agnocast_transient_local =
    is_r2a ? peers.any_transient_local
           : ros2.durability() == rclcpp::DurabilityPolicy::TransientLocal;
  return {BridgeGroup{is_r2a, agnocast_depth, agnocast_transient_local, false}, ros2};
}

bool BridgeGossipPeers::note(const std::string & topic_name, bool is_r2a, Clock::time_point now)
{
  auto & until = until_[{topic_name, is_r2a}];
  const bool was_unknown = until <= now;
  until = now + LEASE;
  return was_unknown;
}

void BridgeGossipPeers::expire(Clock::time_point now)
{
  for (auto it = until_.begin(); it != until_.end();) {
    it = it->second <= now ? until_.erase(it) : std::next(it);
  }
}

bool BridgeGossipPeers::has(const std::string & topic_name, bool is_r2a) const
{
  return until_.count({topic_name, is_r2a}) > 0;
}

std::optional<std::string> static_config_path(const std::string & default_path)
{
  if (const char * env = std::getenv(STATIC_CONFIG_ENV); env != nullptr) {
    return *env != '\0' ? std::optional<std::string>(env) : std::nullopt;
  }
  std::error_code ec;
  if (std::filesystem::is_regular_file(default_path, ec)) {
    return default_path;
  }
  return std::nullopt;
}

BridgeConfig load_bridge_config(const rclcpp::Logger & logger)
{
  const auto config_path = static_config_path();
  if (!config_path) {
    RCLCPP_INFO(
      logger,
      "No bridge static config (%s is empty, or not set and %s is not there): every topic is "
      "created at startup, split by QoS",
      STATIC_CONFIG_ENV, BRIDGE_STATIC_CONFIG_DEFAULT_PATH);
    return BridgeConfig{};
  }
  BridgeConfig config;
  std::vector<std::string> skipped;
  try {
    config = parse_bridge_config_file(*config_path, skipped);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(
      logger,
      "Cannot read the bridge static config %s; running without it (every topic is created at "
      "startup, split by QoS)",
      e.what());
    return BridgeConfig{};
  }
  for (const auto & reason : skipped) {
    RCLCPP_ERROR(
      logger, "Skipped in the bridge static config '%s': %s", config_path->c_str(), reason.c_str());
  }
  // The domain_bridge configs matter only when some topic waits, unlisted or written: the topics
  // they bridge are then still made at startup, so that a cross-domain one does not wait for
  // domain_bridge while domain_bridge waits for it.
  if (config.waits_for_any()) {
    for (const auto & path : domain_bridge_config_paths()) {
      try {
        const auto names = parse_domain_bridge_topics(path);
        config.domain_bridge_topics.insert(names.begin(), names.end());
        RCLCPP_INFO(logger, "domain_bridge config '%s': %zu topics", path.c_str(), names.size());
      } catch (const std::exception & e) {
        RCLCPP_ERROR(logger, "Skipped the domain_bridge config %s", e.what());
      }
    }
  }
  RCLCPP_INFO(
    logger,
    "Bridge static config '%s': unlisted_topics.wait_for_ros2=%s, %zu topics, %zu "
    "from domain_bridge configs, unlisted_services.wait_for_ros2=%s, %zu services",
    config_path->c_str(), config.unlisted_wait_for_ros2 ? "true" : "false", config.topics.size(),
    config.domain_bridge_topics.size(), config.unlisted_services_wait_for_ros2 ? "true" : "false",
    config.services.size());
  return config;
}

}  // namespace agnocast
