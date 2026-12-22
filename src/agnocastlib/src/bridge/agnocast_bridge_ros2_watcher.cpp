#include "agnocast/bridge/agnocast_bridge_ros2_watcher.hpp"

#include <rclcpp/logging.hpp>

#ifdef AGNOCAST_BRIDGE_WITH_CYCLONEDDS
#include <dlfcn.h>
#include <rmw/rmw.h>

#include <cstring>
#include <filesystem>
#endif

namespace agnocast
{

std::unique_ptr<Ros2EndpointWatcher> Ros2EndpointWatcher::create(
  [[maybe_unused]] const rclcpp::Logger & logger, [[maybe_unused]] size_t domain_id)
{
#ifdef AGNOCAST_BRIDGE_WITH_CYCLONEDDS
  const char * rmw = rmw_get_implementation_identifier();
  if (rmw == nullptr || std::strcmp(rmw, "rmw_cyclonedds_cpp") != 0) {
    return nullptr;
  }
  // Installed next to this library. Never closed: the watcher's code is in it.
  void * lib = nullptr;
  void * create_watcher = nullptr;
  Dl_info self{};
  if (dladdr(reinterpret_cast<void *>(&Ros2EndpointWatcher::create), &self) != 0) {
    const auto path =
      std::filesystem::path(self.dli_fname).replace_filename("libagnocast_cyclonedds_watcher.so");
    lib = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
  }
  if (lib != nullptr) {
    create_watcher = dlsym(lib, "agnocast_create_cyclonedds_watcher");
  }
  if (create_watcher == nullptr) {
    const char * error = dlerror();
    RCLCPP_WARN(
      logger, "Cannot load the CycloneDDS watcher (%s); syncing every topic on a graph change",
      error != nullptr ? error : "libagnocast.so not found");
    return nullptr;
  }
  return std::unique_ptr<Ros2EndpointWatcher>(
    reinterpret_cast<decltype(&agnocast_create_cyclonedds_watcher)>(create_watcher)(
      logger, domain_id));
#else
  return nullptr;
#endif
}

}  // namespace agnocast
