#pragma once

#include "agnocast/agnocast_ioctl.hpp"

#include <cstddef>
#include <cstdint>

namespace agnocast
{

inline constexpr size_t SERVICE_NAME_BUFFER_SIZE = 256;
inline constexpr size_t MESSAGE_TYPE_BUFFER_SIZE = 256;
inline constexpr size_t SERVICE_TYPE_BUFFER_SIZE = 256;

enum class BridgeDirection : uint32_t { ROS2_TO_AGNOCAST = 0, AGNOCAST_TO_ROS2 = 1 };

// Wake: an Agnocast publisher or subscription was made. It carries no payload: the bridge manager
// reads the topics and their endpoints from the kernel module, and the message only wakes it so
// that it does so without waiting for its next poll. 2 and 3 were the discovery agent's
// cross-namespace bridge requests; not to be reused.
enum class BridgeMsgType : uint32_t {
  Wake = 0,
  Service = 1,
};

struct BridgeMsgServicePayload
{
  char service_type[SERVICE_TYPE_BUFFER_SIZE];
  char service_name[SERVICE_NAME_BUFFER_SIZE];
  bool create_shadow_node;
  BridgeDirection direction;
  char shadow_node_namespace[NODE_NAME_BUFFER_SIZE];
  char shadow_node_name[NODE_NAME_BUFFER_SIZE];
};

struct BridgeMsg
{
  BridgeMsgType type;
  union Payload {
    BridgeMsgServicePayload service;
  } payload;
};

constexpr size_t BRIDGE_MSG_MAX_SIZE = sizeof(BridgeMsg);

// Wire size of a BridgeMsg carrying a specific payload variant: the tag plus
// just the active variant's bytes. Used both to size the datagram sent over
// the abstract-namespace UDS transport and to size auxiliary buffers.
template <typename PayloadT>
constexpr size_t bridge_msg_wire_size()
{
  return offsetof(BridgeMsg, payload) + sizeof(PayloadT);
}

// A Wake message is the tag alone.
constexpr size_t BRIDGE_WAKE_MSG_SIZE = offsetof(BridgeMsg, payload);

}  // namespace agnocast
