/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
/*
 * The ioctl ABI shared by agnocast_kmod (C, kernel) and the userspace packages (C++).
 * This is the single source of truth: agnocast_kmod/agnocast_ioctl_abi.h is a symlink to this
 * file, and agnocastlib includes it from the installed agnocast_ioctl_wrapper headers.
 *
 * System headers are included first, at global scope. Under C++ the ABI types then live in
 * namespace agnocast so callers never need to wrap this include in a namespace (which would put
 * later-added system includes into that namespace, depending on include order).
 */
#pragma once

#ifdef __KERNEL__
#include <linux/ioctl.h>
#include <linux/limits.h>
#include <linux/types.h>
#define AGNOCAST_ABI_U32_MAX U32_MAX
#else
#include <stdint.h>
#include <sys/ioctl.h>
#include <sys/types.h>
#ifndef __cplusplus
#include <stdbool.h>
#endif
#define AGNOCAST_ABI_U32_MAX UINT32_MAX
#endif

#ifdef __cplusplus
#define AGNOCAST_ABI_ASSERT_SIZE(type, size) \
  static_assert(sizeof(type) == (size), "ioctl ABI size changed: " #type)
#else
#define AGNOCAST_ABI_ASSERT_SIZE(type, size) \
  _Static_assert(sizeof(type) == (size), "ioctl ABI size changed: " #type)
#endif

#ifdef __cplusplus
namespace agnocast
{
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"  // anonymous structs inside unions
#endif

#define MAX_PUBLISHER_NUM 1024    // Maximum number of publishers per topic
#define MAX_TOPIC_LOCAL_ID 16000  // Bitmap size for per-entry subscriber reference tracking
#define MAX_SUBSCRIBER_NUM \
  (MAX_TOPIC_LOCAL_ID - MAX_PUBLISHER_NUM)  // Maximum number of subscribers per topic
/* Maximum number of entries that can be received at one ioctl. This value is heuristically set to
 * balance the number of calling ioctl and the overhead of copying data between user and kernel
 * space. */
#define MAX_RECEIVE_NUM 10
#define MAX_RELEASE_NUM 3           // Maximum number of entries that can be released at one ioctl
#define NODE_NAME_BUFFER_SIZE 256   // Maximum length of node name: 256 characters
#define MAX_NODE_NUM 4096           // Maximum number of node names returned by GET_NODE_NAMES
#define TOPIC_NAME_BUFFER_SIZE 256  // Maximum length of topic name: 256 characters
#define VERSION_BUFFER_LEN 32       // Maximum size of version number represented as a string
#define MAX_TOPIC_NUM 16384         // Max topics returned by GET_TOPIC_LIST and GET_NODE_*_TOPICS

typedef int32_t topic_local_id_t;
struct publisher_shm_info
{
  pid_t pid;  // Must be a local PID, not a global PID
  uint64_t shm_addr;
  uint64_t shm_size;
};
struct name_info
{
  const char * ptr;
  uint64_t len;
};

struct ioctl_get_version_args
{
  char ret_version[VERSION_BUFFER_LEN];
};

union ioctl_get_node_names_args {
  struct
  {
    uint64_t node_name_buffer_addr;
    uint32_t node_name_buffer_size;
  };
  uint32_t ret_node_num;
};

// The unlink daemon has no domain of its own.
#define AGNOCAST_DOMAIN_ID_NONE AGNOCAST_ABI_U32_MAX

enum process_role {
  PROCESS_ROLE_APPLICATION = 0,
  PROCESS_ROLE_BRIDGE_MANAGER = 1,
  PROCESS_ROLE_UNLINK_DAEMON = 2,
};

union ioctl_add_process_args {
  struct
  {
    uint32_t role;       // enum process_role
    uint32_t domain_id;  // The process's ROS_DOMAIN_ID (0 if unset).
  };
  struct
  {
    uint64_t ret_addr;
    uint64_t ret_shm_size;
    bool ret_unlink_daemon_exist;
    bool ret_bridge_daemon_exist;
    bool ret_discovery_agent_exist;
  };
};

union ioctl_add_subscriber_args {
  struct
  {
    struct name_info topic_name;
    struct name_info node_name;
    uint32_t qos_depth;
    bool qos_is_transient_local;
    bool qos_is_reliable;
    bool is_take_sub;
    bool ignore_local_publications;
    bool is_bridge;
    int32_t eventfd;  // eventfd created by userspace, passed to the kernel for publish notification
  };
  struct
  {
    topic_local_id_t ret_id;
  };
};

union ioctl_add_publisher_args {
  struct
  {
    struct name_info topic_name;
    struct name_info node_name;
    uint32_t qos_depth;
    bool qos_is_transient_local;
    bool is_bridge;
  };
  struct
  {
    topic_local_id_t ret_id;
  };
};

struct ioctl_update_entry_args
{
  struct name_info topic_name;
  topic_local_id_t pubsub_id;
  int64_t entry_id;
};

union ioctl_receive_msg_args {
  struct
  {
    struct name_info topic_name;
    topic_local_id_t subscriber_id;
    // Unlike ret_* fields which are returned via the union copy, publisher shm info is written
    // directly to this user-space buffer via copy_to_user. The caller must ensure the buffer
    // remains valid until the ioctl returns.
    uint64_t pub_shm_info_addr;
    uint32_t pub_shm_info_size;
  };
  struct
  {
    uint16_t ret_entry_num;
    bool ret_call_again;
    int64_t ret_entry_ids[MAX_RECEIVE_NUM];
    uint64_t ret_entry_addrs[MAX_RECEIVE_NUM];
    uint32_t ret_pub_shm_num;
  };
};

union ioctl_publish_msg_args {
  struct
  {
    struct name_info topic_name;
    topic_local_id_t publisher_id;
    uint64_t msg_virtual_address;
  };
  struct
  {
    int64_t ret_entry_id;
    uint32_t ret_released_num;
    uint64_t ret_released_addrs[MAX_RELEASE_NUM];
  };
};

union ioctl_take_msg_args {
  struct
  {
    struct name_info topic_name;
    topic_local_id_t subscriber_id;
    bool allow_same_message;
    // Unlike ret_* fields which are returned via the union copy, publisher shm info is written
    // directly to this user-space buffer via copy_to_user. The caller must ensure the buffer
    // remains valid until the ioctl returns.
    uint64_t pub_shm_info_addr;
    uint32_t pub_shm_info_size;
  };
  struct
  {
    uint64_t ret_addr;
    int64_t ret_entry_id;
    uint32_t ret_pub_shm_num;
  };
};

union ioctl_get_subscriber_num_args {
  struct name_info topic_name;
  struct
  {
    uint32_t ret_other_process_subscriber_num;
    uint32_t ret_same_process_subscriber_num;
    uint32_t ret_ros2_subscriber_num;
    // Subscribers in the domain a bridge rule pairs this one with, counted only where the rule
    // delivers this way round. Disjoint from the own-domain counts above.
    uint32_t ret_other_domain_subscriber_num;
    bool ret_a2r_bridge_exist;
    bool ret_r2a_bridge_exist;
  };
};

union ioctl_get_publisher_num_args {
  struct name_info topic_name;
  struct
  {
    uint32_t ret_publisher_num;
    uint32_t ret_ros2_publisher_num;
    bool ret_r2a_bridge_exist;
    bool ret_a2r_bridge_exist;
  };
};

struct ioctl_get_exit_process_args
{
  bool ret_daemon_should_exit;
  pid_t ret_pid;
};

struct ioctl_get_subscriber_qos_args
{
  struct
  {
    struct name_info topic_name;
    topic_local_id_t subscriber_id;
  };
  struct
  {
    uint32_t ret_depth;
    bool ret_is_transient_local;
    bool ret_is_reliable;
  };
};

struct ioctl_get_publisher_qos_args
{
  struct
  {
    struct name_info topic_name;
    topic_local_id_t publisher_id;
  };
  struct
  {
    uint32_t ret_depth;
    bool ret_is_transient_local;
  };
};

struct ioctl_remove_subscriber_args
{
  struct name_info topic_name;
  topic_local_id_t subscriber_id;
};

struct ioctl_remove_publisher_args
{
  struct name_info topic_name;
  topic_local_id_t publisher_id;
};

struct ioctl_add_bridge_args
{
  struct
  {
    struct name_info topic_name;
    bool is_r2a;
  };
  struct
  {
    pid_t ret_pid;
    bool ret_has_r2a;
    bool ret_has_a2r;
  };
};

struct ioctl_remove_bridge_args
{
  struct name_info topic_name;
  bool is_r2a;
};

struct ioctl_check_and_request_bridge_shutdown_args
{
  bool ret_should_shutdown;
};

// The caller's IPC namespace and pid come from `current` in the kmod, so they are
// not passed here; only the domain is (the kernel cannot infer a ROS_DOMAIN_ID).
struct ioctl_discovery_agent_should_exit_args
{
  uint32_t domain_id;
  // false: read-only idle poll (userspace counts consecutive idle polls before exiting).
  // true: atomic exit gate -- deregister iff the domain is truly empty, serialized against
  // add_process so a process racing in vetoes the exit instead of being orphaned.
  bool commit;
  bool ret_should_exit;
};

// The caller's IPC namespace and pid come from `current` in the kmod, so they are
// not passed here; only the domain is (the kernel cannot infer a ROS_DOMAIN_ID).
struct ioctl_add_discovery_agent_args
{
  uint32_t domain_id;
  bool ret_owned_by_caller;  // false: someone else owns this (ns, domain); caller must exit
};

// The caller's IPC namespace and pid come from `current` in the kmod, so they are
// not passed here; only the domain is (the kernel cannot infer a ROS_DOMAIN_ID).
struct ioctl_discovery_agent_exists_args
{
  uint32_t domain_id;
  bool
    ret_exists;  // whether an agent is registered for this (ns, domain); read-only liveness query
};

struct ioctl_set_ros2_subscriber_num_args
{
  struct name_info topic_name;
  uint32_t ros2_subscriber_num;
};

struct ioctl_set_ros2_publisher_num_args
{
  struct name_info topic_name;
  uint32_t ros2_publisher_num;
};

struct ioctl_add_domain_bridge_args
{
  // topic_name_from / topic_name_to may differ (rename); equal for a plain bridge.
  struct name_info topic_name_from;
  struct name_info topic_name_to;
  uint32_t from_domain;
  uint32_t to_domain;
};

// Bridges every topic whose name starts with topic_name_prefix, pairing it with the identical
// name in the other domain. For topic families whose full names appear only at runtime and so
// cannot be listed in a config -- an Agnocast service's per-client response topics.
struct ioctl_add_domain_bridge_prefix_args
{
  struct name_info topic_name_prefix;
  uint32_t from_domain;
  uint32_t to_domain;
};

// ================================================
// ros2cli ioctls

union ioctl_topic_list_args {
  struct
  {
    uint64_t topic_name_buffer_addr;
    // Parallel array of uint32 domain_ids, one per returned topic name. The same
    // topic name can appear in multiple domains, so the caller pairs name[i] with
    // domain_id[i] to disambiguate. Pass 0 to skip domain output.
    uint64_t domain_id_buffer_addr;
    uint32_t topic_name_buffer_size;
  };
  uint32_t ret_topic_num;
};

union ioctl_node_info_args {
  struct
  {
    struct name_info node_name;
    uint64_t topic_name_buffer_addr;
    uint32_t topic_name_buffer_size;
  };
  uint32_t ret_topic_num;
};

struct topic_info_ret
{
  char node_name[NODE_NAME_BUFFER_SIZE];
  uint32_t qos_depth;
  bool qos_is_transient_local;
  bool qos_is_reliable;
  bool is_bridge;
};

union ioctl_topic_info_args {
  struct
  {
    struct name_info topic_name;
    uint64_t topic_info_ret_buffer_addr;
    uint32_t topic_info_ret_buffer_size;
    // Which domain's endpoints to return. A topic name can exist in multiple
    // domains; the caller selects one (paired with get_topic_list output).
    uint32_t domain_id;
  };
  uint32_t ret_topic_info_ret_num;
};

// GPU device-memory region sharing: the module holds each region's liveness
// reference and installs a descriptor for it per importer. See docs/gpu_ipc.md.
#define GPU_DEVICE_UUID_SIZE 16
// Regions a publisher may hold at once. Reaching it is not terminal: a region
// holding no message can be removed to make room for another.
#define MAX_GPU_REGION_NUM_PER_PUBLISHER 16

// The mechanism a region's export uses, mirrored from
// agnocast::internal::GpuMemoryBackendType. The module acts on the value only to
// check that the handle is the kind that mechanism uses, so a mechanism it does
// not know is refused rather than passed through.
//
// These values cross the userspace-kernel ABI: never renumber or reuse one. 2 is
// spoken for by NvSciBuf, which the module does not implement.
#define AGNOCAST_GPU_BACKEND_VMM 1

union ioctl_add_gpu_region_args {
  struct
  {
    struct name_info topic_name;
    topic_local_id_t publisher_id;
    uint32_t backend_type;
    uint32_t slot_size;
    uint32_t slot_count;
    uint64_t mapped_size;
    uint8_t device_uuid[GPU_DEVICE_UUID_SIZE];
    int32_t handle_fd;
  };
  // Unique for the module's lifetime and never reused. The publisher records it
  // in each message written into this region, and a subscriber resolves it back
  // to its own mapping.
  uint32_t ret_region_id;
};

union ioctl_get_gpu_region_args {
  struct
  {
    struct name_info topic_name;
    topic_local_id_t publisher_id;
    // Who is asking: authorization, not routing. Must name a subscriber of this
    // topic belonging to the calling process.
    topic_local_id_t subscriber_id;
    // The region id read out of the message being resolved, or 0 for "any",
    // which is what a caller that has not seen a message yet asks for.
    uint32_t region_id;
  };
  struct
  {
    uint32_t ret_backend_type;
    uint32_t ret_slot_size;
    uint32_t ret_slot_count;
    uint64_t ret_mapped_size;
    uint8_t ret_device_uuid[GPU_DEVICE_UUID_SIZE];
    // A descriptor installed in the calling process for the same open file the
    // kernel module holds.
    int32_t ret_handle_fd;
    uint32_t ret_region_id;
  };
};

// Asks which of the named regions the module still holds. Keyed on region ids
// alone, which are unique for the module's lifetime and never reused, so it
// needs no publisher or subscriber to authorize against -- and an importer can
// still ask after the publisher it imported from is gone, which is exactly when
// it needs to. Batched because an importer sweeps everything it has mapped at
// once.
#define MAX_GPU_REGION_QUERY_NUM 64

union ioctl_gpu_region_exists_args {
  struct
  {
    // Array of `region_num` uint32_t ids, read through copy_from_user rather
    // than the struct, like other variable-length ioctl payloads.
    uint64_t region_ids_addr;
    uint32_t region_num;
  };
  // Bit i is set when the i-th id given is still registered.
  uint64_t ret_exists_bitmap;
};

// Releases the module's liveness reference on one region. The caller must own
// the publisher and must already know that no message refers to the region;
// the module cannot check that, as it never sees which region a message used.
struct ioctl_remove_gpu_region_args
{
  struct name_info topic_name;
  topic_local_id_t publisher_id;
  uint32_t region_id;
};

// Releases the caller's own entries that QoS depth no longer retains, reporting
// their addresses exactly as a publish does. A GPU publisher reclaims its slots
// by destroying the messages named here; a publish is the only other thing that
// reports them, and a publisher with no free slot has nothing to publish. See
// docs/gpu_ipc.md.
union ioctl_reclaim_msgs_args {
  struct
  {
    struct name_info topic_name;
    topic_local_id_t publisher_id;
  };
  struct
  {
    uint32_t ret_released_num;
    uint64_t ret_released_addrs[MAX_RELEASE_NUM];
  };
};


// ================================================
// ioctl commands

#define AGNOCAST_GET_VERSION_CMD _IOR(0xA6, 1, struct ioctl_get_version_args)
#define AGNOCAST_ADD_PROCESS_CMD _IOWR(0xA6, 2, union ioctl_add_process_args)
#define AGNOCAST_ADD_SUBSCRIBER_CMD _IOWR(0xA6, 3, union ioctl_add_subscriber_args)
#define AGNOCAST_ADD_PUBLISHER_CMD _IOWR(0xA6, 4, union ioctl_add_publisher_args)
#define AGNOCAST_RELEASE_SUB_REF_CMD _IOW(0xA6, 6, struct ioctl_update_entry_args)
#define AGNOCAST_PUBLISH_MSG_CMD _IOWR(0xA6, 7, union ioctl_publish_msg_args)
#define AGNOCAST_RECEIVE_MSG_CMD _IOWR(0xA6, 8, union ioctl_receive_msg_args)
#define AGNOCAST_TAKE_MSG_CMD _IOWR(0xA6, 9, union ioctl_take_msg_args)
#define AGNOCAST_GET_SUBSCRIBER_NUM_CMD _IOWR(0xA6, 10, union ioctl_get_subscriber_num_args)
#define AGNOCAST_GET_EXIT_PROCESS_CMD _IOR(0xA6, 11, struct ioctl_get_exit_process_args)
#define AGNOCAST_GET_SUBSCRIBER_QOS_CMD _IOWR(0xA6, 12, struct ioctl_get_subscriber_qos_args)
#define AGNOCAST_GET_PUBLISHER_QOS_CMD _IOWR(0xA6, 13, struct ioctl_get_publisher_qos_args)
#define AGNOCAST_ADD_BRIDGE_CMD _IOWR(0xA6, 14, struct ioctl_add_bridge_args)
#define AGNOCAST_REMOVE_BRIDGE_CMD _IOW(0xA6, 15, struct ioctl_remove_bridge_args)
#define AGNOCAST_GET_PUBLISHER_NUM_CMD _IOWR(0xA6, 16, union ioctl_get_publisher_num_args)
#define AGNOCAST_REMOVE_SUBSCRIBER_CMD _IOW(0xA6, 17, struct ioctl_remove_subscriber_args)
#define AGNOCAST_REMOVE_PUBLISHER_CMD _IOW(0xA6, 18, struct ioctl_remove_publisher_args)
#define AGNOCAST_CHECK_AND_REQUEST_BRIDGE_SHUTDOWN_CMD \
  _IOR(0xA6, 19, struct ioctl_check_and_request_bridge_shutdown_args)
#define AGNOCAST_GET_TOPIC_LIST_CMD _IOWR(0xA6, 20, union ioctl_topic_list_args)
#define AGNOCAST_GET_TOPIC_SUBSCRIBER_INFO_CMD _IOWR(0xA6, 21, union ioctl_topic_info_args)
#define AGNOCAST_GET_TOPIC_PUBLISHER_INFO_CMD _IOWR(0xA6, 22, union ioctl_topic_info_args)
#define AGNOCAST_GET_NODE_SUBSCRIBER_TOPICS_CMD _IOWR(0xA6, 23, union ioctl_node_info_args)
#define AGNOCAST_GET_NODE_PUBLISHER_TOPICS_CMD _IOWR(0xA6, 24, union ioctl_node_info_args)
#define AGNOCAST_SET_ROS2_SUBSCRIBER_NUM_CMD \
  _IOW(0xA6, 25, struct ioctl_set_ros2_subscriber_num_args)
#define AGNOCAST_SET_ROS2_PUBLISHER_NUM_CMD _IOW(0xA6, 26, struct ioctl_set_ros2_publisher_num_args)
#define AGNOCAST_NOTIFY_BRIDGE_SHUTDOWN_CMD _IO(0xA6, 27)
#define AGNOCAST_ADD_DOMAIN_BRIDGE_CMD _IOW(0xA6, 28, struct ioctl_add_domain_bridge_args)
#define AGNOCAST_DISCOVERY_AGENT_SHOULD_EXIT_CMD \
  _IOWR(0xA6, 29, struct ioctl_discovery_agent_should_exit_args)
#define AGNOCAST_ADD_DISCOVERY_AGENT_CMD _IOWR(0xA6, 30, struct ioctl_add_discovery_agent_args)
#define AGNOCAST_DISCOVERY_AGENT_EXISTS_CMD \
  _IOWR(0xA6, 31, struct ioctl_discovery_agent_exists_args)
#define AGNOCAST_ADD_DOMAIN_BRIDGE_PREFIX_CMD \
  _IOW(0xA6, 32, struct ioctl_add_domain_bridge_prefix_args)
#define AGNOCAST_GET_NODE_NAMES_CMD _IOWR(0xA6, 33, union ioctl_get_node_names_args)
#define AGNOCAST_ADD_GPU_REGION_CMD _IOWR(0xA6, 34, union ioctl_add_gpu_region_args)
#define AGNOCAST_GET_GPU_REGION_CMD _IOWR(0xA6, 35, union ioctl_get_gpu_region_args)
#define AGNOCAST_REMOVE_GPU_REGION_CMD _IOW(0xA6, 36, struct ioctl_remove_gpu_region_args)
#define AGNOCAST_RECLAIM_MSGS_CMD _IOWR(0xA6, 37, union ioctl_reclaim_msgs_args)
#define AGNOCAST_GPU_REGION_EXISTS_CMD _IOWR(0xA6, 38, union ioctl_gpu_region_exists_args)

// ================================================
// Size pins (LP64). The ioctl command number encodes the argument size, so any change here is an
// ABI break that must be made deliberately on both the kmod and userspace sides.

AGNOCAST_ABI_ASSERT_SIZE(struct publisher_shm_info, 24);
AGNOCAST_ABI_ASSERT_SIZE(struct name_info, 16);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_get_version_args, 32);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_get_node_names_args, 16);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_add_process_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_add_subscriber_args, 48);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_add_publisher_args, 40);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_update_entry_args, 32);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_receive_msg_args, 176);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_publish_msg_args, 40);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_take_msg_args, 40);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_get_subscriber_num_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_get_publisher_num_args, 16);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_get_exit_process_args, 8);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_get_subscriber_qos_args, 32);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_get_publisher_qos_args, 32);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_remove_subscriber_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_remove_publisher_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_add_bridge_args, 32);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_remove_bridge_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_check_and_request_bridge_shutdown_args, 1);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_discovery_agent_should_exit_args, 8);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_add_discovery_agent_args, 8);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_discovery_agent_exists_args, 8);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_set_ros2_subscriber_num_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_set_ros2_publisher_num_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_add_domain_bridge_args, 40);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_add_domain_bridge_prefix_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_topic_list_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_node_info_args, 32);
AGNOCAST_ABI_ASSERT_SIZE(struct topic_info_ret, 264);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_topic_info_args, 32);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_add_gpu_region_args, 64);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_get_gpu_region_args, 48);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_gpu_region_exists_args, 16);
AGNOCAST_ABI_ASSERT_SIZE(struct ioctl_remove_gpu_region_args, 24);
AGNOCAST_ABI_ASSERT_SIZE(union ioctl_reclaim_msgs_args, 32);

#ifdef __cplusplus
#pragma GCC diagnostic pop
}  // namespace agnocast
#endif

#undef AGNOCAST_ABI_ASSERT_SIZE
