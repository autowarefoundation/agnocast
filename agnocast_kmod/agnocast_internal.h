/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#pragma once

#include "agnocast.h"
#include "agnocast_memory_allocator.h"

#include <linux/device.h>
#include <linux/eventfd.h>
#include <linux/fs.h>
#include <linux/hashtable.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/mm.h>  // kvzalloc, kvfree
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pid_namespace.h>
#include <linux/rcupdate.h>
#include <linux/refcount.h>
#include <linux/rwsem.h>
#include <linux/slab.h>  // kmalloc, kfree
#include <linux/swait.h>
#include <linux/tracepoint.h>
#include <linux/version.h>

extern int major;
extern struct class * agnocast_class;
extern struct device * agnocast_device;

// Locking convention:
//   Only agnocast_ioctl_ prefixed functions acquire locks. All other internal/static functions are
//   lock-free and rely on callers to hold the appropriate locks. Exceptions are
//   agnocast_process_exit_cleanup, agnocast_exit_free_data, and
//   agnocast_increment_message_entry_rc, which manage locks directly.
//
// Lock ordering (to prevent deadlocks, always acquire in this order):
//   1. The namespace lock     (struct agnocast_ns::rwsem, one per IPC namespace)
//   2. topic->rwsem           (per-topic, in struct topic_struct)
//   3. One of the leaf locks below, never two at once:
//      - the namespace registry mutex (agnocast_internal.c)
//      - agnocast_pid_index_lock      (agnocast_internal.c)
//      - mempool_lock                 (agnocast_memory_allocator.c)
// Two namespace locks are never held at once.
//
// The namespace lock is taken through agnocast_ns_read_lock() / agnocast_ns_write_lock() /
// agnocast_ns_write_lock_or_create(), which return the caller's struct agnocast_ns:
// - Read lock: when searching its tables and operating within a topic
// - Write lock: when adding/removing entries of its tables or its processes
// No lock is shared across namespaces except the leaves, which guard only a hash add/del or an
// allocator bookkeeping step. Another container's endpoint churn can still make this one wait, but
// only for one such step: a scan of the memory pools under mempool_lock (registration, exit,
// linking an endpoint, and the first receive after an endpoint change take it). Exit cleanup is
// also shared: one worker thread handles the exited pids of every namespace in order, so a
// namespace whose lock is held long delays the cleanup of the others.

// =========================================
// data structure

// hashtable size becomes 2^HASH_BITS
#define TOPIC_HASH_BITS 10
#define PUB_INFO_HASH_BITS 3
#define SUB_INFO_HASH_BITS 5
#define PROC_INFO_HASH_BITS 10
// At most one agent per (IPC namespace, domain), so the table is tiny.
#define DISCOVERY_AGENT_HASH_BITS 4
#define AGNOCAST_NS_HASH_BITS 6

// Covers typical ROS 2 fan-out without reallocation, at a negligible per-publisher cost.
#define NOTIFY_CTXS_MIN_CAPACITY 8

// All eventfd access goes through these wrappers so the KUnit build can substitute fakes; see
// agnocast_kunit/agnocast_kunit_eventfd.c for why real contexts are unobtainable there.
#ifdef KUNIT_BUILD
struct eventfd_ctx * agnocast_eventfd_get(int fd);
void agnocast_eventfd_signal(struct eventfd_ctx * ctx);
void agnocast_eventfd_put(struct eventfd_ctx * ctx);
#else
static inline struct eventfd_ctx * agnocast_eventfd_get(int fd)
{
  return eventfd_ctx_fdget(fd);
}

static inline void agnocast_eventfd_signal(struct eventfd_ctx * ctx)
{
#if KERNEL_VERSION(6, 8, 0) <= LINUX_VERSION_CODE
  eventfd_signal(ctx);
#else
  eventfd_signal(ctx, 1);
#endif
}

static inline void agnocast_eventfd_put(struct eventfd_ctx * ctx)
{
  eventfd_ctx_put(ctx);
}
#endif

// The KUnit build fakes other containers' PID namespaces, without references.
#ifdef KUNIT_BUILD
struct pid_namespace * agnocast_current_pid_ns(void);
bool agnocast_pid_ns_init_exited(struct pid_namespace * ns);
static inline struct pid_namespace * agnocast_get_pid_ns(struct pid_namespace * ns)
{
  return ns;
}
static inline void agnocast_put_pid_ns(struct pid_namespace * ns)
{
}
#else
static inline struct pid_namespace * agnocast_current_pid_ns(void)
{
  return task_active_pid_ns(current);
}
static inline struct pid_namespace * agnocast_get_pid_ns(struct pid_namespace * ns)
{
  return get_pid_ns(ns);
}
static inline void agnocast_put_pid_ns(struct pid_namespace * ns)
{
  put_pid_ns(ns);
}
// Its init has started exiting, after which the kernel kills its other processes.
static inline bool agnocast_pid_ns_init_exited(struct pid_namespace * ns)
{
  bool exited = true;
  rcu_read_lock();
  struct task_struct * init = pid_task(find_pid_ns(1, ns), PIDTYPE_PID);
  if (init) exited = atomic_read(&init->signal->live) == 0;
  rcu_read_unlock();
  return exited;
}
#endif

// The fields after creation change only while the namespace's state exists, under its lock (write):
// `exited` in the exit cleanup, `role` when a live bridge manager steps down. An exited entry can
// outlive the state (its unlink daemon died with it), but nothing writes it any more, so a reader
// in another namespace needs only RCU, and draining it recreates the state to remove it under the
// lock (agnocast_commit_exit_process()).
struct process_info
{
  bool exited;
  enum process_role role;
  pid_t global_pid;
  pid_t local_pid;
  struct mempool_entry * mempool_entry;
  const struct ipc_namespace * ipc_ns;
  // Referenced, unlike ipc_ns, so its address is not reused: it tells a killed container's exited
  // entries from a later container that got the same ipc_namespace address.
  struct pid_namespace * pid_ns;
  // The process's ROS_DOMAIN_ID (0 if unset), fixed for the process's lifetime.
  // Used as the domain component of the topic key for this process's operations.
  uint32_t domain_id;
  struct hlist_node node;
  struct rcu_head rcu_head;
};

struct publisher_info
{
  topic_local_id_t id;
  // The endpoint's ROS domain. Equals the owning wrapper's domain; carried per
  // endpoint because grouped wrappers share one htable holding both domains.
  uint32_t domain_id;
  pid_t pid;
  char * node_name;
  char * type_name;
  uint32_t qos_depth;
  bool qos_is_transient_local;
  uint32_t entries_num;
  // The messages it has published, so that its n-th carries n as publisher_seq.
  uint64_t published_num;
  bool is_bridge;
  // Set by the bridge manager once the ROS 2 publisher that carries this publisher's messages out
  // of a bridge subscriber with per-publisher history has matched the ROS 2 subscribers that bridge
  // subscriber counts. Until then they are not counted as this publisher's (see
  // ros2_subscriber_num_of()).
  bool bridge_writer_matched;
  // Removed by its owner but kept while a subscriber still references its entries. Left out of the
  // endpoint list.
  bool removed;
  // Bridge group route: when set, this publisher's messages go only to the non-bridge subscribers
  // whose QoS equals the route_qos_* below.
  bool route_by_qos;
  bool route_qos_is_transient_local;
  bool route_qos_is_reliable;
  uint32_t route_qos_depth;
  // Of an R2A bridge publisher: the ROS 2 publishers outside the bridge it passes on, which the
  // subscribers it reaches count as their own (see agnocast_ioctl_get_publisher_num()).
  uint32_t route_ros2_peer_num;
  // The eventfd contexts PUBLISH signals, in no particular order. Membership depends only on the
  // endpoints, never on the message, so the list is built as endpoints register and publish only
  // reads it.
  struct eventfd_ctx ** notify_ctxs;
  uint32_t notify_num;
  // Never below the topic's notifiable subscriber count, and never shrinks, so only a join can grow
  // it and every other rebuild is allocation-free.
  uint32_t notify_capacity;
  struct hlist_node node;
};

static inline void free_publisher_info(struct publisher_info * pub_info)
{
  kvfree(pub_info->notify_ctxs);
  kfree(pub_info->node_name);
  kfree(pub_info->type_name);
  kfree(pub_info);
}

struct subscriber_info
{
  topic_local_id_t id;
  unsigned int reference_slot;
  // The endpoint's ROS domain (see publisher_info::domain_id).
  uint32_t domain_id;
  pid_t pid;
  uint32_t qos_depth;
  bool qos_is_transient_local;
  bool qos_is_reliable;
  int64_t latest_received_entry_id;
  char * node_name;
  char * type_name;
  bool is_take_sub;
  bool ignore_local_publications;
  bool need_mmap_update;
  bool is_bridge;
  // Bridge group route: when set, this subscriber takes messages only of the non-bridge publishers
  // whose durability and depth equal the route_qos_* below.
  bool route_by_qos;
  bool route_qos_is_transient_local;
  uint32_t route_qos_depth;
  // Of an A2R bridge subscriber: the ROS 2 subscribers outside the bridge it passes on to, which
  // the publishers it takes from count as their own (see agnocast_ioctl_get_subscriber_num()).
  uint32_t route_ros2_peer_num;
  // A paused bridge subscriber is neither woken nor handed messages.
  bool paused;
  struct eventfd_ctx * notify_ctx;  // eventfd for publish notifications (NULL for take_sub)
  struct hlist_node node;
};

// Use agnocast_unlink_subscriber_info() instead unless the whole topic is being torn down: a
// subscriber leaving a live topic must also leave the publishers' notify lists.
static inline void free_subscriber_info(struct subscriber_info * sub_info)
{
  if (sub_info->notify_ctx) agnocast_eventfd_put(sub_info->notify_ctx);
  kfree(sub_info->node_name);
  kfree(sub_info->type_name);
  kfree(sub_info);
}

// Helper to copy a name_info string from userspace to a kernel stack buffer.
// Returns 0 on success, -EINVAL if too long, -EFAULT on copy failure.
static inline long copy_name_from_user(char * dst, size_t dst_size, const struct name_info * src)
{
  if (src->len >= dst_size) return -EINVAL;
  if (copy_from_user(dst, (const char __user *)src->ptr, src->len)) return -EFAULT;
  dst[src->len] = '\0';
  return 0;
}

struct domain_bridge_rule;

struct topic_struct
{
  struct rb_root entries;
  DECLARE_HASHTABLE(pub_info_htable, PUB_INFO_HASH_BITS);
  DECLARE_HASHTABLE(sub_info_htable, SUB_INFO_HASH_BITS);
  // Handles stay unique for the topic lifetime. Only the internal reference slots
  // are recycled, under the namespace write lock.
  topic_local_id_t current_pubsub_id;
  DECLARE_BITMAP(subscriber_slots, MAX_SUBSCRIBER_NUM);
  int64_t current_entry_id;
  // A number no earlier topic_struct had, set when it is made. A topic made again after all its
  // endpoints left restarts its ids from 0, so a reader of the endpoint list tells the two apart by
  // this.
  uint64_t generation;
  // Set by the Bridge Manager under the namespace lock READ only, so accessed with
  // READ_ONCE/WRITE_ONCE.
  uint32_t ros2_subscriber_num;
  uint32_t ros2_publisher_num;
  // Per-topic rwsem guarding the entries tree. Publish takes it for write. Receive, take and
  // message-entry reference release take it for read.
  // Structural changes, like adding or removing publishers and subscribers, run under
  // the namespace lock WRITE and do not take this rwsem. This is why holding the namespace read
  // lock for the whole receive keeps both the tree and this struct alive.
  // The query ioctls do not take it, for the same reason.
  struct rw_semaphore rwsem;
  // Number of topic_wrappers sharing this struct. 1 normally; 2 when a domain
  // bridge rule groups two domains' wrappers onto one entry/id space. The struct
  // is freed only when the last referencing wrapper is dropped.
  uint32_t wrapper_refcnt;
  // The domain bridge rule covering this topic, or NULL if none. Cached here so
  // the publish/receive hot path can check delivery direction without a lookup.
  const struct domain_bridge_rule * rule;
};

struct topic_wrapper
{
  // Part of the topic identity: topics with the same name/ipc_ns but different
  // ROS_DOMAIN_ID are distinct wrappers and do not match (ROS 2 domain isolation).
  uint32_t domain_id;
  char * key;
  struct topic_struct * topic;
  struct hlist_node node;
};

struct entry_node
{
  struct rb_node node;
  int64_t entry_id;  // rbtree key
  topic_local_id_t publisher_id;
  uint64_t msg_virtual_address;
  // Which of its publisher's messages this is, counted from 1 (see publisher_info::published_num).
  uint64_t publisher_seq;
  // Per-subscriber boolean flag: if bit is set, subscriber is holding a reference.
  // When subscriber releases the reference, the bit is cleared.
  DECLARE_BITMAP(referencing_subscribers, MAX_TOPIC_LOCAL_ID);
};
// One is allocated per retained message: past 2048 bytes, each would take a 4 KiB object.
static_assert(sizeof(struct entry_node) <= 2048, "entry_node must fit in kmalloc-2k");

struct bridge_info
{
  char * topic_name;
  pid_t pid;
  bool has_r2a;  // ROS2 -> Agnocast
  bool has_a2r;  // Agnocast -> ROS2
  struct hlist_node node;
};

// A domain bridge rule relays one topic between two ROS domains within one IPC
// namespace. The pair is stored canonically (domain_a < domain_b) with the enabled
// direction(s) in a_to_b / b_to_a. See add_domain_rule in agnocast_ioctl.c for the
// rules on adding one.
struct domain_bridge_rule
{
  // Per-domain topic names. Equal when the rule does not rename; a rename pairs
  // topic_name_a@domain_a with topic_name_b@domain_b. Delivery stays zero-copy
  // either way -- only the two wrappers' keys differ.
  char * topic_name_a;
  char * topic_name_b;
  uint32_t domain_a;  // canonical ordering: domain_a < domain_b
  uint32_t domain_b;
  bool a_to_b;  // deliver domain_a's publications to domain_b's subscribers
  bool b_to_a;
  // When set, topic_name_a is a prefix rather than a whole name and topic_name_b equals it: the
  // rule pairs every topic whose name starts with the prefix against the *same* name in the other
  // domain, so a prefix rule never renames.
  bool is_prefix;
  struct hlist_node node;
};

// The state of one IPC namespace. Created by the first ioctl that registers something in it, and
// retired by the write unlock that leaves it empty. The ipc_namespace pointer is only a key: no
// reference is held, because put_ipc_ns() is not exported to modules on every kernel.
struct agnocast_ns
{
  // Both precede the tables below: kvfree_rcu() needs the rcu_head within the first 4 KiB.
  struct rcu_head rcu_head;
  struct hlist_node node;
  // Holders: the registry while the namespace is in it, plus each task between looking it up and
  // unlocking it. The memory is freed when the last one lets go.
  refcount_t ref;
  const struct ipc_namespace * ipc_ns;
  struct rw_semaphore rwsem;
  // Set under rwsem WRITE when the namespace leaves the registry. A task that looked it up before
  // then sees it once it has the lock, and looks the namespace up again.
  bool dead;
  // This namespace's process_info entries that have not exited yet, the unlink daemon's included.
  // An exited entry stays in proc_info_htable until the unlink daemon drains it or its PID
  // namespace's init exits, but does not keep the namespace: the daemon is counted here, and the
  // exit worker recreates the state to remove it.
  uint32_t alive_proc_num;
  // This namespace's entries in discovery_agent_htable.
  uint32_t agent_num;
  DECLARE_HASHTABLE(topic_hashtable, TOPIC_HASH_BITS);
  DECLARE_HASHTABLE(bridge_htable, TOPIC_HASH_BITS);
  DECLARE_HASHTABLE(domain_rule_htable, TOPIC_HASH_BITS);
};

// The namespace state is allocated through this wrapper so the KUnit build can make it fail; see
// agnocast_kunit/agnocast_kunit_ipc_ns.c.
#ifdef KUNIT_BUILD
struct agnocast_ns * agnocast_ns_alloc(void);
#else
static inline struct agnocast_ns * agnocast_ns_alloc(void)
{
  struct agnocast_ns * ns = kvzalloc(sizeof(*ns), GFP_KERNEL);
  return ns;
}
#endif

// Look up the namespace and lock it. Return NULL when it has no state yet, so a read-only caller
// can report "nothing" without creating any.
struct agnocast_ns * agnocast_ns_read_lock(const struct ipc_namespace * ipc_ns);
struct agnocast_ns * agnocast_ns_write_lock(const struct ipc_namespace * ipc_ns);
// For callers that register something. Returns ERR_PTR(-ENOMEM) instead of NULL.
struct agnocast_ns * agnocast_ns_write_lock_or_create(const struct ipc_namespace * ipc_ns);
// The unlock functions accept NULL, the result of a lookup that found nothing, and do nothing.
void agnocast_ns_read_unlock(struct agnocast_ns * ns);
// Retires the namespace if this left it empty.
void agnocast_ns_write_unlock(struct agnocast_ns * ns);
// Module unload: write-locks some namespace (NULL once none is left), to be torn down and
// passed to agnocast_ns_retire_and_unlock().
struct agnocast_ns * agnocast_ns_write_lock_any(void);
void agnocast_ns_retire_and_unlock(struct agnocast_ns * ns);
#ifdef KUNIT_BUILD
// Unlocked, unreferenced lookup, for KUnit cases that only check whether the state exists.
struct agnocast_ns * agnocast_ns_peek(const struct ipc_namespace * ipc_ns);
// A lookup's reference and its lock, split so a KUnit case can retire the namespace in between.
struct agnocast_ns * agnocast_ns_get(const struct ipc_namespace * ipc_ns);
bool agnocast_ns_lock_alive(struct agnocast_ns * ns, bool write);
#endif

// The discovery agent's liveness, owned by the kmod so the fork gate and the
// singleton claim share one source of truth (no userspace flock). Hashed by pid
// (removal and is_agnocast_pid() are by pid); a (ns, domain) lookup scans. Unlike
// process_info there is no `exited` flag: the entry is removed the moment the
// agent exits, so "registered" always means "alive".
struct discovery_agent_info
{
  pid_t pid;
  const struct ipc_namespace * ipc_ns;
  uint32_t domain_id;
  struct hlist_node node;
  struct rcu_head rcu_head;  // read from the atomic sched_process_exit path via is_agnocast_pid()
};

// Caller holds the namespace lock.
struct discovery_agent_info * agnocast_find_discovery_agent(
  const struct agnocast_ns * ns, const uint32_t domain_id);
// The namespace a pid registered its process_info / discovery agent in, or NULL. Only a key for
// agnocast_ns_write_lock(): the entry itself may be gone by the time the caller has the lock.
// Looked up separately because one pid can have both, in different namespaces: a stale exited
// process_info and a live discovery agent that reused the pid.
const struct ipc_namespace * agnocast_find_process_ipc_ns(const pid_t pid);
const struct ipc_namespace * agnocast_find_discovery_agent_ipc_ns(const pid_t pid);

int agnocast_get_size_sub_info_htable(struct topic_wrapper * wrapper);

int agnocast_get_size_pub_info_htable(struct topic_wrapper * wrapper);

// True if the (possibly shared) topic_struct holds any endpoint in this wrapper's
// own domain. Used to decide when to drop a single wrapper of a grouped pair.
bool agnocast_wrapper_has_domain_endpoints(const struct topic_wrapper * wrapper);

bool agnocast_is_referenced(struct entry_node * en);

// Caller holds the namespace lock.
struct process_info * agnocast_find_process_info(const struct agnocast_ns * ns, const pid_t pid);
bool agnocast_pid_has_process_info(const pid_t pid);
// The process and discovery-agent tables are private to agnocast_internal.c. The functions below
// are the only ways to change them, so each change keeps the namespace's alive_proc_num and
// agent_num in step.

// Caller holds the namespace lock (write).
void agnocast_add_process_info(struct agnocast_ns * ns, struct process_info * proc_info);
void agnocast_remove_process_info(struct agnocast_ns * ns, struct process_info * proc_info);
void agnocast_add_discovery_agent_info(
  struct agnocast_ns * ns, struct discovery_agent_info * agent);
void agnocast_remove_discovery_agent_by_pid(struct agnocast_ns * ns, const pid_t pid);

// Read only. Caller holds the namespace lock.
bool agnocast_has_alive_bridge_manager(const struct agnocast_ns * ns, const uint32_t domain_id);
bool agnocast_has_alive_unlink_daemon(const struct agnocast_ns * ns);
int agnocast_get_process_num_except_unlink_daemon(const struct agnocast_ns * ns);
int agnocast_get_process_num_in_domain_except_unlink_daemon(
  const struct agnocast_ns * ns, const uint32_t domain_id);
int agnocast_get_alive_process_num_in_domain_except_unlink_daemon(
  const struct agnocast_ns * ns, const uint32_t domain_id);
// Read only, under RCU. Needs no namespace lock: exited entries outlive the namespace's state.
pid_t agnocast_find_exited_process(
  const struct ipc_namespace * ipc_ns, const struct pid_namespace * pid_ns, pid_t * ret_local_pid);

// Module unload only.
void agnocast_remove_all_process_info(void);
void agnocast_remove_all_discovery_agents(void);

void agnocast_remove_entry_node(struct topic_wrapper * wrapper, struct entry_node * en);

// Unlink a wrapper and free it. The shared topic_struct (its rbtree and the
// struct itself) is freed only when the last referencing wrapper is dropped, so
// a grouped partner keeps working until it too is released.
void agnocast_release_topic_wrapper(struct topic_wrapper * wrapper);

// The single place a subscriber is dropped from a live topic, so that releasing its eventfd
// context and rebuilding the notify lists pointing at it cannot be forgotten at one call site.
// Caller holds the namespace lock (write).
void agnocast_unlink_subscriber_info(
  struct topic_wrapper * wrapper, struct subscriber_info * sub_info);

// Recomputes the publishers' notify lists, for the one caller that unlinks subscribers in bulk and
// so cannot use agnocast_unlink_subscriber_info(). Caller holds the namespace lock (write).
void agnocast_rebuild_notify_lists(struct topic_wrapper * wrapper);

long agnocast_ioctl(struct file * file, unsigned int cmd, unsigned long arg);

// Ring buffer to hold exited pids.
// EXIT_QUEUE_SIZE (65536) far exceeds mempool_num (default 4096), and only Agnocast PIDs are
// enqueued (via is_agnocast_pid()), each exiting at most once, so the ring buffer cannot overflow.
// pid_queue_lock is a raw_spinlock_t and worker_wait an swait queue because
// agnocast_enqueue_exit_pid() runs in tracepoint context, where sleeping locks are forbidden on
// PREEMPT_RT (spinlock_t, including the one embedded in wait_queue_head, becomes a sleeping
// rt_mutex there). No taker runs in IRQ context, so the plain lock variants (without _irqsave)
// suffice.
extern raw_spinlock_t pid_queue_lock;
extern pid_t exit_pid_queue[EXIT_QUEUE_SIZE];
extern uint32_t queue_head;
extern uint32_t queue_tail;

extern struct task_struct * worker_task;
extern struct swait_queue_head worker_wait;
extern int has_new_pid;

extern struct tracepoint * tp_sched_process_exit;

void agnocast_process_exit(void * data, struct task_struct * task);
void agnocast_remove_exited_process_info_of_dead_pid_ns(void);
