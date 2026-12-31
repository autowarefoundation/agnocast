// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_internal.h"

#ifndef KUNIT_BUILD
// Kernel module uses global PIDs, whereas user-space and the interface between them use local PIDs.
// Thus, PIDs must be converted from global to local before they are passed from kernel to user.
static pid_t convert_pid_to_local(pid_t global_pid)
{
  rcu_read_lock();

  struct pid * pid_struct = find_pid_ns(global_pid, &init_pid_ns);
  if (!pid_struct) {
    dev_warn(
      agnocast_device, "Cannot convert global pid=%d to local pid (%s)\n", global_pid, __func__);
    rcu_read_unlock();
    return -1;
  }

  const pid_t local_pid = pid_vnr(pid_struct);

  rcu_read_unlock();

  return local_pid;
}
#endif

static unsigned long get_topic_hash(const char * str)
{
  unsigned long hash = full_name_hash(NULL /*namespace*/, str, strlen(str));
  return hash_min(hash, TOPIC_HASH_BITS);
}

static struct topic_wrapper * find_topic(
  const struct agnocast_ns * ns, const char * topic_name, uint32_t domain_id)
{
  lockdep_assert_held(&ns->rwsem);
  struct topic_wrapper * entry;
  unsigned long hash_val = get_topic_hash(topic_name);

  hash_for_each_possible(ns->topic_hashtable, entry, node, hash_val)
  {
    if (entry->domain_id == domain_id && strcmp(entry->key, topic_name) == 0) return entry;
  }

  return NULL;
}

// A process operates in exactly one ROS_DOMAIN_ID, recorded in its process_info.
// Returns the default domain 0 if the process is not registered.
// Caller must hold the namespace lock (same as agnocast_find_process_info).
static uint32_t get_process_domain_id(const struct agnocast_ns * ns, pid_t pid)
{
  struct process_info * proc_info = agnocast_find_process_info(ns, pid);
  return proc_info ? proc_info->domain_id : 0;
}

static uint32_t get_current_domain_id(const struct agnocast_ns * ns)
{
  return get_process_domain_id(ns, current->tgid);
}

// find_topic variant for operations on behalf of the calling process: matches in
// the caller's own domain. Caller holds the namespace lock.
static struct topic_wrapper * find_topic_for_current(
  const struct agnocast_ns * ns, const char * topic_name)
{
  lockdep_assert_held(&ns->rwsem);
  return find_topic(ns, topic_name, get_current_domain_id(ns));
}

static struct domain_bridge_rule * find_domain_rule(
  const struct agnocast_ns * ns, const char * topic_name, uint32_t domain_id);

// If a domain bridge rule pairs this cell (topic_name, domain_id) with another
// whose wrapper already exists, return that partner's topic_struct so the new
// wrapper can share it. The partner may use a different name (rename), so look it
// up by the rule's name for the partner domain.
static struct topic_struct * find_grouped_topic_struct(
  const struct agnocast_ns * ns, const char * topic_name, uint32_t domain_id)
{
  lockdep_assert_held(&ns->rwsem);
  const struct domain_bridge_rule * rule = find_domain_rule(ns, topic_name, domain_id);
  if (!rule) return NULL;

  uint32_t partner_domain;
  const char * partner_name;
  if (domain_id == rule->domain_a) {
    partner_domain = rule->domain_b;
    partner_name = rule->topic_name_b;
  } else if (domain_id == rule->domain_b) {
    partner_domain = rule->domain_a;
    partner_name = rule->topic_name_a;
  } else {
    return NULL;
  }

  // A prefix rule's stored names are the prefix, not a topic name; it pairs this cell with the
  // identical name in the partner domain.
  if (rule->is_prefix) partner_name = topic_name;

  struct topic_wrapper * partner = find_topic(ns, partner_name, partner_domain);
  return partner ? partner->topic : NULL;
}

// Whether a publication in pub_domain may be delivered to a subscriber in
// sub_domain within this topic_struct. Same domain is always allowed; crossing
// domains requires a rule permitting that direction (from_domain -> to_domain).
//
// A bridge endpoint is excluded from crossing at all: it stands for one domain's ROS 2 side, and
// relaying between domains is the external domain_bridge's job. A rule that reached one would
// duplicate what that node already carries.
static bool domain_delivery_allowed(
  const struct topic_struct * topic, const uint32_t pub_domain, const bool pub_is_bridge,
  const uint32_t sub_domain, const bool sub_is_bridge)
{
  if (pub_domain == sub_domain) return true;

  if (pub_is_bridge || sub_is_bridge) return false;

  const struct domain_bridge_rule * rule = topic->rule;
  if (!rule) return false;
  if (pub_domain == rule->domain_a && sub_domain == rule->domain_b) return rule->a_to_b;
  if (pub_domain == rule->domain_b && sub_domain == rule->domain_a) return rule->b_to_a;
  return false;
}

// Source of topic_struct::generation. Starts at 1, so 0 means "no such topic".
static atomic64_t topic_generation_counter = ATOMIC64_INIT(0);

static int add_topic(
  struct agnocast_ns * ns, const char * topic_name, uint32_t domain_id,
  struct topic_wrapper ** wrapper)
{
  lockdep_assert_held_write(&ns->rwsem);
  *wrapper = find_topic(ns, topic_name, domain_id);
  if (*wrapper) {
    return 0;
  }

  *wrapper = kmalloc(sizeof(struct topic_wrapper), GFP_KERNEL);
  if (!*wrapper) {
    dev_warn(
      agnocast_device, "Failed to add a new topic (topic_name=%s) by kmalloc. (%s)\n", topic_name,
      __func__);
    return -ENOMEM;
  }

  (*wrapper)->key = kstrdup(topic_name, GFP_KERNEL);
  if (!(*wrapper)->key) {
    dev_warn(
      agnocast_device, "Failed to add a new topic (topic_name=%s) by kstrdup. (%s)\n", topic_name,
      __func__);
    kfree(*wrapper);
    return -ENOMEM;
  }
  (*wrapper)->domain_id = domain_id;

  struct topic_struct * grouped = find_grouped_topic_struct(ns, topic_name, domain_id);
  if (grouped) {
    (*wrapper)->topic = grouped;
    grouped->wrapper_refcnt++;
  } else {
    (*wrapper)->topic = kmalloc(sizeof(struct topic_struct), GFP_KERNEL);
    if (!(*wrapper)->topic) {
      dev_warn(
        agnocast_device,
        "Failed to allocate topic_struct for a new topic (topic_name=%s) by kmalloc. (%s)\n",
        topic_name, __func__);
      kfree((*wrapper)->key);
      kfree(*wrapper);
      return -ENOMEM;
    }
    init_rwsem(&(*wrapper)->topic->rwsem);
    (*wrapper)->topic->entries = RB_ROOT;
    hash_init((*wrapper)->topic->pub_info_htable);
    hash_init((*wrapper)->topic->sub_info_htable);
    (*wrapper)->topic->current_pubsub_id = 0;
    (*wrapper)->topic->current_entry_id = 0;
    (*wrapper)->topic->generation = (uint64_t)atomic64_inc_return(&topic_generation_counter);
    (*wrapper)->topic->ros2_subscriber_num = 0;
    (*wrapper)->topic->ros2_publisher_num = 0;
    (*wrapper)->topic->wrapper_refcnt = 1;
    (*wrapper)->topic->rule = find_domain_rule(ns, topic_name, domain_id);
  }
  hash_add(ns->topic_hashtable, &(*wrapper)->node, get_topic_hash(topic_name));

  dev_dbg(agnocast_device, "Topic (topic_name=%s) added. (%s)\n", topic_name, __func__);

  return 0;
}

// Returns true for parameter service topics, whose registration logs are
// suppressed to avoid flooding the kernel log when many agnocast nodes start up.
static bool is_parameter_service_topic(const char * key)
{
  if (strncmp(key, "/AGNOCAST_SRV_", 14) != 0) return false;
  return strstr(key, "/get_parameters") || strstr(key, "/set_parameters") ||
         strstr(key, "/get_parameter_types") || strstr(key, "/describe_parameters") ||
         strstr(key, "/list_parameters");
}

// A response topic exists per (service, client), and every consumer of the topic list keys a
// service off its request topic instead: the discovery agent reads the roles it bridges on from
// the request topic's endpoints.
static bool is_service_response_topic(const char * key)
{
  return str_has_prefix(key, "/AGNOCAST_SRV_RESPONSE");
}

static struct subscriber_info * find_subscriber_info(
  const struct topic_wrapper * wrapper, const topic_local_id_t subscriber_id)
{
  struct subscriber_info * info;
  uint32_t hash_val = hash_min(subscriber_id, SUB_INFO_HASH_BITS);
  hash_for_each_possible(wrapper->topic->sub_info_htable, info, node, hash_val)
  {
    if (info->id == subscriber_id) {
      return info;
    }
  }

  return NULL;
}

// Take subs are excluded, so they cannot inflate every publisher's array.
static uint32_t notifiable_subscriber_num(const struct topic_wrapper * wrapper)
{
  uint32_t num = 0;
  struct subscriber_info * sub_info;
  int bkt_sub_info;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub_info, sub_info, node)
  {
    if (sub_info->notify_ctx) num++;
  }
  return num;
}

// A transient-local bridge subscriber passes each publisher's messages to a ROS 2 publisher of that
// publisher's own, so it keeps a history of its depth per publisher, as the ROS 2 publishers do: a
// publisher that publishes often does not push out the messages of one that publishes rarely.
static bool keeps_history_per_publisher(const struct subscriber_info * sub_info)
{
  return sub_info->is_bridge && sub_info->qos_is_transient_local;
}

// Bridge routes and pauses, the same for waking and for handing out messages.
static bool bridge_route_allows(
  const struct publisher_info * pub_info, const struct subscriber_info * sub_info)
{
  if (sub_info->paused) return false;
  if (
    sub_info->route_by_qos &&
    (pub_info->is_bridge || pub_info->qos_depth != sub_info->route_qos_depth ||
     pub_info->qos_is_transient_local != sub_info->route_qos_is_transient_local))
    return false;
  if (
    pub_info->route_by_qos &&
    (sub_info->is_bridge || sub_info->qos_depth != pub_info->route_qos_depth ||
     sub_info->qos_is_transient_local != pub_info->route_qos_is_transient_local ||
     sub_info->qos_is_reliable != pub_info->route_qos_is_reliable))
    return false;
  return true;
}

// Caller holds the namespace lock (write), so the swap below cannot race a publish: those hold
// the read side for their whole duration. The current list is carried across, so that a caller who
// fails partway through reserving has invalidated no one's list and owes no undo.
static int reserve_notify_ctxs(struct publisher_info * pub_info, const uint32_t needed)
{
  if (needed <= pub_info->notify_capacity) return 0;

  uint32_t new_capacity =
    pub_info->notify_capacity ? pub_info->notify_capacity * 2 : NOTIFY_CTXS_MIN_CAPACITY;
  if (new_capacity > MAX_SUBSCRIBER_NUM) new_capacity = MAX_SUBSCRIBER_NUM;
  // Last, so that the cap above can never leave the list short of what the fill needs.
  if (new_capacity < needed) new_capacity = needed;

  struct eventfd_ctx ** new_ctxs = kvmalloc_array(new_capacity, sizeof(*new_ctxs), GFP_KERNEL);
  if (!new_ctxs) return -ENOMEM;

  if (pub_info->notify_ctxs)
    memcpy(new_ctxs, pub_info->notify_ctxs, pub_info->notify_num * sizeof(*new_ctxs));
  kvfree(pub_info->notify_ctxs);
  pub_info->notify_ctxs = new_ctxs;
  pub_info->notify_capacity = new_capacity;
  return 0;
}

// The fallible half of a rebuild, split out so callers can do it before the change they are about
// to make, while backing out is still free.
static int reserve_all_notify_ctxs(struct topic_wrapper * wrapper, const uint32_t needed)
{
  struct publisher_info * pub_info;
  int bkt_pub_info;
  hash_for_each(wrapper->topic->pub_info_htable, bkt_pub_info, pub_info, node)
  {
    int ret = reserve_notify_ctxs(pub_info, needed);
    if (ret < 0) return ret;
  }
  return 0;
}

// None of the filters below depends on the message, so evaluating them here leaves publish with
// nothing to do but signal. Infallible: the caller reserved the capacity.
static void rebuild_notify_list(struct topic_wrapper * wrapper, struct publisher_info * pub_info)
{
  uint32_t notify_num = 0;
  struct subscriber_info * sub_info;
  int bkt_sub_info;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub_info, sub_info, node)
  {
    // NULL exactly for take subs, which poll instead of being woken.
    if (!sub_info->notify_ctx) continue;
    if (!domain_delivery_allowed(
          wrapper->topic, pub_info->domain_id, pub_info->is_bridge, sub_info->domain_id,
          sub_info->is_bridge))
      continue;
    if (sub_info->ignore_local_publications && sub_info->pid == pub_info->pid) continue;
    if (!bridge_route_allows(pub_info, sub_info)) continue;

    if (WARN_ON_ONCE(notify_num == pub_info->notify_capacity)) break;
    pub_info->notify_ctxs[notify_num++] = sub_info->notify_ctx;
  }
  pub_info->notify_num = notify_num;
}

// Caller holds the namespace lock (write). Infallible, so it can run once a change is already
// visible: only a join needs to grow a list, and it reserves upfront.
static void rebuild_all_notify_lists(struct topic_wrapper * wrapper)
{
  struct publisher_info * pub_info;
  int bkt_pub_info;
  hash_for_each(wrapper->topic->pub_info_htable, bkt_pub_info, pub_info, node)
  {
    rebuild_notify_list(wrapper, pub_info);
  }
}

void agnocast_rebuild_notify_lists(struct topic_wrapper * wrapper)
{
  rebuild_all_notify_lists(wrapper);
}

void agnocast_unlink_subscriber_info(
  struct topic_wrapper * wrapper, struct subscriber_info * sub_info)
{
  const bool was_notifiable = sub_info->notify_ctx;
  hash_del(&sub_info->node);

  // Take subs are in no list, so rebuilding for one would land on the same result. Otherwise this
  // must precede the release below, so that no list is left pointing at a freed context.
  if (was_notifiable) rebuild_all_notify_lists(wrapper);

  free_subscriber_info(sub_info);
}

static int insert_subscriber_info(
  struct topic_wrapper * wrapper, const char * node_name, const char * type_name,
  const pid_t subscriber_pid, const uint32_t qos_depth, const bool qos_is_transient_local,
  const bool qos_is_reliable, const bool is_take_sub, bool ignore_local_publications,
  const bool is_bridge, const bool paused, struct eventfd_ctx * notify_ctx,
  struct subscriber_info ** new_info)
{
  // rebuild_notify_list() skips take subs by testing notify_ctx alone, so the two must agree.
  WARN_ON_ONCE(is_take_sub != (notify_ctx == NULL));

  int count = agnocast_get_size_sub_info_htable(wrapper);
  if (count == MAX_SUBSCRIBER_NUM) {
    dev_warn(
      agnocast_device,
      "The number of subscribers for the topic (topic_name=%s) reached the upper "
      "bound (MAX_SUBSCRIBER_NUM=%d), so no new subscriber can be "
      "added. (%s)\n",
      wrapper->key, MAX_SUBSCRIBER_NUM, __func__);
    return -ENOBUFS;
  }

  if (wrapper->topic->current_pubsub_id >= MAX_TOPIC_LOCAL_ID) {
    dev_warn(
      agnocast_device,
      "current_pubsub_id (%d) for the topic (topic_name=%s) reached the upper "
      "bound (MAX_TOPIC_LOCAL_ID=%d), so no new subscriber can be "
      "added. (%s)\n",
      wrapper->topic->current_pubsub_id, wrapper->key, MAX_TOPIC_LOCAL_ID, __func__);
    return -ENOSPC;
  }

  *new_info = kmalloc(sizeof(struct subscriber_info), GFP_KERNEL);
  if (!*new_info) {
    return -ENOMEM;
  }

  char * node_name_copy = kstrdup(node_name, GFP_KERNEL);
  if (!node_name_copy) {
    kfree(*new_info);
    return -ENOMEM;
  }

  char * type_name_copy = kstrdup(type_name ? type_name : "", GFP_KERNEL);
  if (!type_name_copy) {
    kfree(node_name_copy);
    kfree(*new_info);
    return -ENOMEM;
  }

  // Last failure point: reserving while nothing is committed yet is what lets the rebuild below be
  // infallible, and leaves the id counters untouched on failure.
  if (notify_ctx) {
    int reserve_ret = reserve_all_notify_ctxs(wrapper, notifiable_subscriber_num(wrapper) + 1);
    if (reserve_ret < 0) {
      kfree(type_name_copy);
      kfree(node_name_copy);
      kfree(*new_info);
      // The caller releases notify_ctx on the error path, so it must not be released here.
      return reserve_ret;
    }
  }

  const topic_local_id_t new_id = wrapper->topic->current_pubsub_id;
  wrapper->topic->current_pubsub_id++;

  (*new_info)->id = new_id;
  (*new_info)->domain_id = wrapper->domain_id;
  (*new_info)->pid = subscriber_pid;
  (*new_info)->qos_depth = qos_depth;
  (*new_info)->qos_is_transient_local = qos_is_transient_local;
  (*new_info)->qos_is_reliable = qos_is_reliable;
  if (qos_is_transient_local) {
    (*new_info)->latest_received_entry_id = -1;
  } else {
    (*new_info)->latest_received_entry_id = wrapper->topic->current_entry_id++;
  }
  (*new_info)->node_name = node_name_copy;
  (*new_info)->type_name = type_name_copy;
  (*new_info)->is_take_sub = is_take_sub;
  (*new_info)->ignore_local_publications = ignore_local_publications;
  (*new_info)->need_mmap_update = true;
  (*new_info)->is_bridge = is_bridge;
  (*new_info)->route_by_qos = false;
  (*new_info)->route_qos_is_transient_local = false;
  (*new_info)->route_qos_depth = 0;
  (*new_info)->route_ros2_peer_num = 0;
  (*new_info)->paused = paused;
  (*new_info)->notify_ctx = notify_ctx;
  INIT_HLIST_NODE(&(*new_info)->node);
  uint32_t hash_val = hash_min(new_id, SUB_INFO_HASH_BITS);
  hash_add(wrapper->topic->sub_info_htable, &(*new_info)->node, hash_val);

  if (notify_ctx) rebuild_all_notify_lists(wrapper);

  if (!is_parameter_service_topic(wrapper->key)) {
    dev_info(
      agnocast_device,
      "Subscriber (topic_local_id=%d, pid=%d, node_name=%s) is added to the topic (topic_name=%s). "
      "(%s)\n",
      new_id, subscriber_pid, node_name, wrapper->key, __func__);
  }

  // Check if the topic has any volatile publishers. The bridge's parts are left out: they are
  // routed by QoS, so a transient-local one never meets a volatile one.
  if (qos_is_transient_local && !is_bridge) {
    struct publisher_info * pub_info;
    int bkt_pub_info;
    hash_for_each(wrapper->topic->pub_info_htable, bkt_pub_info, pub_info, node)
    {
      if (!pub_info->qos_is_transient_local && !pub_info->is_bridge) {
        dev_warn(
          agnocast_device,
          "Incompatible QoS is set for the topic (topic_name=%s): subscriber is transient local "
          "but publisher is volatile. (%s)\n",
          wrapper->key, __func__);
        break;
      }
    }
  }

  return 0;
}

static struct publisher_info * find_publisher_info(
  const struct topic_wrapper * wrapper, const topic_local_id_t publisher_id)
{
  struct publisher_info * info;
  uint32_t hash_val = hash_min(publisher_id, PUB_INFO_HASH_BITS);
  hash_for_each_possible(wrapper->topic->pub_info_htable, info, node, hash_val)
  {
    if (info->id == publisher_id) {
      return info;
    }
  }

  return NULL;
}

static int insert_publisher_info(
  struct topic_wrapper * wrapper, const char * node_name, const char * type_name,
  const pid_t publisher_pid, const uint32_t qos_depth, const bool qos_is_transient_local,
  const bool is_bridge, struct publisher_info ** new_info)
{
  int count = agnocast_get_size_pub_info_htable(wrapper);
  if (count == MAX_PUBLISHER_NUM) {
    dev_warn(
      agnocast_device,
      "The number of publishers for the topic (topic_name=%s) reached the upper "
      "bound (MAX_PUBLISHER_NUM=%d), so no new publisher can be "
      "added. (%s)\n",
      wrapper->key, MAX_PUBLISHER_NUM, __func__);
    return -ENOBUFS;
  }

  if (wrapper->topic->current_pubsub_id >= MAX_TOPIC_LOCAL_ID) {
    dev_warn(
      agnocast_device,
      "current_pubsub_id (%d) for the topic (topic_name=%s) reached the upper "
      "bound (MAX_TOPIC_LOCAL_ID=%d), so no new publisher can be "
      "added. (%s)\n",
      wrapper->topic->current_pubsub_id, wrapper->key, MAX_TOPIC_LOCAL_ID, __func__);
    return -ENOSPC;
  }

  *new_info = kmalloc(sizeof(struct publisher_info), GFP_KERNEL);
  if (!*new_info) {
    return -ENOMEM;
  }

  char * node_name_copy = kstrdup(node_name, GFP_KERNEL);
  if (!node_name_copy) {
    kfree(*new_info);
    return -ENOMEM;
  }

  char * type_name_copy = kstrdup(type_name ? type_name : "", GFP_KERNEL);
  if (!type_name_copy) {
    kfree(node_name_copy);
    kfree(*new_info);
    return -ENOMEM;
  }

  const topic_local_id_t new_id = wrapper->topic->current_pubsub_id;
  wrapper->topic->current_pubsub_id++;

  (*new_info)->id = new_id;
  (*new_info)->domain_id = wrapper->domain_id;
  (*new_info)->pid = publisher_pid;
  (*new_info)->node_name = node_name_copy;
  (*new_info)->type_name = type_name_copy;
  (*new_info)->qos_depth = qos_depth;
  (*new_info)->qos_is_transient_local = qos_is_transient_local;
  (*new_info)->entries_num = 0;
  (*new_info)->published_num = 0;
  (*new_info)->is_bridge = is_bridge;
  (*new_info)->bridge_writer_matched = false;
  (*new_info)->removed = false;
  (*new_info)->route_by_qos = false;
  (*new_info)->route_qos_is_transient_local = false;
  (*new_info)->route_qos_is_reliable = false;
  (*new_info)->route_qos_depth = 0;
  (*new_info)->route_ros2_peer_num = 0;
  (*new_info)->notify_ctxs = NULL;
  (*new_info)->notify_num = 0;
  (*new_info)->notify_capacity = 0;
  INIT_HLIST_NODE(&(*new_info)->node);

  // Before hash_add, so a failure needs no more undo than the free below: the fill reads only the
  // subscriber table and the fields set above, so the publisher need not be linked yet.
  int ret = reserve_notify_ctxs(*new_info, notifiable_subscriber_num(wrapper));
  if (ret < 0) {
    free_publisher_info(*new_info);
    return ret;
  }
  rebuild_notify_list(wrapper, *new_info);

  uint32_t hash_val = hash_min(new_id, PUB_INFO_HASH_BITS);
  hash_add(wrapper->topic->pub_info_htable, &(*new_info)->node, hash_val);

  if (!is_parameter_service_topic(wrapper->key)) {
    dev_info(
      agnocast_device,
      "Publisher (topic_local_id=%d, pid=%d, node_name=%s) is added to the topic (topic_name=%s). "
      "(%s)\n",
      new_id, publisher_pid, node_name, wrapper->key, __func__);
  }

  // Check if the topic has any transient local subscribers (the bridge's parts left out, as above).
  if (!qos_is_transient_local && !is_bridge) {
    struct subscriber_info * sub_info;
    int bkt_sub_info;
    hash_for_each(wrapper->topic->sub_info_htable, bkt_sub_info, sub_info, node)
    {
      if (sub_info->qos_is_transient_local && !sub_info->is_bridge) {
        dev_warn(
          agnocast_device,
          "Incompatible QoS is set for the topic (topic_name=%s): publisher is volatile "
          "but subscriber is transient local. (%s)\n",
          wrapper->key, __func__);
        break;
      }
    }
  }

  return 0;
}

// Add subscriber reference to entry (set boolean flag to true).
// Called when subscriber first receives/takes the message.
//
// Returns -EALREADY if this subscriber already held a reference.
// Pass allow_existing=true when that is an expected outcome (a repeated take of the same entry)
// to suppress the warning. The test and the set are deliberately one atomic operation
// rather than a test_bit followed by a conditional set:
// agnocast_ioctl_release_message_entry_reference holds only the topic read lock, so it can clear
// this bit at any point and a separate test would already be stale by the time the set ran.
static int add_subscriber_reference(
  struct entry_node * en, const topic_local_id_t id, const bool allow_existing)
{
  if (id < 0 || id >= MAX_TOPIC_LOCAL_ID) {
    pr_err("subscriber id %d out of range [0, %d). (%s)\n", id, MAX_TOPIC_LOCAL_ID, __func__);
    return -EINVAL;
  }

  if (test_and_set_bit(id, en->referencing_subscribers)) {
    if (!allow_existing) {
      dev_warn(
        agnocast_device,
        "subscriber id=%d already holds a reference for entry_id=%lld. "
        "(%s)\n",
        id, en->entry_id, __func__);
    }
    return -EALREADY;
  }
  return 0;
}

static struct entry_node * find_message_entry(
  struct topic_wrapper * wrapper, const int64_t entry_id)
{
  struct rb_root * root = &wrapper->topic->entries;
  struct rb_node ** new = &(root->rb_node);

  while (*new) {
    struct entry_node * this = container_of(*new, struct entry_node, node);

    if (entry_id < this->entry_id) {
      new = &((*new)->rb_left);
    } else if (entry_id > this->entry_id) {
      new = &((*new)->rb_right);
    } else {
      return this;
    }
  }

  return NULL;
}

// Release subscriber reference from message entry (set boolean flag to false).
// Called when subscriber's last ipc_shared_ptr reference is destroyed.
int agnocast_ioctl_release_message_entry_reference(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const topic_local_id_t pubsub_id,
  const int64_t entry_id)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    dev_warn(agnocast_device, "Topic (topic_name=%s) not found. (%s)\n", topic_name, __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  down_read(&wrapper->topic->rwsem);

  struct entry_node * en = find_message_entry(wrapper, entry_id);
  if (!en) {
    dev_warn(
      agnocast_device,
      "Message entry (topic_name=%s entry_id=%lld) not found. "
      "(%s)\n",
      topic_name, entry_id, __func__);
    ret = -EINVAL;
    goto unlock_all;
  }

  if (pubsub_id < 0 || pubsub_id >= MAX_TOPIC_LOCAL_ID) {
    dev_warn(
      agnocast_device, "pubsub_id %d out of range [0, %d). (%s)\n", pubsub_id, MAX_TOPIC_LOCAL_ID,
      __func__);
    ret = -EINVAL;
    goto unlock_all;
  }

  if (!test_and_clear_bit(pubsub_id, en->referencing_subscribers)) {
    dev_warn(
      agnocast_device,
      "pubsub_id %d does not hold a reference for entry (topic_name=%s entry_id=%lld). "
      "(%s)\n",
      pubsub_id, topic_name, entry_id, __func__);
    ret = -EINVAL;
    goto unlock_all;
  }

unlock_all:
  up_read(&wrapper->topic->rwsem);
unlock_only_ns:
  agnocast_ns_read_unlock(ns);
  return ret;
}

// Takes ownership of new_node only on success.
static int insert_message_entry(
  struct topic_wrapper * wrapper, struct publisher_info * pub_info, struct entry_node * new_node,
  uint64_t msg_virtual_address, union ioctl_publish_msg_args * ioctl_ret)
{
  new_node->entry_id = wrapper->topic->current_entry_id++;
  new_node->publisher_id = pub_info->id;
  new_node->msg_virtual_address = msg_virtual_address;
  new_node->publisher_seq = pub_info->published_num + 1;

  struct rb_root * root = &wrapper->topic->entries;
  struct rb_node ** new = &(root->rb_node);
  struct rb_node * parent = NULL;

  while (*new) {
    const struct entry_node * this = container_of(*new, struct entry_node, node);
    parent = *new;

    if (new_node->entry_id > this->entry_id) {
      new = &((*new)->rb_right);
    } else {
      dev_warn(
        agnocast_device,
        "Unreachable: New message entry (entry_id=%lld) does not have the largest entry_id in the "
        "topic (topic_name=%s). (%s)\n",
        new_node->entry_id, wrapper->key, __func__);
      return -ECANCELED;
    }
  }

  rb_link_node(&new_node->node, parent, new);
  rb_insert_color(&new_node->node, root);

  pub_info->entries_num++;
  pub_info->published_num = new_node->publisher_seq;

  dev_dbg(
    agnocast_device,
    "Insert a message entry (topic_name=%s entry_id=%lld msg_virtual_address=%lld). "
    "(%s)\n",
    wrapper->key, new_node->entry_id, msg_virtual_address, __func__);

  ioctl_ret->ret_entry_id = new_node->entry_id;

  return 0;
}

// The memory pool that a subscriber maps for a publisher, or NULL when it reads nothing from it.
// A subscriber only reads from publishers that deliver to it; a one-way bridge rule can exclude
// opposite-domain publishers. Caller holds the namespace lock.
static struct mempool_entry * pool_to_map(
  const struct agnocast_ns * ns, const struct topic_struct * topic, const pid_t pub_pid,
  const uint32_t pub_domain, const bool pub_is_bridge, const pid_t sub_pid,
  const uint32_t sub_domain, const bool sub_is_bridge)
{
  if (sub_pid == pub_pid) return NULL;
  if (!domain_delivery_allowed(topic, pub_domain, pub_is_bridge, sub_domain, sub_is_bridge)) {
    return NULL;
  }
  const struct process_info * proc_info = agnocast_find_process_info(ns, pub_pid);
  if (!proc_info || proc_info->exited) return NULL;
  return proc_info->mempool_entry;
}

// The add ioctls link each new (subscriber, publisher) pair under the namespace write lock, before
// they insert the endpoint, so that set_publisher_shm_info() allocates nothing under the read lock.
// They are the only source of new pairs, because a bridge rule cannot open a direction after an
// endpoint joined it. A link left by a later failure of the add only keeps the pool referenced
// until the subscriber process exits.
static int link_subscriber_to_publishers(
  const struct agnocast_ns * ns, const struct topic_wrapper * wrapper, const pid_t sub_pid,
  const bool sub_is_bridge)
{
  struct publisher_info * pub_info;
  int bkt;
  hash_for_each(wrapper->topic->pub_info_htable, bkt, pub_info, node)
  {
    struct mempool_entry * pool = pool_to_map(
      ns, wrapper->topic, pub_info->pid, pub_info->domain_id, pub_info->is_bridge, sub_pid,
      wrapper->domain_id, sub_is_bridge);
    if (!pool) continue;
    int ret = reference_memory(pool, sub_pid);
    if (ret < 0 && ret != -EEXIST) return ret;
  }
  return 0;
}

// Reads nothing that topic->rwsem guards, so receive and take call it after the topic unlock.
// Caller holds the namespace lock (read). Only the namespace write lock changes the publisher
// table, links pools, or sets need_mmap_update. agnocastlib's mmap_mtx serializes the calls for one
// subscriber, so the clear below needs no lock.
static int set_publisher_shm_info(
  const struct agnocast_ns * ns, const struct topic_wrapper * wrapper,
  struct subscriber_info * sub_info, struct publisher_shm_info * pub_shm_infos,
  uint32_t pub_shm_infos_size, uint32_t * ret_pub_shm_num)
{
  if (!sub_info->need_mmap_update) {
    *ret_pub_shm_num = 0;
    return 0;
  }

  const pid_t subscriber_pid = sub_info->pid;
  uint32_t publisher_num = 0;
  struct publisher_info * pub_info;
  int bkt;
  hash_for_each(wrapper->topic->pub_info_htable, bkt, pub_info, node)
  {
    struct mempool_entry * pool = pool_to_map(
      ns, wrapper->topic, pub_info->pid, pub_info->domain_id, pub_info->is_bridge, subscriber_pid,
      wrapper->domain_id, sub_info->is_bridge);
    if (!pool) {
      continue;
    }

    int ret = report_memory(pool, subscriber_pid);
    if (ret == -EEXIST) {
      continue;
    }
    if (ret < 0) {
      dev_warn(
        agnocast_device,
        "Unreachable: process (pid=%d) has no link to the memory of (pid=%d). (%s)\n",
        subscriber_pid, pub_info->pid, __func__);
      return ret;
    }

    if (publisher_num == pub_shm_infos_size) {
      dev_warn(
        agnocast_device,
        "The number of publisher processes to be mapped exceeds the buffer size "
        "(pub_shm_infos_size=%u, topic_name=%s, subscriber_pid=%d). (%s)\n",
        pub_shm_infos_size, wrapper->key, subscriber_pid, __func__);
      return -ENOBUFS;
    }

#ifndef KUNIT_BUILD
    const pid_t local_pid = convert_pid_to_local(pub_info->pid);
    if (local_pid == -1) {
      return -ESRCH;
    }
    pub_shm_infos[publisher_num].pid = local_pid;
#else
    pub_shm_infos[publisher_num].pid = pub_info->pid;
#endif

    pub_shm_infos[publisher_num].shm_addr = pool->addr;
    pub_shm_infos[publisher_num].shm_size = mempool_size_bytes;
    publisher_num++;
  }

  *ret_pub_shm_num = publisher_num;
  sub_info->need_mmap_update = false;

  return 0;
}

int agnocast_ioctl_get_version(struct ioctl_get_version_args * ioctl_ret)
{
  strscpy(ioctl_ret->ret_version, VERSION, VERSION_BUFFER_LEN);

  return 0;
}

int agnocast_ioctl_add_process(
  const pid_t pid, const struct ipc_namespace * ipc_ns, const enum process_role role,
  const uint32_t domain_id, union ioctl_add_process_args * ioctl_ret)
{
  int ret = 0;

  if (
    role != PROCESS_ROLE_APPLICATION && role != PROCESS_ROLE_BRIDGE_MANAGER &&
    role != PROCESS_ROLE_UNLINK_DAEMON) {
    dev_warn(
      agnocast_device, "Process (pid=%d) has an unknown role (%u). (%s)\n", pid, (uint32_t)role,
      __func__);
    return -EINVAL;
  }

  // AGNOCAST_DOMAIN_ID_NONE marks the daemon as belonging to no domain, so no other process may
  // hold it. The daemon's own domain_id is assigned below regardless of what it sends.
  if (role != PROCESS_ROLE_UNLINK_DAEMON && domain_id == AGNOCAST_DOMAIN_ID_NONE) {
    dev_warn(
      agnocast_device, "Process (pid=%d) cannot use the reserved domain_id (%u). (%s)\n", pid,
      domain_id, __func__);
    return -EINVAL;
  }

  struct agnocast_ns * ns = agnocast_ns_write_lock_or_create(ipc_ns);
  if (IS_ERR(ns)) return PTR_ERR(ns);

  if (agnocast_pid_has_process_info(pid)) {
    dev_warn(agnocast_device, "Process (pid=%d) already exists. (%s)\n", pid, __func__);
    ret = -EINVAL;
    goto unlock;
  }
  ioctl_ret->ret_unlink_daemon_exist = agnocast_has_alive_unlink_daemon(ns);
  ioctl_ret->ret_bridge_daemon_exist = agnocast_has_alive_bridge_manager(ns, domain_id);
  ioctl_ret->ret_discovery_agent_exist = (agnocast_find_discovery_agent(ns, domain_id) != NULL);

  // Deciding under the write lock add_process already holds is what stops two daemons starting
  // at once from both registering.
  if (role == PROCESS_ROLE_BRIDGE_MANAGER && ioctl_ret->ret_bridge_daemon_exist) {
    goto unlock;
  }
  if (role == PROCESS_ROLE_UNLINK_DAEMON && ioctl_ret->ret_unlink_daemon_exist) {
    goto unlock;
  }

  struct process_info * new_proc_info = kmalloc(sizeof(struct process_info), GFP_KERNEL);
  if (!new_proc_info) {
    ret = -ENOMEM;
    goto unlock;
  }

  new_proc_info->exited = false;
  new_proc_info->role = role;
  new_proc_info->global_pid = pid;
#ifndef KUNIT_BUILD
  new_proc_info->local_pid = convert_pid_to_local(pid);
#else
  new_proc_info->local_pid = pid;
#endif
  new_proc_info->mempool_entry = assign_memory(pid);
  if (!new_proc_info->mempool_entry) {
    dev_warn(agnocast_device, "Process (pid=%d) failed to allocate memory. (%s)\n", pid, __func__);
    kfree(new_proc_info);
    ret = -ENOMEM;
    goto unlock;
  }

  new_proc_info->ipc_ns = ipc_ns;
  new_proc_info->pid_ns = agnocast_get_pid_ns(agnocast_current_pid_ns());
  new_proc_info->domain_id =
    (role == PROCESS_ROLE_UNLINK_DAEMON) ? AGNOCAST_DOMAIN_ID_NONE : domain_id;

  agnocast_add_process_info(ns, new_proc_info);

  ioctl_ret->ret_addr = new_proc_info->mempool_entry->addr;
  ioctl_ret->ret_shm_size = mempool_size_bytes;

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

int agnocast_ioctl_add_subscriber(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const char * node_name,
  const char * type_name, const pid_t subscriber_pid, const uint32_t qos_depth,
  const bool qos_is_transient_local, const bool qos_is_reliable, const bool is_take_sub,
  const bool ignore_local_publications, const bool is_bridge, const bool paused,
  const int32_t eventfd, union ioctl_add_subscriber_args * ioctl_ret)
{
  int ret;
  struct eventfd_ctx * notify_ctx = NULL;

  // Only a bridge subscriber can be paused.
  if (paused && !is_bridge) return -EINVAL;

  if (!is_take_sub) {
    notify_ctx = agnocast_eventfd_get(eventfd);
    if (IS_ERR(notify_ctx)) {
      dev_warn(agnocast_device, "Failed to get the eventfd context (eventfd=%d).\n", eventfd);
      return PTR_ERR(notify_ctx);
    }
  }

  struct agnocast_ns * ns = agnocast_ns_write_lock_or_create(ipc_ns);
  if (IS_ERR(ns)) {
    ret = PTR_ERR(ns);
    goto put_ctx;
  }

  struct topic_wrapper * wrapper;
  ret = add_topic(ns, topic_name, get_process_domain_id(ns, subscriber_pid), &wrapper);
  if (ret < 0) {
    goto unlock;
  }

  ret = link_subscriber_to_publishers(ns, wrapper, subscriber_pid, is_bridge);
  if (ret < 0) {
    goto unlock;
  }

  struct subscriber_info * sub_info;
  ret = insert_subscriber_info(
    wrapper, node_name, type_name, subscriber_pid, qos_depth, qos_is_transient_local,
    qos_is_reliable, is_take_sub, ignore_local_publications, is_bridge, paused, notify_ctx,
    &sub_info);
  if (ret < 0) {
    goto unlock;
  }

  ioctl_ret->ret_id = sub_info->id;

unlock:
  agnocast_ns_write_unlock(ns);
put_ctx:
  if (ret < 0 && notify_ctx) {
    agnocast_eventfd_put(notify_ctx);
  }
  return ret;
}

int agnocast_ioctl_add_publisher(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const char * node_name,
  const char * type_name, const pid_t publisher_pid, const uint32_t qos_depth,
  const bool qos_is_transient_local, const bool is_bridge,
  union ioctl_add_publisher_args * ioctl_ret)
{
  int ret;

  struct agnocast_ns * ns = agnocast_ns_write_lock_or_create(ipc_ns);
  if (IS_ERR(ns)) return PTR_ERR(ns);

  struct topic_wrapper * wrapper;
  ret = add_topic(ns, topic_name, get_process_domain_id(ns, publisher_pid), &wrapper);
  if (ret < 0) {
    goto unlock;
  }

  // Link each subscriber to the new publisher's pool and set need_mmap_update to notify it
  struct subscriber_info * sub_info;
  int bkt_sub_info;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub_info, sub_info, node)
  {
    struct mempool_entry * pool = pool_to_map(
      ns, wrapper->topic, publisher_pid, wrapper->domain_id, is_bridge, sub_info->pid,
      sub_info->domain_id, sub_info->is_bridge);
    if (pool) {
      ret = reference_memory(pool, sub_info->pid);
      if (ret < 0 && ret != -EEXIST) goto unlock;
    }
    sub_info->need_mmap_update = true;
  }

  struct publisher_info * pub_info;
  ret = insert_publisher_info(
    wrapper, node_name, type_name, publisher_pid, qos_depth, qos_is_transient_local, is_bridge,
    &pub_info);
  if (ret < 0) {
    goto unlock;
  }

  ioctl_ret->ret_id = pub_info->id;

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

static int release_msgs_to_meet_depth(
  struct topic_wrapper * wrapper, struct publisher_info * pub_info,
  union ioctl_publish_msg_args * ioctl_ret)
{
  ioctl_ret->ret_released_num = 0;

  if (pub_info->entries_num <= pub_info->qos_depth) {
    return 0;
  }

  const uint32_t leak_warn_threshold = (pub_info->qos_depth <= 100)
                                         ? 100 + pub_info->qos_depth
                                         : pub_info->qos_depth * 2;  // This is rough value.
  if (pub_info->entries_num > leak_warn_threshold) {
    dev_warn(
      agnocast_device,
      "For some reason, the reference count hasn't been decremented, causing the number of "
      "messages for this publisher to increase. (topic_name=%s, id=%d, entries_num=%d)."
      "(%s)\n",
      wrapper->key, pub_info->id, pub_info->entries_num, __func__);
  }

  struct rb_node * node = rb_first(&wrapper->topic->entries);
  if (!node) {
    dev_warn(
      agnocast_device,
      "Unreachable: Failed to get message entries in publisher (id=%d). "
      "(%s)\n",
      pub_info->id, __func__);
    return -ENODATA;
  }

  // Number of entries exceeding qos_depth
  uint32_t num_search_entries = pub_info->entries_num - pub_info->qos_depth;

  // NOTE:
  //   The searched message is either deleted or, if a reference count remains, is not deleted.
  //   In both cases, this number of searches is sufficient, as it does not affect the Queue size of
  //   QoS.
  //
  // HACK:
  //   The current implementation only releases a maximum of MAX_RELEASE_NUM messages at a time, and
  //   if there are more messages to release, qos_depth is temporarily not met.
  //   However, it is rare for more than MAX_RELEASE_NUM messages that are out of qos_depth to be
  //   unreferenced at a specific time. If this happens, as long as the publisher's qos_depth is
  //   greater than the subscriber's qos_depth, this has little effect on system behavior.
  while (num_search_entries > 0 && ioctl_ret->ret_released_num < MAX_RELEASE_NUM) {
    struct entry_node * en = container_of(node, struct entry_node, node);
    node = rb_next(node);
    if (!node) {
      dev_warn(
        agnocast_device,
        "Unreachable: entries_num is inconsistent with actual message entry num. "
        "(%s)\n",
        __func__);
      return -ENODATA;
    }

    if (en->publisher_id != pub_info->id) continue;

    num_search_entries--;

    // This is not counted in a Queue size of QoS.
    if (agnocast_is_referenced(en)) continue;

    ioctl_ret->ret_released_addrs[ioctl_ret->ret_released_num] = en->msg_virtual_address;
    ioctl_ret->ret_released_num++;

    rb_erase(&en->node, &wrapper->topic->entries);
    kfree(en);

    pub_info->entries_num--;

    dev_dbg(
      agnocast_device,
      "Release oldest message in the publisher_info (id=$%d) of the topic "
      "(topic_name=%s) with qos_depth=%d. (%s)\n",
      pub_info->id, wrapper->key, pub_info->qos_depth, __func__);
  }

  return 0;
}

int agnocast_ioctl_publish_msg(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const topic_local_id_t publisher_id,
  const uint64_t msg_virtual_address, union ioctl_publish_msg_args * ioctl_ret)
{
  int ret = 0;

  // Declared here so the error `goto unlock_all` paths reach the signal loop below with
  // notify_num == 0 (a no-op).
  struct eventfd_ctx ** notify_ctxs = NULL;
  uint32_t notify_num = 0;

  // Allocated and zeroed before both locks, so that neither direct reclaim nor the 512-byte bitmap
  // clear runs while other tasks wait for them. The bitmap starts empty because publisher-side
  // handles do not participate in reference counting. Subscribers set their bits on receive/take.
  struct entry_node * new_node = kzalloc(sizeof(*new_node), GFP_KERNEL);
  if (!new_node) {
    return -ENOMEM;
  }

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    dev_warn(agnocast_device, "Topic (topic_name=%s) not found. (%s)\n", topic_name, __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  // These lookups read only state that changes under the namespace write lock, so they run
  // before the topic lock.
  struct publisher_info * pub_info = find_publisher_info(wrapper, publisher_id);
  if (!pub_info) {
    dev_warn(
      agnocast_device, "Publisher (id=%d) not found in the topic (topic_name=%s). (%s)\n",
      publisher_id, topic_name, __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  struct process_info * proc_info = agnocast_find_process_info(ns, pub_info->pid);
  if (!proc_info) {
    dev_warn(agnocast_device, "Process (pid=%d) does not exist. (%s)\n", pub_info->pid, __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  uint64_t mempool_start = proc_info->mempool_entry->addr;
  uint64_t mempool_end = mempool_start + mempool_size_bytes;
  if (msg_virtual_address < mempool_start || msg_virtual_address >= mempool_end) {
    dev_warn(agnocast_device, "msg_virtual_address is out of bounds. (%s)\n", __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  down_write(&wrapper->topic->rwsem);

  ret = insert_message_entry(wrapper, pub_info, new_node, msg_virtual_address, ioctl_ret);
  if (ret < 0) {
    goto unlock_all;
  }
  new_node = NULL;

  ret = release_msgs_to_meet_depth(wrapper, pub_info, ioctl_ret);
  if (ret < 0) {
    goto unlock_all;
  }

  notify_ctxs = pub_info->notify_ctxs;
  notify_num = pub_info->notify_num;

unlock_all:
  up_write(&wrapper->topic->rwsem);

  // Signal outside topic_rwsem: RECEIVE_MSG and TAKE_MSG take it too, so holding it here would
  // block the very subscribers being woken. The list and the contexts both stay valid
  // because a context is released only once every list has stopped pointing at it, and both that
  // and any rebuild happen under the namespace write lock, which is held here for read.
  for (uint32_t i = 0; i < notify_num; i++) {
    agnocast_eventfd_signal(notify_ctxs[i]);
  }

unlock_only_ns:
  agnocast_ns_read_unlock(ns);
  kfree(new_node);
  return ret;
}

// Whether `sub_info` may be handed `en`: 1 when it may, 0 when the entry has to be skipped,
// -ENODATA when the entry's publisher is no longer in the topic.
// Caller holds the namespace lock (read), which keeps pub_info and proc_info alive, and
// wrapper->topic->rwsem (read), which keeps `en` alive.
static int is_entry_deliverable(
  const struct agnocast_ns * ns, const struct topic_wrapper * wrapper,
  const struct subscriber_info * sub_info, const struct entry_node * en)
{
  const struct publisher_info * pub_info = find_publisher_info(wrapper, en->publisher_id);
  if (!pub_info) {
    dev_warn(
      agnocast_device,
      "Unreachable: corresponding publisher(id=%d) not found for entry(id=%lld) in "
      "topic(topic_name=%s). (%s)\n",
      en->publisher_id, en->entry_id, wrapper->key, __func__);
    return -ENODATA;
  }
  // A bridge subscriber does not take the messages of a publisher removed by its owner but kept for
  // a subscriber's reference: the bridge no longer lists it, so they would reach ROS 2 from a
  // publisher that is not there. An exited one's are left out below for everyone.
  // An Agnocast subscriber may still take them, so the last messages of such a publisher may reach
  // Agnocast subscribers and not ROS 2.
  if (sub_info->is_bridge && pub_info->removed) return 0;

  const struct process_info * proc_info = agnocast_find_process_info(ns, pub_info->pid);
  if (!proc_info || proc_info->exited) {
    return 0;
  }

  if (sub_info->ignore_local_publications && (sub_info->pid == pub_info->pid)) {
    return 0;
  }

  if (!bridge_route_allows(pub_info, sub_info)) {
    return 0;
  }

  return domain_delivery_allowed(
    wrapper->topic, pub_info->domain_id, pub_info->is_bridge, sub_info->domain_id,
    sub_info->is_bridge);
}

static int receive_msg_core(
  const struct agnocast_ns * ns, struct topic_wrapper * wrapper, struct subscriber_info * sub_info,
  const topic_local_id_t subscriber_id, union ioctl_receive_msg_args * ioctl_ret)
{
  ioctl_ret->ret_entry_num = 0;
  ioctl_ret->ret_call_again = false;

  struct rb_node * newest_node = rb_last(&wrapper->topic->entries);
  if (!newest_node) {
    return 0;
  }

  if (sub_info->qos_depth == 0) {
    return 0;
  }

  // Retain the oldest MAX_RECEIVE_NUM entries in the deliverable QoS window: the newest qos_depth
  // entries of the topic, or of each publisher for a subscriber that keeps a history per publisher.
  // Both read locks held by the caller keep these entry pointers valid.
  const bool per_publisher = keeps_history_per_publisher(sub_info);
  const int64_t oldest_wanted_entry_id = sub_info->latest_received_entry_id + 1;
  struct entry_node * entries[MAX_RECEIVE_NUM];
  uint32_t deliverable_num = 0;
  for (struct rb_node * back = newest_node; back; back = rb_prev(back)) {
    struct entry_node * en = container_of(back, struct entry_node, node);
    if (en->entry_id < oldest_wanted_entry_id) {
      break;
    }
    int ret = is_entry_deliverable(ns, wrapper, sub_info, en);
    if (ret < 0) {
      return ret;
    }
    if (ret == 0) {
      continue;
    }
    if (per_publisher) {
      // Found by is_entry_deliverable() above. Every entry of a publisher is deliverable or none
      // is, as nothing it checks depends on the entry, so the publisher's newest qos_depth are
      // those with the highest publisher_seq.
      const struct publisher_info * pub_info = find_publisher_info(wrapper, en->publisher_id);
      if (pub_info->published_num - en->publisher_seq >= sub_info->qos_depth) {
        continue;
      }
    }

    entries[deliverable_num % MAX_RECEIVE_NUM] = en;
    if (++deliverable_num >= sub_info->qos_depth && !per_publisher) {
      break;
    }
  }

  // Reverse insertion order preserves oldest-first delivery and the ABI.
  const uint32_t receive_num = min_t(uint32_t, deliverable_num, MAX_RECEIVE_NUM);
  for (uint32_t i = 0; i < receive_num; ++i) {
    struct entry_node * en = entries[(deliverable_num - 1 - i) % MAX_RECEIVE_NUM];
    int ret = add_subscriber_reference(en, subscriber_id, false);
    if (ret < 0) {
      return ret;
    }

    ioctl_ret->ret_entry_ids[ioctl_ret->ret_entry_num] = en->entry_id;
    ioctl_ret->ret_entry_addrs[ioctl_ret->ret_entry_num] = en->msg_virtual_address;
    ioctl_ret->ret_publisher_ids[ioctl_ret->ret_entry_num] = en->publisher_id;
    ioctl_ret->ret_entry_num++;
  }
  ioctl_ret->ret_call_again = deliverable_num > receive_num;

  if (ioctl_ret->ret_entry_num > 0) {
    sub_info->latest_received_entry_id = ioctl_ret->ret_entry_ids[ioctl_ret->ret_entry_num - 1];
  }

  return 0;
}

int agnocast_ioctl_receive_msg(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  const topic_local_id_t subscriber_id, struct publisher_shm_info * pub_shm_infos,
  uint32_t pub_shm_infos_size, union ioctl_receive_msg_args * ioctl_ret)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    dev_warn(agnocast_device, "Topic (topic_name=%s) not found. (%s)\n", topic_name, __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  // sub_info_htable changes only under the namespace write lock, so the lookup runs before the
  // topic lock.
  struct subscriber_info * sub_info = find_subscriber_info(wrapper, subscriber_id);
  if (!sub_info) {
    dev_warn(
      agnocast_device,
      "Subscriber (id=%d) for the topic (topic_name=%s) not found. "
      "(%s)\n",
      subscriber_id, topic_name, __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  // The receive path needs only a read lock.
  // That lets subscriber processes on one topic receive concurrently
  // rather than serializing behind an exclusive lock.
  // The concurrency unit is processes, not subscribers: agnocastlib holds a process-global
  // `mmap_mtx` across the ioctl, so subscribers sharing a process serialize there regardless.
  //
  // Everything this path touches is either guarded by a lock held here, or self-synchronized:
  //
  // 1. Entries rbtree: two classes of writer mutate it, and both are excluded here.
  //      - Publish (insert_message_entry, release_msgs_to_meet_depth) takes topic->rwsem WRITE,
  //        which a read lock excludes.
  //      - Subscriber/publisher removal, process-exit cleanup and module unload take the
  //        namespace lock WRITE. Those never take topic->rwsem at all: the namespace write lock is
  //        what excludes them. Holding its read side is therefore what keeps this very lock alive.
  //    Both locks stay held until the tree walk finishes, so no writer can change the tree during
  //    traversal.
  //
  // 2. Per-subscriber fields (latest_received_entry_id, need_mmap_update) live in disjoint
  //    sub_info structs, so concurrent receivers of different subscribers write different memory.
  //
  //    Two receives for the *same* subscriber are the case to worry about, and agnocastlib can
  //    produce them: a Reentrant callback group on a multi-threaded executor runs one
  //    subscription's callback on several threads at once. What makes that safe is that
  //    agnocastlib holds the process-global mmap_mtx around every receive/take ioctl, so the
  //    kernel never sees two overlap. Were two to overlap, both would read the same
  //    latest_received_entry_id and walk the same entries, and the loser of the test_and_set_bit
  //    on the first of them would fail the ioctl with -EALREADY, which agnocastlib treats as fatal.
  //
  // 3. The reference bitmap update here is a single atomic test_and_set_bit. (bitmap_empty
  //    elsewhere is NOT atomic; every one of its callers holds a write lock.)
  down_read(&wrapper->topic->rwsem);

  ret = receive_msg_core(ns, wrapper, sub_info, subscriber_id, ioctl_ret);

  up_read(&wrapper->topic->rwsem);
  if (ret == 0) {
    ret = set_publisher_shm_info(
      ns, wrapper, sub_info, pub_shm_infos, pub_shm_infos_size, &ioctl_ret->ret_pub_shm_num);
  }

unlock_only_ns:
  agnocast_ns_read_unlock(ns);
  return ret;
}

int agnocast_ioctl_take_msg(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  const topic_local_id_t subscriber_id, bool allow_same_message,
  struct publisher_shm_info * pub_shm_infos, uint32_t pub_shm_infos_size,
  union ioctl_take_msg_args * ioctl_ret)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    dev_warn(agnocast_device, "Topic (topic_name=%s) not found. (%s)\n", topic_name, __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  // See the comments above find_subscriber_info() and `down_read(&wrapper->topic->rwsem)` in
  // agnocast_ioctl_receive_msg().
  struct subscriber_info * sub_info = find_subscriber_info(wrapper, subscriber_id);
  if (!sub_info) {
    dev_warn(
      agnocast_device, "Subscriber (id=%d) for the topic (topic_name=%s) not found. (%s)\n",
      subscriber_id, topic_name, __func__);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  down_read(&wrapper->topic->rwsem);

  // These remains 0 if no message is found to take.
  ioctl_ret->ret_addr = 0;
  ioctl_ret->ret_entry_id = -1;

  uint32_t searched_count = 0;
  struct entry_node * candidate_en = NULL;
  struct rb_node * node = rb_last(&wrapper->topic->entries);
  while (node && searched_count < sub_info->qos_depth) {
    struct entry_node * en = container_of(node, struct entry_node, node);
    node = rb_prev(node);

    if (!allow_same_message && en->entry_id == sub_info->latest_received_entry_id) {
      break;  // Don't take the same message if it's not allowed
    }

    if (en->entry_id < sub_info->latest_received_entry_id) {
      break;  // Never take any messages that are older than the most recently received
    }

    const int deliverable = is_entry_deliverable(ns, wrapper, sub_info, en);
    if (deliverable < 0) {
      ret = deliverable;
      goto unlock_topic;
    }
    if (deliverable == 0) {
      continue;
    }

    candidate_en = en;
    searched_count++;
  }

  if (candidate_en) {
    // Claim the reference. test_and_set_bit reports -EALREADY when this subscriber already holds
    // one, which allow_same_message makes an expected outcome rather than a failure: the existing
    // reference is reused instead of a second being taken.
    ret = add_subscriber_reference(candidate_en, subscriber_id, allow_same_message);
    if (ret < 0 && !(allow_same_message && ret == -EALREADY)) {
      goto unlock_topic;
    }
    ret = 0;

    ioctl_ret->ret_addr = candidate_en->msg_virtual_address;
    ioctl_ret->ret_entry_id = candidate_en->entry_id;

    sub_info->latest_received_entry_id = ioctl_ret->ret_entry_id;
  }

unlock_topic:
  up_read(&wrapper->topic->rwsem);
  if (ret == 0) {
    ret = set_publisher_shm_info(
      ns, wrapper, sub_info, pub_shm_infos, pub_shm_infos_size, &ioctl_ret->ret_pub_shm_num);
  }

unlock_only_ns:
  agnocast_ns_read_unlock(ns);
  return ret;
}

// Forward declaration
static struct bridge_info * find_bridge_info(
  const struct agnocast_ns * ns, const char * topic_name);

// Caller holds the namespace lock. The ROS 2 subscribers a publisher reaches through the bridge:
// those that the A2R bridge subscribers taking its messages pass on to. ROS 2 counts only the
// subscribers whose QoS matches, and the bridge's ROS 2 publisher of a group matches only some.
static uint32_t ros2_subscriber_num_of(
  const struct topic_wrapper * wrapper, const topic_local_id_t publisher_id)
{
  const struct publisher_info * pub_info = find_publisher_info(wrapper, publisher_id);
  if (!pub_info) return 0;

  uint32_t num = 0;
  struct subscriber_info * sub_info;
  int bkt_sub;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub, sub_info, node)
  {
    if (
      sub_info->is_bridge && sub_info->domain_id == wrapper->domain_id &&
      bridge_route_allows(pub_info, sub_info) &&
      (!keeps_history_per_publisher(sub_info) || pub_info->bridge_writer_matched))
      num += sub_info->route_ros2_peer_num;
  }
  return num;
}

// A publisher_info outlives its process while a subscriber still references its entries.
// Caller holds the namespace lock.
static bool owner_is_alive(const struct agnocast_ns * ns, const pid_t pid)
{
  const struct process_info * proc_info = agnocast_find_process_info(ns, pid);
  return proc_info && !proc_info->exited;
}

// A publisher kept only for the entries a subscriber still references is gone: one removed by its
// owner, or one whose process exited, which the exit worker keeps until they are released. Every
// walk that reports or counts publishers skips it. Caller holds the namespace lock.
static bool publisher_is_gone(const struct agnocast_ns * ns, const struct publisher_info * pub_info)
{
  return pub_info->removed || !owner_is_alive(ns, pub_info->pid);
}

// Caller holds the namespace lock. The ROS 2 publishers a subscriber is reached from through the
// bridge: those that the R2A bridge publishers reaching it pass on. A bridge publisher kept only
// for the entries a subscriber still references is gone, and a bridge that comes after it counts
// the same ROS 2 publishers again.
static uint32_t ros2_publisher_num_of(
  const struct agnocast_ns * ns, const struct topic_wrapper * wrapper,
  const topic_local_id_t subscriber_id)
{
  const struct subscriber_info * sub_info = find_subscriber_info(wrapper, subscriber_id);
  if (!sub_info) return 0;

  uint32_t num = 0;
  struct publisher_info * pub_info;
  int bkt_pub;
  hash_for_each(wrapper->topic->pub_info_htable, bkt_pub, pub_info, node)
  {
    if (
      pub_info->is_bridge && !publisher_is_gone(ns, pub_info) &&
      pub_info->domain_id == wrapper->domain_id && bridge_route_allows(pub_info, sub_info))
      num += pub_info->route_ros2_peer_num;
  }
  return num;
}

// for_publisher: count only the ROS 2 subscribers the bridge reaches from publisher_id.
static int get_subscriber_num(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const pid_t pid,
  const bool for_publisher, const topic_local_id_t publisher_id,
  union ioctl_get_subscriber_num_args * ioctl_ret)
{
  ioctl_ret->ret_other_process_subscriber_num = 0;
  ioctl_ret->ret_same_process_subscriber_num = 0;
  ioctl_ret->ret_ros2_subscriber_num = 0;
  ioctl_ret->ret_other_domain_subscriber_num = 0;
  ioctl_ret->ret_bridge_subscriber_num = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  if (!ns) return 0;

  struct topic_wrapper * wrapper = find_topic_for_current(ns, topic_name);

  if (!wrapper) {
    agnocast_ns_read_unlock(ns);
    return 0;
  }

  uint32_t inter_count = 0;
  uint32_t intra_count = 0;
  uint32_t other_domain_count = 0;
  uint32_t bridge_count = 0;

  // Match ROS 2's get_subscription_count: the same/other-process counts report only same-domain
  // subscribers. A bridge rule still delivers cross-domain (see the publish/receive paths), but a
  // publisher does not count subscribers in another domain. Ungrouped topics hold only one domain,
  // so this is a no-op for them.
  struct subscriber_info * sub_info;
  int bkt_sub;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub, sub_info, node)
  {
    if (sub_info->domain_id != wrapper->domain_id) {
      // The ioctl names a topic, not a publisher, so the asking side is assumed not to be a
      // bridge. A bridge publisher asking would be over-counted: nothing it publishes crosses.
      if (domain_delivery_allowed(
            wrapper->topic, wrapper->domain_id, false, sub_info->domain_id, sub_info->is_bridge)) {
        other_domain_count++;
      }
      continue;
    }
    // Bridge subscribers are counted apart: a topic can have several of them (one per QoS group of
    // its publishers), and none of them is a subscriber a publisher should see. On a service
    // request topic, though, a bridge subscriber is an A2R service that answers, which a client
    // counts.
    if (sub_info->is_bridge) {
      // A paused one carries nothing until the bridge resumes it.
      if (!sub_info->paused) bridge_count++;
      continue;
    }
    if (sub_info->pid == pid) {
      intra_count++;
    } else {
      inter_count++;
    }
  }

  ioctl_ret->ret_other_process_subscriber_num = inter_count;
  ioctl_ret->ret_same_process_subscriber_num = intra_count;
  ioctl_ret->ret_other_domain_subscriber_num = other_domain_count;
  ioctl_ret->ret_bridge_subscriber_num = bridge_count;
  ioctl_ret->ret_ros2_subscriber_num = for_publisher
                                         ? ros2_subscriber_num_of(wrapper, publisher_id)
                                         : READ_ONCE(wrapper->topic->ros2_subscriber_num);

  agnocast_ns_read_unlock(ns);

  return 0;
}

int agnocast_ioctl_get_subscriber_num(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const pid_t pid,
  union ioctl_get_subscriber_num_args * ioctl_ret)
{
  return get_subscriber_num(topic_name, ipc_ns, pid, false, 0, ioctl_ret);
}

int agnocast_ioctl_get_subscriber_num_for_publisher(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const pid_t pid,
  const topic_local_id_t publisher_id, union ioctl_get_subscriber_num_args * ioctl_ret)
{
  return get_subscriber_num(topic_name, ipc_ns, pid, true, publisher_id, ioctl_ret);
}

int agnocast_ioctl_set_ros2_subscriber_num(
  const char * topic_name, const struct ipc_namespace * ipc_ns, uint32_t count)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (wrapper) {
    WRITE_ONCE(wrapper->topic->ros2_subscriber_num, count);
  } else {
    ret = -ENOENT;
  }

  agnocast_ns_read_unlock(ns);
  return ret;
}

int agnocast_ioctl_set_ros2_publisher_num(
  const char * topic_name, const struct ipc_namespace * ipc_ns, uint32_t count)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (wrapper) {
    WRITE_ONCE(wrapper->topic->ros2_publisher_num, count);
  } else {
    ret = -ENOENT;
  }

  agnocast_ns_read_unlock(ns);
  return ret;
}

// for_subscriber: count only the ROS 2 publishers the bridge reaches subscriber_id from.
static int get_publisher_num(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const bool for_subscriber,
  const topic_local_id_t subscriber_id, union ioctl_get_publisher_num_args * ioctl_ret)
{
  ioctl_ret->ret_publisher_num = 0;
  ioctl_ret->ret_ros2_publisher_num = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  if (!ns) return 0;

  struct topic_wrapper * wrapper = find_topic_for_current(ns, topic_name);

  if (!wrapper) {
    agnocast_ns_read_unlock(ns);
    return 0;
  }

  ioctl_ret->ret_ros2_publisher_num = for_subscriber
                                        ? ros2_publisher_num_of(ns, wrapper, subscriber_id)
                                        : READ_ONCE(wrapper->topic->ros2_publisher_num);

  // Match ROS 2's get_publisher_count: report only same-domain publishers.
  // A bridge rule still delivers cross-domain (see the publish/receive paths),
  // but a subscriber does not count publishers in another domain. Ungrouped
  // topics hold only one domain, so this is a no-op for them.
  uint32_t publisher_num = 0;
  struct publisher_info * pub_info;
  int bkt_pub;
  hash_for_each(wrapper->topic->pub_info_htable, bkt_pub, pub_info, node)
  {
    if (pub_info->domain_id != wrapper->domain_id) {
      continue;
    }
    // Bridge publishers are not counted, for the same reason as in get_subscriber_num.
    if (pub_info->is_bridge) {
      continue;
    }
    if (publisher_is_gone(ns, pub_info)) continue;
    publisher_num++;
  }
  ioctl_ret->ret_publisher_num = publisher_num;

  agnocast_ns_read_unlock(ns);

  return 0;
}

int agnocast_ioctl_get_publisher_num(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  union ioctl_get_publisher_num_args * ioctl_ret)
{
  return get_publisher_num(topic_name, ipc_ns, false, 0, ioctl_ret);
}

int agnocast_ioctl_get_publisher_num_for_subscriber(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  const topic_local_id_t subscriber_id, union ioctl_get_publisher_num_args * ioctl_ret)
{
  return get_publisher_num(topic_name, ipc_ns, true, subscriber_id, ioctl_ret);
}

// Two-phase ioctl for exit process cleanup:
//   Phase 1 (agnocast_ioctl_get_exit_process): report the exited pid, leaving proc_info in place.
//   Phase 2 (agnocast_commit_exit_process): free proc_info.
//
// Splitting the two lets the dispatch handler copy ret_pid out with no lock held, and only commit
// once that copy succeeded: a failed copy returns -EFAULT before Phase 2, so the entry is not
// dropped kernel-side.
pid_t agnocast_ioctl_get_exit_process(
  const struct ipc_namespace * ipc_ns, struct ioctl_get_exit_process_args * ioctl_ret)
{
  ioctl_ret->ret_pid = -1;
  ioctl_ret->ret_daemon_should_exit = false;

  // Exited entries outlive the namespace's state, so the walk runs even when it is gone, under RCU
  // only and without the namespace lock (see agnocast_find_exited_process()).
  for (;;) {
    const pid_t global_pid =
      agnocast_find_exited_process(ipc_ns, agnocast_current_pid_ns(), &ioctl_ret->ret_pid);
    if (global_pid < 0 || ioctl_ret->ret_pid >= 0) return global_pid;

    // Removed here, as returned without a pid it would end the daemon's drain loop, and the drain
    // path's exit flag would let the daemon exit still registered.
    struct agnocast_ns * ns = agnocast_ns_write_lock_or_create(ipc_ns);
    if (IS_ERR(ns)) return -1;
    struct process_info * proc_info = agnocast_find_process_info(ns, global_pid);
    if (proc_info) agnocast_remove_process_info(ns, proc_info);
    agnocast_ns_write_unlock(ns);
  }
}

void agnocast_commit_exit_process(
  const struct ipc_namespace * ipc_ns, pid_t global_pid, pid_t caller_pid,
  bool * ret_daemon_should_exit)
{
  // Idle polls (once a second) take only the read lock. A waiting writer queues new readers, and
  // PREEMPT_RT cannot boost the in-flight ones, so one preempted reader would stall the namespace's
  // IPC. The write path re-derives the flag because a process can register between the two locks.
  struct agnocast_ns * ns;
  if (global_pid < 0) {
    ns = agnocast_ns_read_lock(ipc_ns);
    *ret_daemon_should_exit = !ns || agnocast_get_process_num_except_unlink_daemon(ns) == 0;
    agnocast_ns_read_unlock(ns);
    if (!*ret_daemon_should_exit) {
      return;
    }
  }

  // An exited entry outlives its namespace's state. Draining one recreates the state, so the entry
  // is still removed under its namespace lock (write), like every other entry of the namespace.
  ns = global_pid >= 0 ? agnocast_ns_write_lock_or_create(ipc_ns) : agnocast_ns_write_lock(ipc_ns);
  if (IS_ERR(ns)) {
    // The entry stays, so the daemon gets it again.
    *ret_daemon_should_exit = false;
    return;
  }
  if (!ns) {
    *ret_daemon_should_exit = true;
    return;
  }

  if (global_pid >= 0) {
    struct process_info * proc_info = agnocast_find_process_info(ns, global_pid);
    if (proc_info) {
      agnocast_remove_process_info(ns, proc_info);
    }
  }

  *ret_daemon_should_exit = (agnocast_get_process_num_except_unlink_daemon(ns) == 0);

  // Deregistering only on death would leave a window where a starting process is told a daemon
  // exists and skips spawning its replacement. Restricted to the idle poll because that is the
  // only call whose flag poll_for_unlink() acts on; the drain loop discards the rest.
  if (*ret_daemon_should_exit && global_pid < 0 && caller_pid >= 0) {
    struct process_info * caller_info = agnocast_find_process_info(ns, caller_pid);
    if (caller_info && caller_info->role == PROCESS_ROLE_UNLINK_DAEMON) {
      agnocast_remove_process_info(ns, caller_info);
      free_memory(caller_pid);
    }
  }

  agnocast_ns_write_unlock(ns);
}

// Copies up to `capacity` of the namespace's topics into the buffers and returns how many there
// are. Caller holds the namespace lock (read).
static uint32_t fill_topic_list(
  const struct agnocast_ns * ns, char * topic_name_buf, uint32_t * domain_id_buf,
  const uint32_t capacity)
{
  lockdep_assert_held(&ns->rwsem);
  uint32_t num = 0;
  struct topic_wrapper * wrapper;
  int bkt_topic;
  hash_for_each(ns->topic_hashtable, bkt_topic, wrapper, node)
  {
    if (is_service_response_topic(wrapper->key)) continue;

    if (num < capacity) {
      strscpy_pad(
        topic_name_buf + (size_t)num * TOPIC_NAME_BUFFER_SIZE, wrapper->key,
        TOPIC_NAME_BUFFER_SIZE);
      domain_id_buf[num] = wrapper->domain_id;
    }
    num++;
  }
  return num;
}

// Intentionally namespace-scoped, not caller-domain-scoped: this returns every
// domain's topics, each stamped with its domain_id, rather than filtering to the
// caller's ROS_DOMAIN_ID. get_topic_*_info takes a domain input and filters here;
// the list stays broad so one call serves both a per-(NS, domain) consumer (which
// filters client-side -- cheap) and a cross-domain view (e.g. a future domain-aware
// `ros2 topic list_agnocast`). Revisit by adding a domain input if a strictly
// per-domain enumeration is ever needed.
//
// kvmalloc can sleep, so it runs with the namespace lock released, and the scratch is sized to
// the topics that exist rather than to max_topic_num. Topics can be added meanwhile, so the walk
// repeats until the scratch holds all of them. On success the caller owns *topic_name_buf (NULL
// when there is no topic) and frees it with kvfree(); *domain_id_buf points into the same
// allocation, after the names, where it stays uint32_t-aligned because a name slot is
// TOPIC_NAME_BUFFER_SIZE bytes. fill_topic_list writes every byte of the first *ret_topic_num
// entries, so the scratch needs no zeroing.
int agnocast_ioctl_get_topic_list(
  const struct ipc_namespace * ipc_ns, const uint32_t max_topic_num, char ** topic_name_buf,
  uint32_t ** domain_id_buf, uint32_t * ret_topic_num)
{
  char * names = NULL;
  uint32_t * domain_ids = NULL;
  uint32_t capacity = 0;
  uint32_t num;

  for (;;) {
    struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
    num = ns ? fill_topic_list(ns, names, domain_ids, capacity) : 0;
    agnocast_ns_read_unlock(ns);

    if (num <= capacity) break;

    kvfree(names);
    names = NULL;
    domain_ids = NULL;
    if (num > max_topic_num) return -ENOBUFS;

    const size_t names_bytes = (size_t)num * TOPIC_NAME_BUFFER_SIZE;
    names = kvmalloc(names_bytes + (size_t)num * sizeof(*domain_ids), GFP_KERNEL);
    if (!names) return -ENOMEM;
    domain_ids = (uint32_t *)(names + names_bytes);
    capacity = num;
  }

  *topic_name_buf = names;
  *domain_id_buf = domain_ids;
  *ret_topic_num = num;
  return 0;
}

// Nothing may sleep under the namespace lock: it is writer-preferring, so a sleeping reader
// stalls every publish behind a waiting endpoint add/remove. Hence the scratch preallocated
// below, and the copy_to_user left to get_node_names_cmd.

#define NODE_NAME_SLOT_BITS 13
#define NODE_NAME_SLOT_NUM (1u << NODE_NAME_SLOT_BITS)
// add_unique_node's probe loop has no bound: it terminates only because a free slot always exists.
static_assert(NODE_NAME_SLOT_NUM >= 2 * MAX_NODE_NUM, "node name slots must outnumber the names");

struct collected_node
{
  uint32_t name_index;
  pid_t pid;
};

struct node_name_collector
{
  struct collected_node * slots;
  char * buf;
  uint32_t capacity;
  uint32_t num;
};

static char * node_name_at(const struct node_name_collector * col, const uint32_t index)
{
  return col->buf + (size_t)index * NODE_NAME_BUFFER_SIZE;
}

// The dedup key is (pid, name), not the name alone, so that same-named nodes in different
// processes stay distinct as rclcpp reports them. Two in one process still collapse, which rclcpp
// does not: the kmod has no node identity finer than the process.
static int add_unique_node(struct node_name_collector * col, const char * name, const pid_t pid)
{
  const size_t len = strlen(name) + 1;
  uint32_t idx = full_name_hash(NULL, name, len - 1) & (NODE_NAME_SLOT_NUM - 1);

  while (col->slots[idx].pid != 0) {
    const struct collected_node * slot = &col->slots[idx];
    if (slot->pid == pid && strcmp(node_name_at(col, slot->name_index), name) == 0) {
      return 0;  // already collected
    }
    idx = (idx + 1) & (NODE_NAME_SLOT_NUM - 1);
  }

  if (col->num >= col->capacity) return -ENOBUFS;

  memcpy(node_name_at(col, col->num), name, len);
  col->slots[idx].name_index = col->num;
  col->slots[idx].pid = pid;
  col->num++;
  return 0;
}

// Collects the nodes owning an endpoint of one topic. Caller holds the namespace lock.
static int collect_node_names_of_topic(
  const struct agnocast_ns * ns, const struct topic_wrapper * wrapper, const uint32_t domain_id,
  struct node_name_collector * col)
{
  struct publisher_info * pub_info;
  int bkt_pub_info;
  hash_for_each(wrapper->topic->pub_info_htable, bkt_pub_info, pub_info, node)
  {
    if (pub_info->domain_id != domain_id || pub_info->is_bridge) continue;
    if (publisher_is_gone(ns, pub_info)) continue;

    const int ret = add_unique_node(col, pub_info->node_name, pub_info->pid);
    if (ret) return ret;
  }

  struct subscriber_info * sub_info;
  int bkt_sub_info;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub_info, sub_info, node)
  {
    if (sub_info->domain_id != domain_id || sub_info->is_bridge) continue;
    if (!owner_is_alive(ns, sub_info->pid)) continue;

    const int ret = add_unique_node(col, sub_info->node_name, sub_info->pid);
    if (ret) return ret;
  }

  return 0;
}

int agnocast_ioctl_get_node_names(
  const struct ipc_namespace * ipc_ns, const pid_t pid, char * buf, const uint32_t buf_node_num,
  uint32_t * ret_node_num)
{
  int ret = 0;
  struct node_name_collector col = {.buf = buf, .capacity = buf_node_num};

  // Beyond MAX_NODE_NUM the dedup table could fill and add_unique_node's probe loop would not
  // terminate.
  if (buf_node_num > MAX_NODE_NUM) return -EINVAL;

  col.slots = kvcalloc(NODE_NAME_SLOT_NUM, sizeof(*col.slots), GFP_KERNEL);
  if (!col.slots) return -ENOMEM;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  if (!ns) {
    *ret_node_num = 0;
    goto free;
  }

  const uint32_t domain_id = get_process_domain_id(ns, pid);

  struct topic_wrapper * wrapper;
  int bkt_topic;
  hash_for_each(ns->topic_hashtable, bkt_topic, wrapper, node)
  {
    if (wrapper->domain_id != domain_id) {
      continue;
    }

    ret = collect_node_names_of_topic(ns, wrapper, domain_id, &col);
    if (ret) goto unlock;
  }

  *ret_node_num = col.num;

unlock:
  agnocast_ns_read_unlock(ns);
free:
  kvfree(col.slots);
  return ret;
}

int agnocast_ioctl_get_node_subscriber_topics(
  const struct ipc_namespace * ipc_ns, const char * node_name, char * topic_name_buf,
  const uint32_t buf_topic_num, uint32_t * ret_topic_num)
{
  int ret = 0;
  uint32_t topic_num = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  if (!ns) {
    *ret_topic_num = 0;
    return 0;
  }

  struct topic_wrapper * wrapper;
  int bkt_topic;

  hash_for_each(ns->topic_hashtable, bkt_topic, wrapper, node)
  {
    struct subscriber_info * sub_info;
    int bkt_sub_info;
    bool found = false;
    hash_for_each(wrapper->topic->sub_info_htable, bkt_sub_info, sub_info, node)
    {
      if (strcmp(sub_info->node_name, node_name) == 0) {
        found = true;
        break;
      }
    }

    if (found) {
      if (topic_num >= buf_topic_num) {
        ret = -ENOBUFS;
        goto unlock;
      }

      strscpy_pad(
        topic_name_buf + (size_t)topic_num * TOPIC_NAME_BUFFER_SIZE, wrapper->key,
        TOPIC_NAME_BUFFER_SIZE);

      topic_num++;
    }
  }

  *ret_topic_num = topic_num;

unlock:
  agnocast_ns_read_unlock(ns);
  return ret;
}

int agnocast_ioctl_get_node_publisher_topics(
  const struct ipc_namespace * ipc_ns, const char * node_name, char * topic_name_buf,
  const uint32_t buf_topic_num, uint32_t * ret_topic_num)
{
  int ret = 0;
  uint32_t topic_num = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  if (!ns) {
    *ret_topic_num = 0;
    return 0;
  }

  struct topic_wrapper * wrapper;
  int bkt_topic;

  hash_for_each(ns->topic_hashtable, bkt_topic, wrapper, node)
  {
    struct publisher_info * pub_info;
    int bkt_pub_info;
    bool found = false;
    hash_for_each(wrapper->topic->pub_info_htable, bkt_pub_info, pub_info, node)
    {
      if (publisher_is_gone(ns, pub_info)) continue;
      if (strcmp(pub_info->node_name, node_name) == 0) {
        found = true;
        break;
      }
    }

    if (found) {
      if (topic_num >= buf_topic_num) {
        ret = -ENOBUFS;
        goto unlock;
      }

      strscpy_pad(
        topic_name_buf + (size_t)topic_num * TOPIC_NAME_BUFFER_SIZE, wrapper->key,
        TOPIC_NAME_BUFFER_SIZE);

      topic_num++;
    }
  }

  *ret_topic_num = topic_num;

unlock:
  agnocast_ns_read_unlock(ns);
  return ret;
}

// Copies up to `capacity` of the topic's subscribers into `buf` and returns how many there are.
// The htable may be shared with a bridged domain, so only endpoints in the topic's domain count.
// Caller holds the namespace lock.
static uint32_t fill_subscriber_info(
  const struct topic_wrapper * wrapper, struct topic_info_ret * buf, const uint32_t capacity)
{
  uint32_t num = 0;
  struct subscriber_info * sub_info;
  int bkt_sub_info;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub_info, sub_info, node)
  {
    if (sub_info->domain_id != wrapper->domain_id) continue;

    if (num < capacity) {
      struct topic_info_ret * temp_info = &buf[num];
      strscpy(temp_info->node_name, sub_info->node_name, NODE_NAME_BUFFER_SIZE);
      temp_info->qos_depth = sub_info->qos_depth;
      temp_info->qos_is_transient_local = sub_info->qos_is_transient_local;
      temp_info->qos_is_reliable = sub_info->qos_is_reliable;
      temp_info->is_bridge = sub_info->is_bridge;
    }
    num++;
  }
  return num;
}

// The publisher counterpart of fill_subscriber_info().
static uint32_t fill_publisher_info(
  const struct agnocast_ns * ns, const struct topic_wrapper * wrapper, struct topic_info_ret * buf,
  const uint32_t capacity)
{
  uint32_t num = 0;
  struct publisher_info * pub_info;
  int bkt_pub_info;
  hash_for_each(wrapper->topic->pub_info_htable, bkt_pub_info, pub_info, node)
  {
    if (pub_info->domain_id != wrapper->domain_id) continue;
    if (publisher_is_gone(ns, pub_info)) continue;

    if (num < capacity) {
      struct topic_info_ret * temp_info = &buf[num];
      strscpy(temp_info->node_name, pub_info->node_name, NODE_NAME_BUFFER_SIZE);
      temp_info->qos_depth = pub_info->qos_depth;
      temp_info->qos_is_transient_local = pub_info->qos_is_transient_local;
      temp_info->qos_is_reliable = false;  // Publishers do not have reliability QoS
      temp_info->is_bridge = pub_info->is_bridge;
    }
    num++;
  }
  return num;
}

// Copies the `num` entries of `topic_info_mem` to the caller's buffer and frees `topic_info_mem`.
// Caller does not hold the namespace lock, because copy_to_user can sleep on a page fault.
static int copy_topic_info_to_user(
  union ioctl_topic_info_args * topic_info_args, struct topic_info_ret * topic_info_mem,
  const uint32_t num, const char * kind, const char * topic_name)
{
  const uint32_t buffer_size = topic_info_args->topic_info_ret_buffer_size;
  struct topic_info_ret __user * user_buffer =
    (struct topic_info_ret __user *)topic_info_args->topic_info_ret_buffer_addr;
  int ret = 0;

  if (num > buffer_size) {
    dev_warn(
      agnocast_device,
      "%s count exceeds limit: num=%u, topic_info_ret_buffer_size=%u (topic_name=%s)\n", kind, num,
      buffer_size, topic_name);
    ret = -ENOBUFS;
  } else if (copy_to_user(user_buffer, topic_info_mem, sizeof(*topic_info_mem) * num)) {
    ret = -EFAULT;
  } else {
    topic_info_args->ret_topic_info_ret_num = num;
  }

  kvfree(topic_info_mem);
  return ret;
}

// kvcalloc and copy_to_user can sleep, so both run with the namespace lock released. The topic
// can gain endpoints meanwhile, so the walk repeats until the buffer holds all of them. Every
// buffer comes zeroed from kvcalloc and is filled at most once, so no stale bytes reach user space.
int agnocast_ioctl_get_topic_subscriber_info(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  union ioctl_topic_info_args * topic_info_args)
{
  struct topic_info_ret * topic_info_mem = NULL;
  uint32_t capacity = 0;
  uint32_t num;

  topic_info_args->ret_topic_info_ret_num = 0;

  for (;;) {
    struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
    const struct topic_wrapper * wrapper =
      ns ? find_topic(ns, topic_name, topic_info_args->domain_id) : NULL;
    num = wrapper ? fill_subscriber_info(wrapper, topic_info_mem, capacity) : 0;
    agnocast_ns_read_unlock(ns);

    if (num <= capacity || num > topic_info_args->topic_info_ret_buffer_size) break;

    kvfree(topic_info_mem);
    topic_info_mem = kvcalloc(num, sizeof(*topic_info_mem), GFP_KERNEL);
    if (!topic_info_mem) return -ENOMEM;
    capacity = num;
  }

  return copy_topic_info_to_user(topic_info_args, topic_info_mem, num, "Subscriber", topic_name);
}

// The publisher counterpart of agnocast_ioctl_get_topic_subscriber_info().
int agnocast_ioctl_get_topic_publisher_info(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  union ioctl_topic_info_args * topic_info_args)
{
  struct topic_info_ret * topic_info_mem = NULL;
  uint32_t capacity = 0;
  uint32_t num;

  topic_info_args->ret_topic_info_ret_num = 0;

  for (;;) {
    struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
    const struct topic_wrapper * wrapper =
      ns ? find_topic(ns, topic_name, topic_info_args->domain_id) : NULL;
    num = wrapper ? fill_publisher_info(ns, wrapper, topic_info_mem, capacity) : 0;
    agnocast_ns_read_unlock(ns);

    if (num <= capacity || num > topic_info_args->topic_info_ret_buffer_size) break;

    kvfree(topic_info_mem);
    topic_info_mem = kvcalloc(num, sizeof(*topic_info_mem), GFP_KERNEL);
    if (!topic_info_mem) return -ENOMEM;
    capacity = num;
  }

  return copy_topic_info_to_user(topic_info_args, topic_info_mem, num, "Publisher", topic_name);
}

// Takes the namespace lock for write: the change reaches the notify lists, which only the
// namespace write lock may rebuild.
int agnocast_ioctl_set_bridge_route(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const pid_t caller_pid,
  const struct ioctl_set_bridge_route_args * route_args)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_write_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    ret = -EINVAL;
    goto unlock;
  }

  if (route_args->is_publisher) {
    struct publisher_info * pub_info = find_publisher_info(wrapper, route_args->id);
    // Only a subscriber can be paused.
    if (!pub_info || !pub_info->is_bridge || route_args->paused) {
      ret = -EINVAL;
      goto unlock;
    }
    if (pub_info->pid != caller_pid) {
      ret = -EPERM;
      goto unlock;
    }
    pub_info->route_by_qos = route_args->by_qos;
    pub_info->route_qos_is_transient_local = route_args->qos_is_transient_local;
    pub_info->route_qos_is_reliable = route_args->qos_is_reliable;
    pub_info->route_qos_depth = route_args->qos_depth;
    pub_info->route_ros2_peer_num = route_args->ros2_peer_num;
    rebuild_notify_list(wrapper, pub_info);
  } else {
    struct subscriber_info * sub_info = find_subscriber_info(wrapper, route_args->id);
    if (!sub_info || !sub_info->is_bridge) {
      ret = -EINVAL;
      goto unlock;
    }
    if (sub_info->pid != caller_pid) {
      ret = -EPERM;
      goto unlock;
    }
    const bool resuming = sub_info->paused && !route_args->paused;
    sub_info->route_by_qos = route_args->by_qos;
    sub_info->route_qos_is_transient_local = route_args->qos_is_transient_local;
    sub_info->route_qos_depth = route_args->qos_depth;
    sub_info->route_ros2_peer_num = route_args->ros2_peer_num;
    sub_info->paused = route_args->paused;
    // A transient-local subscriber keeps where it was, so that it takes what came while paused (or
    // all the latest, made paused before receiving anything), and nothing it took already.
    bool hand_latest = false;
    if (resuming) {
      if (sub_info->qos_is_transient_local) {
        hand_latest = true;
      } else {
        sub_info->latest_received_entry_id = wrapper->topic->current_entry_id++;
      }
    }
    rebuild_all_notify_lists(wrapper);
    // A subscriber resumed to take the latest messages is woken for them: no publish may come to
    // wake it, and a running subscriber receives only when woken.
    if (hand_latest && sub_info->notify_ctx) agnocast_eventfd_signal(sub_info->notify_ctx);
  }

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

// Takes the namespace lock for write, as a route change does. A publisher whose depth shrinks
// releases the excess on its next publish, as any publisher over its depth does.
int agnocast_ioctl_set_bridge_qos(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const pid_t caller_pid,
  const struct ioctl_set_bridge_qos_args * qos_args)
{
  int ret = 0;

  if (qos_args->qos_depth == 0 || qos_args->qos_depth > BRIDGE_QOS_DEPTH_MAX) return -EINVAL;

  struct agnocast_ns * ns = agnocast_ns_write_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    ret = -EINVAL;
    goto unlock;
  }

  if (qos_args->is_publisher) {
    struct publisher_info * pub_info = find_publisher_info(wrapper, qos_args->id);
    if (!pub_info || !pub_info->is_bridge) {
      ret = -EINVAL;
      goto unlock;
    }
    if (pub_info->pid != caller_pid) {
      ret = -EPERM;
      goto unlock;
    }
    pub_info->qos_depth = qos_args->qos_depth;
    pub_info->qos_is_transient_local = qos_args->qos_is_transient_local;
  } else {
    struct subscriber_info * sub_info = find_subscriber_info(wrapper, qos_args->id);
    if (!sub_info || !sub_info->is_bridge) {
      ret = -EINVAL;
      goto unlock;
    }
    if (sub_info->pid != caller_pid) {
      ret = -EPERM;
      goto unlock;
    }
    // A subscriber's durability stays: where it starts receiving was set when it was added.
    if (qos_args->qos_is_transient_local != sub_info->qos_is_transient_local) {
      ret = -EINVAL;
      goto unlock;
    }
    sub_info->qos_depth = qos_args->qos_depth;
  }

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

// Takes the namespace lock for write, as a route change does. Only a process with a bridge
// subscriber that keeps a history per publisher in the topic may mark one of the topic's
// publishers: the mark only changes what such a subscriber counts. The mark stays once set.
int agnocast_ioctl_set_bridge_writer_matched(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const pid_t caller_pid,
  const struct ioctl_set_bridge_writer_matched_args * matched_args)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_write_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    ret = -EINVAL;
    goto unlock;
  }

  struct publisher_info * pub_info = find_publisher_info(wrapper, matched_args->publisher_id);
  if (!pub_info || pub_info->is_bridge) {
    ret = -EINVAL;
    goto unlock;
  }

  bool owns_one = false;
  struct subscriber_info * sub_info;
  int bkt_sub;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub, sub_info, node)
  {
    if (keeps_history_per_publisher(sub_info) && sub_info->pid == caller_pid) {
      owns_one = true;
      break;
    }
  }
  if (!owns_one) {
    ret = -EPERM;
    goto unlock;
  }

  pub_info->bridge_writer_matched = true;

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

// Caller holds the namespace lock. Fills at most `capacity` entries and returns how many exist.
static uint32_t fill_topic_endpoints(
  const struct agnocast_ns * ns, const struct topic_wrapper * wrapper,
  struct topic_endpoint_ret * buf, const uint32_t capacity)
{
  uint32_t num = 0;

  struct publisher_info * pub_info;
  int bkt_pub_info;
  hash_for_each(wrapper->topic->pub_info_htable, bkt_pub_info, pub_info, node)
  {
    if (pub_info->domain_id != wrapper->domain_id) continue;
    if (publisher_is_gone(ns, pub_info)) continue;

    if (num < capacity) {
      struct topic_endpoint_ret * ep = &buf[num];
      ep->id = pub_info->id;
      ep->is_publisher = true;
      ep->qos_depth = pub_info->qos_depth;
      ep->qos_is_transient_local = pub_info->qos_is_transient_local;
      ep->qos_is_reliable = false;  // Publishers do not have reliability QoS
      ep->is_bridge = pub_info->is_bridge;
      strscpy(ep->type_name, pub_info->type_name, TYPE_NAME_BUFFER_SIZE);
    }
    num++;
  }

  struct subscriber_info * sub_info;
  int bkt_sub_info;
  hash_for_each(wrapper->topic->sub_info_htable, bkt_sub_info, sub_info, node)
  {
    if (sub_info->domain_id != wrapper->domain_id) continue;
    if (!owner_is_alive(ns, sub_info->pid)) continue;

    if (num < capacity) {
      struct topic_endpoint_ret * ep = &buf[num];
      ep->id = sub_info->id;
      ep->is_publisher = false;
      ep->qos_depth = sub_info->qos_depth;
      ep->qos_is_transient_local = sub_info->qos_is_transient_local;
      ep->qos_is_reliable = sub_info->qos_is_reliable;
      ep->is_bridge = sub_info->is_bridge;
      strscpy(ep->type_name, sub_info->type_name, TYPE_NAME_BUFFER_SIZE);
    }
    num++;
  }

  return num;
}

// Same retry shape as agnocast_ioctl_get_topic_subscriber_info(): allocation and copy_to_user can
// sleep, so both run with the namespace lock released.
int agnocast_ioctl_get_topic_endpoints(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  union ioctl_topic_endpoints_args * endpoints_args)
{
  struct topic_endpoint_ret * endpoint_mem = NULL;
  uint32_t capacity = 0;
  uint32_t num;
  uint64_t generation;
  int ret = 0;

  const uint32_t buffer_size = endpoints_args->endpoint_ret_buffer_size;
  struct topic_endpoint_ret __user * user_buffer =
    (struct topic_endpoint_ret __user *)endpoints_args->endpoint_ret_buffer_addr;
  const uint32_t domain_id = endpoints_args->domain_id;

  for (;;) {
    struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
    const struct topic_wrapper * wrapper = ns ? find_topic(ns, topic_name, domain_id) : NULL;
    num = wrapper ? fill_topic_endpoints(ns, wrapper, endpoint_mem, capacity) : 0;
    generation = wrapper ? wrapper->topic->generation : 0;
    agnocast_ns_read_unlock(ns);

    if (num <= capacity || num > buffer_size) break;

    kvfree(endpoint_mem);
    endpoint_mem = kvcalloc(num, sizeof(*endpoint_mem), GFP_KERNEL);
    if (!endpoint_mem) return -ENOMEM;
    capacity = num;
  }

  if (num > buffer_size) {
    ret = -ENOBUFS;
  } else if (num > 0 && copy_to_user(user_buffer, endpoint_mem, sizeof(*endpoint_mem) * num)) {
    ret = -EFAULT;
  } else {
    endpoints_args->ret_endpoint_num = num;
    endpoints_args->ret_topic_generation = generation;
  }

  kvfree(endpoint_mem);
  return ret;
}

int agnocast_ioctl_get_subscriber_qos(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  const topic_local_id_t subscriber_id, struct ioctl_get_subscriber_qos_args * args)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    dev_dbg(agnocast_device, "Topic (topic_name=%s) not found. (%s)\n", topic_name, __func__);
    ret = -EINVAL;
    goto unlock;
  }

  const struct subscriber_info * sub_info = find_subscriber_info(wrapper, subscriber_id);
  if (!sub_info) {
    dev_dbg(
      agnocast_device,
      "Subscriber (id=%d) for the topic (topic_name=%s) not found. "
      "(%s)\n",
      subscriber_id, topic_name, __func__);
    ret = -EINVAL;
    goto unlock;
  }

  args->ret_depth = sub_info->qos_depth;
  args->ret_is_transient_local = sub_info->qos_is_transient_local;
  args->ret_is_reliable = sub_info->qos_is_reliable;

unlock:
  agnocast_ns_read_unlock(ns);
  return ret;
}

int agnocast_ioctl_get_publisher_qos(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const topic_local_id_t publisher_id,
  struct ioctl_get_publisher_qos_args * args)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    dev_dbg(agnocast_device, "Topic (topic_name=%s) not found. (%s)\n", topic_name, __func__);
    ret = -EINVAL;
    goto unlock;
  }

  const struct publisher_info * pub_info = find_publisher_info(wrapper, publisher_id);
  if (!pub_info) {
    dev_dbg(
      agnocast_device,
      "Publisher (id=%d) for the topic (topic_name=%s) not found. "
      "(%s)\n",
      publisher_id, topic_name, __func__);
    ret = -EINVAL;
    goto unlock;
  }

  args->ret_depth = pub_info->qos_depth;
  args->ret_is_transient_local = pub_info->qos_is_transient_local;

unlock:
  agnocast_ns_read_unlock(ns);
  return ret;
}

int agnocast_ioctl_remove_subscriber(
  const char * topic_name, const struct ipc_namespace * ipc_ns, topic_local_id_t subscriber_id)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_write_lock(ipc_ns);
  if (!ns) return -EINVAL;

  struct topic_wrapper * wrapper = find_topic_for_current(ns, topic_name);
  if (!wrapper) {
    ret = -EINVAL;
    goto unlock;
  }

  struct subscriber_info * sub_info = find_subscriber_info(wrapper, subscriber_id);
  if (!sub_info) {
    ret = -ENODATA;
    goto unlock;
  }

  agnocast_unlink_subscriber_info(wrapper, sub_info);

  if (!is_parameter_service_topic(topic_name)) {
    dev_info(
      agnocast_device, "Subscriber (id=%d) removed from topic %s.\n", subscriber_id, topic_name);
  }

  if (subscriber_id < 0 || subscriber_id >= MAX_TOPIC_LOCAL_ID) {
    dev_warn(
      agnocast_device, "subscriber_id %d out of range [0, %d). (%s)\n", subscriber_id,
      MAX_TOPIC_LOCAL_ID, __func__);
    ret = -EINVAL;
    goto unlock;
  }

  struct rb_root * root = &wrapper->topic->entries;
  struct rb_node * node = rb_first(root);

  while (node) {
    struct entry_node * en = rb_entry(node, struct entry_node, node);
    node = rb_next(node);

    // The subscriber may not have referenced this entry, so the bit may already be 0.
    clear_bit(subscriber_id, en->referencing_subscribers);

    if (agnocast_is_referenced(en)) continue;

    bool publisher_exited = false;
    struct publisher_info * pub_info;
    uint32_t hash_val = hash_min(en->publisher_id, PUB_INFO_HASH_BITS);
    hash_for_each_possible(wrapper->topic->pub_info_htable, pub_info, node, hash_val)
    {
      if (pub_info->id == en->publisher_id) {
        const struct process_info * proc_info = agnocast_find_process_info(ns, pub_info->pid);
        if (!proc_info || proc_info->exited) {
          publisher_exited = true;
        }
        break;
      }
    }
    if (!publisher_exited) continue;

    agnocast_remove_entry_node(wrapper, en);

    pub_info->entries_num--;
    if (pub_info->entries_num == 0) {
      hash_del(&pub_info->node);
      free_publisher_info(pub_info);
    }
  }

  if (!agnocast_wrapper_has_domain_endpoints(wrapper)) {
    agnocast_release_topic_wrapper(wrapper);
    dev_dbg(agnocast_device, "Topic %s removed (empty).\n", topic_name);
  }

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

int agnocast_ioctl_remove_publisher(
  const char * topic_name, const struct ipc_namespace * ipc_ns, topic_local_id_t publisher_id)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_write_lock(ipc_ns);
  if (!ns) return -EINVAL;

  struct topic_wrapper * wrapper = find_topic_for_current(ns, topic_name);
  if (!wrapper) {
    ret = -EINVAL;
    goto unlock;
  }

  struct publisher_info * pub_info = find_publisher_info(wrapper, publisher_id);
  if (!pub_info) {
    ret = -ENODATA;
    goto unlock;
  }

  // Publisher-side handles do not participate in reference counting, so we don't need
  // to remove publisher references. Just clean up entries that have no subscriber references.
  struct rb_root * root = &wrapper->topic->entries;
  struct rb_node * node = rb_first(root);
  struct rb_node * next_node;

  while (node) {
    next_node = rb_next(node);
    struct entry_node * en = rb_entry(node, struct entry_node, node);
    node = next_node;

    if (en->publisher_id != publisher_id) continue;

    if (!agnocast_is_referenced(en)) {
      pub_info->entries_num--;
      agnocast_remove_entry_node(wrapper, en);
    }
  }

  if (pub_info->entries_num == 0) {
    hash_del(&pub_info->node);
    free_publisher_info(pub_info);

    if (!is_parameter_service_topic(topic_name)) {
      dev_info(
        agnocast_device, "Publisher (id=%d) removed from topic %s.\n", publisher_id, topic_name);
    }
  } else {
    pub_info->removed = true;
  }

  if (!agnocast_wrapper_has_domain_endpoints(wrapper)) {
    agnocast_release_topic_wrapper(wrapper);
    dev_dbg(agnocast_device, "Topic %s removed (empty).\n", topic_name);
  }

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

static struct bridge_info * find_bridge_info(const struct agnocast_ns * ns, const char * topic_name)
{
  lockdep_assert_held(&ns->rwsem);
  struct bridge_info * br_info;
  uint32_t hash_val = full_name_hash(NULL, topic_name, strlen(topic_name));
  hash_for_each_possible(ns->bridge_htable, br_info, node, hash_val)
  {
    if (strcmp(br_info->topic_name, topic_name) == 0) {
      return br_info;
    }
  }
  return NULL;
}

int agnocast_ioctl_add_bridge(
  const char * topic_name, const pid_t pid, const bool is_r2a, const struct ipc_namespace * ipc_ns,
  struct ioctl_add_bridge_args * ioctl_ret)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_write_lock_or_create(ipc_ns);
  if (IS_ERR(ns)) return PTR_ERR(ns);

  struct bridge_info * existing = find_bridge_info(ns, topic_name);

  if (existing) {
    if (existing->pid != pid) {
      ioctl_ret->ret_pid = existing->pid;
      ioctl_ret->ret_has_r2a = existing->has_r2a;
      ioctl_ret->ret_has_a2r = existing->has_a2r;
      ret = -EEXIST;
      goto unlock;
    }

    // pid matches
    if (is_r2a) {
      if (!existing->has_r2a) {
        existing->has_r2a = true;
        dev_info(
          agnocast_device, "Bridge (topic=%s) r2a direction added for pid=%d.\n", topic_name, pid);
      }
    } else {
      if (!existing->has_a2r) {
        existing->has_a2r = true;
        dev_info(
          agnocast_device, "Bridge (topic=%s) a2r direction added for pid=%d.\n", topic_name, pid);
      }
    }

    ioctl_ret->ret_pid = existing->pid;
    ioctl_ret->ret_has_r2a = existing->has_r2a;
    ioctl_ret->ret_has_a2r = existing->has_a2r;
    goto unlock;
  }

  struct bridge_info * br_info = kmalloc(sizeof(*br_info), GFP_KERNEL);
  if (!br_info) {
    ret = -ENOMEM;
    goto unlock;
  }

  br_info->topic_name = kstrdup(topic_name, GFP_KERNEL);
  if (!br_info->topic_name) {
    dev_warn(
      agnocast_device, "Failed to add a new topic (topic_name=%s) by kstrdup. (ioctl_add_bridge)\n",
      topic_name);
    kfree(br_info);
    ret = -ENOMEM;
    goto unlock;
  }

  br_info->pid = pid;

  if (is_r2a) {
    br_info->has_r2a = true;
    br_info->has_a2r = false;
  } else {
    br_info->has_r2a = false;
    br_info->has_a2r = true;
  }

  if (ioctl_ret) {
    ioctl_ret->ret_pid = pid;
    ioctl_ret->ret_has_r2a = br_info->has_r2a;
    ioctl_ret->ret_has_a2r = br_info->has_a2r;
  }

  INIT_HLIST_NODE(&br_info->node);
  uint32_t hash_val = full_name_hash(NULL, topic_name, strlen(topic_name));

  hash_add(ns->bridge_htable, &br_info->node, hash_val);

  dev_info(
    agnocast_device, "Bridge (topic=%s) added. pid=%d, r2a=%d, a2r=%d.\n", topic_name, pid,
    br_info->has_r2a, br_info->has_a2r);

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

// A rule is keyed by cell = (name, domain). Rules are few (one per bridged topic
// pair), so a full scan is cheaper than maintaining a dual-name hash.
// Registration keeps prefix and exact rules disjoint, so a cell has at most one match and the
// first one found can be returned.
static struct domain_bridge_rule * find_domain_rule(
  const struct agnocast_ns * ns, const char * topic_name, uint32_t domain_id)
{
  lockdep_assert_held(&ns->rwsem);
  struct domain_bridge_rule * rule;
  int bkt;
  hash_for_each(ns->domain_rule_htable, bkt, rule, node)
  {
    if (domain_id != rule->domain_a && domain_id != rule->domain_b) continue;
    if (rule->is_prefix) {
      // Both names equal the prefix, so which side matched does not matter.
      if (strncmp(rule->topic_name_a, topic_name, strlen(rule->topic_name_a)) == 0) return rule;
      continue;
    }
    if (
      (domain_id == rule->domain_a && strcmp(rule->topic_name_a, topic_name) == 0) ||
      (domain_id == rule->domain_b && strcmp(rule->topic_name_b, topic_name) == 0)) {
      return rule;
    }
  }
  return NULL;
}

// The caller holds the namespace lock for write and has verified, over everything the new rule
// would cover -- two cells for an exact rule, every name under the prefix for a prefix rule --
// that no domain_bridge_rule overlaps it and that no endpoint has joined it.
static int insert_domain_rule(
  struct agnocast_ns * ns, const char * topic_name_from, const char * topic_name_to,
  const uint32_t from_domain, const uint32_t to_domain, const bool is_prefix)
{
  lockdep_assert_held_write(&ns->rwsem);
  // Store the pair canonically (domain_a < domain_b), each domain keeping its own name
  // (they differ on rename). Direction lives only in the a_to_b / b_to_a flags; grouping
  // (find_grouped_topic_struct) pairs the two cells and delivery direction is enforced by
  // domain_delivery_allowed.
  const bool from_is_a = from_domain < to_domain;
  const char * name_a = from_is_a ? topic_name_from : topic_name_to;
  const char * name_b = from_is_a ? topic_name_to : topic_name_from;

  struct domain_bridge_rule * rule = kmalloc(sizeof(*rule), GFP_KERNEL);
  if (!rule) return -ENOMEM;

  rule->topic_name_a = kstrdup(name_a, GFP_KERNEL);
  rule->topic_name_b = kstrdup(name_b, GFP_KERNEL);
  if (!rule->topic_name_a || !rule->topic_name_b) {
    kfree(rule->topic_name_a);
    kfree(rule->topic_name_b);
    kfree(rule);
    return -ENOMEM;
  }
  rule->domain_a = from_is_a ? from_domain : to_domain;
  rule->domain_b = from_is_a ? to_domain : from_domain;
  rule->a_to_b = from_is_a;
  rule->b_to_a = !from_is_a;
  rule->is_prefix = is_prefix;
  INIT_HLIST_NODE(&rule->node);
  // find_domain_rule scans every bucket, so the hash key is only for even distribution.
  hash_add(ns->domain_rule_htable, &rule->node, full_name_hash(NULL, name_a, strlen(name_a)));

  dev_info(
    agnocast_device, "Domain bridge %srule added (%s@%u -> %s@%u).\n", is_prefix ? "prefix " : "",
    topic_name_from, from_domain, topic_name_to, to_domain);
  return 0;
}

// The caller holds the namespace lock for write.
static int add_domain_rule(
  struct agnocast_ns * ns, const char * topic_name_from, const char * topic_name_to,
  const uint32_t from_domain, const uint32_t to_domain)
{
  lockdep_assert_held_write(&ns->rwsem);
  // Invariant: each cell (name, domain) belongs to at most one rule, and a rule pairs
  // exactly two cells. r_from == r_to (non-NULL) means an existing rule already pairs exactly
  // these two cells -- a re-declaration or the reverse direction. Any other overlap (a cell
  // already paired with a different cell) is a fan-out and is rejected. This is the one place
  // that enforces one pair per cell.
  // TODO: support >2 domains per topic by storing a domain group instead of a fixed pair.
  struct domain_bridge_rule * r_from = find_domain_rule(ns, topic_name_from, from_domain);
  struct domain_bridge_rule * r_to = find_domain_rule(ns, topic_name_to, to_domain);
  if (r_from || r_to) {
    if (r_from != r_to) {
      dev_warn(
        agnocast_device,
        "Domain bridge rule (%s@%u -> %s@%u) rejected: a cell is already paired with another "
        "cell. (%s)\n",
        topic_name_from, from_domain, topic_name_to, to_domain, __func__);
      return -EBUSY;
    }

    // Only a prefix rule can pair a name nobody declared. Taking it as a re-declaration would let
    // one exact declaration turn on a direction for every cell the prefix covers.
    if (r_from->is_prefix) {
      dev_warn(
        agnocast_device,
        "Domain bridge rule (%s@%u -> %s@%u) rejected: covered by a prefix rule. (%s)\n",
        topic_name_from, from_domain, topic_name_to, to_domain, __func__);
      return -EBUSY;
    }

    // Re-running the registration tool with an unchanged config must succeed even after nodes
    // started, so a declaration that enables nothing new is simply accepted.
    const bool from_is_a = from_domain < to_domain;
    if ((from_is_a && r_from->a_to_b) || (!from_is_a && r_from->b_to_a)) return 0;

    // Endpoints that joined while this direction was denied were left out of their publishers'
    // notify lists and skipped by set_publisher_shm_info; neither is repaired here.
    if (find_topic(ns, topic_name_from, from_domain) || find_topic(ns, topic_name_to, to_domain)) {
      dev_warn(
        agnocast_device,
        "Domain bridge rule (%s@%u -> %s@%u) rejected: it adds a direction after an endpoint "
        "joined. (%s)\n",
        topic_name_from, from_domain, topic_name_to, to_domain, __func__);
      return -EBUSY;
    }

    if (from_is_a) {
      r_from->a_to_b = true;
    } else {
      r_from->b_to_a = true;
    }
    return 0;
  }

  // Grouping merges the two domains' id and entry_id spaces, which is only safe
  // before either side has allocated any; reject if an endpoint already joined.
  if (find_topic(ns, topic_name_from, from_domain) || find_topic(ns, topic_name_to, to_domain)) {
    dev_warn(
      agnocast_device,
      "Domain bridge rule (%s@%u -> %s@%u) rejected: an endpoint has already joined. (%s)\n",
      topic_name_from, from_domain, topic_name_to, to_domain, __func__);
    return -EBUSY;
  }

  return insert_domain_rule(ns, topic_name_from, topic_name_to, from_domain, to_domain, false);
}

// A prefix rule groups every cell it covers, and grouping merges id spaces, so it must be
// declared before any of them exist.
static bool any_topic_under_prefix(
  const struct agnocast_ns * ns, const char * prefix, const uint32_t from_domain,
  const uint32_t to_domain)
{
  lockdep_assert_held(&ns->rwsem);
  const size_t prefix_len = strlen(prefix);
  struct topic_wrapper * wrapper;
  int bkt;
  hash_for_each(ns->topic_hashtable, bkt, wrapper, node)
  {
    if (wrapper->domain_id != from_domain && wrapper->domain_id != to_domain) continue;
    if (strncmp(wrapper->key, prefix, prefix_len) == 0) return true;
  }
  return false;
}

// Registers a prefix rule, or folds a re-declaration into the identical existing one. Every other
// overlap is rejected so find_domain_rule never has to choose between two candidates.
// The caller holds the namespace lock for write.
static int add_prefix_domain_rule(
  struct agnocast_ns * ns, const char * prefix, const uint32_t from_domain,
  const uint32_t to_domain)
{
  lockdep_assert_held_write(&ns->rwsem);
  const size_t prefix_len = strlen(prefix);
  const uint32_t domain_a = min(from_domain, to_domain);
  const uint32_t domain_b = max(from_domain, to_domain);
  struct domain_bridge_rule * same = NULL;
  struct domain_bridge_rule * rule;
  int bkt;

  hash_for_each(ns->domain_rule_htable, bkt, rule, node)
  {
    if (rule->is_prefix) {
      const size_t len = strlen(rule->topic_name_a);
      const bool nests = (len <= prefix_len) ? strncmp(rule->topic_name_a, prefix, len) == 0
                                             : strncmp(prefix, rule->topic_name_a, prefix_len) == 0;
      // find_domain_rule filters by domain before testing the name, so two prefix rules can both
      // match a lookup only if their pairs share a domain; over disjoint pairs nesting is harmless.
      const bool shares_domain = rule->domain_a == domain_a || rule->domain_a == domain_b ||
                                 rule->domain_b == domain_a || rule->domain_b == domain_b;
      if (!nests || !shares_domain) continue;

      if (len == prefix_len) {
        if (rule->domain_a == domain_a && rule->domain_b == domain_b) {
          same = rule;
          continue;
        }
        dev_warn(
          agnocast_device,
          "Domain bridge prefix rule (%s@%u -> %s@%u) rejected: the prefix is already paired with "
          "another domain. (%s)\n",
          prefix, from_domain, prefix, to_domain, __func__);
        return -EBUSY;
      }

      dev_warn(
        agnocast_device,
        "Domain bridge prefix rule (%s@%u -> %s@%u) rejected: it nests with an existing prefix "
        "rule. (%s)\n",
        prefix, from_domain, prefix, to_domain, __func__);
      return -EBUSY;
    }

    // An exact rule for a covered name would shadow the prefix, so keep the two disjoint.
    if (
      ((rule->domain_a == domain_a || rule->domain_a == domain_b) &&
       strncmp(prefix, rule->topic_name_a, prefix_len) == 0) ||
      ((rule->domain_b == domain_a || rule->domain_b == domain_b) &&
       strncmp(prefix, rule->topic_name_b, prefix_len) == 0)) {
      dev_warn(
        agnocast_device,
        "Domain bridge prefix rule (%s@%u -> %s@%u) rejected: an exact rule already covers a name "
        "under it. (%s)\n",
        prefix, from_domain, prefix, to_domain, __func__);
      return -EBUSY;
    }
  }

  // A re-declaration that enables nothing new must keep working once nodes are up, so only a new
  // direction needs the guarantee below: endpoints that joined while it was denied were left out
  // of their publishers' notify lists and skipped by set_publisher_shm_info.
  if (same) {
    const bool from_is_a = from_domain < to_domain;
    if ((from_is_a && same->a_to_b) || (!from_is_a && same->b_to_a)) return 0;
    if (any_topic_under_prefix(ns, prefix, from_domain, to_domain)) {
      dev_warn(
        agnocast_device,
        "Domain bridge prefix rule (%s@%u -> %s@%u) rejected: it adds a direction after a covered "
        "endpoint joined. (%s)\n",
        prefix, from_domain, prefix, to_domain, __func__);
      return -EBUSY;
    }
    same->a_to_b |= from_is_a;
    same->b_to_a |= !from_is_a;
    return 0;
  }

  if (any_topic_under_prefix(ns, prefix, from_domain, to_domain)) {
    dev_warn(
      agnocast_device,
      "Domain bridge prefix rule (%s@%u -> %s@%u) rejected: an endpoint under it has already "
      "joined. (%s)\n",
      prefix, from_domain, prefix, to_domain, __func__);
    return -EBUSY;
  }

  return insert_domain_rule(ns, prefix, prefix, from_domain, to_domain, true);
}

// Registration is the whole gate -- domain_delivery_allowed refuses a cross-domain pair that no
// rule covers -- so warning in the two entry points below also reaches a caller that skips the
// ioctl wrapper. Once per module load; insert_domain_rule already records each rule added.
static void warn_domain_bridge_unsupported(void)
{
  dev_warn_once(
    agnocast_device,
    "Registering domain bridge rules is incomplete and unsupported. Use the external "
    "domain_bridge node instead.\n");
}

int agnocast_ioctl_add_domain_bridge(
  const char * topic_name_from, const char * topic_name_to, const uint32_t from_domain,
  const uint32_t to_domain, const struct ipc_namespace * ipc_ns)
{
  warn_domain_bridge_unsupported();

  if (from_domain == to_domain) return -EINVAL;

  struct agnocast_ns * ns = agnocast_ns_write_lock_or_create(ipc_ns);
  if (IS_ERR(ns)) return PTR_ERR(ns);
  const int ret = add_domain_rule(ns, topic_name_from, topic_name_to, from_domain, to_domain);
  agnocast_ns_write_unlock(ns);
  return ret;
}

int agnocast_ioctl_add_domain_bridge_prefix(
  const char * topic_name_prefix, const uint32_t from_domain, const uint32_t to_domain,
  const struct ipc_namespace * ipc_ns)
{
  warn_domain_bridge_unsupported();

  if (from_domain == to_domain) return -EINVAL;
  if (topic_name_prefix[0] != '/' || topic_name_prefix[1] == '\0') return -EINVAL;

  struct agnocast_ns * ns = agnocast_ns_write_lock_or_create(ipc_ns);
  if (IS_ERR(ns)) return PTR_ERR(ns);
  const int ret = add_prefix_domain_rule(ns, topic_name_prefix, from_domain, to_domain);
  agnocast_ns_write_unlock(ns);
  return ret;
}

int agnocast_ioctl_remove_bridge(
  const char * topic_name, const pid_t pid, const bool is_r2a, const struct ipc_namespace * ipc_ns)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_write_lock(ipc_ns);
  struct bridge_info * br_info = ns ? find_bridge_info(ns, topic_name) : NULL;

  if (!br_info) {
    dev_warn(agnocast_device, "Bridge (topic=%s) not found. (%s)\n", topic_name, __func__);
    ret = -ENOENT;
    goto unlock;
  }

  if (br_info->pid != pid) {
    dev_warn(
      agnocast_device, "Bridge (topic=%s) pid mismatch. Expected %d, got %d.\n", topic_name,
      br_info->pid, pid);
    ret = -EPERM;
    goto unlock;
  }

  if (is_r2a) {
    if (!br_info->has_r2a) {
      dev_warn(agnocast_device, "Bridge (topic=%s) r2a flag was already false.\n", topic_name);
    }
    br_info->has_r2a = false;
  } else {
    if (!br_info->has_a2r) {
      dev_warn(agnocast_device, "Bridge (topic=%s) a2r flag was already false.\n", topic_name);
    }
    br_info->has_a2r = false;
  }

  if (!br_info->has_r2a && !br_info->has_a2r) {
    hash_del(&br_info->node);
    kfree(br_info->topic_name);
    kfree(br_info);

    dev_info(agnocast_device, "Bridge (topic=%s) removed completely.\n", topic_name);
  } else {
    dev_info(
      agnocast_device, "Bridge (topic=%s) direction removed. Remaining: r2a=%d, a2r=%d.\n",
      topic_name, br_info->has_r2a, br_info->has_a2r);
  }

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

// A bridge manager is per (ipc_ns, domain), so it must shut down once its
// own domain is empty -- counting the whole namespace would keep it alive while an
// unrelated domain is busy. The manager itself is the remaining process (count == 1).
// Caller holds the namespace lock (read or write).
static bool bridge_manager_is_alone(const struct agnocast_ns * ns, const pid_t pid)
{
  lockdep_assert_held(&ns->rwsem);
  return agnocast_get_process_num_in_domain_except_unlink_daemon(
           ns, get_process_domain_id(ns, pid)) <= 1;
}

int agnocast_ioctl_notify_bridge_shutdown(const pid_t pid)
{
  const struct ipc_namespace * ipc_ns = agnocast_find_process_ipc_ns(pid);
  struct agnocast_ns * ns = ipc_ns ? agnocast_ns_write_lock(ipc_ns) : NULL;
  if (!ns) return 0;
  struct process_info * proc_info = agnocast_find_process_info(ns, pid);
  if (proc_info) {
    proc_info->role = PROCESS_ROLE_APPLICATION;
  }
  agnocast_ns_write_unlock(ns);
  return 0;
}

// The agent is not a registered Agnocast process, so it passes its own pid + ROS_DOMAIN_ID.
//
// commit == false: read-only idle poll; userspace counts consecutive idle polls before exiting.
// commit == true: the atomic exit gate. Deregister iff the domain is truly empty, under the same
// write lock add_process takes -- so either a starting process is counted first and vetoes the
// exit (ret_should_exit = false), or the agent deregisters first and that process then spawns a
// replacement. Neither ordering leaves live processes without an agent.
int agnocast_ioctl_discovery_agent_should_exit(
  const pid_t pid, const struct ipc_namespace * ipc_ns, const uint32_t domain_id, const bool commit,
  bool * ret_should_exit)
{
  struct agnocast_ns * ns;
  if (!commit) {
    ns = agnocast_ns_read_lock(ipc_ns);
    *ret_should_exit =
      !ns || agnocast_get_alive_process_num_in_domain_except_unlink_daemon(ns, domain_id) == 0;
    agnocast_ns_read_unlock(ns);
    return 0;
  }

  ns = agnocast_ns_write_lock(ipc_ns);
  if (!ns) {
    *ret_should_exit = true;
    return 0;
  }
  if (agnocast_get_alive_process_num_in_domain_except_unlink_daemon(ns, domain_id) == 0) {
    agnocast_remove_discovery_agent_by_pid(ns, pid);
    *ret_should_exit = true;
  } else {
    *ret_should_exit = false;
  }
  agnocast_ns_write_unlock(ns);
  return 0;
}

// Atomic singleton claim; replaces the userspace flock. Reports whether the caller owns the
// (ns, domain) slot once the call returns; a caller that does not must exit.
int agnocast_ioctl_add_discovery_agent(
  const pid_t pid, const struct ipc_namespace * ipc_ns, const uint32_t domain_id,
  struct ioctl_add_discovery_agent_args * ioctl_ret)
{
  int ret = 0;
  struct discovery_agent_info * existing;
  // Not owning it is the safe answer, so every early exit including -ENOMEM leaves this false.
  ioctl_ret->ret_owned_by_caller = false;
  struct agnocast_ns * ns = agnocast_ns_write_lock_or_create(ipc_ns);
  if (IS_ERR(ns)) return PTR_ERR(ns);

  existing = agnocast_find_discovery_agent(ns, domain_id);
  if (existing) {
    ioctl_ret->ret_owned_by_caller = (existing->pid == pid);
    goto unlock;
  }

  struct discovery_agent_info * agent = kmalloc(sizeof(struct discovery_agent_info), GFP_KERNEL);
  if (!agent) {
    ret = -ENOMEM;
    goto unlock;
  }
  agent->pid = pid;
  agent->ipc_ns = ipc_ns;
  agent->domain_id = domain_id;
  agnocast_add_discovery_agent_info(ns, agent);
  ioctl_ret->ret_owned_by_caller = true;

unlock:
  agnocast_ns_write_unlock(ns);
  return ret;
}

// Read-only liveness query for the CLI status verb. Now that the kmod owns agent liveness, this
// is the authoritative "is the agent alive?" signal (replacing the userspace flock probe).
int agnocast_ioctl_discovery_agent_exists(
  const struct ipc_namespace * ipc_ns, const uint32_t domain_id, bool * ret_exists)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  *ret_exists = ns && agnocast_find_discovery_agent(ns, domain_id) != NULL;
  agnocast_ns_read_unlock(ns);
  return 0;
}

int agnocast_ioctl_check_and_request_bridge_shutdown(
  const pid_t pid, const struct ipc_namespace * ipc_ns,
  struct ioctl_check_and_request_bridge_shutdown_args * ioctl_ret)
{
  ioctl_ret->ret_should_shutdown = false;

  // Polled about once a second, so it reads first for the same reason as
  // agnocast_commit_exit_process().
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const bool alone = !ns || bridge_manager_is_alone(ns, pid);
  agnocast_ns_read_unlock(ns);
  if (!alone) {
    return 0;
  }

  ns = agnocast_ns_write_lock(ipc_ns);
  // Re-checked because a process can register between the two locks.
  if (!ns || bridge_manager_is_alone(ns, pid)) {
    struct process_info * proc_info = ns ? agnocast_find_process_info(ns, pid) : NULL;
    if (proc_info) {
      proc_info->role = PROCESS_ROLE_APPLICATION;
    }
    ioctl_ret->ret_should_shutdown = true;
  }
  agnocast_ns_write_unlock(ns);
  return 0;
}

static long get_version_cmd(struct ioctl_get_version_args __user * arg)
{
  int ret = 0;

  struct ioctl_get_version_args get_version_args;
  memset(&get_version_args, 0, sizeof(get_version_args));
  ret = agnocast_ioctl_get_version(&get_version_args);
  if (copy_to_user(arg, &get_version_args, sizeof(get_version_args))) return -EFAULT;
  return ret;
}

static long add_process_cmd(union ioctl_add_process_args __user * arg)
{
  int ret = 0;
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_add_process_args add_process_args;
  if (copy_from_user(&add_process_args, arg, sizeof(add_process_args))) return -EFAULT;
  enum process_role role = (enum process_role)add_process_args.role;
  uint32_t domain_id = add_process_args.domain_id;
  ret = agnocast_ioctl_add_process(pid, ipc_ns, role, domain_id, &add_process_args);
  if (ret == 0) {
    if (copy_to_user(arg, &add_process_args, sizeof(add_process_args))) return -EFAULT;
  }
  return ret;
}

static long add_subscriber_cmd(union ioctl_add_subscriber_args __user * arg)
{
  int ret = 0;
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_add_subscriber_args sub_args;
  if (copy_from_user(&sub_args, arg, sizeof(sub_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  char node_name_buf[NODE_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &sub_args.topic_name);
  if (ret) return ret;

  ret = copy_name_from_user(node_name_buf, sizeof(node_name_buf), &sub_args.node_name);
  if (ret) return ret;

  char type_name_buf[TYPE_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(type_name_buf, sizeof(type_name_buf), &sub_args.type_name);
  if (ret) return ret;

  ret = agnocast_ioctl_add_subscriber(
    topic_name_buf, ipc_ns, node_name_buf, type_name_buf, pid, sub_args.qos_depth,
    sub_args.qos_is_transient_local, sub_args.qos_is_reliable, sub_args.is_take_sub,
    sub_args.ignore_local_publications, sub_args.is_bridge, sub_args.paused, sub_args.eventfd,
    &sub_args);
  if (ret == 0) {
    if (copy_to_user(arg, &sub_args, sizeof(sub_args))) return -EFAULT;
  }
  return ret;
}

static long add_publisher_cmd(union ioctl_add_publisher_args __user * arg)
{
  int ret = 0;
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_add_publisher_args pub_args;
  if (copy_from_user(&pub_args, arg, sizeof(pub_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  char node_name_buf[NODE_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &pub_args.topic_name);
  if (ret) return ret;

  ret = copy_name_from_user(node_name_buf, sizeof(node_name_buf), &pub_args.node_name);
  if (ret) return ret;

  char type_name_buf[TYPE_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(type_name_buf, sizeof(type_name_buf), &pub_args.type_name);
  if (ret) return ret;

  ret = agnocast_ioctl_add_publisher(
    topic_name_buf, ipc_ns, node_name_buf, type_name_buf, pid, pub_args.qos_depth,
    pub_args.qos_is_transient_local, pub_args.is_bridge, &pub_args);
  if (ret == 0) {
    if (copy_to_user(arg, &pub_args, sizeof(pub_args))) return -EFAULT;
  }
  return ret;
}

static long release_sub_ref_cmd(struct ioctl_update_entry_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_update_entry_args entry_args;
  if (copy_from_user(&entry_args, arg, sizeof(entry_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &entry_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_release_message_entry_reference(
    topic_name_buf, ipc_ns, entry_args.pubsub_id, entry_args.entry_id);
  return ret;
}

static long receive_msg_cmd(union ioctl_receive_msg_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_receive_msg_args receive_msg_args;
  if (copy_from_user(&receive_msg_args, arg, sizeof(receive_msg_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &receive_msg_args.topic_name);
  if (ret) return ret;

  uint64_t pub_shm_info_addr = receive_msg_args.pub_shm_info_addr;
  uint32_t pub_shm_info_size = receive_msg_args.pub_shm_info_size;
  if (pub_shm_info_size > MAX_PUBLISHER_NUM) {
    return -EINVAL;
  }

  struct publisher_shm_info * pub_shm_infos =
    kcalloc(pub_shm_info_size, sizeof(struct publisher_shm_info), GFP_KERNEL);
  if (!pub_shm_infos) {
    return -ENOMEM;
  }

  ret = agnocast_ioctl_receive_msg(
    topic_name_buf, ipc_ns, receive_msg_args.subscriber_id, pub_shm_infos, pub_shm_info_size,
    &receive_msg_args);

  if (ret == 0 && receive_msg_args.ret_pub_shm_num > 0) {
    if (copy_to_user(
          (struct publisher_shm_info __user *)pub_shm_info_addr, pub_shm_infos,
          receive_msg_args.ret_pub_shm_num * sizeof(struct publisher_shm_info))) {
      kfree(pub_shm_infos);
      return -EFAULT;
    }
  }
  kfree(pub_shm_infos);

  if (ret == 0) {
    if (copy_to_user(arg, &receive_msg_args, sizeof(receive_msg_args))) return -EFAULT;
  }
  return ret;
}

static long publish_msg_cmd(union ioctl_publish_msg_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_publish_msg_args publish_msg_args;
  if (copy_from_user(&publish_msg_args, arg, sizeof(publish_msg_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &publish_msg_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_publish_msg(
    topic_name_buf, ipc_ns, publish_msg_args.publisher_id, publish_msg_args.msg_virtual_address,
    &publish_msg_args);

  // NOTE: the entry is already inserted and every subscriber eventfd already signalled, so
  // -EFAULT here means the publication happened and only its results failed to reach the
  // publisher; the woken subscribers still receive a valid entry. The signalling cannot be
  // deferred past this copy because the contexts are only valid under the namespace lock,
  // which agnocast_ioctl_publish_msg() drops on return.
  if (ret == 0) {
    if (copy_to_user(arg, &publish_msg_args, sizeof(publish_msg_args))) return -EFAULT;
  }
  return ret;
}

static long take_msg_cmd(union ioctl_take_msg_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_take_msg_args take_args;
  if (copy_from_user(&take_args, arg, sizeof(take_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &take_args.topic_name);
  if (ret) return ret;

  uint64_t pub_shm_info_addr = take_args.pub_shm_info_addr;
  uint32_t pub_shm_info_size = take_args.pub_shm_info_size;
  if (pub_shm_info_size > MAX_PUBLISHER_NUM) {
    return -EINVAL;
  }

  struct publisher_shm_info * pub_shm_infos =
    kcalloc(pub_shm_info_size, sizeof(struct publisher_shm_info), GFP_KERNEL);
  if (!pub_shm_infos) {
    return -ENOMEM;
  }

  ret = agnocast_ioctl_take_msg(
    topic_name_buf, ipc_ns, take_args.subscriber_id, take_args.allow_same_message, pub_shm_infos,
    pub_shm_info_size, &take_args);

  if (ret == 0 && take_args.ret_pub_shm_num > 0) {
    if (copy_to_user(
          (struct publisher_shm_info __user *)pub_shm_info_addr, pub_shm_infos,
          take_args.ret_pub_shm_num * sizeof(struct publisher_shm_info))) {
      kfree(pub_shm_infos);
      return -EFAULT;
    }
  }
  kfree(pub_shm_infos);

  if (ret == 0) {
    if (copy_to_user(arg, &take_args, sizeof(take_args))) return -EFAULT;
  }
  return ret;
}

static long get_subscriber_num_cmd(union ioctl_get_subscriber_num_args __user * arg)
{
  int ret = 0;
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_get_subscriber_num_args get_subscriber_num_args;
  if (copy_from_user(&get_subscriber_num_args, arg, sizeof(get_subscriber_num_args)))
    return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(
    topic_name_buf, sizeof(topic_name_buf), &get_subscriber_num_args.topic_name);
  if (ret) return ret;

  ret =
    get_subscriber_num_args.for_publisher
      ? agnocast_ioctl_get_subscriber_num_for_publisher(
          topic_name_buf, ipc_ns, pid, get_subscriber_num_args.publisher_id,
          &get_subscriber_num_args)
      : agnocast_ioctl_get_subscriber_num(topic_name_buf, ipc_ns, pid, &get_subscriber_num_args);
  if (copy_to_user(arg, &get_subscriber_num_args, sizeof(get_subscriber_num_args))) return -EFAULT;
  return ret;
}

static long get_publisher_num_cmd(union ioctl_get_publisher_num_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_get_publisher_num_args get_publisher_num_args;
  if (copy_from_user(&get_publisher_num_args, arg, sizeof(get_publisher_num_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret =
    copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &get_publisher_num_args.topic_name);
  if (ret) return ret;

  ret = get_publisher_num_args.for_subscriber
          ? agnocast_ioctl_get_publisher_num_for_subscriber(
              topic_name_buf, ipc_ns, get_publisher_num_args.subscriber_id, &get_publisher_num_args)
          : agnocast_ioctl_get_publisher_num(topic_name_buf, ipc_ns, &get_publisher_num_args);
  if (copy_to_user(arg, &get_publisher_num_args, sizeof(get_publisher_num_args))) return -EFAULT;
  return ret;
}

static long get_exit_process_cmd(struct ioctl_get_exit_process_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_get_exit_process_args get_exit_process_args = {};

  const pid_t global_pid = agnocast_ioctl_get_exit_process(ipc_ns, &get_exit_process_args);

  // Copy ret_pid to user-space BEFORE commit.
  // ret_daemon_should_exit is not yet known and will be patched after commit.
  if (copy_to_user(arg, &get_exit_process_args, sizeof(get_exit_process_args))) return -EFAULT;

  // Commit: free proc_info. Safe because user-space already has ret_pid.
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(ipc_ns, global_pid, current->tgid, &daemon_should_exit);

  // Patch ret_daemon_should_exit. Not fatal: when a pid was returned, its proc_info has already
  // been committed, so -EFAULT would make the daemon exit while discarding the ret_pid whose shm
  // needs unlinking; the flag is advisory and re-derived on the next poll.
  if (copy_to_user(&arg->ret_daemon_should_exit, &daemon_should_exit, sizeof(daemon_should_exit))) {
    dev_warn(agnocast_device, "Failed to report the daemon exit flag. (%s)\n", __func__);
  }
  return 0;
}

static long get_topic_list_cmd(union ioctl_topic_list_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_topic_list_args topic_list_args;
  if (copy_from_user(&topic_list_args, arg, sizeof(topic_list_args))) return -EFAULT;

  const uint32_t max_topic_num =
    min_t(uint32_t, topic_list_args.topic_name_buffer_size, MAX_TOPIC_NUM);
  char __user * user_topic_name_buf =
    (char __user *)u64_to_user_ptr(topic_list_args.topic_name_buffer_addr);
  uint32_t __user * user_domain_id_buf =
    (uint32_t __user *)u64_to_user_ptr(topic_list_args.domain_id_buffer_addr);

  char * topic_name_buf = NULL;
  uint32_t * domain_id_buf = NULL;
  uint32_t topic_num = 0;
  long ret = agnocast_ioctl_get_topic_list(
    ipc_ns, max_topic_num, &topic_name_buf, &domain_id_buf, &topic_num);
  if (ret != 0) {
    if (ret == -ENOBUFS) {
      dev_warn(
        agnocast_device, "Topic count exceeds limit: MAX_TOPIC_NUM=%d, topic_name_buffer_size=%u\n",
        MAX_TOPIC_NUM, topic_list_args.topic_name_buffer_size);
    }
    return ret;
  }

  if (copy_to_user(
        user_topic_name_buf, topic_name_buf, (size_t)topic_num * TOPIC_NAME_BUFFER_SIZE)) {
    ret = -EFAULT;
    goto free;
  }

  if (
    user_domain_id_buf &&
    copy_to_user(user_domain_id_buf, domain_id_buf, (size_t)topic_num * sizeof(*domain_id_buf))) {
    ret = -EFAULT;
    goto free;
  }

  topic_list_args.ret_topic_num = topic_num;
  if (copy_to_user(arg, &topic_list_args, sizeof(topic_list_args))) ret = -EFAULT;

free:
  kvfree(topic_name_buf);
  return ret;
}

static long get_node_names_cmd(union ioctl_get_node_names_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_get_node_names_args get_node_names_args;
  if (copy_from_user(&get_node_names_args, arg, sizeof(get_node_names_args))) return -EFAULT;

  const uint32_t buf_node_num =
    min_t(uint32_t, get_node_names_args.node_name_buffer_size, MAX_NODE_NUM);
  char __user * user_buf =
    (char __user *)u64_to_user_ptr(get_node_names_args.node_name_buffer_addr);

  char * buf = kvzalloc((size_t)buf_node_num * NODE_NAME_BUFFER_SIZE, GFP_KERNEL);
  if (!buf) return -ENOMEM;

  uint32_t node_num = 0;
  long ret = agnocast_ioctl_get_node_names(ipc_ns, current->tgid, buf, buf_node_num, &node_num);
  if (ret == 0) {
    if (copy_to_user(user_buf, buf, (size_t)node_num * NODE_NAME_BUFFER_SIZE)) {
      ret = -EFAULT;
    } else {
      get_node_names_args.ret_node_num = node_num;
      if (copy_to_user(arg, &get_node_names_args, sizeof(get_node_names_args))) ret = -EFAULT;
    }
  } else if (ret == -ENOBUFS) {
    dev_warn(
      agnocast_device, "Node count exceeds limit: MAX_NODE_NUM=%d, node_name_buffer_size=%u\n",
      MAX_NODE_NUM, get_node_names_args.node_name_buffer_size);
  }

  kvfree(buf);
  return ret;
}

static long get_node_subscriber_topics_cmd(union ioctl_node_info_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_node_info_args node_info_args;
  if (copy_from_user(&node_info_args, arg, sizeof(node_info_args))) return -EFAULT;

  char node_name_buf[NODE_NAME_BUFFER_SIZE];
  int name_ret =
    copy_name_from_user(node_name_buf, sizeof(node_name_buf), &node_info_args.node_name);
  if (name_ret) return name_ret;

  // ret_topic_num shares the union with topic_name_buffer_size, so read the size out first.
  const uint32_t buf_topic_num =
    min_t(uint32_t, node_info_args.topic_name_buffer_size, MAX_TOPIC_NUM);
  char __user * user_buf = (char __user *)u64_to_user_ptr(node_info_args.topic_name_buffer_addr);

  char * buf = kvmalloc((size_t)buf_topic_num * TOPIC_NAME_BUFFER_SIZE, GFP_KERNEL);
  if (!buf) return -ENOMEM;

  uint32_t topic_num = 0;
  long ret = agnocast_ioctl_get_node_subscriber_topics(
    ipc_ns, node_name_buf, buf, buf_topic_num, &topic_num);
  if (ret != 0) {
    if (ret == -ENOBUFS) {
      dev_warn(
        agnocast_device, "Topic count exceeds limit: MAX_TOPIC_NUM=%d, topic_name_buffer_size=%u\n",
        MAX_TOPIC_NUM, node_info_args.topic_name_buffer_size);
    }
    goto free;
  }

  if (copy_to_user(user_buf, buf, (size_t)topic_num * TOPIC_NAME_BUFFER_SIZE)) {
    ret = -EFAULT;
    goto free;
  }

  node_info_args.ret_topic_num = topic_num;
  if (copy_to_user(arg, &node_info_args, sizeof(node_info_args))) ret = -EFAULT;

free:
  kvfree(buf);
  return ret;
}

static long get_node_publisher_topics_cmd(union ioctl_node_info_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_node_info_args node_info_args;
  if (copy_from_user(&node_info_args, arg, sizeof(node_info_args))) return -EFAULT;

  char node_name_buf[NODE_NAME_BUFFER_SIZE];
  int name_ret =
    copy_name_from_user(node_name_buf, sizeof(node_name_buf), &node_info_args.node_name);
  if (name_ret) return name_ret;

  // ret_topic_num shares the union with topic_name_buffer_size, so read the size out first.
  const uint32_t buf_topic_num =
    min_t(uint32_t, node_info_args.topic_name_buffer_size, MAX_TOPIC_NUM);
  char __user * user_buf = (char __user *)u64_to_user_ptr(node_info_args.topic_name_buffer_addr);

  char * buf = kvmalloc((size_t)buf_topic_num * TOPIC_NAME_BUFFER_SIZE, GFP_KERNEL);
  if (!buf) return -ENOMEM;

  uint32_t topic_num = 0;
  long ret =
    agnocast_ioctl_get_node_publisher_topics(ipc_ns, node_name_buf, buf, buf_topic_num, &topic_num);
  if (ret != 0) {
    if (ret == -ENOBUFS) {
      dev_warn(
        agnocast_device, "Topic count exceeds limit: MAX_TOPIC_NUM=%d, topic_name_buffer_size=%u\n",
        MAX_TOPIC_NUM, node_info_args.topic_name_buffer_size);
    }
    goto free;
  }

  if (copy_to_user(user_buf, buf, (size_t)topic_num * TOPIC_NAME_BUFFER_SIZE)) {
    ret = -EFAULT;
    goto free;
  }

  node_info_args.ret_topic_num = topic_num;
  if (copy_to_user(arg, &node_info_args, sizeof(node_info_args))) ret = -EFAULT;

free:
  kvfree(buf);
  return ret;
}

static long get_topic_subscriber_info_cmd(union ioctl_topic_info_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_topic_info_args topic_info_sub_args;
  if (copy_from_user(&topic_info_sub_args, arg, sizeof(topic_info_sub_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret =
    copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &topic_info_sub_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_get_topic_subscriber_info(topic_name_buf, ipc_ns, &topic_info_sub_args);
  if (ret == 0) {
    if (copy_to_user(arg, &topic_info_sub_args, sizeof(topic_info_sub_args))) return -EFAULT;
  }
  return ret;
}

static long set_bridge_route_cmd(struct ioctl_set_bridge_route_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_set_bridge_route_args route_args;
  if (copy_from_user(&route_args, arg, sizeof(route_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  long ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &route_args.topic_name);
  if (ret) return ret;

  return agnocast_ioctl_set_bridge_route(topic_name_buf, ipc_ns, current->tgid, &route_args);
}

static long set_bridge_qos_cmd(struct ioctl_set_bridge_qos_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_set_bridge_qos_args qos_args;
  if (copy_from_user(&qos_args, arg, sizeof(qos_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  long ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &qos_args.topic_name);
  if (ret) return ret;

  return agnocast_ioctl_set_bridge_qos(topic_name_buf, ipc_ns, current->tgid, &qos_args);
}

static long set_bridge_writer_matched_cmd(struct ioctl_set_bridge_writer_matched_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_set_bridge_writer_matched_args matched_args;
  if (copy_from_user(&matched_args, arg, sizeof(matched_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  long ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &matched_args.topic_name);
  if (ret) return ret;

  return agnocast_ioctl_set_bridge_writer_matched(
    topic_name_buf, ipc_ns, current->tgid, &matched_args);
}

static long get_topic_endpoints_cmd(union ioctl_topic_endpoints_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_topic_endpoints_args endpoints_args;
  if (copy_from_user(&endpoints_args, arg, sizeof(endpoints_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &endpoints_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_get_topic_endpoints(topic_name_buf, ipc_ns, &endpoints_args);
  if (ret == 0) {
    if (copy_to_user(arg, &endpoints_args, sizeof(endpoints_args))) return -EFAULT;
  }
  return ret;
}

static long get_topic_publisher_info_cmd(union ioctl_topic_info_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  union ioctl_topic_info_args topic_info_pub_args;
  if (copy_from_user(&topic_info_pub_args, arg, sizeof(topic_info_pub_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret =
    copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &topic_info_pub_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_get_topic_publisher_info(topic_name_buf, ipc_ns, &topic_info_pub_args);
  if (ret == 0) {
    if (copy_to_user(arg, &topic_info_pub_args, sizeof(topic_info_pub_args))) return -EFAULT;
  }
  return ret;
}

static long get_subscriber_qos_cmd(struct ioctl_get_subscriber_qos_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_get_subscriber_qos_args get_sub_qos_args;
  if (copy_from_user(&get_sub_qos_args, arg, sizeof(get_sub_qos_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &get_sub_qos_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_get_subscriber_qos(
    topic_name_buf, ipc_ns, get_sub_qos_args.subscriber_id, &get_sub_qos_args);
  if (ret == 0) {
    if (copy_to_user(arg, &get_sub_qos_args, sizeof(get_sub_qos_args))) return -EFAULT;
  }
  return ret;
}

static long get_publisher_qos_cmd(struct ioctl_get_publisher_qos_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_get_publisher_qos_args get_pub_qos_args;
  if (copy_from_user(&get_pub_qos_args, arg, sizeof(get_pub_qos_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &get_pub_qos_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_get_publisher_qos(
    topic_name_buf, ipc_ns, get_pub_qos_args.publisher_id, &get_pub_qos_args);
  if (ret == 0) {
    if (copy_to_user(arg, &get_pub_qos_args, sizeof(get_pub_qos_args))) return -EFAULT;
  }
  return ret;
}

static long remove_subscriber_cmd(struct ioctl_remove_subscriber_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_remove_subscriber_args remove_subscriber_args;
  if (copy_from_user(&remove_subscriber_args, arg, sizeof(remove_subscriber_args))) {
    return -EFAULT;
  }

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret =
    copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &remove_subscriber_args.topic_name);
  if (ret) return ret;

  ret =
    agnocast_ioctl_remove_subscriber(topic_name_buf, ipc_ns, remove_subscriber_args.subscriber_id);
  return ret;
}

static long remove_publisher_cmd(struct ioctl_remove_publisher_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_remove_publisher_args remove_publisher_args;
  if (copy_from_user(&remove_publisher_args, arg, sizeof(remove_publisher_args))) {
    return -EFAULT;
  }

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret =
    copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &remove_publisher_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_remove_publisher(topic_name_buf, ipc_ns, remove_publisher_args.publisher_id);
  return ret;
}

static long add_bridge_cmd(struct ioctl_add_bridge_args __user * arg)
{
  int ret = 0;
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_add_bridge_args bridge_args;
  if (copy_from_user(&bridge_args, arg, sizeof(bridge_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &bridge_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_add_bridge(topic_name_buf, pid, bridge_args.is_r2a, ipc_ns, &bridge_args);
  if (ret == 0 || ret == -EEXIST) {
    if (copy_to_user((struct ioctl_add_bridge_args __user *)arg, &bridge_args, sizeof(bridge_args)))
      return -EFAULT;
  }
  return ret;
}

static long add_domain_bridge_cmd(struct ioctl_add_domain_bridge_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_add_domain_bridge_args domain_bridge_args;
  if (copy_from_user(&domain_bridge_args, arg, sizeof(domain_bridge_args))) return -EFAULT;

  char from_name_buf[TOPIC_NAME_BUFFER_SIZE];
  char to_name_buf[TOPIC_NAME_BUFFER_SIZE];
  int ret =
    copy_name_from_user(from_name_buf, sizeof(from_name_buf), &domain_bridge_args.topic_name_from);
  if (ret) return ret;
  ret = copy_name_from_user(to_name_buf, sizeof(to_name_buf), &domain_bridge_args.topic_name_to);
  if (ret) return ret;

  return agnocast_ioctl_add_domain_bridge(
    from_name_buf, to_name_buf, domain_bridge_args.from_domain, domain_bridge_args.to_domain,
    ipc_ns);
}

static long add_domain_bridge_prefix_cmd(struct ioctl_add_domain_bridge_prefix_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_add_domain_bridge_prefix_args prefix_args;
  if (copy_from_user(&prefix_args, arg, sizeof(prefix_args))) return -EFAULT;

  char prefix_buf[TOPIC_NAME_BUFFER_SIZE];
  int ret = copy_name_from_user(prefix_buf, sizeof(prefix_buf), &prefix_args.topic_name_prefix);
  if (ret) return ret;

  return agnocast_ioctl_add_domain_bridge_prefix(
    prefix_buf, prefix_args.from_domain, prefix_args.to_domain, ipc_ns);
}

static long remove_bridge_cmd(struct ioctl_remove_bridge_args __user * arg)
{
  int ret = 0;
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_remove_bridge_args remove_bridge_args;
  if (copy_from_user(&remove_bridge_args, arg, sizeof(remove_bridge_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &remove_bridge_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_remove_bridge(topic_name_buf, pid, remove_bridge_args.is_r2a, ipc_ns);
  return ret;
}

static long check_and_request_bridge_shutdown_cmd(
  struct ioctl_check_and_request_bridge_shutdown_args __user * arg)
{
  int ret = 0;
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_check_and_request_bridge_shutdown_args shutdown_args;
  memset(&shutdown_args, 0, sizeof(shutdown_args));
  ret = agnocast_ioctl_check_and_request_bridge_shutdown(pid, ipc_ns, &shutdown_args);
  if (copy_to_user(
        (struct ioctl_check_and_request_bridge_shutdown_args __user *)arg, &shutdown_args,
        sizeof(shutdown_args)))
    return -EFAULT;
  return ret;
}

static long set_ros2_subscriber_num_cmd(struct ioctl_set_ros2_subscriber_num_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_set_ros2_subscriber_num_args set_ros2_sub_args;
  if (copy_from_user(&set_ros2_sub_args, arg, sizeof(set_ros2_sub_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &set_ros2_sub_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_set_ros2_subscriber_num(
    topic_name_buf, ipc_ns, set_ros2_sub_args.ros2_subscriber_num);
  return ret;
}

static long set_ros2_publisher_num_cmd(struct ioctl_set_ros2_publisher_num_args __user * arg)
{
  int ret = 0;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_set_ros2_publisher_num_args set_ros2_pub_args;
  if (copy_from_user(&set_ros2_pub_args, arg, sizeof(set_ros2_pub_args))) return -EFAULT;

  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  ret = copy_name_from_user(topic_name_buf, sizeof(topic_name_buf), &set_ros2_pub_args.topic_name);
  if (ret) return ret;

  ret = agnocast_ioctl_set_ros2_publisher_num(
    topic_name_buf, ipc_ns, set_ros2_pub_args.ros2_publisher_num);
  return ret;
}

static long notify_bridge_shutdown_cmd(void)
{
  int ret = 0;
  const pid_t pid = current->tgid;

  ret = agnocast_ioctl_notify_bridge_shutdown(pid);
  return ret;
}

static long discovery_agent_should_exit_cmd(
  struct ioctl_discovery_agent_should_exit_args __user * arg)
{
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_discovery_agent_should_exit_args args;
  if (copy_from_user(&args, arg, sizeof(args))) return -EFAULT;

  int ret = agnocast_ioctl_discovery_agent_should_exit(
    pid, ipc_ns, args.domain_id, args.commit, &args.ret_should_exit);
  if (copy_to_user(arg, &args, sizeof(args))) return -EFAULT;
  return ret;
}

static long add_discovery_agent_cmd(struct ioctl_add_discovery_agent_args __user * arg)
{
  const pid_t pid = current->tgid;
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_add_discovery_agent_args args;
  if (copy_from_user(&args, arg, sizeof(args))) return -EFAULT;

  int ret = agnocast_ioctl_add_discovery_agent(pid, ipc_ns, args.domain_id, &args);
  if (copy_to_user(arg, &args, sizeof(args))) return -EFAULT;
  return ret;
}

static long discovery_agent_exists_cmd(struct ioctl_discovery_agent_exists_args __user * arg)
{
  const struct ipc_namespace * ipc_ns = current->nsproxy->ipc_ns;

  struct ioctl_discovery_agent_exists_args args;
  if (copy_from_user(&args, arg, sizeof(args))) return -EFAULT;

  int ret = agnocast_ioctl_discovery_agent_exists(ipc_ns, args.domain_id, &args.ret_exists);
  if (copy_to_user(arg, &args, sizeof(args))) return -EFAULT;
  return ret;
}

long agnocast_ioctl(struct file * file, unsigned int cmd, unsigned long arg)
{
  switch (cmd) {
    case AGNOCAST_GET_VERSION_CMD:
      return get_version_cmd((struct ioctl_get_version_args __user *)arg);
    case AGNOCAST_ADD_PROCESS_CMD:
      return add_process_cmd((union ioctl_add_process_args __user *)arg);
    case AGNOCAST_ADD_SUBSCRIBER_CMD:
      return add_subscriber_cmd((union ioctl_add_subscriber_args __user *)arg);
    case AGNOCAST_ADD_PUBLISHER_CMD:
      return add_publisher_cmd((union ioctl_add_publisher_args __user *)arg);
    case AGNOCAST_RELEASE_SUB_REF_CMD:
      return release_sub_ref_cmd((struct ioctl_update_entry_args __user *)arg);
    case AGNOCAST_RECEIVE_MSG_CMD:
      return receive_msg_cmd((union ioctl_receive_msg_args __user *)arg);
    case AGNOCAST_PUBLISH_MSG_CMD:
      return publish_msg_cmd((union ioctl_publish_msg_args __user *)arg);
    case AGNOCAST_TAKE_MSG_CMD:
      return take_msg_cmd((union ioctl_take_msg_args __user *)arg);
    case AGNOCAST_GET_SUBSCRIBER_NUM_CMD:
      return get_subscriber_num_cmd((union ioctl_get_subscriber_num_args __user *)arg);
    case AGNOCAST_GET_PUBLISHER_NUM_CMD:
      return get_publisher_num_cmd((union ioctl_get_publisher_num_args __user *)arg);
    case AGNOCAST_GET_EXIT_PROCESS_CMD:
      return get_exit_process_cmd((struct ioctl_get_exit_process_args __user *)arg);
    case AGNOCAST_GET_TOPIC_LIST_CMD:
      return get_topic_list_cmd((union ioctl_topic_list_args __user *)arg);
    case AGNOCAST_GET_NODE_NAMES_CMD:
      return get_node_names_cmd((union ioctl_get_node_names_args __user *)arg);
    case AGNOCAST_GET_NODE_SUBSCRIBER_TOPICS_CMD:
      return get_node_subscriber_topics_cmd((union ioctl_node_info_args __user *)arg);
    case AGNOCAST_GET_NODE_PUBLISHER_TOPICS_CMD:
      return get_node_publisher_topics_cmd((union ioctl_node_info_args __user *)arg);
    case AGNOCAST_GET_TOPIC_SUBSCRIBER_INFO_CMD:
      return get_topic_subscriber_info_cmd((union ioctl_topic_info_args __user *)arg);
    case AGNOCAST_GET_TOPIC_PUBLISHER_INFO_CMD:
      return get_topic_publisher_info_cmd((union ioctl_topic_info_args __user *)arg);
    case AGNOCAST_GET_TOPIC_ENDPOINTS_CMD:
      return get_topic_endpoints_cmd((union ioctl_topic_endpoints_args __user *)arg);
    case AGNOCAST_SET_BRIDGE_ROUTE_CMD:
      return set_bridge_route_cmd((struct ioctl_set_bridge_route_args __user *)arg);
    case AGNOCAST_SET_BRIDGE_QOS_CMD:
      return set_bridge_qos_cmd((struct ioctl_set_bridge_qos_args __user *)arg);
    case AGNOCAST_SET_BRIDGE_WRITER_MATCHED_CMD:
      return set_bridge_writer_matched_cmd(
        (struct ioctl_set_bridge_writer_matched_args __user *)arg);
    case AGNOCAST_GET_SUBSCRIBER_QOS_CMD:
      return get_subscriber_qos_cmd((struct ioctl_get_subscriber_qos_args __user *)arg);
    case AGNOCAST_GET_PUBLISHER_QOS_CMD:
      return get_publisher_qos_cmd((struct ioctl_get_publisher_qos_args __user *)arg);
    case AGNOCAST_REMOVE_SUBSCRIBER_CMD:
      return remove_subscriber_cmd((struct ioctl_remove_subscriber_args __user *)arg);
    case AGNOCAST_REMOVE_PUBLISHER_CMD:
      return remove_publisher_cmd((struct ioctl_remove_publisher_args __user *)arg);
    case AGNOCAST_ADD_BRIDGE_CMD:
      return add_bridge_cmd((struct ioctl_add_bridge_args __user *)arg);
    case AGNOCAST_REMOVE_BRIDGE_CMD:
      return remove_bridge_cmd((struct ioctl_remove_bridge_args __user *)arg);
    case AGNOCAST_ADD_DOMAIN_BRIDGE_CMD:
      return add_domain_bridge_cmd((struct ioctl_add_domain_bridge_args __user *)arg);
    case AGNOCAST_CHECK_AND_REQUEST_BRIDGE_SHUTDOWN_CMD:
      return check_and_request_bridge_shutdown_cmd(
        (struct ioctl_check_and_request_bridge_shutdown_args __user *)arg);
    case AGNOCAST_SET_ROS2_SUBSCRIBER_NUM_CMD:
      return set_ros2_subscriber_num_cmd((struct ioctl_set_ros2_subscriber_num_args __user *)arg);
    case AGNOCAST_SET_ROS2_PUBLISHER_NUM_CMD:
      return set_ros2_publisher_num_cmd((struct ioctl_set_ros2_publisher_num_args __user *)arg);
    case AGNOCAST_NOTIFY_BRIDGE_SHUTDOWN_CMD:
      return notify_bridge_shutdown_cmd();
    case AGNOCAST_DISCOVERY_AGENT_SHOULD_EXIT_CMD:
      return discovery_agent_should_exit_cmd(
        (struct ioctl_discovery_agent_should_exit_args __user *)arg);
    case AGNOCAST_ADD_DISCOVERY_AGENT_CMD:
      return add_discovery_agent_cmd((struct ioctl_add_discovery_agent_args __user *)arg);
    case AGNOCAST_DISCOVERY_AGENT_EXISTS_CMD:
      return discovery_agent_exists_cmd((struct ioctl_discovery_agent_exists_args __user *)arg);
    case AGNOCAST_ADD_DOMAIN_BRIDGE_PREFIX_CMD:
      return add_domain_bridge_prefix_cmd((struct ioctl_add_domain_bridge_prefix_args __user *)arg);
    default:
      return -EINVAL;
  }
}

// =========================================
// helper functions for KUnit test

#ifdef KUNIT_BUILD

// Add subscriber reference to message entry (set boolean flag to true).
// Called when subscriber first receives/takes the message.
int agnocast_increment_message_entry_rc(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const topic_local_id_t pubsub_id,
  const int64_t entry_id)
{
  int ret = 0;

  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (!wrapper) {
    dev_warn(
      agnocast_device, "Topic (topic_name=%s) not found. (increment_message_entry_rc)\n",
      topic_name);
    ret = -EINVAL;
    goto unlock_only_ns;
  }

  down_read(&wrapper->topic->rwsem);

  struct entry_node * en = find_message_entry(wrapper, entry_id);
  if (!en) {
    dev_warn(
      agnocast_device,
      "Message entry (topic_name=%s entry_id=%lld) not found. "
      "(increment_message_entry_rc)\n",
      topic_name, entry_id);
    ret = -EINVAL;
    goto unlock_all;
  }

  // Adding reference is allowed only for subscribers
  if (!find_subscriber_info(wrapper, pubsub_id)) {
    dev_warn(
      agnocast_device,
      "Subscriber (id=%d) not found in the topic (topic_name=%s). (increment_message_entry_rc)\n",
      pubsub_id, wrapper->key);
    ret = -EINVAL;
    goto unlock_all;
  }

  ret = add_subscriber_reference(en, pubsub_id, false);
  if (ret < 0) {
    goto unlock_all;
  }

unlock_all:
  up_read(&wrapper->topic->rwsem);
unlock_only_ns:
  agnocast_ns_read_unlock(ns);
  return ret;
}

// The KUnit helpers below take the namespace lock (read) like any other reader: the exit worker
// can run concurrently with a test, and the lockdep assertions expect the lock.

int agnocast_get_topic_entries_num(const char * topic_name, const struct ipc_namespace * ipc_ns)
{
  int count = 0;
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  if (wrapper) {
    struct rb_node * node;
    for (node = rb_first(&wrapper->topic->entries); node; node = rb_next(node)) {
      count++;
    }
  }
  agnocast_ns_read_unlock(ns);
  return count;
}

bool agnocast_is_in_topic_entries(
  const char * topic_name, const struct ipc_namespace * ipc_ns, int64_t entry_id)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  const bool found = wrapper && find_message_entry(wrapper, entry_id);
  agnocast_ns_read_unlock(ns);
  return found;
}

// Returns 1 if subscriber is holding a reference to the entry, 0 otherwise.
// Returns -1 if topic or entry not found.
int agnocast_get_entry_rc(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const int64_t entry_id,
  const topic_local_id_t pubsub_id)
{
  if (pubsub_id < 0 || pubsub_id >= MAX_TOPIC_LOCAL_ID) {
    return -1;
  }

  int rc = -1;
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  const struct entry_node * en = wrapper ? find_message_entry(wrapper, entry_id) : NULL;
  if (en) {
    rc = test_bit(pubsub_id, en->referencing_subscribers) ? 1 : 0;
  }
  agnocast_ns_read_unlock(ns);
  return rc;
}

int64_t agnocast_get_latest_received_entry_id(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  const topic_local_id_t subscriber_id)
{
  int64_t entry_id = -1;
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  const struct subscriber_info * sub_info =
    wrapper ? find_subscriber_info(wrapper, subscriber_id) : NULL;
  if (sub_info) {
    entry_id = sub_info->latest_received_entry_id;
  }
  agnocast_ns_read_unlock(ns);
  return entry_id;
}

bool agnocast_is_in_subscriber_htable(
  const char * topic_name, const struct ipc_namespace * ipc_ns,
  const topic_local_id_t subscriber_id)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  const bool found = wrapper && find_subscriber_info(wrapper, subscriber_id);
  agnocast_ns_read_unlock(ns);
  return found;
}

bool agnocast_is_in_publisher_htable(
  const char * topic_name, const struct ipc_namespace * ipc_ns, const topic_local_id_t publisher_id)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const struct topic_wrapper * wrapper = ns ? find_topic_for_current(ns, topic_name) : NULL;
  const bool found = wrapper && find_publisher_info(wrapper, publisher_id);
  agnocast_ns_read_unlock(ns);
  return found;
}

int agnocast_get_topic_num(const struct ipc_namespace * ipc_ns)
{
  int count = 0;
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  if (ns) {
    struct topic_wrapper * wrapper;
    int bkt_wrapper;
    hash_for_each(ns->topic_hashtable, bkt_wrapper, wrapper, node)
    {
      count++;
    }
  }
  agnocast_ns_read_unlock(ns);
  return count;
}

bool agnocast_is_in_topic_htable(const char * topic_name, const struct ipc_namespace * ipc_ns)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const bool found = ns && find_topic_for_current(ns, topic_name);
  agnocast_ns_read_unlock(ns);
  return found;
}

bool agnocast_is_in_bridge_htable(const char * topic_name, const struct ipc_namespace * ipc_ns)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const bool found = ns && find_bridge_info(ns, topic_name);
  agnocast_ns_read_unlock(ns);
  return found;
}

pid_t agnocast_get_bridge_owner_pid(const char * topic_name, const struct ipc_namespace * ipc_ns)
{
  pid_t pid = -1;
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const struct bridge_info * br_info = ns ? find_bridge_info(ns, topic_name) : NULL;
  if (br_info) {
    pid = br_info->pid;
  }
  agnocast_ns_read_unlock(ns);
  return pid;
}

bool agnocast_get_domain_rule(
  const char * topic_name, const struct ipc_namespace * ipc_ns, uint32_t domain,
  uint32_t * domain_a, uint32_t * domain_b, bool * a_to_b, bool * b_to_a)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  if (!ns) return false;
  const struct domain_bridge_rule * rule = find_domain_rule(ns, topic_name, domain);
  bool found = rule != NULL;
  if (found) {
    *domain_a = rule->domain_a;
    *domain_b = rule->domain_b;
    *a_to_b = rule->a_to_b;
    *b_to_a = rule->b_to_a;
  }
  agnocast_ns_read_unlock(ns);
  return found;
}

int agnocast_topic_wrapper_refcnt(
  const char * topic_name, const struct ipc_namespace * ipc_ns, uint32_t domain_id)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  if (!ns) return 0;
  const struct topic_wrapper * wrapper = find_topic(ns, topic_name, domain_id);
  int refcnt = wrapper ? (int)wrapper->topic->wrapper_refcnt : 0;
  agnocast_ns_read_unlock(ns);
  return refcnt;
}

#endif
