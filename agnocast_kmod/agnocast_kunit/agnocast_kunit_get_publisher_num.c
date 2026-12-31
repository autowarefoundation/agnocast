// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_kunit_get_publisher_num.h"

#include "../agnocast.h"
#include "agnocast_kunit_helpers.h"

#include <linux/delay.h>

#define KUNIT_PUB_SHM_BUF_SIZE 4

static const char * node_name = "/kunit_test_node";
static const uint32_t qos_depth = 10;
static const bool qos_is_transient_local;
static const bool qos_is_reliable = true;
static pid_t subscriber_pid = 1000;
static pid_t publisher_pid = 2000;
static const bool is_take_sub;
static const bool ignore_local_publications;
static const bool is_bridge;

static void setup_one_subscriber(struct kunit * test, char * topic_name)
{
  subscriber_pid++;
  agnocast_kunit_setup_one_subscriber(
    test, topic_name, node_name, subscriber_pid, qos_depth, qos_is_transient_local, qos_is_reliable,
    is_take_sub, ignore_local_publications, is_bridge, -1, 0);
}

static void setup_one_publisher(struct kunit * test, char * topic_name)
{
  publisher_pid++;
  agnocast_kunit_setup_one_publisher(
    test, topic_name, node_name, publisher_pid, qos_depth, qos_is_transient_local, is_bridge, 0);
}

static void setup_one_publisher_with_bridge(struct kunit * test, char * topic_name)
{
  publisher_pid++;
  agnocast_kunit_setup_one_publisher(
    test, topic_name, node_name, publisher_pid, qos_depth, qos_is_transient_local, true, 0);
}

void test_case_get_publisher_num_normal(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  setup_one_publisher(test, topic_name);

  union ioctl_get_publisher_num_args publisher_num_args;
  int ret =
    agnocast_ioctl_get_publisher_num(topic_name, current->nsproxy->ipc_ns, &publisher_num_args);

  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, 1);
}

void test_case_get_publisher_num_many(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  for (int i = 0; i < MAX_PUBLISHER_NUM; i++) {
    setup_one_publisher(test, topic_name);
  }

  union ioctl_get_publisher_num_args publisher_num_args;
  int ret =
    agnocast_ioctl_get_publisher_num(topic_name, current->nsproxy->ipc_ns, &publisher_num_args);

  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, MAX_PUBLISHER_NUM);
}

void test_case_get_publisher_num_different_topic(struct kunit * test)
{
  char * topic_name1 = "/kunit_test_topic1";
  char * topic_name2 = "/kunit_test_topic2";
  setup_one_publisher(test, topic_name1);
  setup_one_publisher(test, topic_name2);

  union ioctl_get_publisher_num_args publisher_num_args1;
  union ioctl_get_publisher_num_args publisher_num_args2;
  int ret1 =
    agnocast_ioctl_get_publisher_num(topic_name1, current->nsproxy->ipc_ns, &publisher_num_args1);
  int ret2 =
    agnocast_ioctl_get_publisher_num(topic_name2, current->nsproxy->ipc_ns, &publisher_num_args2);

  KUNIT_EXPECT_EQ(test, ret1, 0);
  KUNIT_EXPECT_EQ(test, ret2, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args1.ret_publisher_num, 1);
  KUNIT_EXPECT_EQ(test, publisher_num_args2.ret_publisher_num, 1);
}

void test_case_get_publisher_num_with_exit(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  setup_one_publisher(test, topic_name);

  union ioctl_get_publisher_num_args publisher_num_args;
  agnocast_process_exit_cleanup(publisher_pid);
  int ret =
    agnocast_ioctl_get_publisher_num(topic_name, current->nsproxy->ipc_ns, &publisher_num_args);

  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, 0);
}

void test_case_get_publisher_num_no_publisher(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  setup_one_subscriber(test, topic_name);

  union ioctl_get_publisher_num_args publisher_num_args;
  int ret =
    agnocast_ioctl_get_publisher_num(topic_name, current->nsproxy->ipc_ns, &publisher_num_args);

  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, 0);
}

void test_case_get_publisher_num_bridge_not_counted(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  setup_one_publisher(test, topic_name);
  setup_one_publisher_with_bridge(test, topic_name);

  union ioctl_get_publisher_num_args publisher_num_args;
  int ret =
    agnocast_ioctl_get_publisher_num(topic_name, current->nsproxy->ipc_ns, &publisher_num_args);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, 1);
}

void test_case_get_publisher_num_ros2_publisher_num(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  setup_one_publisher(test, topic_name);

  int ret1 = agnocast_ioctl_set_ros2_publisher_num(topic_name, current->nsproxy->ipc_ns, 3);
  KUNIT_EXPECT_EQ(test, ret1, 0);

  union ioctl_get_publisher_num_args publisher_num_args;
  int ret2 =
    agnocast_ioctl_get_publisher_num(topic_name, current->nsproxy->ipc_ns, &publisher_num_args);
  KUNIT_EXPECT_EQ(test, ret2, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, 1);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_ros2_publisher_num, 3);
}

void test_case_get_publisher_num_unknown_topic(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  setup_one_publisher(test, topic_name);

  union ioctl_get_publisher_num_args publisher_num_args;
  int ret = agnocast_ioctl_get_publisher_num(
    "/kunit_unknown_topic", current->nsproxy->ipc_ns, &publisher_num_args);

  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, 0);
}

// A publisher whose message a subscriber still references, kept in the kmod for it: the subscriber
// takes a message and holds it.
static topic_local_id_t setup_publisher_kept_for_a_reference(
  struct kunit * test, const char * topic_name, const pid_t pid)
{
  const uint64_t addr = agnocast_kunit_setup_process(test, pid, 0);
  const topic_local_id_t pub = agnocast_kunit_setup_publisher(
    test, topic_name, node_name, pid, qos_depth, qos_is_transient_local, is_bridge);
  subscriber_pid++;
  const topic_local_id_t sub = agnocast_kunit_setup_one_subscriber(
    test, topic_name, node_name, subscriber_pid, qos_depth, qos_is_transient_local, qos_is_reliable,
    is_take_sub, ignore_local_publications, is_bridge, -1, 0);

  union ioctl_publish_msg_args publish_ret;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_publish_msg(topic_name, current->nsproxy->ipc_ns, pub, addr, &publish_ret),
    0);
  struct publisher_shm_info pub_shm_infos[KUNIT_PUB_SHM_BUF_SIZE] = {0};
  union ioctl_receive_msg_args receive_ret = {0};
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_receive_msg(
      topic_name, current->nsproxy->ipc_ns, sub, pub_shm_infos, KUNIT_PUB_SHM_BUF_SIZE,
      &receive_ret),
    0);
  KUNIT_ASSERT_EQ(test, receive_ret.ret_entry_num, 1);
  return pub;
}

// A publisher its owner removed is not counted, though kept for a subscriber's reference.
void test_case_get_publisher_num_removed_publisher_kept_for_a_reference(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  publisher_pid++;
  const topic_local_id_t pub =
    setup_publisher_kept_for_a_reference(test, topic_name, publisher_pid);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_remove_publisher(topic_name, current->nsproxy->ipc_ns, pub), 0);

  union ioctl_get_publisher_num_args publisher_num_args;
  int ret =
    agnocast_ioctl_get_publisher_num(topic_name, current->nsproxy->ipc_ns, &publisher_num_args);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, 0);
}

// A publisher whose process exited is not counted, though kept for a subscriber's reference.
void test_case_get_publisher_num_exited_publisher_kept_for_a_reference(struct kunit * test)
{
  char * topic_name = "/kunit_test_topic";
  publisher_pid++;
  const pid_t owner = publisher_pid;
  setup_publisher_kept_for_a_reference(test, topic_name, owner);
  agnocast_enqueue_exit_pid(owner);
  msleep(20);  // for exit_worker_thread to handle the exit
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(owner));

  union ioctl_get_publisher_num_args publisher_num_args;
  int ret =
    agnocast_ioctl_get_publisher_num(topic_name, current->nsproxy->ipc_ns, &publisher_num_args);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, publisher_num_args.ret_publisher_num, 0);
}
