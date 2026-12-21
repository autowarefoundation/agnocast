// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_kunit_get_node_publisher_topics.h"

#include "../agnocast.h"
#include "agnocast_kunit_helpers.h"

#include <kunit/test.h>
#include <linux/delay.h>

#define KUNIT_PUB_SHM_BUF_SIZE 4

static const char * TOPIC_NAME = "/kunit_test_topic";
static const char * NODE_NAME = "/kunit_test_node";
static const char * NODE_NAME_WITH_SUFFIX = "/kunit_test_node_extra";
static const char * SUB_NODE_NAME = "/kunit_test_sub_node";
static const pid_t PID = 1000;
static const pid_t SUB_PID = 1002;
static const uint32_t QOS_DEPTH = 1;
static const bool IS_BRIDGE = false;

void test_case_get_node_pub_topics_exact_match(struct kunit * test)
{
  char buf[1][TOPIC_NAME_BUFFER_SIZE];
  uint32_t topic_num = UINT_MAX;
  int ret;

  agnocast_kunit_setup_process(test, PID, 0);
  agnocast_kunit_setup_publisher(test, TOPIC_NAME, NODE_NAME, PID, QOS_DEPTH, false, IS_BRIDGE);

  ret = agnocast_ioctl_get_node_publisher_topics(
    current->nsproxy->ipc_ns, NODE_NAME, (char *)buf, ARRAY_SIZE(buf), &topic_num);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, topic_num, 1);
  KUNIT_EXPECT_STREQ(test, buf[0], TOPIC_NAME);
}

void test_case_get_node_pub_topics_prefix_no_match(struct kunit * test)
{
  char buf[1][TOPIC_NAME_BUFFER_SIZE];
  uint32_t topic_num = UINT_MAX;
  int ret;

  agnocast_kunit_setup_process(test, PID, 0);
  agnocast_kunit_setup_publisher(
    test, TOPIC_NAME, NODE_NAME_WITH_SUFFIX, PID, QOS_DEPTH, false, IS_BRIDGE);

  ret = agnocast_ioctl_get_node_publisher_topics(
    current->nsproxy->ipc_ns, NODE_NAME, (char *)buf, ARRAY_SIZE(buf), &topic_num);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ_MSG(
    test, topic_num, (uint32_t)0, "Prefix of node name should not match (strcmp, not strncmp)");
}

void test_case_get_node_pub_topics_buffer_size_exceeded(struct kunit * test)
{
  char buf[1][TOPIC_NAME_BUFFER_SIZE];
  uint32_t topic_num = UINT_MAX;
  int ret;

  agnocast_kunit_setup_process(test, PID, 0);
  agnocast_kunit_setup_publisher(test, TOPIC_NAME, NODE_NAME, PID, QOS_DEPTH, false, IS_BRIDGE);

  ret = agnocast_ioctl_get_node_publisher_topics(
    current->nsproxy->ipc_ns, NODE_NAME, (char *)buf, 0, &topic_num);
  KUNIT_EXPECT_EQ(test, ret, -ENOBUFS);
  KUNIT_EXPECT_EQ(test, topic_num, UINT_MAX);
}

// A publisher of NODE_NAME whose message a subscriber of another node still references, kept in the
// kmod for it: the subscriber receives the message and holds it.
static topic_local_id_t setup_publisher_kept_for_a_reference(struct kunit * test)
{
  const uint64_t addr = agnocast_kunit_setup_process(test, PID, 0);
  const topic_local_id_t pub =
    agnocast_kunit_setup_publisher(test, TOPIC_NAME, NODE_NAME, PID, QOS_DEPTH, false, IS_BRIDGE);
  agnocast_kunit_setup_process(test, SUB_PID, 0);
  const topic_local_id_t sub = agnocast_kunit_setup_subscriber(
    test, TOPIC_NAME, SUB_NODE_NAME, SUB_PID, QOS_DEPTH, false, true, false, false, IS_BRIDGE, -1);

  union ioctl_publish_msg_args publish_ret;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_publish_msg(TOPIC_NAME, current->nsproxy->ipc_ns, pub, addr, &publish_ret),
    0);
  struct publisher_shm_info pub_shm_infos[KUNIT_PUB_SHM_BUF_SIZE] = {0};
  union ioctl_receive_msg_args receive_ret = {0};
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_receive_msg(
      TOPIC_NAME, current->nsproxy->ipc_ns, sub, pub_shm_infos, KUNIT_PUB_SHM_BUF_SIZE,
      &receive_ret),
    0);
  KUNIT_ASSERT_EQ(test, receive_ret.ret_entry_num, 1);
  return pub;
}

// A publisher its owner removed is not listed for its node, though kept for a subscriber's
// reference.
void test_case_get_node_pub_topics_removed_publisher_kept_for_a_reference(struct kunit * test)
{
  char buf[1][TOPIC_NAME_BUFFER_SIZE];
  uint32_t topic_num = UINT_MAX;

  const topic_local_id_t pub = setup_publisher_kept_for_a_reference(test);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_remove_publisher(TOPIC_NAME, current->nsproxy->ipc_ns, pub), 0);

  const int ret = agnocast_ioctl_get_node_publisher_topics(
    current->nsproxy->ipc_ns, NODE_NAME, (char *)buf, ARRAY_SIZE(buf), &topic_num);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, topic_num, (uint32_t)0);
}

// A publisher whose process exited is not listed for its node, though kept for a subscriber's
// reference.
void test_case_get_node_pub_topics_exited_publisher_kept_for_a_reference(struct kunit * test)
{
  char buf[1][TOPIC_NAME_BUFFER_SIZE];
  uint32_t topic_num = UINT_MAX;

  const topic_local_id_t pub = setup_publisher_kept_for_a_reference(test);
  agnocast_enqueue_exit_pid(PID);
  msleep(20);  // for exit_worker_thread to handle the exit
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(PID));
  KUNIT_ASSERT_TRUE(
    test, agnocast_is_in_publisher_htable(TOPIC_NAME, current->nsproxy->ipc_ns, pub));

  const int ret = agnocast_ioctl_get_node_publisher_topics(
    current->nsproxy->ipc_ns, NODE_NAME, (char *)buf, ARRAY_SIZE(buf), &topic_num);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, topic_num, (uint32_t)0);
}
