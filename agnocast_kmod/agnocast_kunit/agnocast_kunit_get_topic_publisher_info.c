// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_kunit_get_topic_publisher_info.h"

#include "../agnocast.h"
#include "agnocast_kunit_helpers.h"

#include <kunit/test.h>

#define KUNIT_PUB_SHM_BUF_SIZE 4

static const char * TOPIC_NAME = "/kunit_test_topic";
static const char * NODE_NAME = "/kunit_test_node";
static const pid_t PID = 1000;
static const uint32_t QOS_DEPTH = 1;
static const bool IS_BRIDGE = false;

// Normal case: one publisher exists, should return count == 1
void test_case_get_topic_pub_info_one_publisher(struct kunit * test)
{
  union ioctl_topic_info_args topic_info_args = {0};
  int ret;

  agnocast_kunit_setup_process(test, PID, 0);
  agnocast_kunit_setup_publisher(test, TOPIC_NAME, NODE_NAME, PID, QOS_DEPTH, false, IS_BRIDGE);

  // copy_to_user inside agnocast_ioctl_get_topic_publisher_info returns -EFAULT in KUnit
  // (kernel thread) context, but reaching it confirms the publisher was counted.
  topic_info_args.topic_info_ret_buffer_size = MAX_PUBLISHER_NUM;
  ret =
    agnocast_ioctl_get_topic_publisher_info(TOPIC_NAME, current->nsproxy->ipc_ns, &topic_info_args);
  KUNIT_EXPECT_TRUE(
    test, ret == -EFAULT || (ret == 0 && topic_info_args.ret_topic_info_ret_num == 1));
}

// No publishers on the topic (topic exists via subscriber, but no publisher)
void test_case_get_topic_pub_info_no_publishers(struct kunit * test)
{
  union ioctl_topic_info_args topic_info_args = {0};
  int ret;

  agnocast_kunit_setup_process(test, PID, 0);
  agnocast_kunit_setup_subscriber(
    test, TOPIC_NAME, NODE_NAME, PID, QOS_DEPTH, false, false, false, false, IS_BRIDGE, -1);

  topic_info_args.topic_info_ret_buffer_size = MAX_PUBLISHER_NUM;
  ret =
    agnocast_ioctl_get_topic_publisher_info(TOPIC_NAME, current->nsproxy->ipc_ns, &topic_info_args);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, topic_info_args.ret_topic_info_ret_num, (uint32_t)0);
}

// Topic does not exist
void test_case_get_topic_pub_info_topic_not_found(struct kunit * test)
{
  union ioctl_topic_info_args topic_info_args = {0};

  topic_info_args.topic_info_ret_buffer_size = MAX_PUBLISHER_NUM;
  int ret = agnocast_ioctl_get_topic_publisher_info(
    "/nonexistent_topic", current->nsproxy->ipc_ns, &topic_info_args);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, topic_info_args.ret_topic_info_ret_num, (uint32_t)0);
}

// The query selects the wrapper by domain: a publisher registered in domain 1 is
// visible only when domain_id == 1, regardless of the caller's own domain.
void test_case_get_topic_pub_info_selects_by_domain(struct kunit * test)
{
  const pid_t pid_d1 = 1001;
  int ret;

  agnocast_kunit_setup_process(test, pid_d1, 1);
  agnocast_kunit_setup_publisher(test, TOPIC_NAME, NODE_NAME, pid_d1, QOS_DEPTH, false, IS_BRIDGE);

  // domain 1: the topic exists -> the publisher is counted (copy_to_user
  // fails with -EFAULT in KUnit context, but reaching it confirms the count).
  union ioctl_topic_info_args args_d1 = {0};
  args_d1.domain_id = 1;
  args_d1.topic_info_ret_buffer_size = MAX_PUBLISHER_NUM;
  ret = agnocast_ioctl_get_topic_publisher_info(TOPIC_NAME, current->nsproxy->ipc_ns, &args_d1);
  KUNIT_EXPECT_TRUE(test, ret == -EFAULT || (ret == 0 && args_d1.ret_topic_info_ret_num == 1));

  // domain 0: no wrapper for this name -> nothing found.
  union ioctl_topic_info_args args_d0 = {0};
  args_d0.domain_id = 0;
  args_d0.topic_info_ret_buffer_size = MAX_PUBLISHER_NUM;
  ret = agnocast_ioctl_get_topic_publisher_info(TOPIC_NAME, current->nsproxy->ipc_ns, &args_d0);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, args_d0.ret_topic_info_ret_num, (uint32_t)0);
}

// More publishers than the caller's buffer holds: -ENOBUFS, and none are reported.
void test_case_get_topic_pub_info_buffer_too_small(struct kunit * test)
{
  union ioctl_topic_info_args topic_info_args = {0};

  agnocast_kunit_setup_process(test, PID, 0);
  agnocast_kunit_setup_publisher(test, TOPIC_NAME, NODE_NAME, PID, QOS_DEPTH, false, IS_BRIDGE);
  agnocast_kunit_setup_publisher(test, TOPIC_NAME, NODE_NAME, PID, QOS_DEPTH, false, IS_BRIDGE);

  topic_info_args.topic_info_ret_buffer_size = 1;
  int ret =
    agnocast_ioctl_get_topic_publisher_info(TOPIC_NAME, current->nsproxy->ipc_ns, &topic_info_args);
  KUNIT_EXPECT_EQ(test, ret, -ENOBUFS);
  KUNIT_EXPECT_EQ(test, topic_info_args.ret_topic_info_ret_num, (uint32_t)0);
}

// A publisher its owner removed is not listed, though kept for a subscriber's reference. With no
// publisher listed, nothing is copied to user space, so the call succeeds in KUnit context as well.
void test_case_get_topic_pub_info_removed_publisher_kept_for_a_reference(struct kunit * test)
{
  const pid_t sub_pid = 1002;
  const uint64_t addr = agnocast_kunit_setup_process(test, PID, 0);
  const topic_local_id_t pub =
    agnocast_kunit_setup_publisher(test, TOPIC_NAME, NODE_NAME, PID, QOS_DEPTH, false, IS_BRIDGE);
  agnocast_kunit_setup_process(test, sub_pid, 0);
  const topic_local_id_t sub = agnocast_kunit_setup_subscriber(
    test, TOPIC_NAME, NODE_NAME, sub_pid, QOS_DEPTH, false, true, false, false, IS_BRIDGE, -1);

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
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_remove_publisher(TOPIC_NAME, current->nsproxy->ipc_ns, pub), 0);

  union ioctl_topic_info_args topic_info_args = {0};
  topic_info_args.topic_info_ret_buffer_size = MAX_PUBLISHER_NUM;
  const int ret =
    agnocast_ioctl_get_topic_publisher_info(TOPIC_NAME, current->nsproxy->ipc_ns, &topic_info_args);
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, topic_info_args.ret_topic_info_ret_num, (uint32_t)0);
}
