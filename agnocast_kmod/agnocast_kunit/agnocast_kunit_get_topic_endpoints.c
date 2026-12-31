// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_kunit_get_topic_endpoints.h"

#include "../agnocast.h"
#include "agnocast_kunit_helpers.h"

#include <kunit/test.h>
#include <linux/delay.h>

static const char * TOPIC_NAME = "/kunit_test_topic";
static const char * NODE_NAME = "/kunit_test_node";
static const pid_t PUBLISHER_PID = 1000;
static const pid_t SUBSCRIBER_PID = 2000;

// Small buffer size for KUnit tests to avoid exceeding kernel stack frame limits.
#define KUNIT_PUB_SHM_BUF_SIZE 4

static topic_local_id_t setup_publisher(struct kunit * test, uint64_t * addr)
{
  *addr = agnocast_kunit_setup_process(test, PUBLISHER_PID, 0);
  return agnocast_kunit_setup_publisher(
    test, TOPIC_NAME, NODE_NAME, PUBLISHER_PID, 1, false, false);
}

static topic_local_id_t setup_subscriber(struct kunit * test)
{
  return agnocast_kunit_setup_one_subscriber(
    test, TOPIC_NAME, NODE_NAME, SUBSCRIBER_PID, 1, false, true, false, false, false, -1, 0);
}

// The subscriber takes the publisher's one message and keeps referencing it.
static void publish_and_receive(
  struct kunit * test, const topic_local_id_t publisher_id, const uint64_t addr,
  const topic_local_id_t subscriber_id)
{
  union ioctl_publish_msg_args publish_ret;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_publish_msg(
      TOPIC_NAME, current->nsproxy->ipc_ns, publisher_id, addr, &publish_ret),
    0);

  struct publisher_shm_info pub_shm_infos[KUNIT_PUB_SHM_BUF_SIZE] = {0};
  union ioctl_receive_msg_args receive_ret = {0};
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_receive_msg(
      TOPIC_NAME, current->nsproxy->ipc_ns, subscriber_id, pub_shm_infos, KUNIT_PUB_SHM_BUF_SIZE,
      &receive_ret),
    0);
  KUNIT_ASSERT_EQ(test, receive_ret.ret_entry_num, (uint16_t)1);
}

// GET_TOPIC_ENDPOINTS with room for `buffer_size` endpoints. When they all fit, copy_to_user
// returns -EFAULT in KUnit (kernel thread) context, and reaching it confirms that they fit.
static int get_endpoints(const uint32_t buffer_size, union ioctl_topic_endpoints_args * args)
{
  memset(args, 0, sizeof(*args));
  args->endpoint_ret_buffer_size = buffer_size;
  args->domain_id = 0;
  return agnocast_ioctl_get_topic_endpoints(TOPIC_NAME, current->nsproxy->ipc_ns, args);
}

// A publisher and a subscriber: they fit a buffer of two endpoints, but not of one.
void test_case_get_topic_endpoints_publisher_and_subscriber(struct kunit * test)
{
  uint64_t addr;
  setup_publisher(test, &addr);
  setup_subscriber(test);

  union ioctl_topic_endpoints_args args;
  const int ret = get_endpoints(2, &args);
  KUNIT_EXPECT_TRUE(test, ret == -EFAULT || (ret == 0 && args.ret_endpoint_num == 2));
  KUNIT_EXPECT_EQ(test, get_endpoints(1, &args), -ENOBUFS);
}

void test_case_get_topic_endpoints_topic_not_found(struct kunit * test)
{
  union ioctl_topic_endpoints_args args = {0};
  args.endpoint_ret_buffer_size = 16;
  args.domain_id = 0;

  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_get_topic_endpoints("/nonexistent_topic", current->nsproxy->ipc_ns, &args),
    0);
  KUNIT_EXPECT_EQ(test, args.ret_endpoint_num, (uint32_t)0);
  KUNIT_EXPECT_EQ(test, args.ret_topic_generation, (uint64_t)0);
}

void test_case_get_topic_endpoints_buffer_too_small(struct kunit * test)
{
  uint64_t addr;
  setup_publisher(test, &addr);
  setup_subscriber(test);

  union ioctl_topic_endpoints_args args;
  KUNIT_EXPECT_EQ(test, get_endpoints(0, &args), -ENOBUFS);
}

// A publisher removed while a subscriber still references one of its messages is kept by the kmod,
// but is left out of the list: only the subscriber is listed.
void test_case_get_topic_endpoints_leave_out_a_removed_publisher(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, &addr);
  const topic_local_id_t sub = setup_subscriber(test);
  publish_and_receive(test, pub, addr, sub);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_remove_publisher(TOPIC_NAME, current->nsproxy->ipc_ns, pub), 0);

  union ioctl_topic_endpoints_args args;
  const int ret = get_endpoints(1, &args);
  KUNIT_EXPECT_TRUE(test, ret == -EFAULT || (ret == 0 && args.ret_endpoint_num == 1));
}

// A publisher whose process exited is left out of the list too, while the subscriber still
// references one of its messages.
void test_case_get_topic_endpoints_leave_out_an_exited_publisher(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, &addr);
  const topic_local_id_t sub = setup_subscriber(test);
  publish_and_receive(test, pub, addr, sub);
  agnocast_enqueue_exit_pid(PUBLISHER_PID);
  msleep(20);  // for exit_worker_thread to handle the exit
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(PUBLISHER_PID));

  union ioctl_topic_endpoints_args args;
  const int ret = get_endpoints(1, &args);
  KUNIT_EXPECT_TRUE(test, ret == -EFAULT || (ret == 0 && args.ret_endpoint_num == 1));
}
