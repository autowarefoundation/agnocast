// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_kunit_bridge_route.h"

#include "../agnocast.h"
#include "agnocast_kunit_eventfd.h"
#include "agnocast_kunit_helpers.h"

#include <kunit/test.h>
#include <linux/delay.h>
#include <linux/string.h>

// The bridge's route and QoS ioctls: SET_BRIDGE_ROUTE routes a bridge endpoint to a QoS group and
// pauses and resumes a bridge subscriber; SET_BRIDGE_QOS changes a bridge endpoint's depth.

static char * TOPIC_NAME = "/kunit_test_topic";
static char * NODE_NAME = "/kunit_test_node";

// Small buffer size for KUnit tests to avoid exceeding kernel stack frame limits.
#define KUNIT_PUB_SHM_BUF_SIZE 4

static topic_local_id_t setup_publisher(
  struct kunit * test, const pid_t pid, const uint32_t qos_depth, const bool transient_local,
  const bool is_bridge, uint64_t * addr)
{
  *addr = agnocast_kunit_setup_process(test, pid, 0);
  return agnocast_kunit_setup_publisher(
    test, TOPIC_NAME, NODE_NAME, pid, qos_depth, transient_local, is_bridge);
}

static topic_local_id_t setup_subscriber(
  struct kunit * test, const pid_t pid, const uint32_t qos_depth, const bool transient_local,
  const bool is_bridge)
{
  return agnocast_kunit_setup_one_subscriber(
    test, TOPIC_NAME, NODE_NAME, pid, qos_depth, transient_local, true, false, false, is_bridge, -1,
    0);
}

static struct ioctl_set_bridge_route_args subscriber_route(const topic_local_id_t id)
{
  struct ioctl_set_bridge_route_args args = {0};
  args.id = id;
  args.is_publisher = false;
  return args;
}

static int64_t publish(
  struct kunit * test, const topic_local_id_t publisher_id, const uint64_t addr)
{
  union ioctl_publish_msg_args publish_ret;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_publish_msg(
      TOPIC_NAME, current->nsproxy->ipc_ns, publisher_id, addr, &publish_ret),
    0);
  return publish_ret.ret_entry_id;
}

static uint16_t receive(
  struct kunit * test, const topic_local_id_t subscriber_id, union ioctl_receive_msg_args * ret)
{
  struct publisher_shm_info pub_shm_infos[KUNIT_PUB_SHM_BUF_SIZE] = {0};
  memset(ret, 0, sizeof(*ret));
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_receive_msg(
      TOPIC_NAME, current->nsproxy->ipc_ns, subscriber_id, pub_shm_infos, KUNIT_PUB_SHM_BUF_SIZE,
      ret),
    0);
  return ret->ret_entry_num;
}

static struct ioctl_set_bridge_route_args publisher_route(const topic_local_id_t id)
{
  struct ioctl_set_bridge_route_args args = {0};
  args.id = id;
  args.is_publisher = true;
  return args;
}

void test_case_bridge_route_rejects_a_non_bridge_endpoint(struct kunit * test)
{
  const pid_t pid = 2000;
  const topic_local_id_t sub = setup_subscriber(test, pid, 1, false, false);
  struct ioctl_set_bridge_route_args args = subscriber_route(sub);

  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, pid, &args),
    -EINVAL);
}

void test_case_bridge_route_only_from_the_endpoint_owner(struct kunit * test)
{
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, false, true);
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 1, false, true, &addr);
  struct ioctl_set_bridge_route_args sub_args = subscriber_route(sub);
  struct ioctl_set_bridge_route_args pub_args = {0};
  pub_args.id = pub;
  pub_args.is_publisher = true;

  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, 3000, &sub_args),
    -EPERM);
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, 3000, &pub_args),
    -EPERM);
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &sub_args),
    0);
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, 1000, &pub_args),
    0);
  // A publisher cannot be paused.
  pub_args.paused = true;
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, 1000, &pub_args),
    -EINVAL);
}

// A paused bridge subscriber (an A2R service whose ROS 2 service is gone) is not counted, so that a
// client does not take the service for ready.
void test_case_bridge_paused_subscriber_not_counted(struct kunit * test)
{
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, false, true);
  union ioctl_get_subscriber_num_args num = {0};
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_get_subscriber_num(TOPIC_NAME, current->nsproxy->ipc_ns, current->tgid, &num),
    0);
  KUNIT_EXPECT_EQ(test, num.ret_bridge_subscriber_num, (uint32_t)1);

  struct ioctl_set_bridge_route_args args = subscriber_route(sub);
  args.paused = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_get_subscriber_num(TOPIC_NAME, current->nsproxy->ipc_ns, current->tgid, &num),
    0);
  KUNIT_EXPECT_EQ(test, num.ret_bridge_subscriber_num, (uint32_t)0);

  args.paused = false;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_get_subscriber_num(TOPIC_NAME, current->nsproxy->ipc_ns, current->tgid, &num),
    0);
  KUNIT_EXPECT_EQ(test, num.ret_bridge_subscriber_num, (uint32_t)1);
}

// A bridge subscriber routed to a QoS group takes only from the non-bridge publishers of that QoS.
void test_case_bridge_route_by_qos_takes_only_its_group(struct kunit * test)
{
  uint64_t addr_a;
  uint64_t addr_b;
  uint64_t addr_bridge;
  const topic_local_id_t pub_a = setup_publisher(test, 1000, 1, false, false, &addr_a);
  const topic_local_id_t pub_b = setup_publisher(test, 1001, 5, false, false, &addr_b);
  const topic_local_id_t pub_bridge = setup_publisher(test, 1002, 1, false, true, &addr_bridge);
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 10, false, true);
  struct ioctl_set_bridge_route_args args = subscriber_route(sub);
  args.by_qos = true;
  args.qos_depth = 1;
  args.qos_is_transient_local = false;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);

  const int64_t entry_a = publish(test, pub_a, addr_a);
  publish(test, pub_b, addr_b);
  publish(test, pub_bridge, addr_bridge);

  union ioctl_receive_msg_args ret;
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 1);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[0], entry_a);
  KUNIT_EXPECT_EQ(test, ret.ret_publisher_ids[0], pub_a);
}

// A bridge publisher routed to a QoS group (the R2A sender) reaches only the non-bridge
// subscribers of that QoS.
void test_case_bridge_publisher_route_by_qos_reaches_only_its_group(struct kunit * test)
{
  const pid_t owner = 1000;
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, owner, 1, false, true, &addr);
  const topic_local_id_t sub_a = setup_subscriber(test, 2000, 1, false, false);
  const topic_local_id_t sub_b = setup_subscriber(test, 2001, 5, false, false);
  const topic_local_id_t sub_bridge = setup_subscriber(test, 2002, 1, false, true);
  struct ioctl_set_bridge_route_args args = publisher_route(pub);
  args.by_qos = true;
  args.qos_depth = 1;
  args.qos_is_transient_local = false;
  args.qos_is_reliable = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);

  const int64_t entry = publish(test, pub, addr);

  union ioctl_receive_msg_args ret;
  KUNIT_ASSERT_EQ(test, receive(test, sub_a, &ret), 1);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[0], entry);
  KUNIT_EXPECT_EQ(test, receive(test, sub_b, &ret), 0);
  KUNIT_EXPECT_EQ(test, receive(test, sub_bridge, &ret), 0);
}

// A subscriber can be added paused, but only a bridge one. Paused, it receives
// nothing until resumed.
void test_case_bridge_subscriber_added_paused(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 1, true, false, &addr);
  publish(test, pub, addr);
  const pid_t owner = 2000;
  agnocast_kunit_setup_process(test, owner, 0);
  union ioctl_add_subscriber_args add_args;
  KUNIT_EXPECT_EQ(
    test,
    agnocast_ioctl_add_subscriber(
      TOPIC_NAME, current->nsproxy->ipc_ns, NODE_NAME, "", owner, 1, true, true, false, false,
      false /* is_bridge */, true /* paused */, -1, &add_args),
    -EINVAL);
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_subscriber(
      TOPIC_NAME, current->nsproxy->ipc_ns, NODE_NAME, "", owner, 1, true, true, false, false,
      true /* is_bridge */, true /* paused */, -1, &add_args),
    0);
  const topic_local_id_t sub = add_args.ret_id;
  union ioctl_receive_msg_args ret;
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 0);

  struct ioctl_set_bridge_route_args args = subscriber_route(sub);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 1);
}

// A paused bridge subscriber receives nothing. Resumed volatile, it takes only what comes next.
void test_case_bridge_route_pause_and_resume_volatile(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 10, false, false, &addr);
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 10, false, true);
  struct ioctl_set_bridge_route_args args = subscriber_route(sub);
  args.paused = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);

  publish(test, pub, addr);
  union ioctl_receive_msg_args ret;
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 0);

  args.paused = false;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 0);

  const int64_t next = publish(test, pub, addr + 1);
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 1);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[0], next);
}

// As the bridge makes a receiver: paused when added, resumed once routed. Resumed transient local,
// it takes the latest messages, published before it came.
void test_case_bridge_route_resume_transient_local_hands_the_latest(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 1, true, false, &addr);
  const int64_t entry = publish(test, pub, addr);
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, true, true);
  struct ioctl_set_bridge_route_args args = subscriber_route(sub);
  args.paused = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  union ioctl_receive_msg_args ret;
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 0);

  args.paused = false;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);

  KUNIT_ASSERT_EQ(test, receive(test, sub, &ret), 1);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[0], entry);
}

// A transient-local bridge subscriber resumed to take the latest messages is woken for them, as no
// publish may come to wake it. A volatile one is not.
void test_case_bridge_route_resume_wakes_a_transient_local_subscriber(struct kunit * test)
{
  agnocast_kunit_eventfd_reset();
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 5, true, false, &addr);
  const pid_t owner = 2000;
  const int tl_fd = 3;
  const int volatile_fd = 4;
  const topic_local_id_t tl_sub = agnocast_kunit_setup_one_subscriber(
    test, TOPIC_NAME, NODE_NAME, owner, 5, true, true, false, false, true, tl_fd, 0);
  const topic_local_id_t volatile_sub = agnocast_kunit_setup_subscriber(
    test, TOPIC_NAME, NODE_NAME, owner, 5, false, true, false, false, true, volatile_fd);
  struct ioctl_set_bridge_route_args tl_args = subscriber_route(tl_sub);
  struct ioctl_set_bridge_route_args volatile_args = subscriber_route(volatile_sub);
  tl_args.paused = true;
  volatile_args.paused = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &tl_args),
    0);
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &volatile_args),
    0);
  publish(test, pub, addr);
  const uint32_t tl_before = agnocast_kunit_eventfd_slot_of(tl_fd)->signal_count;
  const uint32_t volatile_before = agnocast_kunit_eventfd_slot_of(volatile_fd)->signal_count;

  tl_args.paused = false;
  volatile_args.paused = false;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &tl_args),
    0);
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &volatile_args),
    0);

  KUNIT_EXPECT_EQ(test, agnocast_kunit_eventfd_slot_of(tl_fd)->signal_count, tl_before + 1);
  KUNIT_EXPECT_EQ(test, agnocast_kunit_eventfd_slot_of(volatile_fd)->signal_count, volatile_before);
}

// Paused and resumed after it received, a transient-local bridge subscriber takes only what came
// while it was paused.
void test_case_bridge_route_resume_takes_what_came_while_paused(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 5, true, false, &addr);
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 5, true, true);
  publish(test, pub, addr);
  union ioctl_receive_msg_args ret;
  KUNIT_ASSERT_EQ(test, receive(test, sub, &ret), 1);

  struct ioctl_set_bridge_route_args args = subscriber_route(sub);
  args.paused = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  const int64_t second = publish(test, pub, addr + 1);
  const int64_t third = publish(test, pub, addr + 2);
  args.paused = false;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);

  KUNIT_ASSERT_EQ(test, receive(test, sub, &ret), 2);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[0], second);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[1], third);
}

// A subscriber that still holds an entry is not handed it again on resume.
void test_case_bridge_route_resume_skips_a_held_entry(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 1, true, false, &addr);
  publish(test, pub, addr);
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, true, true);
  union ioctl_receive_msg_args ret;
  KUNIT_ASSERT_EQ(test, receive(test, sub, &ret), 1);

  struct ioctl_set_bridge_route_args args = subscriber_route(sub);
  args.paused = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  args.paused = false;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);

  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 0);
}

static struct ioctl_set_bridge_qos_args bridge_qos(
  const topic_local_id_t id, const bool is_publisher, const uint32_t depth,
  const bool transient_local)
{
  struct ioctl_set_bridge_qos_args args = {0};
  args.id = id;
  args.is_publisher = is_publisher;
  args.qos_depth = depth;
  args.qos_is_transient_local = transient_local;
  return args;
}

void test_case_bridge_qos_only_from_the_endpoint_owner(struct kunit * test)
{
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, false, true);
  struct ioctl_set_bridge_qos_args args = bridge_qos(sub, false, 7, false);

  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, 3000, &args), -EPERM);
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);

  struct ioctl_get_subscriber_qos_args qos = {0};
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_get_subscriber_qos(TOPIC_NAME, current->nsproxy->ipc_ns, sub, &qos), 0);
  KUNIT_EXPECT_EQ(test, qos.ret_depth, (uint32_t)7);
  KUNIT_EXPECT_FALSE(test, qos.ret_is_transient_local);
}

void test_case_bridge_qos_rejects_a_non_bridge_endpoint(struct kunit * test)
{
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, false, false);
  struct ioctl_set_bridge_qos_args args = bridge_qos(sub, false, 7, false);

  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args),
    -EINVAL);
}

// A depth over the cap is refused, so that the kmod's depth arithmetic cannot overflow.
void test_case_bridge_qos_rejects_a_depth_over_the_cap(struct kunit * test)
{
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, false, true);
  struct ioctl_set_bridge_qos_args args = bridge_qos(sub, false, BRIDGE_QOS_DEPTH_MAX + 1, false);
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args),
    -EINVAL);
  args.qos_depth = BRIDGE_QOS_DEPTH_MAX;
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
}

void test_case_bridge_qos_rejects_zero_depth(struct kunit * test)
{
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, false, true);
  struct ioctl_set_bridge_qos_args args = bridge_qos(sub, false, 0, false);

  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args),
    -EINVAL);
}

// A subscriber's durability cannot be changed: where it starts receiving was set when it was added.
// A publisher's can.
void test_case_bridge_qos_keeps_a_subscriber_durability(struct kunit * test)
{
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, false, true);
  struct ioctl_set_bridge_qos_args args = bridge_qos(sub, false, 1, true);
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args),
    -EINVAL);
}

void test_case_bridge_qos_on_a_publisher(struct kunit * test)
{
  const pid_t owner = 1000;
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, owner, 1, false, true, &addr);
  struct ioctl_set_bridge_qos_args args = bridge_qos(pub, true, 7, true);

  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, 3000, &args), -EPERM);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);

  struct ioctl_get_publisher_qos_args qos = {0};
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_get_publisher_qos(TOPIC_NAME, current->nsproxy->ipc_ns, pub, &qos), 0);
  KUNIT_EXPECT_EQ(test, qos.ret_depth, (uint32_t)7);
  KUNIT_EXPECT_TRUE(test, qos.ret_is_transient_local);
}

// A transient-local bridge subscriber whose depth was raised while paused takes as many of the
// latest messages as its new depth when it is resumed.
void test_case_bridge_qos_deeper_subscriber_takes_more_of_the_latest(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 3, true, false, &addr);
  publish(test, pub, addr);
  publish(test, pub, addr);
  publish(test, pub, addr);
  const pid_t owner = 2000;
  const topic_local_id_t sub = setup_subscriber(test, owner, 1, true, true);
  struct ioctl_set_bridge_route_args route = subscriber_route(sub);
  route.paused = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &route), 0);

  struct ioctl_set_bridge_qos_args args = bridge_qos(sub, false, 3, true);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  route.paused = false;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &route), 0);

  union ioctl_receive_msg_args ret;
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 3);
}

// A bridge publisher whose depth was raised keeps as many messages as its new depth for a
// subscriber that has not taken them yet, such as an R2A service bridge's Agnocast client for a
// deeper Agnocast service.
void test_case_bridge_qos_deeper_publisher_keeps_more_for_a_later_subscriber(struct kunit * test)
{
  const pid_t owner = 1000;
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, owner, 1, true, true, &addr);
  struct ioctl_set_bridge_qos_args args = bridge_qos(pub, true, 3, true);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_qos(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  publish(test, pub, addr);
  publish(test, pub, addr);
  publish(test, pub, addr);

  const topic_local_id_t sub = setup_subscriber(test, 2000, 3, true, false);
  union ioctl_receive_msg_args ret;
  KUNIT_EXPECT_EQ(test, receive(test, sub, &ret), 3);
}

// A bridge subscriber is not handed the messages of a publisher removed but kept for another
// subscriber's reference.
void test_case_bridge_subscriber_skips_a_removed_publisher(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 1, true, false, &addr);
  const topic_local_id_t holder = setup_subscriber(test, 2000, 1, true, false);
  publish(test, pub, addr);
  union ioctl_receive_msg_args ret;
  KUNIT_ASSERT_EQ(test, receive(test, holder, &ret), 1);  // Keeps the publisher in the kmod.
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_remove_publisher(TOPIC_NAME, current->nsproxy->ipc_ns, pub), 0);

  const topic_local_id_t bridge_sub = setup_subscriber(test, 3000, 1, true, true);
  KUNIT_EXPECT_EQ(test, receive(test, bridge_sub, &ret), 0);
}

// A transient-local bridge subscriber keeps a history of its depth per publisher: a publisher that
// publishes often does not push out the message of one that publishes rarely, as with the ROS 2
// publishers it passes them to. A non-bridge subscriber keeps its depth over the whole topic.
void test_case_bridge_history_per_publisher(struct kunit * test)
{
  uint64_t addr_a;
  uint64_t addr_b;
  const topic_local_id_t pub_a = setup_publisher(test, 1000, 3, true, false, &addr_a);
  const topic_local_id_t pub_b = setup_publisher(test, 1001, 3, true, false, &addr_b);
  const int64_t a1 = publish(test, pub_a, addr_a);
  publish(test, pub_b, addr_b);
  publish(test, pub_b, addr_b);
  const int64_t b3 = publish(test, pub_b, addr_b);

  const topic_local_id_t bridge_sub = setup_subscriber(test, 2000, 1, true, true);
  union ioctl_receive_msg_args ret;
  KUNIT_ASSERT_EQ(test, receive(test, bridge_sub, &ret), 2);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[0], a1);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[1], b3);
  KUNIT_EXPECT_FALSE(test, ret.ret_call_again);

  const topic_local_id_t sub = setup_subscriber(test, 3000, 1, true, false);
  KUNIT_ASSERT_EQ(test, receive(test, sub, &ret), 1);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[0], b3);
}

// The same per-publisher history across receives: what came after the last receive is taken up to
// the depth of each publisher.
void test_case_bridge_history_per_publisher_across_receives(struct kunit * test)
{
  uint64_t addr_a;
  uint64_t addr_b;
  const topic_local_id_t pub_a = setup_publisher(test, 1000, 3, true, false, &addr_a);
  const topic_local_id_t pub_b = setup_publisher(test, 1001, 3, true, false, &addr_b);
  const topic_local_id_t bridge_sub = setup_subscriber(test, 2000, 2, true, true);
  union ioctl_receive_msg_args ret;
  KUNIT_ASSERT_EQ(test, receive(test, bridge_sub, &ret), 0);

  const int64_t a1 = publish(test, pub_a, addr_a);
  publish(test, pub_b, addr_b);
  const int64_t b2 = publish(test, pub_b, addr_b);
  const int64_t b3 = publish(test, pub_b, addr_b);
  KUNIT_ASSERT_EQ(test, receive(test, bridge_sub, &ret), 3);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[0], a1);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[1], b2);
  KUNIT_EXPECT_EQ(test, ret.ret_entry_ids[2], b3);
}

static uint32_t ros2_subscriber_num_of(struct kunit * test, const topic_local_id_t publisher_id)
{
  union ioctl_get_subscriber_num_args num = {0};
  KUNIT_EXPECT_EQ(
    test,
    agnocast_ioctl_get_subscriber_num_for_publisher(
      TOPIC_NAME, current->nsproxy->ipc_ns, current->tgid, publisher_id, &num),
    0);
  return num.ret_ros2_subscriber_num;
}

static uint32_t ros2_publisher_num_of(struct kunit * test, const topic_local_id_t subscriber_id)
{
  union ioctl_get_publisher_num_args num = {0};
  KUNIT_EXPECT_EQ(
    test,
    agnocast_ioctl_get_publisher_num_for_subscriber(
      TOPIC_NAME, current->nsproxy->ipc_ns, subscriber_id, &num),
    0);
  return num.ret_ros2_publisher_num;
}

// A publisher asking for its own count gets the ROS 2 subscribers of the A2R group taking its
// messages, not those of the topic: another group's ROS 2 publisher may match other subscribers.
void test_case_bridge_route_publisher_counts_its_groups_ros2_subscribers(struct kunit * test)
{
  uint64_t addr_volatile;
  uint64_t addr_transient_local;
  const topic_local_id_t pub_volatile =
    setup_publisher(test, 1000, 1, false, false, &addr_volatile);
  const topic_local_id_t pub_transient_local =
    setup_publisher(test, 1001, 1, true, false, &addr_transient_local);
  const pid_t owner = 2000;
  const topic_local_id_t receiver = setup_subscriber(test, owner, 1, false, true);
  struct ioctl_set_bridge_route_args args = subscriber_route(receiver);
  args.by_qos = true;
  args.qos_depth = 1;
  args.qos_is_transient_local = false;
  args.ros2_peer_num = 2;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_ros2_subscriber_num(TOPIC_NAME, current->nsproxy->ipc_ns, 7), 0);

  KUNIT_EXPECT_EQ(test, ros2_subscriber_num_of(test, pub_volatile), (uint32_t)2);
  // No receiver takes its messages.
  KUNIT_EXPECT_EQ(test, ros2_subscriber_num_of(test, pub_transient_local), (uint32_t)0);
  union ioctl_get_subscriber_num_args topic_num = {0};
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_get_subscriber_num(
      TOPIC_NAME, current->nsproxy->ipc_ns, current->tgid, &topic_num),
    0);
  KUNIT_EXPECT_EQ(test, topic_num.ret_ros2_subscriber_num, (uint32_t)7);

  // A paused receiver passes nothing on.
  args.paused = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  KUNIT_EXPECT_EQ(test, ros2_subscriber_num_of(test, pub_volatile), (uint32_t)0);
}

// A subscriber asking for its own count gets the ROS 2 publishers of the R2A group reaching it, not
// those of the topic: another group's ROS 2 subscriber may match other publishers.
void test_case_bridge_route_subscriber_counts_its_groups_ros2_publishers(struct kunit * test)
{
  const pid_t owner = 1000;
  uint64_t addr;
  const topic_local_id_t sender = setup_publisher(test, owner, 1, false, true, &addr);
  const topic_local_id_t sub_in_group = setup_subscriber(test, 2000, 1, false, false);
  const topic_local_id_t sub_out_of_group = setup_subscriber(test, 2001, 5, false, false);
  struct ioctl_set_bridge_route_args args = publisher_route(sender);
  args.by_qos = true;
  args.qos_depth = 1;
  args.qos_is_transient_local = false;
  args.qos_is_reliable = true;
  args.ros2_peer_num = 3;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args), 0);
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_ros2_publisher_num(TOPIC_NAME, current->nsproxy->ipc_ns, 4), 0);

  KUNIT_EXPECT_EQ(test, ros2_publisher_num_of(test, sub_in_group), (uint32_t)3);
  KUNIT_EXPECT_EQ(test, ros2_publisher_num_of(test, sub_out_of_group), (uint32_t)0);
  union ioctl_get_publisher_num_args topic_num = {0};
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_get_publisher_num(TOPIC_NAME, current->nsproxy->ipc_ns, &topic_num), 0);
  KUNIT_EXPECT_EQ(test, topic_num.ret_ros2_publisher_num, (uint32_t)4);
}

// An R2A sender whose bridge exited is kept while the subscriber still references one of its
// messages, but its ROS 2 publishers are no longer counted: the bridge that comes after it counts
// them again.
void test_case_bridge_route_subscriber_leaves_out_an_exited_bridges_ros2_publishers(
  struct kunit * test)
{
  const pid_t old_owner = 1000;
  uint64_t addr;
  const topic_local_id_t old_sender = setup_publisher(test, old_owner, 1, false, true, &addr);
  const topic_local_id_t sub = setup_subscriber(test, 2000, 1, false, false);
  struct ioctl_set_bridge_route_args args = publisher_route(old_sender);
  args.by_qos = true;
  args.qos_depth = 1;
  args.qos_is_transient_local = false;
  args.qos_is_reliable = true;
  args.ros2_peer_num = 3;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, old_owner, &args),
    0);
  publish(test, old_sender, addr);
  union ioctl_receive_msg_args ret;
  KUNIT_ASSERT_EQ(test, receive(test, sub, &ret), 1);
  KUNIT_EXPECT_EQ(test, ros2_publisher_num_of(test, sub), (uint32_t)3);

  agnocast_enqueue_exit_pid(old_owner);
  msleep(20);  // for exit_worker_thread to handle the exit
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(old_owner));
  KUNIT_EXPECT_EQ(test, ros2_publisher_num_of(test, sub), (uint32_t)0);

  const pid_t new_owner = 1001;
  uint64_t new_addr;
  const topic_local_id_t new_sender = setup_publisher(test, new_owner, 1, false, true, &new_addr);
  args.id = new_sender;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, new_owner, &args),
    0);
  KUNIT_EXPECT_EQ(test, ros2_publisher_num_of(test, sub), (uint32_t)3);
}

static struct ioctl_set_bridge_writer_matched_args writer_matched(
  const topic_local_id_t publisher_id)
{
  struct ioctl_set_bridge_writer_matched_args args = {0};
  args.publisher_id = publisher_id;
  return args;
}

// The ROS 2 subscribers of a transient-local A2R group count as a publisher's only once the bridge
// marks its ROS 2 publisher as matched with them: that publisher is the publisher's own, made after
// it, so a message published at once could reach none of them. Only the receiver's owner marks.
void test_case_bridge_writer_matched_counts_ros2_subscribers(struct kunit * test)
{
  uint64_t addr;
  const topic_local_id_t pub = setup_publisher(test, 1000, 1, true, false, &addr);
  const pid_t owner = 2000;
  const topic_local_id_t receiver = setup_subscriber(test, owner, 1, true, true);
  struct ioctl_set_bridge_route_args route = subscriber_route(receiver);
  route.by_qos = true;
  route.qos_depth = 1;
  route.qos_is_transient_local = true;
  route.ros2_peer_num = 2;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_set_bridge_route(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &route), 0);
  KUNIT_EXPECT_EQ(test, ros2_subscriber_num_of(test, pub), (uint32_t)0);

  struct ioctl_set_bridge_writer_matched_args args = writer_matched(pub);
  KUNIT_EXPECT_EQ(
    test,
    agnocast_ioctl_set_bridge_writer_matched(TOPIC_NAME, current->nsproxy->ipc_ns, 3000, &args),
    -EPERM);
  KUNIT_EXPECT_EQ(test, ros2_subscriber_num_of(test, pub), (uint32_t)0);
  KUNIT_EXPECT_EQ(
    test,
    agnocast_ioctl_set_bridge_writer_matched(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args),
    0);
  KUNIT_EXPECT_EQ(test, ros2_subscriber_num_of(test, pub), (uint32_t)2);

  // A bridge publisher or one not in the topic cannot be marked.
  uint64_t bridge_addr;
  const topic_local_id_t bridge_pub = setup_publisher(test, 4000, 1, true, true, &bridge_addr);
  args = writer_matched(bridge_pub);
  KUNIT_EXPECT_EQ(
    test,
    agnocast_ioctl_set_bridge_writer_matched(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args),
    -EINVAL);
  args = writer_matched(bridge_pub + 100);
  KUNIT_EXPECT_EQ(
    test,
    agnocast_ioctl_set_bridge_writer_matched(TOPIC_NAME, current->nsproxy->ipc_ns, owner, &args),
    -EINVAL);
}
