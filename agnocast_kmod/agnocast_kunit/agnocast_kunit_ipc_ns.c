// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_kunit_ipc_ns.h"

#include "../agnocast.h"
#include "../agnocast_internal.h"
#include "agnocast_kunit_helpers.h"

#include <kunit/test.h>

static const pid_t PID = 1000;
static const pid_t OTHER_PID = 1001;
static const pid_t DAEMON_PID = 1002;
static const pid_t AGENT_PID = 1003;
static const char * TOPIC_NAME = "/kunit_test_topic";
static const char * NODE_NAME = "/kunit_test_node";

// Only ever used as a key, never dereferenced.
static struct ipc_namespace other_ipc_ns;

static void setup_process_in(
  struct kunit * test, const struct ipc_namespace * ipc_ns, const pid_t pid,
  const enum process_role role)
{
  union ioctl_add_process_args add_process_args;
  KUNIT_ASSERT_EQ(test, agnocast_ioctl_add_process(pid, ipc_ns, role, 0, &add_process_args), 0);
}

static topic_local_id_t setup_publisher_in(
  struct kunit * test, const struct ipc_namespace * ipc_ns, const pid_t pid)
{
  setup_process_in(test, ipc_ns, pid, PROCESS_ROLE_APPLICATION);

  union ioctl_add_publisher_args add_publisher_args;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_publisher(
      TOPIC_NAME, ipc_ns, NODE_NAME, pid, 1, false, false, &add_publisher_args),
    0);
  return add_publisher_args.ret_id;
}

void test_case_ipc_ns_same_topic_name_is_separate(struct kunit * test)
{
  // Arrange
  setup_publisher_in(test, current->nsproxy->ipc_ns, PID);
  const topic_local_id_t other_id = setup_publisher_in(test, &other_ipc_ns, OTHER_PID);

  // Act
  const int ret = agnocast_ioctl_remove_publisher(TOPIC_NAME, &other_ipc_ns, other_id);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, agnocast_get_topic_num(&other_ipc_ns), 0);
  KUNIT_EXPECT_EQ(test, agnocast_get_topic_num(current->nsproxy->ipc_ns), 1);
}

void test_case_ipc_ns_exit_cleans_up_only_own_namespace(struct kunit * test)
{
  // Arrange
  setup_publisher_in(test, current->nsproxy->ipc_ns, PID);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);

  // Act
  agnocast_process_exit_cleanup(OTHER_PID);

  // Assert
  KUNIT_EXPECT_TRUE(test, agnocast_is_proc_exited(OTHER_PID));
  KUNIT_EXPECT_EQ(test, agnocast_get_topic_num(&other_ipc_ns), 0);
  KUNIT_EXPECT_FALSE(test, agnocast_is_proc_exited(PID));
  KUNIT_EXPECT_EQ(test, agnocast_get_topic_num(current->nsproxy->ipc_ns), 1);
}

// The usual end of a namespace: its unlink daemon drains the exited process, then leaves.
void test_case_ipc_ns_retired_once_unlink_daemon_leaves(struct kunit * test)
{
  // Arrange
  setup_process_in(test, &other_ipc_ns, DAEMON_PID, PROCESS_ROLE_UNLINK_DAEMON);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  // The live unlink daemon keeps the namespace, so it can drain the exited process.
  KUNIT_ASSERT_NOT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
  struct ioctl_get_exit_process_args get_exit_process_args = {};
  const pid_t global_pid = agnocast_ioctl_get_exit_process(&other_ipc_ns, &get_exit_process_args);
  KUNIT_ASSERT_EQ(test, global_pid, OTHER_PID);
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(&other_ipc_ns, global_pid, -1, &daemon_should_exit);
  KUNIT_ASSERT_TRUE(test, daemon_should_exit);
  KUNIT_ASSERT_NOT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act: the daemon's idle poll deregisters it.
  daemon_should_exit = false;
  agnocast_commit_exit_process(&other_ipc_ns, -1, DAEMON_PID, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_TRUE(test, daemon_should_exit);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// A namespace killed as a whole: nothing will drain the exited process, so the namespace must not
// wait for it.
void test_case_ipc_ns_retired_when_unlink_daemon_dies(struct kunit * test)
{
  // Arrange
  setup_process_in(test, &other_ipc_ns, DAEMON_PID, PROCESS_ROLE_UNLINK_DAEMON);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  KUNIT_ASSERT_NOT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  agnocast_process_exit_cleanup(DAEMON_PID);

  // Assert: the namespace is gone; the undrained exited process stays, as it always did.
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
  KUNIT_EXPECT_TRUE(test, agnocast_is_proc_exited(OTHER_PID));
}

void test_case_ipc_ns_exited_entry_drained_after_retirement(struct kunit * test)
{
  // Arrange
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  struct ioctl_get_exit_process_args get_exit_process_args = {};
  const pid_t global_pid = agnocast_ioctl_get_exit_process(&other_ipc_ns, &get_exit_process_args);
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(&other_ipc_ns, global_pid, -1, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_EQ(test, global_pid, OTHER_PID);
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(OTHER_PID));
  KUNIT_EXPECT_TRUE(test, daemon_should_exit);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// A discovery agent in one namespace reuses the pid of an exited, undrained process left in
// another. Its exit must still remove the agent from its own namespace.
void test_case_ipc_ns_agent_reusing_stale_pid_is_removed(struct kunit * test)
{
  // Arrange
  setup_publisher_in(test, current->nsproxy->ipc_ns, PID);
  agnocast_process_exit_cleanup(PID);
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(PID));
  struct ioctl_add_discovery_agent_args add_agent_args = {};
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(PID, &other_ipc_ns, 0, &add_agent_args), 0);
  KUNIT_ASSERT_TRUE(test, add_agent_args.ret_owned_by_caller);

  // Act
  agnocast_process_exit_cleanup(PID);

  // Assert
  bool exists = true;
  KUNIT_EXPECT_EQ(test, agnocast_ioctl_discovery_agent_exists(&other_ipc_ns, 0, &exists), 0);
  KUNIT_EXPECT_FALSE(test, exists);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 0);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// Draining a namespace whose state is gone must not remove an exited process of another one.
void test_case_ipc_ns_exited_entry_kept_when_other_namespace_drains(struct kunit * test)
{
  // Arrange
  setup_publisher_in(test, current->nsproxy->ipc_ns, PID);
  agnocast_process_exit_cleanup(PID);
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(current->nsproxy->ipc_ns));
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(&other_ipc_ns, PID, -1, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_TRUE(test, daemon_should_exit);
  KUNIT_EXPECT_TRUE(test, agnocast_is_proc_exited(PID));
}

void test_case_ipc_ns_drain_of_unknown_pid_is_noop(struct kunit * test)
{
  // Arrange
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(&other_ipc_ns, OTHER_PID, -1, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_TRUE(test, daemon_should_exit);
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(OTHER_PID));
}

// An unlink daemon must not drain an exited process of another namespace, even while its own
// namespace state is alive.
void test_case_ipc_ns_daemon_drain_ignores_other_namespace(struct kunit * test)
{
  // Arrange
  setup_process_in(test, current->nsproxy->ipc_ns, DAEMON_PID, PROCESS_ROLE_UNLINK_DAEMON);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(OTHER_PID));

  // Act
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(current->nsproxy->ipc_ns, OTHER_PID, -1, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_TRUE(test, agnocast_is_proc_exited(OTHER_PID));
  KUNIT_EXPECT_NOT_NULL(test, agnocast_ns_peek(current->nsproxy->ipc_ns));
}

// The idle poll deregisters its caller only if the caller is an unlink daemon of the same
// namespace.
void test_case_ipc_ns_idle_poll_keeps_daemon_of_other_namespace(struct kunit * test)
{
  // Arrange
  setup_process_in(test, current->nsproxy->ipc_ns, DAEMON_PID, PROCESS_ROLE_UNLINK_DAEMON);
  setup_process_in(test, &other_ipc_ns, OTHER_PID, PROCESS_ROLE_UNLINK_DAEMON);

  // Act
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(current->nsproxy->ipc_ns, -1, OTHER_PID, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_TRUE(test, daemon_should_exit);
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(OTHER_PID));
  KUNIT_EXPECT_NOT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
  KUNIT_EXPECT_NOT_NULL(test, agnocast_ns_peek(current->nsproxy->ipc_ns));
}

// A process in another namespace must not keep this namespace's unlink daemon alive.
void test_case_ipc_ns_daemon_exits_despite_other_namespace(struct kunit * test)
{
  // Arrange
  setup_process_in(test, current->nsproxy->ipc_ns, DAEMON_PID, PROCESS_ROLE_UNLINK_DAEMON);
  setup_process_in(test, &other_ipc_ns, OTHER_PID, PROCESS_ROLE_APPLICATION);

  // Act
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(current->nsproxy->ipc_ns, -1, DAEMON_PID, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_TRUE(test, daemon_should_exit);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(current->nsproxy->ipc_ns));
  KUNIT_EXPECT_NOT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// A process in the same domain of another namespace must not keep this bridge manager alive.
void test_case_ipc_ns_bridge_shutdown_despite_other_namespace(struct kunit * test)
{
  // Arrange
  setup_process_in(test, current->nsproxy->ipc_ns, PID, PROCESS_ROLE_BRIDGE_MANAGER);
  setup_process_in(test, &other_ipc_ns, OTHER_PID, PROCESS_ROLE_APPLICATION);

  // Act
  struct ioctl_check_and_request_bridge_shutdown_args args = {};
  const int ret =
    agnocast_ioctl_check_and_request_bridge_shutdown(PID, current->nsproxy->ipc_ns, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_TRUE(test, args.ret_should_shutdown);
}

// A process in the same domain of another namespace must not keep this discovery agent alive.
void test_case_ipc_ns_agent_exits_despite_other_namespace(struct kunit * test)
{
  // Arrange
  struct ioctl_add_discovery_agent_args add_agent_args = {};
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_discovery_agent(AGENT_PID, current->nsproxy->ipc_ns, 0, &add_agent_args), 0);
  KUNIT_ASSERT_TRUE(test, add_agent_args.ret_owned_by_caller);
  setup_process_in(test, &other_ipc_ns, OTHER_PID, PROCESS_ROLE_APPLICATION);

  // Act
  bool should_exit = false;
  const int ret = agnocast_ioctl_discovery_agent_should_exit(
    AGENT_PID, current->nsproxy->ipc_ns, 0, true, &should_exit);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_TRUE(test, should_exit);
  bool exists = true;
  KUNIT_EXPECT_EQ(
    test, agnocast_ioctl_discovery_agent_exists(current->nsproxy->ipc_ns, 0, &exists), 0);
  KUNIT_EXPECT_FALSE(test, exists);
}

// Deregistering an agent by pid must not remove an agent with that pid in another namespace.
void test_case_ipc_ns_agent_exit_keeps_agent_of_other_namespace(struct kunit * test)
{
  // Arrange
  struct ioctl_add_discovery_agent_args add_agent_args = {};
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(AGENT_PID, &other_ipc_ns, 0, &add_agent_args), 0);
  KUNIT_ASSERT_TRUE(test, add_agent_args.ret_owned_by_caller);
  setup_process_in(test, current->nsproxy->ipc_ns, DAEMON_PID, PROCESS_ROLE_UNLINK_DAEMON);

  // Act
  bool should_exit = false;
  const int ret = agnocast_ioctl_discovery_agent_should_exit(
    AGENT_PID, current->nsproxy->ipc_ns, 0, true, &should_exit);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_TRUE(test, should_exit);
  bool exists = false;
  KUNIT_EXPECT_EQ(test, agnocast_ioctl_discovery_agent_exists(&other_ipc_ns, 0, &exists), 0);
  KUNIT_EXPECT_TRUE(test, exists);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);
}

// An agent in another namespace must not be reported for this one.
void test_case_ipc_ns_agent_of_other_namespace_is_not_found(struct kunit * test)
{
  // Arrange
  struct ioctl_add_discovery_agent_args add_agent_args = {};
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(AGENT_PID, &other_ipc_ns, 0, &add_agent_args), 0);
  setup_process_in(test, current->nsproxy->ipc_ns, PID, PROCESS_ROLE_APPLICATION);

  // Act
  bool exists = true;
  const int ret = agnocast_ioctl_discovery_agent_exists(current->nsproxy->ipc_ns, 0, &exists);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_FALSE(test, exists);
}

// Queries on a namespace that has no state yet report nothing.
void test_case_ipc_ns_queries_without_state_report_nothing(struct kunit * test)
{
  // Arrange
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  char topic_name_buf[TOPIC_NAME_BUFFER_SIZE];
  uint32_t sub_topic_num = 1;
  const int sub_topics_ret = agnocast_ioctl_get_node_subscriber_topics(
    &other_ipc_ns, NODE_NAME, topic_name_buf, 1, &sub_topic_num);
  uint32_t pub_topic_num = 1;
  const int pub_topics_ret = agnocast_ioctl_get_node_publisher_topics(
    &other_ipc_ns, NODE_NAME, topic_name_buf, 1, &pub_topic_num);
  struct ioctl_get_subscriber_qos_args sub_qos_args = {};
  const int sub_qos_ret =
    agnocast_ioctl_get_subscriber_qos(TOPIC_NAME, &other_ipc_ns, 0, &sub_qos_args);
  struct ioctl_get_publisher_qos_args pub_qos_args = {};
  const int pub_qos_ret =
    agnocast_ioctl_get_publisher_qos(TOPIC_NAME, &other_ipc_ns, 0, &pub_qos_args);

  // Assert
  KUNIT_EXPECT_EQ(test, sub_topics_ret, 0);
  KUNIT_EXPECT_EQ(test, sub_topic_num, 0);
  KUNIT_EXPECT_EQ(test, pub_topics_ret, 0);
  KUNIT_EXPECT_EQ(test, pub_topic_num, 0);
  KUNIT_EXPECT_EQ(test, sub_qos_ret, -EINVAL);
  KUNIT_EXPECT_EQ(test, pub_qos_ret, -EINVAL);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// Removing an endpoint from a namespace that has no state fails without creating the state.
void test_case_ipc_ns_removal_without_state_fails(struct kunit * test)
{
  // Arrange
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  const int sub_ret = agnocast_ioctl_remove_subscriber(TOPIC_NAME, &other_ipc_ns, 0);
  const int pub_ret = agnocast_ioctl_remove_publisher(TOPIC_NAME, &other_ipc_ns, 0);

  // Assert
  KUNIT_EXPECT_EQ(test, sub_ret, -EINVAL);
  KUNIT_EXPECT_EQ(test, pub_ret, -EINVAL);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// A bridge manager whose namespace has no state is alone, so it is told to shut down.
void test_case_ipc_ns_bridge_shutdown_without_state(struct kunit * test)
{
  // Arrange
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  struct ioctl_check_and_request_bridge_shutdown_args args = {};
  const int check_ret =
    agnocast_ioctl_check_and_request_bridge_shutdown(OTHER_PID, &other_ipc_ns, &args);
  const int notify_ret = agnocast_ioctl_notify_bridge_shutdown(OTHER_PID);

  // Assert
  KUNIT_EXPECT_EQ(test, check_ret, 0);
  KUNIT_EXPECT_TRUE(test, args.ret_should_shutdown);
  KUNIT_EXPECT_EQ(test, notify_ret, 0);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// A discovery agent whose namespace has no state should exit, from both the idle poll and the
// commit.
void test_case_ipc_ns_agent_without_state_should_exit(struct kunit * test)
{
  // Arrange
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  bool poll_should_exit = false;
  const int poll_ret = agnocast_ioctl_discovery_agent_should_exit(
    AGENT_PID, &other_ipc_ns, 0, false, &poll_should_exit);
  bool commit_should_exit = false;
  const int commit_ret = agnocast_ioctl_discovery_agent_should_exit(
    AGENT_PID, &other_ipc_ns, 0, true, &commit_should_exit);

  // Assert
  KUNIT_EXPECT_EQ(test, poll_ret, 0);
  KUNIT_EXPECT_TRUE(test, poll_should_exit);
  KUNIT_EXPECT_EQ(test, commit_ret, 0);
  KUNIT_EXPECT_TRUE(test, commit_should_exit);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// The idle poll of a caller that is not registered tells it to exit but removes nothing.
void test_case_ipc_ns_idle_poll_of_unregistered_caller(struct kunit * test)
{
  // Arrange
  setup_process_in(test, current->nsproxy->ipc_ns, DAEMON_PID, PROCESS_ROLE_UNLINK_DAEMON);

  // Act
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(current->nsproxy->ipc_ns, -1, OTHER_PID, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_TRUE(test, daemon_should_exit);
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(DAEMON_PID));
  KUNIT_EXPECT_NOT_NULL(test, agnocast_ns_peek(current->nsproxy->ipc_ns));
}

// A bridge manager that exited after its namespace state was retired has nothing to notify.
void test_case_ipc_ns_bridge_shutdown_notify_after_retirement(struct kunit * test)
{
  // Arrange
  setup_process_in(test, &other_ipc_ns, OTHER_PID, PROCESS_ROLE_BRIDGE_MANAGER);
  agnocast_process_exit_cleanup(OTHER_PID);
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(OTHER_PID));

  // Act
  const int ret = agnocast_ioctl_notify_bridge_shutdown(OTHER_PID);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}
