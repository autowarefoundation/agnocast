// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_kunit_ipc_ns.h"

#include "../agnocast.h"
#include "../agnocast_internal.h"
#include "agnocast_kunit_eventfd.h"
#include "agnocast_kunit_helpers.h"

#include <kunit/test.h>

// Above PID_MAX_LIMIT (4194304 on 64-bit), so no real process has them: a real process with the
// same pid exiting would make the exit worker clean these entries up in the middle of a test.
static const pid_t PID = 4194304 + 1000;
static const pid_t OTHER_PID = 4194304 + 1001;
static const pid_t DAEMON_PID = 4194304 + 1002;
static const pid_t AGENT_PID = 4194304 + 1003;
static const pid_t RACER_PID = 4194304 + 1004;
static const pid_t SIBLING_PID = 4194304 + 1005;
static const char * TOPIC_NAME = "/kunit_test_topic";
static const char * NODE_NAME = "/kunit_test_node";

// Only ever used as a key, never dereferenced.
static struct ipc_namespace other_ipc_ns;

// Keys for namespaces that must share a bucket of the namespace table. Like other_ipc_ns, only
// their addresses are used.
static char collision_ns_keys[512];

static bool ns_alloc_fails;
static const struct ipc_namespace * ns_alloc_racer_ipc_ns;

// The KUnit build's agnocast_ns_alloc() (see agnocast_internal.h). After fail_next_ns_alloc() it
// fails once, so a test can reach the -ENOMEM paths of the namespace state. After
// race_next_ns_alloc() it first registers RACER_PID in that namespace, as another task would while
// the caller allocates without the registry lock, so a test can reach the lost creation races.
struct agnocast_ns * agnocast_ns_alloc(void)
{
  const bool fails = ns_alloc_fails;
  const struct ipc_namespace * racer_ipc_ns = ns_alloc_racer_ipc_ns;
  ns_alloc_fails = false;
  ns_alloc_racer_ipc_ns = NULL;
  if (racer_ipc_ns) {
    union ioctl_add_process_args args;
    agnocast_ioctl_add_process(RACER_PID, racer_ipc_ns, PROCESS_ROLE_APPLICATION, 0, &args);
  }
  if (fails) {
    return NULL;
  }
  struct agnocast_ns * ns = kvzalloc(sizeof(*ns), GFP_KERNEL);
  return ns;
}

// Called from agnocast_test_exit(), so a failure or race armed by a test that aborted before
// consuming it does not leak into the next test.
void agnocast_kunit_ns_alloc_reset(void)
{
  ns_alloc_fails = false;
  ns_alloc_racer_ipc_ns = NULL;
}

// Other containers' PID namespaces. Only the init's liveness (PIDNS_ADDING) is read from them.
static struct pid_namespace dead_pid_ns;
static struct pid_namespace live_pid_ns = {.pid_allocated = PIDNS_ADDING};
static struct pid_namespace * caller_pid_ns;

// The KUnit build's agnocast_current_pid_ns().
struct pid_namespace * agnocast_current_pid_ns(void)
{
  return caller_pid_ns ? caller_pid_ns : task_active_pid_ns(current);
}

// The KUnit build's agnocast_pid_ns_init_exited().
bool agnocast_pid_ns_init_exited(struct pid_namespace * ns)
{
  return !(READ_ONCE(ns->pid_allocated) & PIDNS_ADDING);
}

void agnocast_kunit_pid_ns_reset(void)
{
  caller_pid_ns = NULL;
}

// NULL runs in the test's own PID namespace again.
static void run_in_pid_ns(struct pid_namespace * pid_ns)
{
  caller_pid_ns = pid_ns;
}

static void race_next_ns_alloc(struct kunit * test, const struct ipc_namespace * ipc_ns)
{
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(ipc_ns));
  ns_alloc_racer_ipc_ns = ipc_ns;
}

static int process_num_in(const struct ipc_namespace * ipc_ns)
{
  struct agnocast_ns * ns = agnocast_ns_read_lock(ipc_ns);
  const int num = ns ? agnocast_get_process_num_except_unlink_daemon(ns) : -1;
  agnocast_ns_read_unlock(ns);
  return num;
}

static void fail_next_ns_alloc(struct kunit * test)
{
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
  ns_alloc_fails = true;
}

// Asserts the armed failure was the one consumed, then disarms it for the next test.
static void expect_ns_alloc_failed(struct kunit * test)
{
  KUNIT_EXPECT_FALSE(test, ns_alloc_fails);
  ns_alloc_fails = false;
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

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
      TOPIC_NAME, ipc_ns, NODE_NAME, "", pid, 1, false, false, &add_publisher_args),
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

// The point of the per-namespace lock: one namespace registering endpoints must not hold up
// another's publish/receive.
void test_case_ipc_ns_write_lock_leaves_other_namespace_free(struct kunit * test)
{
  // Arrange
  setup_publisher_in(test, current->nsproxy->ipc_ns, PID);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  // Checked before taking the lock: a failed ASSERT leaves the test at once, and a write lock left
  // held would hang the suite's cleanup.
  struct agnocast_ns * other_ns = agnocast_ns_peek(&other_ipc_ns);
  KUNIT_ASSERT_NOT_NULL(test, other_ns);
  struct agnocast_ns * ns = agnocast_ns_write_lock(current->nsproxy->ipc_ns);
  KUNIT_ASSERT_NOT_NULL(test, ns);

  // Act: the one place two namespace locks are held at once, and only as a trylock, which cannot
  // wait. The unreferenced other_ns stays valid: none of this test's pids can reach the exit
  // worker.
  const bool other_free = down_read_trylock(&other_ns->rwsem);

  // Assert
  KUNIT_EXPECT_PTR_NE(test, ns, other_ns);
  KUNIT_EXPECT_TRUE(test, other_free);

  if (other_free) up_read(&other_ns->rwsem);
  agnocast_ns_write_unlock(ns);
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

void test_case_ipc_ns_exited_entry_drain_without_memory(struct kunit * test)
{
  // Arrange: only the exited entry is left, and draining it has to recreate the state.
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
  struct ioctl_get_exit_process_args get_exit_process_args = {};
  const pid_t global_pid = agnocast_ioctl_get_exit_process(&other_ipc_ns, &get_exit_process_args);
  KUNIT_ASSERT_EQ(test, global_pid, OTHER_PID);
  fail_next_ns_alloc(test);

  // Act
  bool daemon_should_exit = true;
  agnocast_commit_exit_process(&other_ipc_ns, global_pid, -1, &daemon_should_exit);

  // Assert: the entry stays for the next poll, and the daemon is kept to drain it.
  KUNIT_EXPECT_FALSE(test, daemon_should_exit);
  expect_ns_alloc_failed(test);
  KUNIT_EXPECT_TRUE(test, agnocast_is_proc_exited(OTHER_PID));
}

// The allocation fails, but another task created the state meanwhile: the caller uses that one.
void test_case_ipc_ns_alloc_failure_uses_state_created_meanwhile(struct kunit * test)
{
  // Arrange
  race_next_ns_alloc(test, &other_ipc_ns);
  fail_next_ns_alloc(test);

  // Act
  union ioctl_add_process_args args;
  const int ret =
    agnocast_ioctl_add_process(OTHER_PID, &other_ipc_ns, PROCESS_ROLE_APPLICATION, 0, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_NULL(test, ns_alloc_racer_ipc_ns);
  KUNIT_EXPECT_FALSE(test, ns_alloc_fails);
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(RACER_PID));
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(OTHER_PID));
  KUNIT_EXPECT_EQ(test, process_num_in(&other_ipc_ns), 2);
}

// Another task registers the state while the caller allocates its own: the caller's copy is
// dropped and both processes land in the one state.
void test_case_ipc_ns_lost_creation_race_uses_winner(struct kunit * test)
{
  // Arrange
  race_next_ns_alloc(test, &other_ipc_ns);

  // Act
  union ioctl_add_process_args args;
  const int ret =
    agnocast_ioctl_add_process(OTHER_PID, &other_ipc_ns, PROCESS_ROLE_APPLICATION, 0, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_NULL(test, ns_alloc_racer_ipc_ns);
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(RACER_PID));
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(OTHER_PID));
  KUNIT_EXPECT_EQ(test, process_num_in(&other_ipc_ns), 2);
}

// A lookup took its reference, then the namespace was retired before it got the lock: it must
// see the state as dead and drop its reference instead of using it.
void test_case_ipc_ns_lock_after_retirement_is_refused(struct kunit * test)
{
  // Arrange: two lookups hold references, one for each lock kind.
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  struct agnocast_ns * ns = agnocast_ns_get(&other_ipc_ns);
  KUNIT_ASSERT_NOT_NULL(test, ns);
  KUNIT_ASSERT_PTR_EQ(test, agnocast_ns_get(&other_ipc_ns), ns);
  agnocast_process_exit_cleanup(OTHER_PID);

  // Act
  const bool read_locked = agnocast_ns_lock_alive(ns, false);
  const bool write_locked = agnocast_ns_lock_alive(ns, true);  // drops the last reference

  // Assert
  KUNIT_EXPECT_FALSE(test, read_locked);
  KUNIT_EXPECT_FALSE(test, write_locked);
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
}

// An exited entry left after its namespace was retired keeps its pid: a new process reusing that
// pid elsewhere is refused, as on main, and the entry stays as it was. See #1685.
void test_case_ipc_ns_exited_entry_keeps_pid_after_retirement(struct kunit * test)
{
  // Arrange
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  KUNIT_ASSERT_NULL(test, agnocast_ns_peek(&other_ipc_ns));

  // Act
  union ioctl_add_process_args add_process_args;
  const int ret = agnocast_ioctl_add_process(
    OTHER_PID, current->nsproxy->ipc_ns, PROCESS_ROLE_APPLICATION, 0, &add_process_args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, -EINVAL);
  KUNIT_EXPECT_TRUE(test, agnocast_is_proc_exited(OTHER_PID));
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

void test_case_ipc_ns_add_process_without_memory(struct kunit * test)
{
  // Arrange
  fail_next_ns_alloc(test);

  // Act
  union ioctl_add_process_args args;
  const int ret =
    agnocast_ioctl_add_process(OTHER_PID, &other_ipc_ns, PROCESS_ROLE_APPLICATION, 0, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, -ENOMEM);
  expect_ns_alloc_failed(test);
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(OTHER_PID));
}

void test_case_ipc_ns_add_subscriber_without_memory(struct kunit * test)
{
  // Arrange
  agnocast_kunit_eventfd_reset();
  fail_next_ns_alloc(test);

  // Act
  union ioctl_add_subscriber_args args;
  const int ret = agnocast_ioctl_add_subscriber(
    TOPIC_NAME, &other_ipc_ns, NODE_NAME, "", OTHER_PID, 1, false, true, false, false, false, false,
    0, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, -ENOMEM);
  expect_ns_alloc_failed(test);
  // The eventfd context taken before the namespace lock is released on the failure path.
  KUNIT_EXPECT_EQ(test, agnocast_kunit_eventfd_slot_of(0)->get_count, 1);
  KUNIT_EXPECT_EQ(test, agnocast_kunit_eventfd_outstanding(), 0);
}

void test_case_ipc_ns_add_publisher_without_memory(struct kunit * test)
{
  // Arrange
  fail_next_ns_alloc(test);

  // Act
  union ioctl_add_publisher_args args;
  const int ret = agnocast_ioctl_add_publisher(
    TOPIC_NAME, &other_ipc_ns, NODE_NAME, "", OTHER_PID, 1, false, false, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, -ENOMEM);
  expect_ns_alloc_failed(test);
}

void test_case_ipc_ns_add_bridge_without_memory(struct kunit * test)
{
  // Arrange
  fail_next_ns_alloc(test);

  // Act
  struct ioctl_add_bridge_args args = {};
  const int ret = agnocast_ioctl_add_bridge(TOPIC_NAME, OTHER_PID, true, &other_ipc_ns, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, -ENOMEM);
  expect_ns_alloc_failed(test);
}

void test_case_ipc_ns_add_domain_bridge_without_memory(struct kunit * test)
{
  // Arrange
  fail_next_ns_alloc(test);

  // Act
  const int ret = agnocast_ioctl_add_domain_bridge(TOPIC_NAME, TOPIC_NAME, 1, 2, &other_ipc_ns);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, -ENOMEM);
  expect_ns_alloc_failed(test);
}

void test_case_ipc_ns_add_domain_bridge_prefix_without_memory(struct kunit * test)
{
  // Arrange
  fail_next_ns_alloc(test);

  // Act
  const int ret =
    agnocast_ioctl_add_domain_bridge_prefix("/kunit_test_prefix_", 1, 2, &other_ipc_ns);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, -ENOMEM);
  expect_ns_alloc_failed(test);
}

void test_case_ipc_ns_add_discovery_agent_without_memory(struct kunit * test)
{
  // Arrange
  fail_next_ns_alloc(test);

  // Act
  struct ioctl_add_discovery_agent_args args = {};
  const int ret = agnocast_ioctl_add_discovery_agent(AGENT_PID, &other_ipc_ns, 0, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, -ENOMEM);
  expect_ns_alloc_failed(test);
  KUNIT_EXPECT_FALSE(test, args.ret_owned_by_caller);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 0);
}

// Two namespaces whose keys share a bucket of the namespace table stay separate.
void test_case_ipc_ns_colliding_namespaces_are_separate(struct kunit * test)
{
  // Arrange
  const struct ipc_namespace * ns_a = (const struct ipc_namespace *)&collision_ns_keys[0];
  const struct ipc_namespace * ns_b = NULL;
  for (size_t i = 1; i < sizeof(collision_ns_keys); i++) {
    const struct ipc_namespace * key = (const struct ipc_namespace *)&collision_ns_keys[i];
    if (
      hash_min((unsigned long)key, AGNOCAST_NS_HASH_BITS) ==
      hash_min((unsigned long)ns_a, AGNOCAST_NS_HASH_BITS)) {
      ns_b = key;
      break;
    }
  }
  KUNIT_ASSERT_NOT_NULL(test, ns_b);
  // ns_b is added last, so looking up ns_a walks past it first.
  setup_publisher_in(test, ns_a, PID);
  const topic_local_id_t b_id = setup_publisher_in(test, ns_b, OTHER_PID);

  // Act
  const int ret = agnocast_ioctl_remove_publisher(TOPIC_NAME, ns_b, b_id);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, agnocast_get_topic_num(ns_b), 0);
  KUNIT_EXPECT_EQ(test, agnocast_get_topic_num(ns_a), 1);
  KUNIT_EXPECT_NOT_NULL(test, agnocast_ns_peek(ns_a));
}

// Two discovery agents whose pids share a bucket: the exit of one removes only that one.
void test_case_ipc_ns_colliding_agent_pids_exit_separately(struct kunit * test)
{
  // Arrange
  pid_t other_agent_pid = -1;
  for (pid_t candidate = AGENT_PID + 1; candidate < AGENT_PID + 1000; candidate++) {
    if (
      hash_min(candidate, DISCOVERY_AGENT_HASH_BITS) ==
      hash_min(AGENT_PID, DISCOVERY_AGENT_HASH_BITS)) {
      other_agent_pid = candidate;
      break;
    }
  }
  KUNIT_ASSERT_GT(test, other_agent_pid, 0);
  struct ioctl_add_discovery_agent_args args = {};
  KUNIT_ASSERT_EQ(test, agnocast_ioctl_add_discovery_agent(AGENT_PID, &other_ipc_ns, 0, &args), 0);
  // Added last, so the lookups for AGENT_PID walk past it first.
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(other_agent_pid, &other_ipc_ns, 1, &args), 0);

  // Act
  agnocast_process_exit_cleanup(AGENT_PID);

  // Assert
  bool exists = true;
  KUNIT_EXPECT_EQ(test, agnocast_ioctl_discovery_agent_exists(&other_ipc_ns, 0, &exists), 0);
  KUNIT_EXPECT_FALSE(test, exists);
  KUNIT_EXPECT_EQ(test, agnocast_ioctl_discovery_agent_exists(&other_ipc_ns, 1, &exists), 0);
  KUNIT_EXPECT_TRUE(test, exists);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);
}

// Two topics whose names share a bucket of the topic table stay separate.
void test_case_ipc_ns_colliding_topic_names_are_separate(struct kunit * test)
{
  // Arrange
  static char colliding_name[64];
  // Same key as get_topic_hash(): the name hash widened to unsigned long.
  const unsigned long bucket =
    hash_min((unsigned long)full_name_hash(NULL, TOPIC_NAME, strlen(TOPIC_NAME)), TOPIC_HASH_BITS);
  bool found = false;
  for (int i = 0; i < 100000 && !found; i++) {
    snprintf(colliding_name, sizeof(colliding_name), "%s_%d", TOPIC_NAME, i);
    found = hash_min(
              (unsigned long)full_name_hash(NULL, colliding_name, strlen(colliding_name)),
              TOPIC_HASH_BITS) == bucket;
  }
  KUNIT_ASSERT_TRUE(test, found);
  setup_publisher_in(test, current->nsproxy->ipc_ns, PID);
  union ioctl_add_publisher_args add_publisher_args;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_publisher(
      colliding_name, current->nsproxy->ipc_ns, NODE_NAME, "", PID, 1, false, false,
      &add_publisher_args),
    0);

  // Act
  union ioctl_get_publisher_num_args args;
  const int ret = agnocast_ioctl_get_publisher_num(TOPIC_NAME, current->nsproxy->ipc_ns, &args);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_EQ(test, args.ret_publisher_num, 1);
  KUNIT_EXPECT_EQ(test, agnocast_get_topic_num(current->nsproxy->ipc_ns), 2);
}

// Two bridges whose topic names share a bucket of the bridge table stay separate.
void test_case_ipc_ns_colliding_bridge_names_are_separate(struct kunit * test)
{
  // Arrange
  static char colliding_name[64];
  // Same key as find_bridge_info(): the 32-bit name hash.
  const u32 bucket =
    hash_min(full_name_hash(NULL, TOPIC_NAME, strlen(TOPIC_NAME)), TOPIC_HASH_BITS);
  bool found = false;
  for (int i = 0; i < 100000 && !found; i++) {
    snprintf(colliding_name, sizeof(colliding_name), "%s_%d", TOPIC_NAME, i);
    found =
      hash_min(full_name_hash(NULL, colliding_name, strlen(colliding_name)), TOPIC_HASH_BITS) ==
      bucket;
  }
  KUNIT_ASSERT_TRUE(test, found);
  struct ioctl_add_bridge_args args = {};
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_bridge(TOPIC_NAME, PID, true, current->nsproxy->ipc_ns, &args), 0);
  // Added last, so the lookup for TOPIC_NAME walks past it first.
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_bridge(colliding_name, OTHER_PID, true, current->nsproxy->ipc_ns, &args), 0);

  // Act
  const pid_t owner = agnocast_get_bridge_owner_pid(TOPIC_NAME, current->nsproxy->ipc_ns);

  // Assert
  KUNIT_EXPECT_EQ(test, owner, PID);
}

// An unlink daemon draining a pid that has no entry changes nothing.
void test_case_ipc_ns_daemon_drain_of_unknown_pid_is_noop(struct kunit * test)
{
  // Arrange
  setup_process_in(test, current->nsproxy->ipc_ns, DAEMON_PID, PROCESS_ROLE_UNLINK_DAEMON);

  // Act
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(current->nsproxy->ipc_ns, OTHER_PID, -1, &daemon_should_exit);

  // Assert
  KUNIT_EXPECT_TRUE(test, daemon_should_exit);
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(DAEMON_PID));
  KUNIT_EXPECT_NOT_NULL(test, agnocast_ns_peek(current->nsproxy->ipc_ns));
}

// A killed container's exited process must not hand its local pid to a later container.
void test_case_ipc_ns_exited_entry_of_other_pid_ns_is_removed_without_pid(struct kunit * test)
{
  // Arrange: its init has not exited yet when the namespace's state is retired.
  run_in_pid_ns(&live_pid_ns);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  run_in_pid_ns(NULL);

  // Act
  struct ioctl_get_exit_process_args get_exit_process_args = {};
  const pid_t global_pid = agnocast_ioctl_get_exit_process(&other_ipc_ns, &get_exit_process_args);

  // Assert
  KUNIT_EXPECT_EQ(test, global_pid, -1);
  KUNIT_EXPECT_EQ(test, get_exit_process_args.ret_pid, -1);
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(OTHER_PID));
}

// The daemon's drain loop stops at the first poll without a pid.
void test_case_ipc_ns_exited_entry_of_other_pid_ns_does_not_hide_own(struct kunit * test)
{
  // Arrange
  run_in_pid_ns(&live_pid_ns);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  run_in_pid_ns(NULL);
  setup_publisher_in(test, &other_ipc_ns, PID);
  agnocast_process_exit_cleanup(PID);

  // Act
  struct ioctl_get_exit_process_args first_args = {};
  const pid_t first = agnocast_ioctl_get_exit_process(&other_ipc_ns, &first_args);
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(&other_ipc_ns, first, -1, &daemon_should_exit);
  struct ioctl_get_exit_process_args second_args = {};
  const pid_t second = agnocast_ioctl_get_exit_process(&other_ipc_ns, &second_args);

  // Assert
  KUNIT_EXPECT_EQ(test, first, PID);
  KUNIT_EXPECT_EQ(test, first_args.ret_pid, PID);
  KUNIT_EXPECT_EQ(test, second, -1);
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(OTHER_PID));
}

// Entries of the caller's own PID namespace are drained with their local pids.
void test_case_ipc_ns_exited_entry_of_own_pid_ns_gets_pid(struct kunit * test)
{
  // Arrange
  run_in_pid_ns(&live_pid_ns);
  setup_publisher_in(test, &other_ipc_ns, PID);
  agnocast_process_exit_cleanup(PID);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);

  // Act: the daemon runs in live_pid_ns too.
  struct ioctl_get_exit_process_args first_args = {};
  const pid_t first = agnocast_ioctl_get_exit_process(&other_ipc_ns, &first_args);
  bool daemon_should_exit = false;
  agnocast_commit_exit_process(&other_ipc_ns, first, -1, &daemon_should_exit);
  struct ioctl_get_exit_process_args second_args = {};
  const pid_t second = agnocast_ioctl_get_exit_process(&other_ipc_ns, &second_args);
  agnocast_commit_exit_process(&other_ipc_ns, second, -1, &daemon_should_exit);
  run_in_pid_ns(NULL);

  // Assert
  KUNIT_EXPECT_EQ(test, first_args.ret_pid, first);
  KUNIT_EXPECT_EQ(test, second_args.ret_pid, second);
  KUNIT_EXPECT_EQ(test, first + second, PID + OTHER_PID);
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(PID));
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(OTHER_PID));
}

void test_case_ipc_ns_process_exiting_after_pid_ns_init_is_removed(struct kunit * test)
{
  // Arrange
  run_in_pid_ns(&dead_pid_ns);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  run_in_pid_ns(NULL);

  // Act: what the exit worker does for the process.
  agnocast_process_exit_cleanup(OTHER_PID);
  agnocast_remove_exited_process_info_of_dead_pid_ns();

  // Assert
  KUNIT_EXPECT_NULL(test, agnocast_ns_peek(&other_ipc_ns));
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(OTHER_PID));
}

void test_case_ipc_ns_exited_entries_removed_when_pid_ns_init_exits(struct kunit * test)
{
  // Arrange
  static struct pid_namespace pid_ns;
  pid_ns.pid_allocated = PIDNS_ADDING;
  run_in_pid_ns(&pid_ns);
  setup_publisher_in(test, &other_ipc_ns, OTHER_PID);
  agnocast_process_exit_cleanup(OTHER_PID);
  setup_process_in(test, &other_ipc_ns, SIBLING_PID, PROCESS_ROLE_APPLICATION);
  run_in_pid_ns(NULL);
  setup_publisher_in(test, current->nsproxy->ipc_ns, PID);
  agnocast_process_exit_cleanup(PID);

  agnocast_remove_exited_process_info_of_dead_pid_ns();
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(OTHER_PID));

  // Act
  pid_ns.pid_allocated = 0;
  agnocast_remove_exited_process_info_of_dead_pid_ns();

  // Assert: a process still alive is left to its own exit cleanup.
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(OTHER_PID));
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(SIBLING_PID));
  KUNIT_EXPECT_FALSE(test, agnocast_is_proc_exited(SIBLING_PID));
  KUNIT_EXPECT_TRUE(test, agnocast_is_proc_exited(PID));
}
