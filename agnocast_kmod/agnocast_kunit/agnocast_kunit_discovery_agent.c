// SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause
#include "agnocast_kunit_discovery_agent.h"

#include "../agnocast.h"

#include <kunit/test.h>
#include <linux/delay.h>

static pid_t pid = 1000;

// The first agent to claim a (ns, domain) wins and is recorded.
void test_case_discovery_agent_register_first_wins(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(pid++, current->nsproxy->ipc_ns, 10, &reg), 0);
  KUNIT_EXPECT_TRUE(test, reg.ret_owned_by_caller);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);
}

// A second claim on the same (ns, domain) loses; the registry keeps exactly one agent.
void test_case_discovery_agent_register_duplicate_loses(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  struct ioctl_add_discovery_agent_args first;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(pid++, current->nsproxy->ipc_ns, 11, &first), 0);
  KUNIT_EXPECT_TRUE(test, first.ret_owned_by_caller);

  struct ioctl_add_discovery_agent_args second;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(pid++, current->nsproxy->ipc_ns, 11, &second), 0);
  KUNIT_EXPECT_FALSE(test, second.ret_owned_by_caller);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);
}

// agnocastlib claims in a forked child and then execs the agent, which keeps the pid, so the
// agent's own claim lands on a slot it already holds and has to win rather than be told to exit.
void test_case_discovery_agent_same_pid_reclaim_wins(struct kunit * test)
{
  // Arrange
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  const pid_t agent_pid = pid++;
  struct ioctl_add_discovery_agent_args claimed;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_pid, current->nsproxy->ipc_ns, 20, &claimed), 0);
  KUNIT_ASSERT_TRUE(test, claimed.ret_owned_by_caller);

  // Act
  struct ioctl_add_discovery_agent_args reclaimed;
  int ret = agnocast_ioctl_add_discovery_agent(agent_pid, current->nsproxy->ipc_ns, 20, &reclaimed);

  // Assert
  KUNIT_EXPECT_EQ(test, ret, 0);
  KUNIT_EXPECT_TRUE(test, reclaimed.ret_owned_by_caller);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);  // re-claimed, not a second entry
}

// The fork gate reflects agent registration, not the process count: a live process alone does
// not make the agent "exist"; registering one does.
void test_case_discovery_agent_exist_reflects_registration(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  union ioctl_add_process_args before;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_process(
      pid++, current->nsproxy->ipc_ns, PROCESS_ROLE_APPLICATION, 12, &before),
    0);
  KUNIT_EXPECT_FALSE(test, before.ret_discovery_agent_exist);  // process alive, no agent yet

  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(pid++, current->nsproxy->ipc_ns, 12, &reg), 0);

  union ioctl_add_process_args after;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_process(
      pid++, current->nsproxy->ipc_ns, PROCESS_ROLE_APPLICATION, 12, &after),
    0);
  KUNIT_EXPECT_TRUE(test, after.ret_discovery_agent_exist);  // now an agent is registered
}

// commit on an empty domain deregisters the agent and tells it to exit.
void test_case_discovery_agent_commit_exit_when_idle(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  const pid_t agent_pid = pid++;
  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_pid, current->nsproxy->ipc_ns, 13, &reg), 0);

  bool should_exit = false;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_discovery_agent_should_exit(
      agent_pid, current->nsproxy->ipc_ns, 13, true, &should_exit),
    0);
  KUNIT_EXPECT_TRUE(test, should_exit);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 0);  // deregistered
}

// commit is vetoed while the domain still has a live process; the agent stays registered.
void test_case_discovery_agent_commit_exit_vetoed_when_busy(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  const pid_t agent_pid = pid++;
  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_pid, current->nsproxy->ipc_ns, 14, &reg), 0);

  union ioctl_add_process_args proc;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_process(
      pid++, current->nsproxy->ipc_ns, PROCESS_ROLE_APPLICATION, 14, &proc),
    0);

  bool should_exit = true;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_discovery_agent_should_exit(
      agent_pid, current->nsproxy->ipc_ns, 14, true, &should_exit),
    0);
  KUNIT_EXPECT_FALSE(test, should_exit);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);  // retained
}

// The agent has no proc_info, so its liveness must be wired into the exit pipeline: its pid is an
// agnocast pid while registered, and the exit cleanup drains its registry entry.
void test_case_discovery_agent_reaped_on_exit(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  const pid_t agent_pid = pid++;
  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_pid, current->nsproxy->ipc_ns, 15, &reg), 0);
  KUNIT_EXPECT_TRUE(test, is_agnocast_pid(agent_pid));

  agnocast_enqueue_exit_pid(agent_pid);
  msleep(20);  // let exit_worker_thread run agnocast_process_exit_cleanup
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 0);
  KUNIT_EXPECT_FALSE(test, is_agnocast_pid(agent_pid));
}

// The orphan race the whole registry exists to close: the agent's final exit (commit) and a new
// process's add_process are serialized, so the domain never ends up with live processes and no
// agent. Here commit wins first, then a new process spawns a replacement that registers cleanly.
void test_case_discovery_agent_orphan_race(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  const pid_t agent_a = pid++;
  struct ioctl_add_discovery_agent_args reg_a;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_a, current->nsproxy->ipc_ns, 16, &reg_a), 0);

  bool should_exit = false;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_discovery_agent_should_exit(
      agent_a, current->nsproxy->ipc_ns, 16, true, &should_exit),
    0);
  KUNIT_ASSERT_TRUE(test, should_exit);  // idle domain -> A deregisters

  union ioctl_add_process_args p2;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_process(pid++, current->nsproxy->ipc_ns, PROCESS_ROLE_APPLICATION, 16, &p2),
    0);
  KUNIT_EXPECT_FALSE(test, p2.ret_discovery_agent_exist);  // A is gone -> P2 must spawn one

  const pid_t agent_b = pid++;
  struct ioctl_add_discovery_agent_args reg_b;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_b, current->nsproxy->ipc_ns, 16, &reg_b), 0);
  KUNIT_EXPECT_TRUE(test, reg_b.ret_owned_by_caller);            // replacement wins
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);  // exactly one agent, no orphan
}

// The read-only liveness ioctl (backing the CLI status verb) reflects registration per domain.
void test_case_discovery_agent_exists_ioctl(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  bool exists = true;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_discovery_agent_exists(current->nsproxy->ipc_ns, 17, &exists), 0);
  KUNIT_EXPECT_FALSE(test, exists);  // none registered

  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(pid++, current->nsproxy->ipc_ns, 17, &reg), 0);

  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_discovery_agent_exists(current->nsproxy->ipc_ns, 17, &exists), 0);
  KUNIT_EXPECT_TRUE(test, exists);  // registered in domain 17

  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_discovery_agent_exists(current->nsproxy->ipc_ns, 18, &exists), 0);
  KUNIT_EXPECT_FALSE(test, exists);  // a different domain
}

// An exited-but-not-yet-drained process must not veto the commit: it lingers in proc_info_htable
// until the unlink daemon reaps it, but get_alive_process_num_in_domain() skips ->exited entries,
// so the domain reads empty and the agent is allowed to exit.
void test_case_discovery_agent_commit_ignores_exited_process(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  const pid_t agent_pid = pid++;
  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_pid, current->nsproxy->ipc_ns, 19, &reg), 0);

  const pid_t app_pid = pid++;
  union ioctl_add_process_args app;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_process(
      app_pid, current->nsproxy->ipc_ns, PROCESS_ROLE_APPLICATION, 19, &app),
    0);

  agnocast_enqueue_exit_pid(app_pid);
  msleep(20);  // let exit_worker_thread mark it exited (still present, not yet drained)
  KUNIT_ASSERT_TRUE(test, agnocast_is_proc_exited(app_pid));

  bool should_exit = false;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_discovery_agent_should_exit(
      agent_pid, current->nsproxy->ipc_ns, 19, true, &should_exit),
    0);
  KUNIT_EXPECT_TRUE(test, should_exit);                          // exited process does not veto
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 0);  // agent deregistered
}

// The idle poll (commit == false) reports an empty domain but leaves the agent registered.
void test_case_discovery_agent_poll_reports_idle(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  const pid_t agent_pid = pid++;
  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_pid, current->nsproxy->ipc_ns, 21, &reg), 0);

  bool should_exit = false;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_discovery_agent_should_exit(
      agent_pid, current->nsproxy->ipc_ns, 21, false, &should_exit),
    0);
  KUNIT_EXPECT_TRUE(test, should_exit);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);  // retained
}

// The idle poll reports a live process in the domain.
void test_case_discovery_agent_poll_reports_busy(struct kunit * test)
{
  KUNIT_ASSERT_EQ(test, agnocast_get_discovery_agent_num(), 0);

  const pid_t agent_pid = pid++;
  struct ioctl_add_discovery_agent_args reg;
  KUNIT_ASSERT_EQ(
    test, agnocast_ioctl_add_discovery_agent(agent_pid, current->nsproxy->ipc_ns, 22, &reg), 0);

  union ioctl_add_process_args proc;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_add_process(
      pid++, current->nsproxy->ipc_ns, PROCESS_ROLE_APPLICATION, 22, &proc),
    0);

  bool should_exit = true;
  KUNIT_ASSERT_EQ(
    test,
    agnocast_ioctl_discovery_agent_should_exit(
      agent_pid, current->nsproxy->ipc_ns, 22, false, &should_exit),
    0);
  KUNIT_EXPECT_FALSE(test, should_exit);
  KUNIT_EXPECT_EQ(test, agnocast_get_discovery_agent_num(), 1);  // retained
}
