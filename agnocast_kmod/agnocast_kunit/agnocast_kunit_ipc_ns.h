/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#pragma once
#include <kunit/test.h>

#define TEST_CASES_IPC_NS                                                             \
  KUNIT_CASE(test_case_ipc_ns_same_topic_name_is_separate),                           \
    KUNIT_CASE(test_case_ipc_ns_exit_cleans_up_only_own_namespace),                   \
    KUNIT_CASE(test_case_ipc_ns_write_lock_leaves_other_namespace_free),              \
    KUNIT_CASE(test_case_ipc_ns_retired_once_unlink_daemon_leaves),                   \
    KUNIT_CASE(test_case_ipc_ns_retired_when_unlink_daemon_dies),                     \
    KUNIT_CASE(test_case_ipc_ns_exited_entry_drained_after_retirement),               \
    KUNIT_CASE(test_case_ipc_ns_exited_entry_drain_without_memory),                   \
    KUNIT_CASE(test_case_ipc_ns_alloc_failure_uses_state_created_meanwhile),          \
    KUNIT_CASE(test_case_ipc_ns_lost_creation_race_uses_winner),                      \
    KUNIT_CASE(test_case_ipc_ns_lock_after_retirement_is_refused),                    \
    KUNIT_CASE(test_case_ipc_ns_exited_entry_keeps_pid_after_retirement),             \
    KUNIT_CASE(test_case_ipc_ns_agent_reusing_stale_pid_is_removed),                  \
    KUNIT_CASE(test_case_ipc_ns_exited_entry_kept_when_other_namespace_drains),       \
    KUNIT_CASE(test_case_ipc_ns_drain_of_unknown_pid_is_noop),                        \
    KUNIT_CASE(test_case_ipc_ns_daemon_drain_ignores_other_namespace),                \
    KUNIT_CASE(test_case_ipc_ns_idle_poll_keeps_daemon_of_other_namespace),           \
    KUNIT_CASE(test_case_ipc_ns_daemon_exits_despite_other_namespace),                \
    KUNIT_CASE(test_case_ipc_ns_bridge_shutdown_despite_other_namespace),             \
    KUNIT_CASE(test_case_ipc_ns_agent_exits_despite_other_namespace),                 \
    KUNIT_CASE(test_case_ipc_ns_agent_exit_keeps_agent_of_other_namespace),           \
    KUNIT_CASE(test_case_ipc_ns_agent_of_other_namespace_is_not_found),               \
    KUNIT_CASE(test_case_ipc_ns_queries_without_state_report_nothing),                \
    KUNIT_CASE(test_case_ipc_ns_removal_without_state_fails),                         \
    KUNIT_CASE(test_case_ipc_ns_bridge_shutdown_without_state),                       \
    KUNIT_CASE(test_case_ipc_ns_agent_without_state_should_exit),                     \
    KUNIT_CASE(test_case_ipc_ns_idle_poll_of_unregistered_caller),                    \
    KUNIT_CASE(test_case_ipc_ns_bridge_shutdown_notify_after_retirement),             \
    KUNIT_CASE(test_case_ipc_ns_add_process_without_memory),                          \
    KUNIT_CASE(test_case_ipc_ns_add_subscriber_without_memory),                       \
    KUNIT_CASE(test_case_ipc_ns_add_publisher_without_memory),                        \
    KUNIT_CASE(test_case_ipc_ns_add_bridge_without_memory),                           \
    KUNIT_CASE(test_case_ipc_ns_add_domain_bridge_without_memory),                    \
    KUNIT_CASE(test_case_ipc_ns_add_domain_bridge_prefix_without_memory),             \
    KUNIT_CASE(test_case_ipc_ns_add_discovery_agent_without_memory),                  \
    KUNIT_CASE(test_case_ipc_ns_colliding_namespaces_are_separate),                   \
    KUNIT_CASE(test_case_ipc_ns_colliding_agent_pids_exit_separately),                \
    KUNIT_CASE(test_case_ipc_ns_colliding_topic_names_are_separate),                  \
    KUNIT_CASE(test_case_ipc_ns_colliding_bridge_names_are_separate),                 \
    KUNIT_CASE(test_case_ipc_ns_daemon_drain_of_unknown_pid_is_noop),                 \
    KUNIT_CASE(test_case_ipc_ns_exited_entry_of_other_pid_ns_is_removed_without_pid), \
    KUNIT_CASE(test_case_ipc_ns_exited_entry_of_other_pid_ns_does_not_hide_own),      \
    KUNIT_CASE(test_case_ipc_ns_exited_entry_of_own_pid_ns_gets_pid),                 \
    KUNIT_CASE(test_case_ipc_ns_process_whose_pid_ns_init_exited_is_removed_at_exit), \
    KUNIT_CASE(test_case_ipc_ns_exited_entries_removed_when_pid_ns_init_exits)

void agnocast_kunit_ns_alloc_reset(void);
void agnocast_kunit_pid_ns_reset(void);

void test_case_ipc_ns_same_topic_name_is_separate(struct kunit * test);
void test_case_ipc_ns_exit_cleans_up_only_own_namespace(struct kunit * test);
void test_case_ipc_ns_write_lock_leaves_other_namespace_free(struct kunit * test);
void test_case_ipc_ns_retired_once_unlink_daemon_leaves(struct kunit * test);
void test_case_ipc_ns_retired_when_unlink_daemon_dies(struct kunit * test);
void test_case_ipc_ns_exited_entry_drained_after_retirement(struct kunit * test);
void test_case_ipc_ns_exited_entry_drain_without_memory(struct kunit * test);
void test_case_ipc_ns_alloc_failure_uses_state_created_meanwhile(struct kunit * test);
void test_case_ipc_ns_lost_creation_race_uses_winner(struct kunit * test);
void test_case_ipc_ns_lock_after_retirement_is_refused(struct kunit * test);
void test_case_ipc_ns_exited_entry_keeps_pid_after_retirement(struct kunit * test);
void test_case_ipc_ns_agent_reusing_stale_pid_is_removed(struct kunit * test);
void test_case_ipc_ns_exited_entry_kept_when_other_namespace_drains(struct kunit * test);
void test_case_ipc_ns_drain_of_unknown_pid_is_noop(struct kunit * test);
void test_case_ipc_ns_daemon_drain_ignores_other_namespace(struct kunit * test);
void test_case_ipc_ns_idle_poll_keeps_daemon_of_other_namespace(struct kunit * test);
void test_case_ipc_ns_daemon_exits_despite_other_namespace(struct kunit * test);
void test_case_ipc_ns_bridge_shutdown_despite_other_namespace(struct kunit * test);
void test_case_ipc_ns_agent_exits_despite_other_namespace(struct kunit * test);
void test_case_ipc_ns_agent_exit_keeps_agent_of_other_namespace(struct kunit * test);
void test_case_ipc_ns_agent_of_other_namespace_is_not_found(struct kunit * test);
void test_case_ipc_ns_queries_without_state_report_nothing(struct kunit * test);
void test_case_ipc_ns_removal_without_state_fails(struct kunit * test);
void test_case_ipc_ns_bridge_shutdown_without_state(struct kunit * test);
void test_case_ipc_ns_agent_without_state_should_exit(struct kunit * test);
void test_case_ipc_ns_idle_poll_of_unregistered_caller(struct kunit * test);
void test_case_ipc_ns_bridge_shutdown_notify_after_retirement(struct kunit * test);
void test_case_ipc_ns_add_process_without_memory(struct kunit * test);
void test_case_ipc_ns_add_subscriber_without_memory(struct kunit * test);
void test_case_ipc_ns_add_publisher_without_memory(struct kunit * test);
void test_case_ipc_ns_add_bridge_without_memory(struct kunit * test);
void test_case_ipc_ns_add_domain_bridge_without_memory(struct kunit * test);
void test_case_ipc_ns_add_domain_bridge_prefix_without_memory(struct kunit * test);
void test_case_ipc_ns_add_discovery_agent_without_memory(struct kunit * test);
void test_case_ipc_ns_colliding_namespaces_are_separate(struct kunit * test);
void test_case_ipc_ns_colliding_agent_pids_exit_separately(struct kunit * test);
void test_case_ipc_ns_colliding_topic_names_are_separate(struct kunit * test);
void test_case_ipc_ns_colliding_bridge_names_are_separate(struct kunit * test);
void test_case_ipc_ns_daemon_drain_of_unknown_pid_is_noop(struct kunit * test);
void test_case_ipc_ns_exited_entry_of_other_pid_ns_is_removed_without_pid(struct kunit * test);
void test_case_ipc_ns_exited_entry_of_other_pid_ns_does_not_hide_own(struct kunit * test);
void test_case_ipc_ns_exited_entry_of_own_pid_ns_gets_pid(struct kunit * test);
void test_case_ipc_ns_process_whose_pid_ns_init_exited_is_removed_at_exit(struct kunit * test);
void test_case_ipc_ns_exited_entries_removed_when_pid_ns_init_exits(struct kunit * test);
