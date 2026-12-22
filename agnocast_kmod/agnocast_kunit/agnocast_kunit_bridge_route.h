/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#pragma once
#include <kunit/test.h>

#define TEST_CASES_BRIDGE_ROUTE                                                          \
  KUNIT_CASE(test_case_bridge_route_rejects_a_non_bridge_endpoint),                      \
    KUNIT_CASE(test_case_bridge_route_only_from_the_endpoint_owner),                     \
    KUNIT_CASE(test_case_bridge_paused_subscriber_not_counted),                          \
    KUNIT_CASE(test_case_bridge_route_by_qos_takes_only_its_group),                      \
    KUNIT_CASE(test_case_bridge_publisher_route_by_qos_reaches_only_its_group),          \
    KUNIT_CASE(test_case_bridge_subscriber_added_paused),                                \
    KUNIT_CASE(test_case_bridge_route_pause_and_resume_volatile),                        \
    KUNIT_CASE(test_case_bridge_route_resume_transient_local_hands_the_latest),          \
    KUNIT_CASE(test_case_bridge_route_resume_wakes_a_transient_local_subscriber),        \
    KUNIT_CASE(test_case_bridge_route_resume_takes_what_came_while_paused),              \
    KUNIT_CASE(test_case_bridge_route_resume_skips_a_held_entry),                        \
    KUNIT_CASE(test_case_bridge_qos_only_from_the_endpoint_owner),                       \
    KUNIT_CASE(test_case_bridge_qos_rejects_a_non_bridge_endpoint),                      \
    KUNIT_CASE(test_case_bridge_qos_rejects_a_depth_over_the_cap),                       \
    KUNIT_CASE(test_case_bridge_qos_rejects_zero_depth),                                 \
    KUNIT_CASE(test_case_bridge_qos_keeps_a_subscriber_durability),                      \
    KUNIT_CASE(test_case_bridge_qos_on_a_publisher),                                     \
    KUNIT_CASE(test_case_bridge_qos_deeper_subscriber_takes_more_of_the_latest),         \
    KUNIT_CASE(test_case_bridge_qos_deeper_publisher_keeps_more_for_a_later_subscriber), \
    KUNIT_CASE(test_case_bridge_subscriber_skips_a_removed_publisher),                   \
    KUNIT_CASE(test_case_bridge_route_publisher_counts_its_groups_ros2_subscribers),     \
    KUNIT_CASE(test_case_bridge_route_subscriber_counts_its_groups_ros2_publishers),     \
    KUNIT_CASE(test_case_bridge_history_per_publisher),                                  \
    KUNIT_CASE(test_case_bridge_history_per_publisher_across_receives),                  \
    KUNIT_CASE(test_case_bridge_writer_matched_counts_ros2_subscribers),                 \
    KUNIT_CASE(test_case_bridge_route_subscriber_leaves_out_an_exited_bridges_ros2_publishers)

void test_case_bridge_route_rejects_a_non_bridge_endpoint(struct kunit * test);
void test_case_bridge_route_only_from_the_endpoint_owner(struct kunit * test);
void test_case_bridge_paused_subscriber_not_counted(struct kunit * test);
void test_case_bridge_route_by_qos_takes_only_its_group(struct kunit * test);
void test_case_bridge_publisher_route_by_qos_reaches_only_its_group(struct kunit * test);
void test_case_bridge_subscriber_added_paused(struct kunit * test);
void test_case_bridge_route_pause_and_resume_volatile(struct kunit * test);
void test_case_bridge_route_resume_transient_local_hands_the_latest(struct kunit * test);
void test_case_bridge_route_resume_wakes_a_transient_local_subscriber(struct kunit * test);
void test_case_bridge_route_resume_takes_what_came_while_paused(struct kunit * test);
void test_case_bridge_route_resume_skips_a_held_entry(struct kunit * test);
void test_case_bridge_qos_only_from_the_endpoint_owner(struct kunit * test);
void test_case_bridge_qos_rejects_a_non_bridge_endpoint(struct kunit * test);
void test_case_bridge_qos_rejects_a_depth_over_the_cap(struct kunit * test);
void test_case_bridge_qos_rejects_zero_depth(struct kunit * test);
void test_case_bridge_qos_keeps_a_subscriber_durability(struct kunit * test);
void test_case_bridge_qos_on_a_publisher(struct kunit * test);
void test_case_bridge_qos_deeper_subscriber_takes_more_of_the_latest(struct kunit * test);
void test_case_bridge_qos_deeper_publisher_keeps_more_for_a_later_subscriber(struct kunit * test);
void test_case_bridge_subscriber_skips_a_removed_publisher(struct kunit * test);
void test_case_bridge_route_publisher_counts_its_groups_ros2_subscribers(struct kunit * test);
void test_case_bridge_route_subscriber_counts_its_groups_ros2_publishers(struct kunit * test);
void test_case_bridge_history_per_publisher(struct kunit * test);
void test_case_bridge_history_per_publisher_across_receives(struct kunit * test);
void test_case_bridge_writer_matched_counts_ros2_subscribers(struct kunit * test);
void test_case_bridge_route_subscriber_leaves_out_an_exited_bridges_ros2_publishers(
  struct kunit * test);
