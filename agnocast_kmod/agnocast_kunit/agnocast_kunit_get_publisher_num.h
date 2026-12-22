/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#pragma once
#include <kunit/test.h>

#define TEST_CASES_GET_PUBLISHER_NUM                                                            \
  KUNIT_CASE(test_case_get_publisher_num_normal), KUNIT_CASE(test_case_get_publisher_num_many), \
    KUNIT_CASE(test_case_get_publisher_num_different_topic),                                    \
    KUNIT_CASE(test_case_get_publisher_num_with_exit),                                          \
    KUNIT_CASE(test_case_get_publisher_num_no_publisher),                                       \
    KUNIT_CASE(test_case_get_publisher_num_bridge_not_counted),                                 \
    KUNIT_CASE(test_case_get_publisher_num_ros2_publisher_num),                                 \
    KUNIT_CASE(test_case_get_publisher_num_unknown_topic),                                      \
    KUNIT_CASE(test_case_get_publisher_num_removed_publisher_kept_for_a_reference),             \
    KUNIT_CASE(test_case_get_publisher_num_exited_publisher_kept_for_a_reference)

void test_case_get_publisher_num_normal(struct kunit * test);
void test_case_get_publisher_num_many(struct kunit * test);
void test_case_get_publisher_num_different_topic(struct kunit * test);
void test_case_get_publisher_num_with_exit(struct kunit * test);
void test_case_get_publisher_num_no_publisher(struct kunit * test);
void test_case_get_publisher_num_bridge_not_counted(struct kunit * test);
void test_case_get_publisher_num_ros2_publisher_num(struct kunit * test);
void test_case_get_publisher_num_unknown_topic(struct kunit * test);
void test_case_get_publisher_num_removed_publisher_kept_for_a_reference(struct kunit * test);
void test_case_get_publisher_num_exited_publisher_kept_for_a_reference(struct kunit * test);
