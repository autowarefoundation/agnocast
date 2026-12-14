/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#pragma once
#include <kunit/test.h>

#define TEST_CASES_GET_SUBSCRIBER_NUM                                                             \
  KUNIT_CASE(test_case_get_subscriber_num_normal), KUNIT_CASE(test_case_get_subscriber_num_many), \
    KUNIT_CASE(test_case_get_subscriber_num_different_topic),                                     \
    KUNIT_CASE(test_case_get_subscriber_num_with_exit),                                           \
    KUNIT_CASE(test_case_get_subscriber_num_no_subscriber),                                       \
    KUNIT_CASE(test_case_get_subscriber_num_include_ros2),                                        \
    KUNIT_CASE(test_case_get_subscriber_num_bridge_counted_apart),                                \
    KUNIT_CASE(test_case_get_subscriber_num_intra_process),                                       \
    KUNIT_CASE(test_case_get_subscriber_num_other_domain),                                        \
    KUNIT_CASE(test_case_get_subscriber_num_other_domain_reversed_pair),                          \
    KUNIT_CASE(test_case_get_subscriber_num_other_domain_undelivered),                            \
    KUNIT_CASE(test_case_get_subscriber_num_other_domain_bridge_not_counted),                     \
    KUNIT_CASE(test_case_get_subscriber_num_same_domain_bridge_still_counted),                    \
    KUNIT_CASE(test_case_get_subscriber_num_unknown_topic)

void test_case_get_subscriber_num_normal(struct kunit * test);
void test_case_get_subscriber_num_many(struct kunit * test);
void test_case_get_subscriber_num_different_topic(struct kunit * test);
void test_case_get_subscriber_num_with_exit(struct kunit * test);
void test_case_get_subscriber_num_no_subscriber(struct kunit * test);
void test_case_get_subscriber_num_include_ros2(struct kunit * test);
void test_case_get_subscriber_num_bridge_counted_apart(struct kunit * test);
void test_case_get_subscriber_num_intra_process(struct kunit * test);
void test_case_get_subscriber_num_other_domain(struct kunit * test);
void test_case_get_subscriber_num_other_domain_reversed_pair(struct kunit * test);
void test_case_get_subscriber_num_other_domain_undelivered(struct kunit * test);
void test_case_get_subscriber_num_other_domain_bridge_not_counted(struct kunit * test);
void test_case_get_subscriber_num_same_domain_bridge_still_counted(struct kunit * test);
void test_case_get_subscriber_num_unknown_topic(struct kunit * test);
