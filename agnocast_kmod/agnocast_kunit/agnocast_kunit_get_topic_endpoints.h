/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#pragma once
#include <kunit/test.h>

#define TEST_CASES_GET_TOPIC_ENDPOINTS                                       \
  KUNIT_CASE(test_case_get_topic_endpoints_publisher_and_subscriber),        \
    KUNIT_CASE(test_case_get_topic_endpoints_topic_not_found),               \
    KUNIT_CASE(test_case_get_topic_endpoints_buffer_too_small),              \
    KUNIT_CASE(test_case_get_topic_endpoints_leave_out_a_removed_publisher), \
    KUNIT_CASE(test_case_get_topic_endpoints_leave_out_an_exited_publisher)

void test_case_get_topic_endpoints_publisher_and_subscriber(struct kunit * test);
void test_case_get_topic_endpoints_topic_not_found(struct kunit * test);
void test_case_get_topic_endpoints_buffer_too_small(struct kunit * test);
void test_case_get_topic_endpoints_leave_out_a_removed_publisher(struct kunit * test);
void test_case_get_topic_endpoints_leave_out_an_exited_publisher(struct kunit * test);
