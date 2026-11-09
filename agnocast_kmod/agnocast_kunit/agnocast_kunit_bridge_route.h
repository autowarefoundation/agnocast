/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#pragma once
#include <kunit/test.h>

#define TEST_CASES_BRIDGE_ROUTE                                                       \
  KUNIT_CASE(test_case_bridge_route_rejects_a_non_bridge_endpoint),                   \
    KUNIT_CASE(test_case_bridge_route_only_from_the_endpoint_owner),                  \
    KUNIT_CASE(test_case_bridge_qos_only_from_the_endpoint_owner),                    \
    KUNIT_CASE(test_case_bridge_qos_rejects_zero_depth),                              \
    KUNIT_CASE(test_case_bridge_route_by_qos_takes_only_its_group),                   \
    KUNIT_CASE(test_case_bridge_route_pause_and_resume_volatile),                     \
    KUNIT_CASE(test_case_bridge_route_resume_transient_local_takes_the_latest_again), \
    KUNIT_CASE(test_case_topic_endpoints_of_a_missing_topic),                         \
    KUNIT_CASE(test_case_topic_endpoints_buffer_too_small)

void test_case_bridge_route_rejects_a_non_bridge_endpoint(struct kunit * test);
void test_case_bridge_route_only_from_the_endpoint_owner(struct kunit * test);
void test_case_bridge_qos_only_from_the_endpoint_owner(struct kunit * test);
void test_case_bridge_qos_rejects_zero_depth(struct kunit * test);
void test_case_bridge_route_by_qos_takes_only_its_group(struct kunit * test);
void test_case_bridge_route_pause_and_resume_volatile(struct kunit * test);
void test_case_bridge_route_resume_transient_local_takes_the_latest_again(struct kunit * test);
void test_case_topic_endpoints_of_a_missing_topic(struct kunit * test);
void test_case_topic_endpoints_buffer_too_small(struct kunit * test);
