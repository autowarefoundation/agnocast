/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#pragma once
#include <kunit/test.h>

#define TEST_CASES_GET_NODE_PUBLISHER_TOPICS                                          \
  KUNIT_CASE(test_case_get_node_pub_topics_exact_match),                              \
    KUNIT_CASE(test_case_get_node_pub_topics_prefix_no_match),                        \
    KUNIT_CASE(test_case_get_node_pub_topics_buffer_size_exceeded),                   \
    KUNIT_CASE(test_case_get_node_pub_topics_removed_publisher_kept_for_a_reference), \
    KUNIT_CASE(test_case_get_node_pub_topics_exited_publisher_kept_for_a_reference)

void test_case_get_node_pub_topics_exact_match(struct kunit * test);
void test_case_get_node_pub_topics_prefix_no_match(struct kunit * test);
void test_case_get_node_pub_topics_buffer_size_exceeded(struct kunit * test);
void test_case_get_node_pub_topics_removed_publisher_kept_for_a_reference(struct kunit * test);
void test_case_get_node_pub_topics_exited_publisher_kept_for_a_reference(struct kunit * test);
