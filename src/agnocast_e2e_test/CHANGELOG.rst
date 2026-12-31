^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package agnocast_e2e_test
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.0.0 (2026-12-24)
------------------
* feat(agnocastlib): add a static bridge config to make topics wait for the other side and to set their ROS 2 QoS (`#1756 <https://github.com/tier4/agnocast/issues/1756>`_)
* feat(agnocast_kmod, agnocastlib)[needs minor version update]: follow the other side's depth in the service bridges and bridge the parameter services up front (`#1752 <https://github.com/tier4/agnocast/issues/1752>`_)
* feat(agnocastlib): add set_callback_group_name for stable callback group IDs (`#1759 <https://github.com/tier4/agnocast/issues/1759>`_)
* feat(agnocast_kmod, agnocastlib)[needs minor version update]: bridge each QoS group of a topic apart (`#1749 <https://github.com/tier4/agnocast/issues/1749>`_)
* refactor: replace ament_target_dependencies with target_link_libraries (`#1730 <https://github.com/tier4/agnocast/issues/1730>`_)
* style: adopt Ruff for Python linting and formatting (`#1729 <https://github.com/tier4/agnocast/issues/1729>`_)
* fix(agnocast_cie_thread_configurator): spin one executor per rclcpp context (`#1718 <https://github.com/tier4/agnocast/issues/1718>`_)
* ci: speed-up kmod-integration-test by splitting the tests and applying ccache (`#1690 <https://github.com/tier4/agnocast/issues/1690>`_)
* fix(cie): avoid data race on node_wrappers\_ in the callback group monitor (`#1713 <https://github.com/tier4/agnocast/issues/1713>`_)
* feat(e2e_tests): enhance 2to2 test script with parallel execution and cleanup handling (`#1695 <https://github.com/tier4/agnocast/issues/1695>`_)

2.4.2 (2026-11-11)
------------------
* fix(cie): retry child cancellation until executor thread exits (`#1684 <https://github.com/tier4/agnocast/issues/1684>`_)
* fix(agnocast_components): fire Agnocast timers in timer-only callback groups (`#1672 <https://github.com/tier4/agnocast/issues/1672>`_)

2.4.1 (2026-09-25)
------------------
* fix(agnocastlib): count same-process subscribers like rclcpp does (`#1613 <https://github.com/tier4/agnocast/issues/1613>`_)

2.4.0 (2026-09-01)
------------------
* feat(agnocastlib): add create_take_subscription() factories (`#1581 <https://github.com/tier4/agnocast/issues/1581>`_)
* feat(agnocast_cie_thread_configurator): apply kernel thread and IRQ configs with reapply support (`#1546 <https://github.com/tier4/agnocast/issues/1546>`_)
* test(e2e_test): add e2e service tests (`#1476 <https://github.com/tier4/agnocast/issues/1476>`_)
* fix(agnocast_cie_thread_configurator): take 'nice' instead of 'priority' for CFS policies (`#1529 <https://github.com/tier4/agnocast/issues/1529>`_)
* feat(agnocast_cie_thread_configurator): support wildcard callback group ids (<node name>/*) in the config YAML (`#1454 <https://github.com/tier4/agnocast/issues/1454>`_)
* refactor(agnocastlib): remove standard bridge code (`#1402 <https://github.com/tier4/agnocast/issues/1402>`_)

2.3.5 (2026-06-09)
------------------

2.3.4 (2026-05-21)
------------------
* fix: e2e stress workaround (`#1340 <https://github.com/autowarefoundation/agnocast/issues/1340>`_)
* fix(sample_application): add agnocast\_ prefix to sample app and thread_configurator (`#1319 <https://github.com/autowarefoundation/agnocast/issues/1319>`_)
* feat(cie_thread_configurator): add ~/reapply_config service for runtime YAML reload (`#1303 <https://github.com/autowarefoundation/agnocast/issues/1303>`_)
* refactor(cie_thread_configurator): migrate non-ROS thread reporting from rclcpp pub/sub to abstract Unix domain socket (`#1295 <https://github.com/autowarefoundation/agnocast/issues/1295>`_)
* chore: remove @veqcc from maintainers (`#1296 <https://github.com/autowarefoundation/agnocast/issues/1296>`_)
* fix(cie_thread_configurator): always re-apply configuration regardless of thread_id (`#1262 <https://github.com/autowarefoundation/agnocast/issues/1262>`_)
* refactor(thread_configurator): split into separate executables and use ROS parameters (`#1234 <https://github.com/autowarefoundation/agnocast/issues/1234>`_)
* refactor(e2e_test): move CIE tests from agnocastlib to agnocast_e2e_test (`#1229 <https://github.com/autowarefoundation/agnocast/issues/1229>`_)
* test(e2e_test): add multi_domain_cie_talker integration test (`#1221 <https://github.com/autowarefoundation/agnocast/issues/1221>`_)
* fix(agnocast_components): allow agnocast_components_register_node to coexist with rclcpp_components_register_node (`#1230 <https://github.com/autowarefoundation/agnocast/issues/1230>`_)
* refactor(e2e_test): move CIE component container test to agnocast_e2e_test (`#1228 <https://github.com/autowarefoundation/agnocast/issues/1228>`_)
* refactor(test): replace assertSequentialStdout with direct proc_output access (`#1225 <https://github.com/autowarefoundation/agnocast/issues/1225>`_)

2.3.3 (2026-04-02)
------------------

2.3.2 (2026-03-24)
------------------

2.3.1 (2026-03-17)
------------------

2.3.0 (2026-03-09)
------------------
* fix(bridge): create bridge with checking ros2 pub/sub (`#1164 <https://github.com/autowarefoundation/agnocast/issues/1164>`_)
* fix(components): move tests for component container in `agnocast_components` (`#1126 <https://github.com/autowarefoundation/agnocast/issues/1126>`_)
* fix(scripts): add shebang and file extension (`#1133 <https://github.com/autowarefoundation/agnocast/issues/1133>`_)
* test: parallel execution mode available in e2e_test 1to1 (`#1092 <https://github.com/autowarefoundation/agnocast/issues/1092>`_)

2.2.0 (2026-02-19)
------------------
* fix e2e test (`#1075 <https://github.com/tier4/agnocast/issues/1075>`_)
* fix: delete deprecated agnocast mempool size (`#1068 <https://github.com/tier4/agnocast/issues/1068>`_)
* feat(kmod)[need-minor-update]: increase MAX_PUBLISHER_NUM (`#1060 <https://github.com/tier4/agnocast/issues/1060>`_)
* feat(agnocast_e2e_test): add r2a and a2r test (`#983 <https://github.com/tier4/agnocast/issues/983>`_)
* fix(agnocast_e2e_test): 1to1 e2e test failure when Bridge Mode is off (`#1008 <https://github.com/tier4/agnocast/issues/1008>`_)
* feat(agnocast_e2e_test): add r2a bridge test (`#970 <https://github.com/tier4/agnocast/issues/970>`_)
* fix(agnocast_e2e_test): verification logic (`#957 <https://github.com/tier4/agnocast/issues/957>`_)
* feat(agnocastlib)[need-minor-update]: add get_intra_subscription_count api (`#934 <https://github.com/tier4/agnocast/issues/934>`_)
* feat(agnocastlib): enable bridge function (`#872 <https://github.com/tier4/agnocast/issues/872>`_)

2.1.2 (2025-08-18)
------------------

2.1.1 (2025-05-13)
------------------
* fix(e2e_test): extend ready_delay waiting time (`#630 <https://github.com/tier4/agnocast/issues/630>`_)
* fix(e2e test): extend waiting time for receiving transient local messages (`#628 <https://github.com/tier4/agnocast/issues/628>`_)

2.1.0 (2025-04-15)
------------------

2.0.1 (2025-04-03)
------------------

2.0.0 (2025-04-02)
------------------
* fix: use AGNOCAST prefix for MEMPOOL_SIZE (`#580 <https://github.com/tier4/agnocast/issues/580>`_)
* fix: e2e test in restricted environments in terms of the number of cores (`#539 <https://github.com/tier4/agnocast/issues/539>`_)

1.0.2 (2025-03-14)
------------------
* feat: add validation if agnocast cb and ros2 cb belong to same MutuallyExclusive cbg in MultiThreadedAgnocastExecutor (`#515 <https://github.com/tier4/agnocast/issues/515>`_)
* fix: stress test (`#526 <https://github.com/tier4/agnocast/issues/526>`_)
* improve: stress test (`#522 <https://github.com/tier4/agnocast/issues/522>`_)
* fix: remove launch_testing_ament_cmake (`#513 <https://github.com/tier4/agnocast/issues/513>`_)

1.0.1 (2025-03-10)
------------------
* fix: not to check display order in e2e tests (`#475 <https://github.com/tier4/agnocast/issues/475>`_)

1.0.0 (2024-03-03)
------------------
* First release.
