import os
import time
import unittest

import launch_testing
import launch_testing.markers
import yaml
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, TimerAction
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

CONFIG_PATH = os.environ.get(
    'E2E_CONFIG_PATH', os.path.join(os.path.dirname(__file__), 'config_test_2to2.yaml')
)
with open(CONFIG_PATH) as f:
    CONFIG = yaml.safe_load(f)

TEST_MODE = CONFIG.get('test_mode', os.environ.get('TEST_MODE', 'agno2agno'))
TOPIC_NAME = os.environ.get('E2E_TOPIC_NAME', '/test_topic')
QOS_DEPTH = 10
PUB_NUM = int(QOS_DEPTH / 2)
TIMEOUT = float(os.environ.get('STRESS_TEST_TIMEOUT', 8.0))
FOREVER = bool(os.environ.get('STRESS_TEST_TIMEOUT'))
# ReadyToTest must fire within launch_testing's ~15s limit; the stress soak
# is done in Test2To2.setUpClass.
READY_TO_TEST_DELAY = 8.0


def generate_test_description():
    bridge_mode = os.environ.get('AGNOCAST_BRIDGE_MODE', 'on').lower()
    if TEST_MODE != 'agno2agno' and bridge_mode in ('0', 'off'):
        raise RuntimeError(
            f'TEST_MODE={TEST_MODE} requires the bridge to be enabled (set AGNOCAST_BRIDGE_MODE=on)'
        )

    pub_i = 0
    sub_i = 0
    containers = []
    testing_processes = {}
    for i in range(4):
        container_key = f'container{i}'
        nodes = CONFIG.get(container_key, [])

        composable_nodes = []
        for node in nodes:
            if node == 'p':
                if TEST_MODE == 'ros2agno':
                    composable_nodes.append(
                        ComposableNode(
                            package='agnocast_e2e_test',
                            plugin='TestROS2Publisher',
                            name=f'test_talker_node_{pub_i}',
                            parameters=[
                                {
                                    'topic_name': TOPIC_NAME,
                                    'qos_depth': QOS_DEPTH,
                                    'transient_local': False,
                                    'init_pub_num': 0,
                                    'pub_num': PUB_NUM,
                                    # Standard DDS discovery detects both ROS 2 talker nodes
                                    # (publishers).
                                    'planned_pub_count': 2,
                                    # The Bridge Manager creates a single ROS 2 Subscriber (ROS 2
                                    # cannot detect Agnocast subscribers).
                                    'planned_sub_count': 1,
                                    'forever': FOREVER,
                                }
                            ],
                        )
                    )
                else:
                    composable_nodes.append(
                        ComposableNode(
                            package='agnocast_e2e_test',
                            plugin='TestPublisher',
                            name=f'test_talker_node_{pub_i}',
                            parameters=[
                                {
                                    'topic_name': TOPIC_NAME,
                                    'qos_depth': QOS_DEPTH,
                                    'transient_local': False,
                                    'init_pub_num': 0,
                                    'pub_num': PUB_NUM,
                                    # For agno2agno mode, no ROS 2 bridge is created (no external
                                    # ROS 2 pub/sub exists), so 0 planned ROS 2 publishers.
                                    # In agno2ros mode the bridge creates exactly 1 ROS 2 publisher.
                                    'planned_pub_count': 1 if TEST_MODE != 'agno2agno' else 0,
                                    # Number of external Agnocast subscribers.
                                    'planned_sub_count': 2,
                                    'forever': FOREVER,
                                }
                            ],
                        )
                    )
                pub_i += 1
            else:  # s
                if TEST_MODE == 'agno2ros':
                    composable_nodes.append(
                        ComposableNode(
                            package='agnocast_e2e_test',
                            plugin='TestROS2Subscriber',
                            name=f'test_listener_node_{sub_i}',
                            parameters=[
                                {
                                    'topic_name': TOPIC_NAME,
                                    'qos_depth': QOS_DEPTH,
                                    'transient_local': False,
                                    'forever': FOREVER,
                                    'target_end_id': PUB_NUM
                                    - 1,  # Target the last publisher id (PUB_NUM - 1).
                                    'target_end_count': 2,  # Number of external Agnocast.
                                }
                            ],
                        )
                    )
                else:
                    composable_nodes.insert(
                        0,
                        ComposableNode(
                            package='agnocast_e2e_test',
                            plugin='TestSubscriber',
                            name=f'test_listener_node_{sub_i}',
                            parameters=[
                                {
                                    'topic_name': TOPIC_NAME,
                                    'qos_depth': QOS_DEPTH,
                                    'transient_local': False,
                                    'forever': FOREVER,
                                    'target_end_id': PUB_NUM
                                    - 1,  # Target the last publisher id (PUB_NUM - 1).
                                    'target_end_count': 2,  # Number of external Agnocast.
                                }
                            ],
                        ),
                    )
                sub_i += 1

        container = ComposableNodeContainer(
            name=f'test_container_{i}',
            namespace='',
            package='agnocast_components',
            executable='agnocast_component_container_mt',
            composable_node_descriptions=composable_nodes,
            output='screen',
            parameters=[{'number_of_ros2_threads': 8, 'number_of_agnocast_threads': 8}],
            additional_env={
                'LD_PRELOAD': f'libagnocast_heaphook.so:{os.getenv("LD_PRELOAD", "")}',
            },
        )
        containers.append(container)
        testing_processes[f'container{i}'] = container

    return (
        LaunchDescription(
            [
                SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '0'),
                *containers,
                TimerAction(
                    period=READY_TO_TEST_DELAY, actions=[launch_testing.actions.ReadyToTest()]
                ),
            ]
        ),
        testing_processes,
    )


class Test2To2(unittest.TestCase):
    pub_i_ = 0
    sub_i_ = 0

    @classmethod
    def setUpClass(cls):
        # Stress soak: forever=True nodes keep running while we sleep here.
        if FOREVER:
            time.sleep(TIMEOUT)

    def common_assert(self, proc_output, container_proc, nodes):
        if not nodes:
            return

        output_text = ''.join(output.text.decode('utf-8') for output in proc_output[container_proc])

        # The display order is not guaranteed, so the message order is not checked.
        for node in nodes:
            if node == 'p':
                prefix = f'[test_talker_node_{self.pub_i_}]: '
                for i in range(PUB_NUM):
                    self.assertEqual(output_text.count(f'{prefix}Publishing {i}.'), 1)
                self.assertEqual(
                    output_text.count(f'{prefix}All messages published. Shutting down.'), 1
                )
                self.pub_i_ += 1
            else:  # s
                prefix = f'[test_listener_node_{self.sub_i_}]: '
                for i in range(PUB_NUM):
                    self.assertEqual(output_text.count(f'{prefix}Receiving {i}.'), 2)
                self.assertEqual(
                    output_text.count(f'{prefix}All messages received. Shutting down.'), 1
                )
                self.sub_i_ += 1

    def test_all_container(self, proc_output, container0, container1, container2, container3):
        nodes = CONFIG['container0']
        self.common_assert(proc_output, container0, nodes)

        nodes = CONFIG['container1']
        self.common_assert(proc_output, container1, nodes)

        nodes = CONFIG['container2']
        self.common_assert(proc_output, container2, nodes)

        nodes = CONFIG['container3']
        self.common_assert(proc_output, container3, nodes)
