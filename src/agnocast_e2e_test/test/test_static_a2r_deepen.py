import os
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, TimerAction
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_testing.actions import ReadyToTest

from ros2agnocast._ioctl import _endpoints, _load_lib

# A topic with its A2R QoS in the static config, its depth not written, has one A2R group for all
# its Agnocast publishers, as deep as the deepest of them then. A deeper publisher that comes later
# deepens that group, and so the receiver, as it would get a group of its own depth without the
# config: a shallower receiver would take fewer of its messages between two wake-ups than it keeps.
# The ROS 2 subscriber is shallow, so that it does not deepen the receiver itself.

TOPIC_NAME = '/test_static_a2r_deepen'
CONFIG_PATH = os.path.join(os.path.dirname(__file__), 'config_static_a2r_deepen.yaml')
SHALLOW_DEPTH = 1
DEEP_DEPTH = 8
# The shallow publisher's bridge is seen before the deeper publisher starts.
DEEP_PUBLISHER_DELAY_SEC = 5.0
DEEPEN_TIMEOUT_SEC = 4.0
POLL_INTERVAL_SEC = 0.2


def container(name, plugin, parameters):
    return ComposableNodeContainer(
        name=name,
        namespace='',
        package='agnocast_components',
        executable='agnocast_component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='agnocast_e2e_test',
                plugin=plugin,
                name=f'{name}_node',
                parameters=[parameters],
            )
        ],
        output='screen',
        emulate_tty=True,
        additional_env={'LD_PRELOAD': f'libagnocast_heaphook.so:{os.getenv("LD_PRELOAD", "")}'},
    )


def publisher_container(name, depth):
    return container(
        name,
        'TestPublisher',
        {
            'topic_name': TOPIC_NAME,
            'qos_depth': depth,
            'transient_local': False,
            'init_pub_num': 0,
            'pub_num': 1000000,
            'planned_sub_count': 0,
            'forever': True,
        },
    )


def generate_test_description():
    return LaunchDescription(
        [
            SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '0'),
            SetEnvironmentVariable('AGNOCAST_BRIDGE_STATIC_CONFIG', CONFIG_PATH),
            container(
                'ros2_subscriber_container',
                'TestROS2Subscriber',
                {
                    'topic_name': TOPIC_NAME,
                    'qos_depth': SHALLOW_DEPTH,
                    'transient_local': False,
                    'forever': True,
                },
            ),
            publisher_container('shallow_publisher_container', SHALLOW_DEPTH),
            TimerAction(
                period=DEEP_PUBLISHER_DELAY_SEC,
                actions=[publisher_container('deep_publisher_container', DEEP_DEPTH)],
            ),
            ReadyToTest(),
        ]
    )


def bridge_receiver_depths(lib, domain_id):
    """Return the depths of the bridge's subscribers of the topic: the A2R receivers."""
    with _endpoints(lib, lib.get_agnocast_sub_nodes, TOPIC_NAME, domain_id) as subs:
        return [ep.qos_depth for ep in subs if ep.is_bridge]


class TestStaticA2RDeepen(unittest.TestCase):
    def wait_for_depth(self, lib, domain_id, depth, deadline):
        depths = None
        while time.monotonic() < deadline:
            depths = bridge_receiver_depths(lib, domain_id)
            if depths == [depth]:
                return
            time.sleep(POLL_INTERVAL_SEC)
        self.fail(f'the bridge had receivers of depth {depths}, not one of depth {depth}')

    def test_deeper_publisher_deepens_the_static_a2r_receiver(self):
        lib = _load_lib()
        self.assertIsNotNone(lib, 'libagnocast_ioctl_wrapper.so could not be loaded')
        domain_id = int(os.getenv('ROS_DOMAIN_ID', '0'))
        start = time.monotonic()

        self.wait_for_depth(lib, domain_id, SHALLOW_DEPTH, start + DEEP_PUBLISHER_DELAY_SEC)
        self.wait_for_depth(
            lib, domain_id, DEEP_DEPTH, start + DEEP_PUBLISHER_DELAY_SEC + DEEPEN_TIMEOUT_SEC
        )
