import os
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, TimerAction
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_testing.actions import ReadyToTest

from ros2agnocast._ioctl import _endpoints, _load_lib

# A topic with its R2A QoS in the static config has one R2A group for all its Agnocast
# subscribers, with one sender made as deep as the deepest of them then. A deeper subscriber that
# comes later deepens that sender, as it would get a group of its own depth without the config: a
# shallower sender would keep fewer messages than the subscriber takes when it falls behind.

TOPIC_NAME = '/test_static_r2a_deepen'
CONFIG_PATH = os.path.join(os.path.dirname(__file__), 'config_static_r2a_deepen.yaml')
SHALLOW_DEPTH = 1
DEEP_DEPTH = 8
# The shallow subscriber's bridge is seen before the deeper subscriber starts.
DEEP_SUBSCRIBER_DELAY_SEC = 5.0
DEEPEN_TIMEOUT_SEC = 4.0
POLL_INTERVAL_SEC = 0.2


def subscriber_container(name, depth):
    return ComposableNodeContainer(
        name=name,
        namespace='',
        package='agnocast_components',
        executable='agnocast_component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='agnocast_e2e_test',
                plugin='TestSubscriber',
                name=f'{name}_node',
                parameters=[
                    {
                        'topic_name': TOPIC_NAME,
                        'qos_depth': depth,
                        'transient_local': False,
                        'forever': True,
                    }
                ],
            )
        ],
        output='screen',
        emulate_tty=True,
        additional_env={'LD_PRELOAD': f'libagnocast_heaphook.so:{os.getenv("LD_PRELOAD", "")}'},
    )


def generate_test_description():
    return LaunchDescription(
        [
            SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '0'),
            SetEnvironmentVariable('AGNOCAST_BRIDGE_STATIC_CONFIG', CONFIG_PATH),
            subscriber_container('shallow_subscriber_container', SHALLOW_DEPTH),
            TimerAction(
                period=DEEP_SUBSCRIBER_DELAY_SEC,
                actions=[subscriber_container('deep_subscriber_container', DEEP_DEPTH)],
            ),
            ReadyToTest(),
        ]
    )


def bridge_sender_depths(lib, domain_id):
    """Return the depths of the bridge's publishers of the topic: the R2A senders."""
    with _endpoints(lib, lib.get_agnocast_pub_nodes, TOPIC_NAME, domain_id) as pubs:
        return [ep.qos_depth for ep in pubs if ep.is_bridge]


class TestStaticR2ADeepen(unittest.TestCase):
    def wait_for_depth(self, lib, domain_id, depth, deadline):
        depths = None
        while time.monotonic() < deadline:
            depths = bridge_sender_depths(lib, domain_id)
            if depths == [depth]:
                return
            time.sleep(POLL_INTERVAL_SEC)
        self.fail(f'the bridge had senders of depth {depths}, not one of depth {depth}')

    def test_deeper_subscriber_deepens_the_static_r2a_sender(self):
        lib = _load_lib()
        self.assertIsNotNone(lib, 'libagnocast_ioctl_wrapper.so could not be loaded')
        domain_id = int(os.getenv('ROS_DOMAIN_ID', '0'))
        start = time.monotonic()

        self.wait_for_depth(lib, domain_id, SHALLOW_DEPTH, start + DEEP_SUBSCRIBER_DELAY_SEC)
        self.wait_for_depth(
            lib, domain_id, DEEP_DEPTH, start + DEEP_SUBSCRIBER_DELAY_SEC + DEEPEN_TIMEOUT_SEC
        )
