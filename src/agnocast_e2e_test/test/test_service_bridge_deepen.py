import ctypes
import os
import time
import unittest

from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, TimerAction
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_testing.actions import ReadyToTest

from ros2agnocast._ioctl import _endpoints, _load_lib

# An Agnocast service with a shallow server only, and then a deeper server of the same name: the
# R2A service bridge, made for the shallow one, deepens its Agnocast client to the deeper one's
# depth, both the request publisher and the response subscriber. A response subscriber left
# shallow would take only the newest of the responses that came between two wake-ups and skip the
# others for good.

SERVICE_NAME = '/test_service_bridge_deepen'
SHALLOW_DEPTH = 1
DEEP_DEPTH = 8
# The shallow server's bridge is seen before the deeper server starts. Both servers end on their
# own 10 s after they start, without a request.
DEEP_SERVER_DELAY_SEC = 5.0
DEEPEN_TIMEOUT_SEC = 4.0
POLL_INTERVAL_SEC = 0.2

REQUEST_TOPIC = '/AGNOCAST_SRV_REQUEST' + SERVICE_NAME
RESPONSE_TOPIC_PREFIX = '/AGNOCAST_SRV_RESPONSE' + SERVICE_NAME + '_SEP_'


def server_container(name, depth):
    return ComposableNodeContainer(
        name=name,
        namespace='',
        package='agnocast_components',
        executable='agnocast_component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='agnocast_e2e_test',
                plugin='TestServer',
                name=f'{name}_node',
                parameters=[
                    {
                        'service_name': SERVICE_NAME,
                        'qos_depth': depth,
                        'target_count': 1,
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
            server_container('shallow_server_container', SHALLOW_DEPTH),
            TimerAction(
                period=DEEP_SERVER_DELAY_SEC,
                actions=[server_container('deep_server_container', DEEP_DEPTH)],
            ),
            ReadyToTest(),
        ]
    )


def subscribed_topic_names(lib, node_name):
    lib.get_agnocast_sub_topics.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_int)]
    lib.get_agnocast_sub_topics.restype = ctypes.POINTER(ctypes.POINTER(ctypes.c_char))
    count = ctypes.c_int()
    topics = lib.get_agnocast_sub_topics(node_name.encode('utf-8'), ctypes.byref(count))
    try:
        return [
            ctypes.cast(topics[i], ctypes.c_char_p).value.decode('utf-8')
            for i in range(count.value)
        ]
    finally:
        if count.value != 0:
            lib.free_agnocast_topics(topics, count)


def bridge_client_depths(lib, domain_id):
    """Return the depths of the bridge's request publishers and response subscribers."""
    with _endpoints(lib, lib.get_agnocast_pub_nodes, REQUEST_TOPIC, domain_id) as pubs:
        bridge_pubs = [(ep.node_name, ep.qos_depth) for ep in pubs if ep.is_bridge]
    request = [depth for _, depth in bridge_pubs]
    # The topic list leaves the response topics out, so they are found through the node the
    # bridge client is made on, which holds the response subscriber too.
    response = []
    for node_name in {node for node, _ in bridge_pubs}:
        for name in subscribed_topic_names(lib, node_name):
            if not name.startswith(RESPONSE_TOPIC_PREFIX):
                continue
            with _endpoints(lib, lib.get_agnocast_sub_nodes, name, domain_id) as subs:
                response += [ep.qos_depth for ep in subs if ep.is_bridge]
    return request, response


class TestServiceBridgeDeepen(unittest.TestCase):
    def wait_for_depths(self, lib, domain_id, depth, deadline):
        request, response = None, None
        while time.monotonic() < deadline:
            request, response = bridge_client_depths(lib, domain_id)
            if request == [depth] and response == [depth]:
                return
            time.sleep(POLL_INTERVAL_SEC)
        self.fail(
            f'the bridge client had request publishers of depth {request} and response '
            f'subscribers of depth {response}, not one of each of depth {depth}'
        )

    def test_deeper_server_deepens_both_sides_of_the_bridge_client(self):
        lib = _load_lib()
        self.assertIsNotNone(lib, 'libagnocast_ioctl_wrapper.so could not be loaded')
        domain_id = int(os.getenv('ROS_DOMAIN_ID', '0'))
        start = time.monotonic()

        self.wait_for_depths(lib, domain_id, SHALLOW_DEPTH, start + DEEP_SERVER_DELAY_SEC)
        self.wait_for_depths(
            lib, domain_id, DEEP_DEPTH, start + DEEP_SERVER_DELAY_SEC + DEEPEN_TIMEOUT_SEC
        )
