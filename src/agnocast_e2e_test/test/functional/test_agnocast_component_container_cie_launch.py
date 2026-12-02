import time
import unittest

import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import rclpy
from composition_interfaces.srv import ListNodes, LoadNode, UnloadNode

CONTAINER_NAME = '/test_component_container'
LATE_CALLBACK_GROUP_PLUGIN = 'agnocast_e2e_test::TestLateCallbackGroupComponent'
LATE_CALLBACK_GROUP_NODE_NAME = 'test_late_callback_group_node'
LATE_TIMER_LOG = 'Late callback group timer fired'


def generate_test_description():
    thread_configurator_node = launch_ros.actions.Node(
        package='agnocast_cie_thread_configurator',
        executable='prerun_node',
        name='prerun_node',
        output='screen'
    )

    component_container = ComposableNodeContainer(
        name='test_component_container',
        namespace='',
        package='agnocast_components',
        executable='agnocast_component_container_cie',
        composable_node_descriptions=[
            ComposableNode(
                package='agnocast_e2e_test',
                plugin='agnocast_e2e_test::TestPublisherComponent',
                name='test_publisher_node',
            ),
            ComposableNode(
                package='agnocast_e2e_test',
                plugin='agnocast_e2e_test::TestSubscriptionComponent',
                name='test_subscription_node',
            ),
            ComposableNode(
                package='agnocast_e2e_test',
                plugin=LATE_CALLBACK_GROUP_PLUGIN,
                name=LATE_CALLBACK_GROUP_NODE_NAME,
            )
        ],
        output='screen',
        parameters=[{'get_next_timeout_ms': 50}]
    )

    return (
        launch.LaunchDescription([
            launch.actions.SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '0'),
            thread_configurator_node,
            launch.actions.TimerAction(
                period=3.0,
                actions=[component_container]
            ),
            launch.actions.TimerAction(
                period=6.0,
                actions=[launch_testing.actions.ReadyToTest()]
            )
        ]),
        {
            'thread_configurator': thread_configurator_node,
            'component_container': component_container
        }
    )


def _output_text(proc_output, process):
    return "".join(output.text.decode('utf-8') for output in proc_output[process])


def _callback_info_count(proc_output, thread_configurator):
    # Join all chunks before splitting into lines: a line can be split across two chunks.
    lines = _output_text(proc_output, thread_configurator).splitlines(keepends=True)
    # The last line may still be incomplete while we are polling.
    if lines and not lines[-1].endswith('\n'):
        lines = lines[:-1]
    filtered_output_text = "".join(
        line for line in lines if 'agnocast_bridge_node' not in line
    )
    return filtered_output_text.count('Received CallbackGroupInfo:')


def _wait_for_count(count_func, expected, timeout_sec=10.0):
    deadline = time.monotonic() + timeout_sec
    count = count_func()
    while count < expected and time.monotonic() < deadline:
        time.sleep(0.1)
        count = count_func()
    return count


def _call_service(node, srv_type, name, request, timeout_sec=10.0):
    client = node.create_client(srv_type, name)
    if not client.wait_for_service(timeout_sec=timeout_sec):
        raise RuntimeError(f'service {name} not available')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
    if not future.done():
        raise RuntimeError(f'service {name} timed out')
    return future.result()


class TestComponentContainerCIE(unittest.TestCase):

    def test_component_publishes(self, proc_output, component_container):
        proc_output.assertWaitFor(
            'Publishing:',
            timeout=10.0,
            process=component_container
        )

    def test_component_receives(self, proc_output, component_container):
        proc_output.assertWaitFor(
            'Received:',
            timeout=10.0,
            process=component_container
        )

    def test_agnocast_timer_fires(self, proc_output, component_container):
        proc_output.assertWaitFor(
            'Agnocast timer fired',
            timeout=10.0,
            process=component_container
        )

    def test_late_callback_group_timer_fires(self, proc_output, component_container):
        # The callback group is created in a timer callback after loading, so its executor is
        # started by the container's monitor, not by the initial add_node_to_executor().
        proc_output.assertWaitFor(
            LATE_TIMER_LOG,
            timeout=10.0,
            process=component_container
        )

    def test_thread_configurator_receives_callback_info(
            self, proc_output, thread_configurator, component_container):
        # Wait until the late callback group has its executor before counting.
        proc_output.assertWaitFor(
            LATE_TIMER_LOG,
            timeout=10.0,
            process=component_container
        )
        _wait_for_count(lambda: _callback_info_count(proc_output, thread_configurator), 4)
        # Wait several monitor periods (100 ms each) so that an extra message would show up.
        time.sleep(1.0)
        callback_info_count = _callback_info_count(proc_output, thread_configurator)

        # Total expected: 4
        # - test_publisher_node: 1 (not 2, because the callback group with
        #   `automatically_add_to_executor = false` should be skipped)
        # - test_subscription_node: 1
        # - test_late_callback_group_node: 2 (the default group and the late group)
        # The node reloaded in test_unload_and_reload_component is not counted either way:
        # prerun_node drops a CallbackGroupInfo whose (domain, callback group ID) it has already
        # received, and the reloaded node has the same callback group IDs.
        self.assertEqual(
            callback_info_count, 4,
            f"Expected exactly 4 'Received CallbackGroupInfo:' messages, but got {callback_info_count}"
        )

    def test_thread_configurator_receives_non_ros_thread_info(self, proc_output, thread_configurator):
        # spawn_non_ros2_thread sends NonRosThreadInfo via abstract Unix datagram socket;
        # the sender retries up to 1 s waiting for the listener to bind. Wait for the
        # message to appear in the configurator's log.
        proc_output.assertWaitFor(
            'Received NonRosThreadInfo:',
            timeout=10.0,
            process=thread_configurator
        )

        output_text = "".join(
            output.text.decode('utf-8') for output in proc_output[thread_configurator]
        )
        non_ros_thread_info_count = output_text.count('Received NonRosThreadInfo:')

        # Expected: 1 (for test_non_ros_worker)
        self.assertEqual(
            non_ros_thread_info_count, 1,
            f"Expected exactly 1 'Received NonRosThreadInfo:' message, but got {non_ros_thread_info_count}"
        )

    def test_unload_and_reload_component(self, proc_output, component_container):
        proc_output.assertWaitFor(
            LATE_TIMER_LOG,
            timeout=10.0,
            process=component_container
        )

        rclpy.init()
        try:
            node = rclpy.create_node('test_cie_reload_client')
            try:
                nodes = _call_service(
                    node, ListNodes, f'{CONTAINER_NAME}/_container/list_nodes',
                    ListNodes.Request())
                full_name = f'/{LATE_CALLBACK_GROUP_NODE_NAME}'
                self.assertIn(full_name, nodes.full_node_names)
                unique_id = nodes.unique_ids[nodes.full_node_names.index(full_name)]

                unload_request = UnloadNode.Request()
                unload_request.unique_id = unique_id
                unload_response = _call_service(
                    node, UnloadNode, f'{CONTAINER_NAME}/_container/unload_node', unload_request)
                self.assertTrue(unload_response.success, unload_response.error_message)

                load_request = LoadNode.Request()
                load_request.package_name = 'agnocast_e2e_test'
                load_request.plugin_name = LATE_CALLBACK_GROUP_PLUGIN
                load_request.node_name = LATE_CALLBACK_GROUP_NODE_NAME
                load_response = _call_service(
                    node, LoadNode, f'{CONTAINER_NAME}/_container/load_node', load_request)
                self.assertTrue(load_response.success, load_response.error_message)
            finally:
                node.destroy_node()
        finally:
            rclpy.shutdown()

        # The reloaded node creates its late callback group again, and the monitor starts an
        # executor for it.
        late_timer_count = _wait_for_count(
            lambda: _output_text(proc_output, component_container).count(LATE_TIMER_LOG), 2)
        self.assertEqual(
            late_timer_count, 2,
            f"Expected '{LATE_TIMER_LOG}' twice (before and after reload), but got {late_timer_count}"
        )


@launch_testing.post_shutdown_test()
class TestComponentContainerCIEShutdown(unittest.TestCase):

    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)

    @classmethod
    def tearDownClass(cls):
        import os
        template_yaml = os.path.join(os.path.expanduser("~"), "agnocast", "template.yaml")
        if os.path.exists(template_yaml):
            os.remove(template_yaml)
