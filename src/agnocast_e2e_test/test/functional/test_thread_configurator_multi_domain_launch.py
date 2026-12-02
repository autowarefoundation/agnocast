import os
import shutil
import signal
import subprocess
import tempfile
import time
import unittest

import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import yaml
from ament_index_python.packages import get_package_prefix

import rclpy
from agnocast_cie_config_msgs.srv import ReapplyConfig
from rclpy.executors import SingleThreadedExecutor

CONFIG_DIR = os.path.join(
    tempfile.gettempdir(), 'agnocast_test_thread_configurator_multi_domain'
)
CONFIG_FILE = os.path.join(CONFIG_DIR, 'template.yaml')

REAPPLY_SERVICE = '/thread_configurator_node/reapply_config'

# The configurator runs in MAIN_DOMAIN and gets the announcements of
# EXTRA_DOMAIN through a second node, which spins on its own thread.
MAIN_DOMAIN = 0
EXTRA_DOMAIN = 1


def _env_with_domain(domain_id):
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(domain_id)
    return env


def _run_prerun():
    """Run prerun_node with one test_cie_publisher per domain to generate the config YAML."""
    if os.path.exists(CONFIG_DIR):
        shutil.rmtree(CONFIG_DIR)
    os.makedirs(CONFIG_DIR)

    tc_prefix = get_package_prefix('agnocast_cie_thread_configurator')
    prerun_exe = os.path.join(
        tc_prefix, 'lib', 'agnocast_cie_thread_configurator', 'prerun_node'
    )

    e2e_prefix = get_package_prefix('agnocast_e2e_test')
    publisher_exe = os.path.join(
        e2e_prefix, 'lib', 'agnocast_e2e_test', 'test_cie_publisher'
    )

    prerun_log = tempfile.NamedTemporaryFile(
        mode='w', suffix='.log', delete=False
    )
    prerun_proc = subprocess.Popen(
        [prerun_exe, '--ros-args', '-p', f'domains:=[{MAIN_DOMAIN}, {EXTRA_DOMAIN}]'],
        cwd=CONFIG_DIR,
        env=_env_with_domain(MAIN_DOMAIN),
        stdout=prerun_log,
        stderr=subprocess.STDOUT,
    )
    publisher_procs = [
        subprocess.Popen(
            [publisher_exe],
            env=_env_with_domain(domain_id),
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        for domain_id in (MAIN_DOMAIN, EXTRA_DOMAIN)
    ]

    time.sleep(5)

    try:
        for proc in publisher_procs:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=10)
        prerun_proc.send_signal(signal.SIGINT)
        prerun_proc.wait(timeout=10)
    finally:
        for proc in publisher_procs + [prerun_proc]:
            if proc.poll() is None:
                proc.kill()
                proc.wait()

    prerun_log.close()
    with open(prerun_log.name) as f:
        prerun_output = f.read()
    os.unlink(prerun_log.name)
    if not os.path.exists(CONFIG_FILE):
        raise RuntimeError(
            f'prerun_node failed to generate {CONFIG_FILE}.\n'
            f'Output:\n{prerun_output}'
        )
    with open(CONFIG_FILE) as f:
        domains = {e['domain_id'] for e in yaml.safe_load(f).get('callback_groups', [])}
    if domains != {MAIN_DOMAIN, EXTRA_DOMAIN}:
        raise RuntimeError(
            f'{CONFIG_FILE} has callback_groups for domains {sorted(domains)}, '
            f'expected {[MAIN_DOMAIN, EXTRA_DOMAIN]}.\nOutput:\n{prerun_output}'
        )


def _call_reapply(timeout_sec=10.0):
    """Call the reapply_config service in MAIN_DOMAIN and return the response."""
    context = rclpy.Context()
    rclpy.init(context=context, domain_id=MAIN_DOMAIN)
    try:
        node = rclpy.create_node('test_reapply_client', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        client = node.create_client(ReapplyConfig, REAPPLY_SERVICE)
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError(f'service {REAPPLY_SERVICE} not available')
        future = client.call_async(ReapplyConfig.Request())
        executor.spin_until_future_complete(future, timeout_sec=timeout_sec)
        if not future.done():
            raise RuntimeError('reapply service call timed out')
        return future.result()
    finally:
        rclpy.shutdown(context=context)


def generate_test_description():
    _run_prerun()

    thread_configurator = launch_ros.actions.Node(
        package='agnocast_cie_thread_configurator',
        executable='thread_configurator_node',
        name='thread_configurator_node',
        output='screen',
        parameters=[{'config_file': CONFIG_FILE}],
        additional_env={'ROS_DOMAIN_ID': str(MAIN_DOMAIN)},
    )

    # Keep the default node name: the callback group IDs in the template
    # contain it.
    apps = [
        launch_ros.actions.Node(
            package='agnocast_e2e_test',
            executable='test_cie_publisher',
            output='screen',
            additional_env={'ROS_DOMAIN_ID': str(domain_id)},
        )
        for domain_id in (MAIN_DOMAIN, EXTRA_DOMAIN)
    ]

    return (
        launch.LaunchDescription([
            launch.actions.SetEnvironmentVariable(
                'RCUTILS_LOGGING_BUFFERED_STREAM', '0'
            ),

            thread_configurator,

            # Start the target apps after DDS discovery has time to settle.
            launch.actions.TimerAction(
                period=2.0,
                actions=apps,
            ),

            launch.actions.TimerAction(
                period=8.0,
                actions=[launch_testing.actions.ReadyToTest()],
            ),
        ]),
        {
            'thread_configurator': thread_configurator,
        },
    )


class TestThreadConfiguratorMultiDomain(unittest.TestCase):

    def _wait_for_both_domains(self, proc_output, thread_configurator):
        for domain_id in (MAIN_DOMAIN, EXTRA_DOMAIN):
            proc_output.assertWaitFor(
                f'Received CallbackGroupInfo: domain={domain_id} ',
                timeout=20.0,
                process=thread_configurator,
            )

    def test_configurator_receives_registration_from_both_domains(
            self, proc_output, thread_configurator):
        self._wait_for_both_domains(proc_output, thread_configurator)

    def test_reapply_applies_entries_of_both_domains(self, proc_output, thread_configurator):
        self._wait_for_both_domains(proc_output, thread_configurator)

        with open(CONFIG_FILE) as f:
            cfg = yaml.safe_load(f)
        # SCHED_OTHER + positive nice value: lowering priority needs no
        # CAP_SYS_NICE, which is not guaranteed in CI sandboxes.
        for entry in cfg['callback_groups']:
            entry['policy'] = 'SCHED_OTHER'
            entry['nice'] = 10
            entry.pop('priority', None)
        with open(CONFIG_FILE, 'w') as f:
            yaml.safe_dump(cfg, f)

        response = _call_reapply()
        self.assertTrue(
            response.success,
            f'reapply failed unexpectedly: error_message={response.error_message!r}',
        )
        applied_domains = {
            int(key.split(':', 1)[0]) for key in response.applied_callback_groups
        }
        self.assertEqual(
            applied_domains, {MAIN_DOMAIN, EXTRA_DOMAIN},
            f'applied_callback_groups={list(response.applied_callback_groups)}',
        )

        proc_output.assertWaitFor(
            'Reapply done:',
            timeout=10.0,
            process=thread_configurator,
        )


@launch_testing.post_shutdown_test()
class TestThreadConfiguratorMultiDomainShutdown(unittest.TestCase):

    # SIGINT must end the thread of the extra domain too, or the node hangs
    # in the join and launch kills it with SIGKILL.
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -signal.SIGINT]
        )

    @classmethod
    def tearDownClass(cls):
        if os.path.isdir(CONFIG_DIR):
            shutil.rmtree(CONFIG_DIR)
