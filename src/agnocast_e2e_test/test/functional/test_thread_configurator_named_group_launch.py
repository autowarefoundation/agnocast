import os
import re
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

CONFIG_DIR = os.path.join(tempfile.gettempdir(), 'agnocast_test_thread_configurator_named_group')
CONFIG_FILE = os.path.join(CONFIG_DIR, 'template.yaml')

TARGET_NODE = '/test_named_callback_group_component'
EXACT_NAMED_ID = TARGET_NODE + '@Name(exact)'
WILD_NAMED_ID = TARGET_NODE + '@Name(wild)'
UNNAMED_ID = TARGET_NODE + '@Timer(300000000)'
WILDCARD_ID = TARGET_NODE + '/*'

# SCHED_OTHER + positive nice values: lowering priority needs no CAP_SYS_NICE, which is not
# guaranteed in CI sandboxes. One value per entry, so a thread's nice value names its entry.
NICE_EXACT_NAMED = 11
NICE_UNNAMED = 12
NICE_WILDCARD = 13

ANNOUNCEMENT = re.compile(r'Received CallbackGroupInfo: domain=\d+ \| tid=(\d+) \| (\S+)')

# The target node's ids that the prerun mode wrote.
_PRERUN_IDS = None


def _run_prerun():
    """Run prerun_node alongside test_cie_named_callback_group to generate config YAML."""
    if os.path.exists(CONFIG_DIR):
        shutil.rmtree(CONFIG_DIR)
    os.makedirs(CONFIG_DIR)

    tc_prefix = get_package_prefix('agnocast_cie_thread_configurator')
    prerun_exe = os.path.join(tc_prefix, 'lib', 'agnocast_cie_thread_configurator', 'prerun_node')

    e2e_prefix = get_package_prefix('agnocast_e2e_test')
    app_exe = os.path.join(e2e_prefix, 'lib', 'agnocast_e2e_test', 'test_cie_named_callback_group')

    with tempfile.NamedTemporaryFile(mode='w', suffix='.log', delete=False) as prerun_log:
        prerun_proc = subprocess.Popen(
            [prerun_exe],
            cwd=CONFIG_DIR,
            stdout=prerun_log,
            stderr=subprocess.STDOUT,
        )
        prerun_log_name = prerun_log.name
    app_proc = subprocess.Popen(
        [app_exe],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    time.sleep(5)

    try:
        app_proc.send_signal(signal.SIGINT)
        app_proc.wait(timeout=10)
        prerun_proc.send_signal(signal.SIGINT)
        prerun_proc.wait(timeout=10)
    finally:
        for proc in [app_proc, prerun_proc]:
            if proc.poll() is None:
                proc.kill()
                proc.wait()

    if not os.path.exists(CONFIG_FILE):
        with open(prerun_log_name) as f:
            prerun_output = f.read()
        os.unlink(prerun_log_name)
        raise RuntimeError(
            f'prerun_node failed to generate {CONFIG_FILE}.\nOutput:\n{prerun_output}'
        )
    os.unlink(prerun_log_name)


def _write_mixed_entries():
    """Replace the target node's entries with a named id, a full id and a "<node>/*" entry.

    Entries are matched at announcement time only, so all three must already be in the config
    when the configurator starts.
    """
    global _PRERUN_IDS
    # BaseLoader keeps every scalar as a string: safe_load would turn hardware_info values like
    # 'cpu_max_mhz: 2101.0000' into floats whose re-dumped form ('2101.0') fails the
    # configurator's startup hardware validation.
    with open(CONFIG_FILE) as f:
        cfg = yaml.load(f, Loader=yaml.BaseLoader)
    groups = cfg.get('callback_groups', [])
    target = [e for e in groups if e['id'].split('@', 1)[0] == TARGET_NODE]
    if len(target) == 0:
        raise RuntimeError(f'prerun produced no callback_groups for {TARGET_NODE}')
    _PRERUN_IDS = {e['id'] for e in target}
    domain_id = target[0].get('domain_id', 0)

    def entry(callback_group_id, nice):
        return {
            'id': callback_group_id,
            'domain_id': domain_id,
            'policy': 'SCHED_OTHER',
            'nice': nice,
            'affinity': [],
        }

    cfg['callback_groups'] = [e for e in groups if e not in target] + [
        entry(EXACT_NAMED_ID, NICE_EXACT_NAMED),
        entry(UNNAMED_ID, NICE_UNNAMED),
        entry(WILDCARD_ID, NICE_WILDCARD),
    ]
    with open(CONFIG_FILE, 'w') as f:
        yaml.safe_dump(cfg, f)


def generate_test_description():
    _run_prerun()
    _write_mixed_entries()

    thread_configurator = launch_ros.actions.Node(
        package='agnocast_cie_thread_configurator',
        executable='thread_configurator_node',
        name='thread_configurator_node',
        output='screen',
        parameters=[{'config_file': CONFIG_FILE}],
    )

    test_app = launch_ros.actions.Node(
        package='agnocast_e2e_test',
        executable='test_cie_named_callback_group',
        output='screen',
    )

    return (
        launch.LaunchDescription(
            [
                launch.actions.SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '0'),
                thread_configurator,
                # Start the target app after DDS discovery has time to settle.
                launch.actions.TimerAction(
                    period=2.0,
                    actions=[test_app],
                ),
                launch.actions.TimerAction(
                    period=8.0,
                    actions=[launch_testing.actions.ReadyToTest()],
                ),
            ]
        ),
        {
            'thread_configurator': thread_configurator,
            'test_app': test_app,
        },
    )


class TestThreadConfiguratorNamedGroup(unittest.TestCase):
    def test_prerun_writes_named_ids(self):
        for callback_group_id in (EXACT_NAMED_ID, WILD_NAMED_ID, UNNAMED_ID):
            self.assertIn(callback_group_id, _PRERUN_IDS)

    def test_each_thread_gets_the_scheduling_of_its_entry(self, proc_output, thread_configurator):
        # The wildcard takes every group of the node without an exact entry: the named group
        # "wild" and the default group.
        expected = dict.fromkeys(_PRERUN_IDS, NICE_WILDCARD)
        expected[EXACT_NAMED_ID] = NICE_EXACT_NAMED
        expected[UNNAMED_ID] = NICE_UNNAMED

        for callback_group_id in expected:
            proc_output.assertWaitFor(
                f'| {callback_group_id}',
                timeout=20.0,
                process=thread_configurator,
            )
        tids = {}
        for event in proc_output[thread_configurator]:
            for match in ANNOUNCEMENT.finditer(event.text.decode(errors='replace')):
                tids[match.group(2)] = int(match.group(1))

        for callback_group_id, nice in expected.items():
            tid = tids[callback_group_id]
            # The configurator logs the announcement just before its syscalls.
            deadline = time.monotonic() + 5.0
            while os.getpriority(os.PRIO_PROCESS, tid) != nice and time.monotonic() < deadline:
                time.sleep(0.1)
            self.assertEqual(
                os.getpriority(os.PRIO_PROCESS, tid),
                nice,
                f'thread {tid} of {callback_group_id}',
            )


@launch_testing.post_shutdown_test()
class TestThreadConfiguratorNamedGroupShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -signal.SIGINT])

    @classmethod
    def tearDownClass(cls):
        if os.path.isdir(CONFIG_DIR):
            shutil.rmtree(CONFIG_DIR)
