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
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix

from agnocast_cie_config_msgs.srv import ReapplyConfig

CONFIG_DIR = os.path.join(tempfile.gettempdir(), 'agnocast_test_thread_configurator_reapply')
CONFIG_FILE = os.path.join(CONFIG_DIR, 'template.yaml')

REAPPLY_SERVICE = '/thread_configurator_node/reapply_config'

# The node this test launches itself, and the only one whose callback groups
# are guaranteed to still be running when reapply is called.
TARGET_NODE = '/test_publisher_component'


def _run_prerun():
    """Run prerun_node alongside test_cie_publisher to generate config YAML."""
    if os.path.exists(CONFIG_DIR):
        shutil.rmtree(CONFIG_DIR)
    os.makedirs(CONFIG_DIR)

    tc_prefix = get_package_prefix('agnocast_cie_thread_configurator')
    prerun_exe = os.path.join(tc_prefix, 'lib', 'agnocast_cie_thread_configurator', 'prerun_node')

    e2e_prefix = get_package_prefix('agnocast_e2e_test')
    publisher_exe = os.path.join(e2e_prefix, 'lib', 'agnocast_e2e_test', 'test_cie_publisher')

    with tempfile.NamedTemporaryFile(mode='w', suffix='.log', delete=False) as prerun_log:
        prerun_proc = subprocess.Popen(
            [prerun_exe],
            cwd=CONFIG_DIR,
            stdout=prerun_log,
            stderr=subprocess.STDOUT,
        )
        prerun_log_name = prerun_log.name
    publisher_proc = subprocess.Popen(
        [publisher_exe],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    time.sleep(5)

    try:
        publisher_proc.send_signal(signal.SIGINT)
        publisher_proc.wait(timeout=10)
        prerun_proc.send_signal(signal.SIGINT)
        prerun_proc.wait(timeout=10)
    finally:
        for proc in [publisher_proc, prerun_proc]:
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


def _read_config():
    with open(CONFIG_FILE) as f:
        return yaml.safe_load(f)


def _write_config(cfg):
    with open(CONFIG_FILE, 'w') as f:
        yaml.safe_dump(cfg, f)


def _target_node_entries(cfg):
    """Return the prerun entries announced by TARGET_NODE.

    prerun also captures callback groups from every other node alive in the
    same ROS domain, and the CallbackGroupInfo topic is transient_local, so a
    leftover bridge daemon replays groups whose threads have already exited.
    Those cannot be applied, and they sort ahead of the publisher's entries
    ('Client(' < 'Service(' < 'Subscription('), so a test that needs a live
    target must select TARGET_NODE instead of taking whatever comes first.
    Its id also carries no pid, so it is stable across the prerun and launch
    phases, unlike the bridge node's own group.
    """
    return [e for e in cfg.get('callback_groups', []) if e['id'].split('@', 1)[0] == TARGET_NODE]


def _read_irq_affinity_cpus(irq):
    """Live /proc/irq/<N>/smp_affinity_list as a CPU set, mirroring the node's
    parse_manageable_cpu_list (CPUs at or above the configured count dropped).
    None when unreadable.
    """
    try:
        with open(f'/proc/irq/{irq}/smp_affinity_list') as f:
            raw = f.read().strip()
        cpus = set()
        for token in raw.split(','):
            if '-' in token:
                first, last = token.split('-')
                cpus.update(range(int(first), int(last) + 1))
            else:
                cpus.add(int(token))
        return {c for c in cpus if c < os.cpu_count()}
    except (OSError, ValueError):
        return None


def _call_reapply(timeout_sec=10.0):
    """Call the reapply_config service synchronously and return the response."""
    rclpy.init()
    try:
        node = rclpy.create_node('test_reapply_client')
        client = node.create_client(ReapplyConfig, REAPPLY_SERVICE)
        if not client.wait_for_service(timeout_sec=timeout_sec):
            node.destroy_node()
            raise RuntimeError(f'service {REAPPLY_SERVICE} not available')
        future = client.call_async(ReapplyConfig.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
        if not future.done():
            node.destroy_node()
            raise RuntimeError('reapply service call timed out')
        response = future.result()
        node.destroy_node()
        return response
    finally:
        rclpy.shutdown()


# Snapshot of the prerun-generated YAML, restored by setUp before each test.
_ORIGINAL_CONFIG_BYTES = None


def _snapshot_original_config():
    global _ORIGINAL_CONFIG_BYTES
    with open(CONFIG_FILE, 'rb') as f:
        _ORIGINAL_CONFIG_BYTES = f.read()


def _restore_original_config():
    if _ORIGINAL_CONFIG_BYTES is None:
        raise RuntimeError('_restore_original_config called before _snapshot_original_config')
    with open(CONFIG_FILE, 'wb') as f:
        f.write(_ORIGINAL_CONFIG_BYTES)


def generate_test_description():
    _run_prerun()
    _snapshot_original_config()

    thread_configurator = launch_ros.actions.Node(
        package='agnocast_cie_thread_configurator',
        executable='thread_configurator_node',
        name='thread_configurator_node',
        output='screen',
        parameters=[{'config_file': CONFIG_FILE}],
    )

    test_app = launch_ros.actions.Node(
        package='agnocast_e2e_test',
        executable='test_cie_publisher',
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


class TestThreadConfiguratorReapply(unittest.TestCase):
    # Tests wait for 'Received CallbackGroupInfo' (not 'All applied') because
    # the publisher's worker thread race with the configurator can leave the
    # initial apply pass incomplete; receiving one CallbackGroupInfo is the
    # precondition the reapply tests actually need.

    def setUp(self):
        _restore_original_config()

    def test_configurator_receives_registration(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Received CallbackGroupInfo',
            timeout=20.0,
            process=thread_configurator,
        )

    def test_reapply_after_nice_change(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Received CallbackGroupInfo',
            timeout=20.0,
            process=thread_configurator,
        )

        cfg = _read_config()
        target_entries = _target_node_entries(cfg)
        self.assertGreater(
            len(target_entries),
            0,
            f'prerun must produce a callback_group for {TARGET_NODE}',
        )
        target = target_entries[0]
        # SCHED_OTHER + positive nice value: lowering priority needs no
        # CAP_SYS_NICE, which is not guaranteed in CI sandboxes.
        target['policy'] = 'SCHED_OTHER'
        target['nice'] = 10
        target.setdefault('affinity', [])
        _write_config(cfg)

        response = _call_reapply()
        self.assertTrue(
            response.success,
            f'reapply failed unexpectedly: error_message={response.error_message!r}',
        )
        # Equality (not >=) catches both the silent no-op case and any
        # future bug that double-routes an entry into multiple arrays.
        outcomes_total = (
            len(response.applied_callback_groups)
            + len(response.skipped_callback_groups)
            + len(response.failed_callback_groups)
        )
        self.assertEqual(
            outcomes_total,
            len(cfg['callback_groups']),
            'reapply must visit every callback_group entry exactly once',
        )
        target_key = f'{target["domain_id"]}:{target["id"]}'
        self.assertIn(
            target_key,
            list(response.applied_callback_groups),
            'modified callback_group must appear in applied_callback_groups',
        )

        proc_output.assertWaitFor(
            'Reapply done:',
            timeout=10.0,
            process=thread_configurator,
        )

    def test_reapply_accepts_added_entry(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Received CallbackGroupInfo',
            timeout=20.0,
            process=thread_configurator,
        )

        cfg = _read_config()
        added_entry = {
            'id': 'fictitious_unannounced_cbg',
            'domain_id': 0,
            'policy': 'SCHED_OTHER',
            'nice': 0,
            'affinity': [],
        }
        cfg.setdefault('callback_groups', []).append(added_entry)
        _write_config(cfg)

        response = _call_reapply()
        self.assertTrue(
            response.success,
            f'reapply rejected unexpectedly: error_message={response.error_message!r}',
        )
        added_key = f'{added_entry["domain_id"]}:{added_entry["id"]}'
        self.assertIn(added_key, list(response.skipped_callback_groups))

    # 'zz_' prefix forces alphabetical-last execution: removing the cb-group
    # clears in-memory state and there is no re-announcement mechanism, so
    # this test would poison every test that runs after it.
    def test_zz_reapply_accepts_removed_entry(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Received CallbackGroupInfo',
            timeout=20.0,
            process=thread_configurator,
        )

        cfg = _read_config()
        target_entries = _target_node_entries(cfg)
        self.assertGreater(
            len(target_entries),
            0,
            f'prerun must produce a callback_group for {TARGET_NODE}',
        )
        # Removing an announced, still-running group is what makes the
        # assertions below meaningful: a dead foreign entry would be absent
        # from every outcome array anyway.
        removed = target_entries[0]
        cfg['callback_groups'].remove(removed)
        _write_config(cfg)

        response = _call_reapply()
        self.assertTrue(
            response.success,
            f'reapply rejected unexpectedly: error_message={response.error_message!r}',
        )
        removed_key = f'{removed.get("domain_id", 0)}:{removed["id"]}'
        for arr in (
            response.applied_callback_groups,
            response.skipped_callback_groups,
            response.failed_callback_groups,
        ):
            self.assertNotIn(removed_key, list(arr))

    def test_reapply_non_ros_thread_nice_change(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Received NonRosThreadInfo',
            timeout=20.0,
            process=thread_configurator,
        )

        cfg = _read_config()
        nrts = cfg.get('non_ros_threads', []) or []
        target = next((e for e in nrts if e.get('name') == 'test_non_ros_worker'), None)
        if target is None:
            self.skipTest('prerun did not produce test_non_ros_worker non_ros_thread entry')
        target['policy'] = 'SCHED_OTHER'
        target['nice'] = 10
        target.setdefault('affinity', [])
        _write_config(cfg)

        response = _call_reapply()
        self.assertTrue(
            response.success,
            f'reapply failed unexpectedly: error_message={response.error_message!r}',
        )
        self.assertIn(
            'test_non_ros_worker',
            list(response.applied_non_ros_threads),
            'modified non_ros_thread must appear in applied_non_ros_threads',
        )

    def test_reapply_wildcard_without_instances_is_skipped(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Received CallbackGroupInfo',
            timeout=20.0,
            process=thread_configurator,
        )

        cfg = _read_config()
        added_entry = {
            'id': '/fictitious_node/*',
            'domain_id': 0,
            'policy': 'SCHED_OTHER',
            'nice': 0,
            'affinity': [],
        }
        cfg.setdefault('callback_groups', []).append(added_entry)
        _write_config(cfg)

        response = _call_reapply()
        self.assertTrue(
            response.success,
            f'reapply rejected unexpectedly: error_message={response.error_message!r}',
        )
        pattern_key = f'{added_entry["domain_id"]}:{added_entry["id"]}'
        self.assertIn(pattern_key, list(response.skipped_callback_groups))
        for arr in (
            response.applied_callback_groups,
            response.failed_callback_groups,
        ):
            self.assertNotIn(pattern_key, list(arr))

    def test_reapply_rejects_invalid_policy(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Received CallbackGroupInfo',
            timeout=20.0,
            process=thread_configurator,
        )

        cfg = _read_config()
        target_entries = _target_node_entries(cfg)
        self.assertGreater(
            len(target_entries),
            0,
            f'prerun must produce a callback_group for {TARGET_NODE}',
        )
        target_entries[0]['policy'] = 'NOT_A_POLICY'
        _write_config(cfg)

        response = _call_reapply()
        self.assertFalse(response.success)
        self.assertIn('Unknown scheduling policy', response.error_message)

    def test_template_contains_kernel_threads_and_irqs_sections(
        self, proc_output, thread_configurator
    ):
        cfg = _read_config()
        self.assertIn('kernel_threads', cfg)
        self.assertIn('irqs', cfg)
        # In CI pid namespaces host kthreads are invisible, so kernel_threads
        # may legitimately be empty; entries that do exist must be fully
        # formed, with observed values (never YAML null) as the initial ones.
        for entry in cfg['kernel_threads'] or []:
            for key in ('comm', 'policy', 'affinity'):
                self.assertIn(key, entry)
                self.assertIsNotNone(entry[key])
            # The emitter writes the policy-appropriate tunable: nice for CFS
            # policies, priority for RT or UNMANAGEABLE policies.
            if entry['policy'] in ('SCHED_OTHER', 'SCHED_BATCH', 'SCHED_IDLE'):
                self.assertIn('nice', entry)
                self.assertIsNotNone(entry['nice'])
            else:
                self.assertIn('priority', entry)
                self.assertIsNotNone(entry['priority'])
            self.assertFalse(entry['comm'].startswith('kworker/'))
        for entry in cfg['irqs'] or []:
            for key in ('irq', 'name', 'affinity'):
                self.assertIn(key, entry)
                self.assertIsNotNone(entry[key])

    def test_startup_logs_kernel_irq_summary(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Kernel threads and IRQs configured:',
            timeout=20.0,
            process=thread_configurator,
        )

    def test_reapply_reports_unknown_kernel_thread_as_skipped(
        self, proc_output, thread_configurator
    ):
        proc_output.assertWaitFor(
            'Received CallbackGroupInfo',
            timeout=20.0,
            process=thread_configurator,
        )

        cfg = _read_config()
        added_entry = {
            'comm': 'fictitious_kthread',
            # SCHED_OTHER + positive nice mirrors the CI-safe pattern above;
            # no syscall happens anyway for a comm with no live match.
            'policy': 'SCHED_OTHER',
            'nice': 10,
            'affinity': None,
        }
        if not cfg.get('kernel_threads'):
            cfg['kernel_threads'] = []
        cfg['kernel_threads'].append(added_entry)
        _write_config(cfg)

        response = _call_reapply()
        self.assertTrue(
            response.success,
            f'reapply rejected unexpectedly: error_message={response.error_message!r}',
        )
        self.assertIn('fictitious_kthread', list(response.skipped_kernel_threads))
        for arr in (response.applied_kernel_threads, response.failed_kernel_threads):
            for key in list(arr):
                self.assertFalse(key.startswith('fictitious_kthread:'))

    def test_reapply_reports_in_sync_irq_as_applied(self, proc_output, thread_configurator):
        proc_output.assertWaitFor(
            'Received CallbackGroupInfo',
            timeout=20.0,
            process=thread_configurator,
        )

        cfg = _read_config()
        target = next(
            (e for e in (cfg.get('irqs') or []) if isinstance(e.get('affinity'), list)),
            None,
        )
        if target is None:
            self.skipTest('no IRQ with a readable affinity list in the template')
        irq = target['irq']

        # Compare-before-set precedes the irqbalance gate, so an entry whose
        # live affinity still equals the template value must be reported as
        # applied without any write (no privileges needed in CI, irqbalance
        # running or not). Sample the live value on both sides of the call and
        # skip when it moved mid-call, since the expectation is undecidable.
        before = _read_irq_affinity_cpus(irq)
        response = _call_reapply()
        after = _read_irq_affinity_cpus(irq)
        self.assertTrue(
            response.success,
            f'reapply rejected unexpectedly: error_message={response.error_message!r}',
        )
        key = str(irq)
        applied = list(response.applied_irqs)
        failed = list(response.failed_irqs)
        self.assertEqual(
            applied.count(key) + failed.count(key),
            1,
            'each managed IRQ must be reported exactly once',
        )
        if before != after:
            self.skipTest('IRQ affinity changed during the reapply call')
        if before == set(target['affinity']):
            self.assertIn(key, applied)
        else:
            # A drifted entry needs a real write; whether that lands in
            # applied or failed depends on privileges and irqbalance, both
            # owned by the environment.
            self.skipTest('live affinity no longer matches the template value')


@launch_testing.post_shutdown_test()
class TestThreadConfiguratorReapplyShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -signal.SIGINT])

    @classmethod
    def tearDownClass(cls):
        if os.path.isdir(CONFIG_DIR):
            shutil.rmtree(CONFIG_DIR)
