"""End-to-end: fake RIO <-> companion + synthetic pose node, over real UDP on loopback.

Checks the guarantees the RIO depends on:
  - every Stream 2 datagram is exactly 40 bytes;
  - every Stream 2 timestamp is bit-for-bit the timestamp of a trigger the RIO sent;
  - Stream 2 timestamps strictly increase, across a robot-program restart too;
that Stream 4 reaches spine/raw_odometry with sample_ts bit-exact; and that the companion's
counters see the injected faults (no-fix, stale, out-of-order, a lost trigger burst, a junk
datagram, a restart, a wrong-length Stream 4 datagram, a Stream 4 seq gap, a run that starts
with no triggers and a trigger pause while disabled).
"""

import os
import struct
import sys
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from spine_interfaces.msg import LinkEvent, LinkStats, SpineRawOdometry

sys.path.insert(0, os.path.dirname(__file__))
from fake_rio import FakeRio  # noqa: E402

# Off the default ports, so a running bench or RIO sim can't interfere.
ODOM_PORT = 25801
POSE_PORT = 25802
TRIG_PORT = 25803
RAW_PORT = 25804


@pytest.mark.launch_test
def generate_test_description():
    params = os.path.join(get_package_share_directory('spine_bringup'), 'config', 'spine.yaml')
    ipc = [{'use_intra_process_comms': True}]
    container = ComposableNodeContainer(
        name='spine_test_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='spine_link', plugin='spine::SpineCompanionNode',
                name='spine_companion',
                parameters=[params, {
                    'bind_address': '127.0.0.1', 'rio_address': '127.0.0.1',
                    'odometry_port': ODOM_PORT, 'trigger_port': TRIG_PORT,
                    'raw_odometry_port': RAW_PORT,
                    'rio_pose_port': POSE_PORT, 'stats_period_s': 0.25}],
                extra_arguments=ipc),
            ComposableNode(
                package='spine_link', plugin='spine::SyntheticPoseNode',
                name='spine_synthetic_pose',
                parameters=[params, {
                    'latency_mean_s': 0.04, 'latency_jitter_s': 0.03,
                    'drop_probability': 0.05, 'invalid_probability': 0.1,
                    'stale_probability': 0.05, 'stale_delay_s': 2.0, 'seed': 42}],
                extra_arguments=ipc),
        ],
        output='screen')
    return launch.LaunchDescription([container, launch_testing.actions.ReadyToTest()])


class TestBench(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('spine_bench_test')
        cls.stats = []
        cls.raw = []
        cls.events = []
        cls.node.create_subscription(LinkStats, 'spine/stats', cls.stats.append, 10)
        cls.node.create_subscription(SpineRawOdometry, 'spine/raw_odometry', cls.raw.append, 200)
        cls.diag = []
        cls.node.create_subscription(DiagnosticArray, '/diagnostics', cls.diag.append, 10)
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.node.create_subscription(LinkEvent, 'spine/events', cls.events.append, qos)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_link_end_to_end(self):
        rio = FakeRio('127.0.0.1', ODOM_PORT, TRIG_PORT, POSE_PORT, raw_port=RAW_PORT)
        try:
            # Let the container come up: wait for the companion's first stats message, so the
            # no-trigger lead below isn't eaten by a slow start.
            deadline = time.monotonic() + 30.0
            while not self.stats and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            self.assertTrue(self.stats, 'companion never published spine/stats')
            self.spin_for(0.5)
            # Run 1, with network faults: Streams 1 and 4 flow 1.5 s before the first trigger,
            # and from 4.5 s the triggers stop for good while Stream 4 reports the robot
            # disabled, so a stall is still active when the robot program restarts.
            diag_before = len(self.diag)
            rio.run(7.5, no_trigger_lead_s=1.5, trigger_pause=(4.5, 3.0))
            rio.run(3.0, faults=False)     # robot-program restart: seqs from 0, clock continues
            # The /diagnostics history (depth 10, 4 Hz) now holds run 2's last 2.5 s.
            self.spin_for(0.3)
            run2_diag = self.diag[diag_before:]
            self.spin_for(3.0)             # stale poses flush, final stats arrive
        finally:
            rio.close()

        poses = list(rio.poses)
        self.assertGreater(len(poses), 100, 'expected a steady stream of poses')

        for d in poses:
            self.assertEqual(len(d), 40)

        stamps = []
        for d in poses:
            raw = d[8:16]
            self.assertIn(raw, rio.trigger_ts_bytes,
                          'Stream 2 timestamp is not bit-identical to any trigger sent')
            stamps.append(struct.unpack('<d', raw)[0])
        for older, newer in zip(stamps, stamps[1:]):
            self.assertGreater(newer, older, 'Stream 2 timestamps must strictly increase')

        self.assertTrue(self.stats, 'no spine/stats received')
        s = self.stats[-1]
        print(f'[bench] poses={len(poses)} sent={s.poses_sent} noFix={s.withheld_no_fix} '
              f'stale={s.withheld_stale} outOfOrder={s.withheld_out_of_order} '
              f'restarts={s.rio_restarts} missed={s.triggers_missed} '
              f'decodeErrors={s.decode_errors} odom={s.odom_recvd} trig={s.trig_recvd}')
        self.assertEqual(s.poses_sent, len(poses))
        self.assertGreater(s.withheld_no_fix, 0)
        self.assertGreater(s.withheld_stale, 0)
        self.assertGreater(s.withheld_out_of_order, 0, 'latency jitter should reorder results')
        self.assertEqual(s.withheld_bad_timestamp, 0)
        self.assertEqual(s.rio_restarts, 1)
        self.assertEqual(s.triggers_missed, rio.lost_triggers)
        self.assertEqual(s.decode_errors, rio.junk_sent + rio.raw_junk_sent)
        self.assertEqual(s.send_errors, 0)

        # Stream 4.
        print(f'[bench] raw={s.raw_recvd} rawGaps={s.raw_seq_gaps} '
              f'rawDecodeErrors={s.raw_decode_errors} trigStalls={s.trig_stalls} '
              f'rawMsgs={len(self.raw)}')
        self.assertGreater(s.raw_recvd, 1000)
        self.assertEqual(s.raw_decode_errors, rio.raw_junk_sent)
        self.assertEqual(s.raw_seq_gaps, rio.raw_seq_gap)
        # The test node only spins between FakeRio runs, so the subscription's KEEP_LAST history
        # (depth 200) holds the newest 200 messages; raw_recvd above counts all of them.
        self.assertGreaterEqual(len(self.raw), 150, 'spine/raw_odometry should carry Stream 4')
        for m in self.raw:
            self.assertEqual(m.module_count, 4)
            self.assertEqual(len(m.drive_pos), 4)
            self.assertIn(struct.pack('<d', m.sample_ts), rio.raw_sample_ts_bytes,
                          'raw sample_ts is not bit-identical to any Stream 4 packet sent')
            self.assertEqual(struct.pack('<d', m.drive_ts[3]), struct.pack('<d', m.sample_ts))

        # Trigger stall check: the no-trigger start and the disabled pause, nothing else (the
        # 100 ms trigger loss and the robot-program restart must not count).
        self.assertEqual(s.trig_stalls, rio.trigger_pauses)
        stalls = [e for e in self.events if e.kind == LinkEvent.TRIGGER_STALL]
        self.assertEqual(len(stalls), rio.trigger_pauses)
        self.assertTrue(any('no trigger seen' in e.detail for e in stalls))
        self.assertTrue(any('gated on enable' in e.detail for e in stalls))
        # The restart ended the stall that was active at the time: run 2's diagnostics recover.
        companion = [st for a in run2_diag for st in a.status if st.name.startswith('spine_link')]
        self.assertTrue(companion, 'no /diagnostics from run 2')
        self.assertTrue(any(st.level == DiagnosticStatus.OK for st in companion),
                        'diagnostics stuck after a restart during a stall: '
                        + str([st.message for st in companion]))
