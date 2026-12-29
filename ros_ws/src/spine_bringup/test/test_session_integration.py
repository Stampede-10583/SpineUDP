"""End-to-end session handshake (D1 option B), over real UDP, NT4, ROS and shared memory, all on
loopback:

  fake RIO (this process: Streams 1, 3, 4 over UDP, NT4 server, the RIO's session responder that
  skips k = 2 pulses and then fires S)
    <-> spine_stats (NT4 client: relays /Spine/Session/{rio,orin} <-> spine/session/{rio_rx,orin_tx})
    <-> companion (SessionCore; /spine.data and /spine.session producer; /tavslam.* consumer;
        Stream 2 gated on LIVE)
    <-> synthetic node as a fake TavSLAM over the rings (FOUND from its own trigger table; poses
        to /tavslam.pose only while live)

The fake TavSLAM here ignores the session and sends every pose (fake_tavslam_ignore_live), so the
companion's own Stream 2 gate (layer 2) is what keeps poses of a non-LIVE session, or from before
the start trigger S, off the wire.

Checks: the session goes LIVE; Stream 2 carries poses only after the start trigger S of a LIVE
session, each stamp bit-identical to a trigger the RIO sent and strictly increasing; a robot-program
restart (new rio_sid) and a quiet RIO that returns both lead to a new LIVE session; no ring record
is lost; the RIO row's skipped pulses never consume a triggerSeq.
"""

import os
import struct
import sys
import threading
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import ntcore
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from spine_interfaces.msg import LinkStats

sys.path.insert(0, os.path.dirname(__file__))
from fake_rio import FakeRio, FakeRioSession  # noqa: E402

ODOM_PORT = 26801
POSE_PORT = 26802
TRIG_PORT = 26803
RAW_PORT = 26804
NT_PORT = 26810
RING_PREFIX = f'spine_it_{os.getpid()}_'


@pytest.mark.launch_test
def generate_test_description():
    params = os.path.join(get_package_share_directory('spine_bringup'), 'config', 'spine.yaml')
    ipc = [{'use_intra_process_comms': True}]
    container = ComposableNodeContainer(
        name='spine_session_test_container', namespace='',
        package='rclcpp_components', executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='spine_link', plugin='spine::SpineCompanionNode', name='spine_companion',
                parameters=[params, {
                    'bind_address': '127.0.0.1', 'rio_address': '127.0.0.1',
                    'odometry_port': ODOM_PORT, 'trigger_port': TRIG_PORT,
                    'raw_odometry_port': RAW_PORT, 'rio_pose_port': POSE_PORT,
                    'stats_period_s': 0.25, 'shm_rings': True, 'session_enabled': True,
                    'pose_source': 'shm', 'ring_name_prefix': RING_PREFIX}],
                extra_arguments=ipc),
            ComposableNode(
                package='spine_link', plugin='spine::SyntheticPoseNode',
                name='spine_synthetic_pose',
                parameters=[params, {
                    'latency_mean_s': 0.02, 'latency_jitter_s': 0.005, 'seed': 7,
                    'fake_tavslam_shm': True, 'fake_tavslam_ignore_live': True,
                    'ring_name_prefix': RING_PREFIX}],
                extra_arguments=ipc),
        ],
        output='screen')
    stats = Node(
        package='spine_stats', executable='spine_stats', name='spine_stats',
        parameters=[params, {'nt_server': '127.0.0.1', 'nt_port': NT_PORT,
                             'log_dir': f'/tmp/spine_session_it_{os.getpid()}'}],
        output='screen')
    return launch.LaunchDescription([container, stats, launch_testing.actions.ReadyToTest()])


class SessionLoop:
    """The fake RIO's 0.1 s main loop: reads /Spine/Session/orin, runs the responder, publishes
    /Spine/Session/rio (sendAll, flushed), as the bench robot's SpineSessionClient does."""

    def __init__(self, nt, session):
        self.session = session
        self.quiet = False
        self.orin_states = []
        self.trace = []         # (t, orin state, req_n, failures, last_reason, fault, rio state)
        opts = ntcore.PubSubOptions(sendAll=True, periodic=0.01, keepDuplicates=True)
        self._pub = nt.getIntegerArrayTopic('/Spine/Session/rio').publish(opts)
        self._sub = nt.getIntegerArrayTopic('/Spine/Session/orin').subscribe([], opts)
        self._nt = nt
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            orin = list(self._sub.get())
            row = self.session.update(orin if orin else None)
            if orin:
                self.orin_states.append(orin[3])
                key = (orin[3], orin[4], orin[11], orin[12], orin[13], row[3], self.quiet)
                if not self.trace or self.trace[-1][1:] != key:
                    self.trace.append((round(time.monotonic(), 2),) + key)
            if not self.quiet:
                self._pub.set(row)
                self._nt.flush()
            time.sleep(0.1)

    def close(self):
        self._stop.set()
        self._thread.join(timeout=2.0)


class TestSession(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('spine_session_test')
        cls.stats = []
        cls.node.create_subscription(LinkStats, 'spine/stats', cls.stats.append, 10)
        cls.nt = ntcore.NetworkTableInstance.create()
        cls.nt.startServer(f'/tmp/spine_session_it_{os.getpid()}.json', '127.0.0.1', 0, NT_PORT)

    @classmethod
    def tearDownClass(cls):
        ntcore.NetworkTableInstance.destroy(cls.nt)
        cls.node.destroy_node()
        rclpy.shutdown()
        for base in ('spine.data', 'spine.session', 'tavslam.session', 'tavslam.pose'):
            try:
                os.unlink(f'/dev/shm/{RING_PREFIX}{base}')
            except FileNotFoundError:
                pass

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_session_end_to_end(self):
        rio = FakeRio('127.0.0.1', ODOM_PORT, TRIG_PORT, POSE_PORT, raw_port=RAW_PORT)
        session = FakeRioSession(rio.now, k=2, seed=3)
        rio.session = session
        loop = SessionLoop(self.nt, session)
        starts = []     # start_ts of the LIVE start of each phase
        run_starts = []  # RIO time at the start of each phase's run
        try:
            deadline = time.monotonic() + 30.0
            while not self.stats and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.05)
            self.assertTrue(self.stats, 'companion never published spine/stats')
            deadline = time.monotonic() + 20.0
            while not self.nt.getConnections() and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertTrue(self.nt.getConnections(), 'spine_stats never connected to NT')

            # Run 1: the session must go LIVE and poses must flow.
            run_starts.append(rio.now())
            rio.run(8.0, faults=False)
            self.assertGreaterEqual(session.lives, 1, f'never LIVE; orin states '
                                    f'{sorted(set(loop.orin_states))}')
            starts.append(session.start_ts)
            poses_run1 = len(rio.poses)
            self.assertGreater(poses_run1, 50, 'no poses after LIVE')

            # Robot-program restart: new rio_sid, triggerSeq from 0, the clock continues.
            session.restart()
            run_starts.append(rio.now())
            rio.run(9.0, faults=False)
            self.assertGreaterEqual(session.lives, 1, 'no LIVE after a robot-program restart')
            starts.append(session.start_ts)
            poses_run2 = len(rio.poses)
            self.assertGreater(poses_run2, poses_run1 + 50, 'no poses after the restart')

            # A quiet RIO (no NT rows for 1.5 s) that returns: the node leaves LIVE, then a new
            # session starts.
            lives_before = session.lives
            loop.quiet = True
            t_quiet = time.monotonic()
            quiet_thread = threading.Thread(target=lambda: (time.sleep(1.5),
                                                            setattr(loop, 'quiet', False)))
            quiet_thread.start()
            run_starts.append(rio.now())
            rio.run(9.0, faults=False)
            quiet_thread.join()
            self.assertGreater(time.monotonic() - t_quiet, 8.0)
            self.assertGreater(session.lives, lives_before, 'no new LIVE after the RIO returned')
            starts.append(session.start_ts)
            self.spin_for(1.0)
        finally:
            loop.close()
            rio.close()
            print('[session] trace (t, state, req_n, failures, last_reason, fault, rio_state, '
                  'quiet):')
            for t in loop.trace:
                print('   ', t)

        # Every Stream 2 stamp is a trigger the RIO sent, bit for bit, strictly increasing, and
        # never before the first start trigger S.
        stamps = []
        for d in rio.poses:
            self.assertEqual(len(d), 40)
            raw = d[8:16]
            self.assertIn(raw, rio.trigger_ts_bytes, 'Stream 2 stamp is not a trigger stamp')
            stamps.append(struct.unpack('<d', raw)[0])
        for older, newer in zip(stamps, stamps[1:]):
            self.assertGreater(newer, older, 'Stream 2 timestamps must strictly increase')
        self.assertGreaterEqual(stamps[0], starts[0], 'a pose older than the first S was sent')
        # In every phase, nothing between the run's start and that phase's LIVE start S: those
        # poses exist (the fake TavSLAM sends them) and only the companion's gate withholds them.
        for run_start, s_ts in zip(run_starts, starts):
            early = [t for t in stamps if run_start <= t < s_ts]
            self.assertEqual(early, [], f'{len(early)} poses before S={s_ts:.3f} were sent')

        s = self.stats[-1]
        print(f'[session] poses={len(rio.poses)} lives={s.session_lives} starts={s.session_starts} '
              f'failures={s.session_failures_total} rioRestarts={s.session_restarts_rio} '
              f'notLive={s.withheld_session_not_live} notInTable={s.withheld_session_not_in_table} '
              f'beforeStart={s.withheld_session_before_start} ringWritten={s.ring_written} '
              f'ringUnwritten={s.ring_unwritten} notAttached={s.ring_not_attached} '
              f'state={s.session_state} fault={s.session_fault} '
              f'rioAnswered={session.answered}')
        self.assertGreaterEqual(s.session_lives, 3)
        self.assertGreater(s.withheld_session_not_live, 0, 'the companion gate never acted')
        self.assertGreaterEqual(s.session_restarts_rio, 1)
        self.assertEqual(s.ring_unwritten, 0, 'a ring record was not written')
        self.assertEqual(s.ring_full_events, 0)
        self.assertGreater(s.ring_written, 1000)
        self.assertEqual(s.poses_sent, len(rio.poses))
        self.assertEqual(s.session_clock_backwards, 0, 'core calls saw time out of order')
