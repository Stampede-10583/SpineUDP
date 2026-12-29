#!/usr/bin/env python3
"""T4 / D1 tripwire: measure the session relay hop of option B (row 13 of the architecture page).

What is timed: the added latency between NetworkTables and the companion's ROS topics, i.e.
  forward  (RIO -> node):  NT /Spine/Session/rio set + flush  ->  ROS spine/session/rio_rx received
  reverse  (node -> RIO):  ROS spine/session/orin_tx published ->  NT /Spine/Session/orin received
through a real spine_stats process (rclpy + pyntcore) started by this script, over loopback NT4
and inter-process DDS. Both ends of each measurement are in THIS process, so one clock
(time.monotonic_ns) times both: no cross-machine clock is involved. This is a test harness: the
clock read here never reaches any row, packet or pose (D3).

What it leaves out: the RIO <-> Orin network hop (it exists in option A too, so the tripwire does
not count it) and the core's 0.1 s publish grid (also common to A and B). What it includes that A
would not have: NT client in Python, the ROS hop between two processes, and Python scheduling.

Usage (after scripts/build.sh; source scripts/env.sh first):
  python3 ros_ws/src/spine_bringup/scripts/measure_relay_hop.py --seconds 60 [--rate 10]
Prints count, p50, p90, p99, p99.9 and max in ms for each direction and the verdict against the
tripwire: p99 must be <= 10 % of T_to (T_to = 0.5 s PLACEHOLDER -> 50 ms).
"""

import argparse
import os
import signal
import subprocess
import sys
import threading
import time

import ntcore
import rclpy
from rclpy.node import Node
from spine_interfaces.msg import SessionRow

T_TO_S = 0.5            # PLACEHOLDER (Aiden 2026-12-09 / 2026-12-13)
TRIPWIRE_FRACTION = 0.10


def percentiles(samples_ns):
    if not samples_ns:
        return None
    s = sorted(samples_ns)

    def p(q):
        return s[min(len(s) - 1, int(round(q * (len(s) - 1))))] / 1e6
    return {'n': len(s), 'p50': p(0.50), 'p90': p(0.90), 'p99': p(0.99), 'p99.9': p(0.999),
            'max': s[-1] / 1e6}


class Harness(Node):
    def __init__(self):
        super().__init__('relay_hop_harness')
        self.lock = threading.Lock()
        self.fwd_sent, self.fwd = {}, []
        self.rev_sent, self.rev = {}, []
        self.create_subscription(SessionRow, 'spine/session/rio_rx', self.on_rio_rx, 100)
        self.orin_pub = self.create_publisher(SessionRow, 'spine/session/orin_tx', 100)

    def on_rio_rx(self, msg):
        t = time.monotonic_ns()
        if not msg.present or len(msg.values) < 3:
            return
        seq = msg.values[2]
        with self.lock:
            t0 = self.fwd_sent.pop(seq, None)
            if t0 is not None:
                self.fwd.append(t - t0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--seconds', type=float, default=60.0)
    ap.add_argument('--rate', type=float, default=10.0, help='rows per second each way (T_hb 0.1 s)')
    ap.add_argument('--port', type=int, default=25810, help='NT4 port for the private server')
    ap.add_argument('--warmup', type=float, default=3.0)
    args = ap.parse_args()

    nt = ntcore.NetworkTableInstance.create()
    nt.startServer('/tmp/relay_hop_networktables.json', '127.0.0.1', 0, args.port)
    opts = ntcore.PubSubOptions(sendAll=True, periodic=0.01, keepDuplicates=True)
    rio_pub = nt.getIntegerArrayTopic('/Spine/Session/rio').publish(opts)
    orin_sub = nt.getIntegerArrayTopic('/Spine/Session/orin').subscribe([], opts)

    rclpy.init()
    h = Harness()

    def on_orin(event):
        t = time.monotonic_ns()
        v = event.data.value
        if v is None or not v.isIntegerArray():
            return
        arr = v.getIntegerArray()
        if len(arr) < 3:
            return
        with h.lock:
            t0 = h.rev_sent.pop(arr[2], None)
            if t0 is not None:
                h.rev.append(t - t0)
    nt.addListener(orin_sub, ntcore.EventFlags.kValueAll, on_orin)

    stats = subprocess.Popen(
        ['ros2', 'run', 'spine_stats', 'spine_stats', '--ros-args',
         '-p', 'nt_server:=127.0.0.1', '-p', f'nt_port:={args.port}',
         '-p', 'period_s:=1.0', '-p', f'log_dir:={os.environ.get("TMPDIR", "/tmp")}/relay_hop_logs'],
        stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)

    spin = threading.Thread(target=rclpy.spin, args=(h,), daemon=True)
    spin.start()
    try:
        deadline = time.monotonic() + 20.0
        while not nt.getConnections() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not nt.getConnections():
            print('spine_stats never connected to the NT server', file=sys.stderr)
            return 2
        period = 1.0 / args.rate
        seq = 0
        t_start = time.monotonic()
        t_measure = t_start + args.warmup
        t_end = t_measure + args.seconds
        nxt = t_start
        while time.monotonic() < t_end:
            seq += 1
            measuring = time.monotonic() >= t_measure
            row = [1, 11, seq, 3, 0, 0, 0, -1, 0, 2, 0, 0, 0]        # RIO row shape, hb = seq
            orin = [1, 22, seq, 5, 0, 11, 0, 0, 0, -1, 0, 0, 0, 0]   # Orin row shape, hb = seq
            with h.lock:
                if measuring:
                    h.fwd_sent[seq] = time.monotonic_ns()
            rio_pub.set(row)
            nt.flush()
            m = SessionRow()
            m.values = orin
            m.present = True
            with h.lock:
                if measuring:
                    h.rev_sent[seq] = time.monotonic_ns()
            h.orin_pub.publish(m)
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))
        time.sleep(1.0)  # let the last rows land
    finally:
        os.killpg(stats.pid, signal.SIGINT)
        try:
            stats.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(stats.pid, signal.SIGKILL)
        h.destroy_node()
        rclpy.shutdown()
        ntcore.NetworkTableInstance.destroy(nt)

    limit_ms = T_TO_S * TRIPWIRE_FRACTION * 1e3
    worst = 0.0
    with h.lock:
        sent_fwd = len(h.fwd) + len(h.fwd_sent)
        sent_rev = len(h.rev) + len(h.rev_sent)
        results = (('forward NT->ROS (row 12 path)', h.fwd, sent_fwd),
                   ('reverse ROS->NT (row 11 path)', h.rev, sent_rev))
    print(f'relay hop, {args.seconds:.0f} s at {args.rate:g} rows/s each way, loopback, '
          f'spine_stats in its own process (ROUGH: this machine, not the Orin)')
    for name, samples, sent in results:
        p = percentiles(samples)
        if p is None:
            print(f'  {name}: no samples ({sent} sent)')
            worst = float('inf')
            continue
        print(f'  {name}: n={p["n"]}/{sent} p50={p["p50"]:.2f} p90={p["p90"]:.2f} '
              f'p99={p["p99"]:.2f} p99.9={p["p99.9"]:.2f} max={p["max"]:.2f} ms')
        worst = max(worst, p['p99'])
    verdict = 'PASS (stay on B)' if worst <= limit_ms else 'FAIL (tripwire: move to A)'
    print(f'  tripwire: worst p99 {worst:.2f} ms vs {limit_ms:.0f} ms (10 % of T_to {T_TO_S} s): '
          f'{verdict}')
    return 0 if worst <= limit_ms else 1


if __name__ == '__main__':
    sys.exit(main())
