"""A fake roboRIO for tests: sends Streams 1, 3 and 4, records every Stream 2 datagram.

It keeps its own "controller clock" (a monotonic offset), the way the real RIO keeps
MathSharedStore time, and builds packets exactly as SpineUDP.java does. The trigger stream can
inject the network misbehaviour the companion must handle: coalesced packets, duplicates, a
reordered older packet, a burst of lost packets, a junk datagram, and a robot-program restart.
Stream 4 (four modules, tick-only stamps) can inject a wrong-length datagram and a seq gap, and a
run can start with no triggers or pause the triggers while "disabled", to exercise the
companion's trigger stall check.
"""

import socket
import struct
import threading
import time


class FakeRio:

    RAW_MODULES = 4
    RAW_SIZE = 168 + 48 * RAW_MODULES
    # drive 0-3, steer 8-11, gyro 16, accel 17, yaw 18; bit 20 (enabled) is added per packet.
    RAW_STATUS_GOOD = 0xF | (0xF << 8) | (0x7 << 16)
    RAW_STATUS_ENABLED = 1 << 20

    def __init__(self, orin_host, odometry_port, trigger_port, pose_port, clock_base=500.0,
                 raw_port=None):
        self._orin_odom = (orin_host, odometry_port)
        self._orin_trig = (orin_host, trigger_port)
        self._orin_raw = (orin_host, raw_port) if raw_port else None
        self._tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx.bind(('127.0.0.1', pose_port))
        self._rx.settimeout(0.2)
        self._t0 = time.monotonic()
        self._clock_base = clock_base

        self.poses = []                 # (datagram bytes) in arrival order
        self.trigger_ts_bytes = set()   # raw 8-byte timestamps of every trigger sent
        self.junk_sent = 0
        self.lost_triggers = 0          # triggers that never appeared in any delivered packet
        self.raw_sample_ts_bytes = set()  # raw 8-byte sample_ts of every Stream 4 packet sent
        self.raw_junk_sent = 0
        self.raw_seq_gap = 0              # Stream 4 seq values skipped on purpose
        self.trigger_pauses = 0           # pauses long enough to be a stall (incl. a no-trigger start)
        self._stop = threading.Event()
        self._rx_thread = threading.Thread(target=self._receive, daemon=True)

    # ---------------------------------------------------------------------------------------
    def now(self):
        """The fake controller clock: never resets, like the RIO's across a program restart."""
        return self._clock_base + (time.monotonic() - self._t0)

    def _receive(self):
        while not self._stop.is_set():
            try:
                data, _ = self._rx.recvfrom(256)
            except socket.timeout:
                continue
            self.poses.append(data)

    # ---------------------------------------------------------------------------------------
    @staticmethod
    def trigger_packet(packet_seq, table):
        """table: list of (triggerSeq, timestamp), most recent first, up to 5 entries."""
        out = struct.pack('<q', packet_seq)
        for i in range(5):
            if i < len(table):
                out += struct.pack('<qd', *table[i])
            else:
                out += struct.pack('<qd', -1, 0.0)
        return out

    @classmethod
    def raw_packet(cls, seq, ts, enabled):
        """A 4-module Stream 4 packet with tick-only stamps (every _ts = sample_ts)."""
        status = cls.RAW_STATUS_GOOD | (cls.RAW_STATUS_ENABLED if enabled else 0)
        out = struct.pack('<qdq', seq, ts, status)
        for i in range(cls.RAW_MODULES):
            # drive_pos, drive_vel, drive_current, drive_ts, steer, steer_ts
            out += struct.pack('<6d', 0.1 * seq + i, 10.0, 2.0, ts, 0.25 * i, ts)
        nan = float('nan')
        out += struct.pack('<11d', 0.0, 0.0, 0.5, ts, 0.0, 0.0, 9.80665, ts, 1.0, 1.0, ts)
        out += struct.pack('<7d', *([nan] * 7))
        assert len(out) == cls.RAW_SIZE
        return out

    def run(self, seconds, trigger_hz=60.0, odom_hz=200.0, faults=True, no_trigger_lead_s=0.0,
            trigger_pause=None):
        """Runs one robot-program run: seq numbers from 0, clock continuing.

        no_trigger_lead_s: Streams 1 and 4 flow this long before the first trigger.
        trigger_pause: (start_s, duration_s) after the run starts with no triggers, and Stream 4
        reporting the robot disabled, as a pulser gated on enable would behave.
        """
        self._rx_thread.is_alive() or self._rx_thread.start()
        raw_seq = 0
        odom_seq = 0
        trig_seq = 0
        packet_seq = 0
        table = []          # (seq, ts), most recent first
        history = []        # every packet built, for the reordered-packet fault
        start = time.monotonic()
        end = start + seconds
        next_odom = start
        next_trig = start + no_trigger_lead_s
        if no_trigger_lead_s > 0.5:
            self.trigger_pauses += 1
        if trigger_pause and trigger_pause[1] > 0.5:
            self.trigger_pauses += 1
        while time.monotonic() < end:
            now_wall = time.monotonic()
            paused = bool(trigger_pause) and (
                trigger_pause[0] <= now_wall - start < trigger_pause[0] + trigger_pause[1])
            if now_wall >= next_odom:
                ts = self.now()
                self._tx.sendto(struct.pack('<q7d', odom_seq, ts, 0.01 * odom_seq, 0.0,
                                            0.0, 0.5, 0.0, 0.0), self._orin_odom)
                odom_seq += 1
                if self._orin_raw:
                    if faults and raw_seq == 300:
                        self._tx.sendto(b'\x00' * (self.RAW_SIZE - 8), self._orin_raw)  # wrong N
                        self.raw_junk_sent += 1
                    if faults and raw_seq == 400:
                        raw_seq += 3  # three Stream 4 packets lost
                        self.raw_seq_gap += 3
                    self.raw_sample_ts_bytes.add(struct.pack('<d', ts))
                    self._tx.sendto(self.raw_packet(raw_seq, ts, enabled=not paused),
                                    self._orin_raw)
                    raw_seq += 1
                next_odom += 1.0 / odom_hz
            if paused:
                next_trig = max(next_trig, now_wall)  # no pulses (and no triggerSeq) while paused
            elif now_wall >= next_trig:
                ts = self.now()
                self.trigger_ts_bytes.add(struct.pack('<d', ts))
                table = [(trig_seq, ts)] + table[:4]
                pkt = self.trigger_packet(packet_seq, table)
                history.append(pkt)
                packet_seq += 1
                k = trig_seq
                trig_seq += 1
                next_trig += 1.0 / trigger_hz

                if faults and 100 <= k <= 105:
                    continue  # 6 packets lost in a row: triggers 100 and 101 are never seen
                if faults and k % 25 == 7:
                    continue  # coalesced: the next packet carries this trigger too
                self._tx.sendto(pkt, self._orin_trig)
                if faults and k % 40 == 13:
                    self._tx.sendto(pkt, self._orin_trig)            # duplicate
                if faults and k == 50:
                    self._tx.sendto(history[-4], self._orin_trig)    # older packet, reordered
                if faults and k == 60:
                    self._tx.sendto(b'\x00' * 10, self._orin_trig)   # junk
                    self.junk_sent += 1
            time.sleep(0.0005)
        if faults and trig_seq > 106:
            self.lost_triggers += 2

    def close(self):
        self._stop.set()
        if self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        self._tx.close()
        self._rx.close()
