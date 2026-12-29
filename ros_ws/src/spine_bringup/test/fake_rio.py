"""A fake roboRIO for tests: sends Streams 1, 3 and 4, records every Stream 2 datagram.

It keeps its own "controller clock" (a monotonic offset), the way the real RIO keeps
MathSharedStore time, and builds packets exactly as SpineUDP.java does. The trigger stream can
inject the network misbehaviour the companion must handle: coalesced packets, duplicates, a
reordered older packet, a burst of lost packets, a junk datagram, and a robot-program restart.
Stream 4 (four modules, tick-only stamps) can inject a wrong-length datagram and a seq gap, and a
run can start with no triggers or pause the triggers while "disabled", to exercise the
companion's trigger stall check.
"""

import random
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
        self.session = None               # a FakeRioSession, if the handshake is exercised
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
        if self.session is not None:
            self.session.new_run()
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
            elif now_wall >= next_trig and self.session is not None and self.session.pulser_skip():
                next_trig += 1.0 / trigger_hz   # a skipped tick: no pulse, no triggerSeq
            elif now_wall >= next_trig:
                ts = self.now()
                if self.session is not None:
                    self.session.pulser_fired(trig_seq, ts)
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


def _f64_bits(ts):
    return struct.unpack('<q', struct.pack('<d', ts))[0]


class FakeRioSession:
    """The RIO end of the session handshake (docs/session-handshake.md sections 3, 4 and 9), as the
    bench robot's SessionResponder behaves, for the integration test. Not thread-hot: the trigger
    loop calls pulser_skip()/pulser_fired(); a 0.1 s loop calls update() with the Orin row.

    RIO row: [version, rio_sid, hb, rio_state, echo_orin_sid, echo_orin_hb, ans_n, start_seq,
              start_bits, gap_k, answers_last_minute, fault, enabled]
    """

    WAIT_ORIN, GAP_PENDING, ANSWERED, LIVE, LOST = range(5)
    ORIN_REQUESTING, ORIN_LIVE = 2, 5

    def __init__(self, now, k=2, t_to=0.5, seed=None):
        self._now = now                     # the fake controller clock (RIO time)
        self.k = k
        self.t_to = t_to
        self._rng = random.Random(seed)
        self.restart()

    def restart(self):
        """A robot-program restart: new rio_sid, everything else forgotten."""
        self.rio_sid = self._rng.randrange(1, 2**62)
        self.hb = 0
        self.state = self.WAIT_ORIN
        self.orin_sid = 0
        self.orin_hb = 0
        self.orin_hb_seen_at = None
        self.ans_n = 0
        self.start_seq = -1
        self.start_ts = None
        self.answers = []
        self._pending_n = 0                 # main loop -> pulser
        self._skips_left = 0
        self._fired = None                  # pulser -> main loop: (n, seq, ts)
        self._any_trigger = False           # a trigger fired in this run (S needs an S-1)
        self.lives = 0
        self.answered = 0

    def new_run(self):
        """triggerSeq restarts from 0 (FakeRio.run): the next trigger is the run's first."""
        self._any_trigger = False

    # trigger loop ------------------------------------------------------------------------
    def pulser_skip(self):
        # As SessionStartGate: never make the run's first trigger S (S needs an S-1).
        if self._pending_n and self._skips_left > 0 and self._any_trigger:
            self._skips_left -= 1
            return True
        return False

    def pulser_fired(self, seq, ts):
        first = not self._any_trigger
        self._any_trigger = True
        if first:
            return  # the run's first trigger is never S
        if self._pending_n and self._skips_left == 0 and self._fired is None:
            self._fired = (self._pending_n, seq, ts)
            self._pending_n = 0

    # 0.1 s loop -----------------------------------------------------------------------------
    def update(self, orin):
        now = self._now()
        self.hb += 1
        fresh = False
        if orin is not None and len(orin) >= 14 and orin[0] == 1:
            if orin[2] != self.orin_hb or orin[1] != self.orin_sid:
                self.orin_hb_seen_at = now
            self.orin_sid, self.orin_hb = orin[1], orin[2]
            fresh = self.orin_hb_seen_at is not None and now - self.orin_hb_seen_at <= self.t_to
        if not fresh:
            if self.state in (self.ANSWERED, self.LIVE):
                self.state = self.LOST
            elif self.state != self.LOST:
                self.state = self.WAIT_ORIN
            return self.row()
        if self._fired is not None:
            n, seq, ts = self._fired
            self._fired = None
            self.ans_n, self.start_seq, self.start_ts = n, seq, ts
            self.answered += 1
            self.state = self.ANSWERED
        orin_state, req_n = orin[3], orin[4]
        if (orin_state == self.ORIN_REQUESTING and req_n > 0 and req_n != self.ans_n
                and not self._pending_n and self._fired is None):
            self.answers = [t for t in self.answers if now - t < 60.0]
            if len(self.answers) < 6:
                self.answers.append(now)
                self._pending_n = req_n
                self._skips_left = self.k
                self.state = self.GAP_PENDING
        live_match = (orin_state == self.ORIN_LIVE and orin[5] == self.rio_sid
                      and orin[4] == self.ans_n and orin[9] == self.start_seq
                      and self.start_ts is not None and orin[10] == _f64_bits(self.start_ts))
        if live_match and self.state != self.LIVE:
            self.state = self.LIVE
            self.lives += 1
        elif not live_match and self.state == self.LIVE:
            self.state = self.WAIT_ORIN
        elif self.state == self.LOST:
            self.state = self.WAIT_ORIN
        return self.row()

    def allows_pose(self, ts):
        return self.state == self.LIVE and self.start_ts is not None and ts >= self.start_ts

    def row(self):
        bits = _f64_bits(self.start_ts) if self.start_ts is not None else 0
        return [1, self.rio_sid, self.hb, self.state, self.orin_sid, self.orin_hb, self.ans_n,
                self.start_seq, bits, self.k, len(self.answers), 0, 0]
