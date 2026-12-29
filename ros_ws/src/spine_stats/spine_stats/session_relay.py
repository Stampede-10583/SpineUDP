"""Session handshake relay between NetworkTables and the companion (D5 option B).

docs/session-handshake.md sections 8 and 9. spine_stats is the Orin's only NT4 client, so it carries
the two handshake rows between NT and ROS, verbatim:

  NT /Spine/Session/rio  -> ROS spine/session/rio_rx   (SessionRow, present=False on unpublish or
                                                         NT disconnect)
  ROS spine/session/orin_tx -> NT /Spine/Session/orin  (created on the first row, so nothing appears
                                                         on NT while the companion's session.enabled
                                                         is false)

Both directions forward at once from the callback that received the value (no timer, no queue),
and the NT publisher is flushed after each set, so the relay adds only the NT and ROS hops. The
rows carry no time; this module reads no clock except in the opt-in hop measurement
(spine_bringup/scripts/measure_relay_hop.py does its own timing).

It also mirrors a few fields of the Orin row under Spine/Orin/session/* for dashboards, and returns
a short dict for the JSONL log whenever the state, fault or failure count changes.
"""

# Index of each field in the NT int[] rows (docs/session-handshake.md section 9). Keep in step with
# spine_link/session_core.hpp (OrinRow / RioRow) and frc.lib.SpineUDP SessionRows.
ORIN_ROW_LEN = 14
ORIN = {
    'version': 0, 'orin_sid': 1, 'hb': 2, 'state': 3, 'req_n': 4, 'echo_rio_sid': 5,
    'echo_rio_hb': 6, 'tavslam_instance': 7, 'tavslam_cam_mask': 8, 'live_start_seq': 9,
    'live_start_bits': 10, 'failures': 11, 'last_reason': 12, 'fault': 13,
}
RIO_ROW_LEN = 13
RIO = {
    'version': 0, 'rio_sid': 1, 'hb': 2, 'rio_state': 3, 'echo_orin_sid': 4, 'echo_orin_hb': 5,
    'ans_n': 6, 'start_seq': 7, 'start_bits': 8, 'gap_k': 9, 'answers_last_minute': 10,
    'fault': 11, 'enabled': 12,
}

STATE_NAMES = ['NOT_READY', 'WAIT_RIO', 'REQUESTING', 'MATCHING', 'CONFIRMING', 'LIVE', 'BACKOFF']
REASON_NAMES = [
    'NONE', 'NO_ANSWER', 'BITS_MISMATCH', 'NO_GAP', 'TOO_OLD', 'ANSWER_CHANGED', 'NOT_FOUND',
    'NO_LOCK', 'CONFIRM_TIMEOUT', 'RIO_NOT_LIVE', 'SESSION_DROPPED', 'ECHO_TIMEOUT',
    'TAVSLAM_REQUEST', 'STREAM3_RESTART', 'RIO_RESTART', 'TAVSLAM_RESTART', 'RIO_STALE',
    'TAVSLAM_STALE',
]
FAULT_NAMES = {
    0: 'NONE', 1: 'FAILURES', 2: 'NO_SESSION', 3: 'CAP_REACHED', 4: 'TAVSLAM_NOT_READY',
    10: 'RING_FULL', 11: 'RING_STALE_CONSUMER', 12: 'RING_VERSION', 13: 'RING_STALE_PRODUCER',
}

# Spine/Orin/session/<name> <- Orin row field
MIRRORED = {
    'state': 'state', 'reqN': 'req_n', 'failures': 'failures', 'lastReason': 'last_reason',
    'fault': 'fault', 'tavslamCamMask': 'tavslam_cam_mask', 'liveStartSeq': 'live_start_seq',
}


def _name(table, code):
    if isinstance(table, dict):
        return table.get(code, str(code))
    return table[code] if 0 <= code < len(table) else str(code)


def orin_mirror(values):
    """Orin row -> {Spine/Orin/session/<name>: int}, or None if the row is malformed."""
    if len(values) < ORIN_ROW_LEN or values[ORIN['version']] != 1:
        return None
    return {nt: int(values[ORIN[field]]) for nt, field in MIRRORED.items()}


def orin_summary(values):
    """Orin row -> the dict logged on a change of state, fault or failures (names spelled out)."""
    m = orin_mirror(values)
    if m is None:
        return None
    return {
        'state': _name(STATE_NAMES, m['state']),
        'fault': _name(FAULT_NAMES, m['fault']),
        'failures': m['failures'],
        'lastReason': _name(REASON_NAMES, m['lastReason']),
        'reqN': m['reqN'],
    }


class SessionRelay:
    """NT <-> ROS forwarding. ntcore and the ROS publisher are injected so tests can fake them."""

    def __init__(self, nt_instance, ros_publish_rio, ntcore_module, log=None):
        self._nt = nt_instance
        self._ntcore = ntcore_module
        self._publish_rio = ros_publish_rio
        self._log = log
        self._orin_pub = None
        self._orin_mirror_pubs = {}
        self._last_summary = None
        self.rio_rows = 0
        self.orin_rows = 0
        opts = ntcore_module.PubSubOptions(sendAll=True, periodic=0.01, keepDuplicates=True)
        self._rio_sub = nt_instance.getIntegerArrayTopic('/Spine/Session/rio').subscribe([], opts)
        mask = (ntcore_module.EventFlags.kValueAll | ntcore_module.EventFlags.kUnpublish)
        self._listener = nt_instance.addListener(self._rio_sub, mask, self._on_rio_event)
        self._conn_listener = nt_instance.addConnectionListener(False, self._on_connection)

    # NT thread
    def _on_rio_event(self, event):
        flags = self._ntcore.EventFlags
        if event.is_(flags.kUnpublish):
            self._publish_rio([], False)
            return
        value = event.data.value
        if value is None or not value.isIntegerArray():
            return
        self.rio_rows += 1
        self._publish_rio(list(value.getIntegerArray()), True)

    # NT thread
    def _on_connection(self, event):
        if not event.is_(self._ntcore.EventFlags.kConnected):
            self._publish_rio([], False)

    # ROS executor thread
    def on_orin_row(self, values):
        values = [int(v) for v in values]
        if self._orin_pub is None:
            opts = self._ntcore.PubSubOptions(sendAll=True, periodic=0.01, keepDuplicates=True)
            self._orin_pub = self._nt.getIntegerArrayTopic('/Spine/Session/orin').publish(opts)
            table = self._nt.getTable('Spine/Orin/session')
            self._orin_mirror_pubs = {n: table.getIntegerTopic(n).publish() for n in MIRRORED}
        self._orin_pub.set(values)
        self._nt.flush()
        self.orin_rows += 1
        mirror = orin_mirror(values)
        if mirror is not None:
            for name, v in mirror.items():
                self._orin_mirror_pubs[name].set(v)
        summary = orin_summary(values)
        key = None if summary is None else (summary['state'], summary['fault'],
                                            summary['failures'])
        if key != self._last_summary:
            self._last_summary = key
            if self._log is not None and summary is not None:
                self._log.write('session', **summary)

    def close(self):
        self._nt.removeListener(self._listener)
        self._nt.removeListener(self._conn_listener)
