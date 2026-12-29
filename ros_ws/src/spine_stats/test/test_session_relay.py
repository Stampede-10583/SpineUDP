"""SessionRelay with a fake ntcore: rows are forwarded verbatim in both directions, the NT topic
/Spine/Session/orin does not exist until the companion sends a row (inert while disabled), and an
unpublish or a disconnect reaches the companion as present=False."""

from spine_stats.session_relay import ORIN, ORIN_ROW_LEN, SessionRelay, orin_summary


class _Flags:
    kValueAll = 1
    kUnpublish = 2
    kConnected = 4


class _Event:
    def __init__(self, flags, value=None):
        self._flags = flags
        self.data = type('D', (), {'value': value})()

    def is_(self, f):
        return bool(self._flags & f)


class _Value:
    def __init__(self, arr):
        self._arr = arr

    def isIntegerArray(self):
        return True

    def getIntegerArray(self):
        return self._arr


class _Pub:
    def __init__(self, log, name):
        self.log, self.name = log, name

    def set(self, v):
        self.log.append((self.name, v))


class _Topic:
    def __init__(self, inst, name):
        self.inst, self.name = inst, name

    def subscribe(self, default, opts):
        return ('sub', self.name)

    def publish(self, opts=None):
        self.inst.published.append(self.name)
        return _Pub(self.inst.sets, self.name)


class _Table:
    def __init__(self, inst, prefix):
        self.inst, self.prefix = inst, prefix

    def getIntegerTopic(self, n):
        return _Topic(self.inst, f'/{self.prefix}/{n}')


class _Inst:
    def __init__(self):
        self.published, self.sets, self.listeners, self.flushes = [], [], [], 0

    def getIntegerArrayTopic(self, name):
        return _Topic(self, name)

    def getTable(self, name):
        return _Table(self, name)

    def addListener(self, sub, mask, cb):
        self.listeners.append(cb)
        return len(self.listeners)

    def addConnectionListener(self, immediate, cb):
        self.conn = cb
        return 99

    def removeListener(self, h):
        pass

    def flush(self):
        self.flushes += 1


class _NtModule:
    EventFlags = _Flags

    class PubSubOptions:
        def __init__(self, **kw):
            self.kw = kw


class _Log:
    def __init__(self):
        self.records = []

    def write(self, kind, **kw):
        self.records.append((kind, kw))


def _orin_row(state=5, fault=0, failures=0):
    row = [0] * ORIN_ROW_LEN
    row[ORIN['version']] = 1
    row[ORIN['state']] = state
    row[ORIN['fault']] = fault
    row[ORIN['failures']] = failures
    return row


def test_rio_row_forwarded_verbatim_and_unpublish_is_absent():
    inst, got = _Inst(), []
    SessionRelay(inst, lambda v, p: got.append((v, p)), _NtModule)
    row = [1, -5, 7, 3, 9, 10, 2, 44, -4616189618054758400, 2, 1, 0, 1]
    inst.listeners[0](_Event(_Flags.kValueAll, _Value(row)))
    inst.listeners[0](_Event(_Flags.kUnpublish))
    inst.conn(_Event(0))  # disconnect
    assert got == [(row, True), ([], False), ([], False)]


def test_orin_topic_absent_until_first_row_then_flushed():
    inst = _Inst()
    relay = SessionRelay(inst, lambda v, p: None, _NtModule)
    assert '/Spine/Session/orin' not in inst.published
    row = _orin_row()
    relay.on_orin_row(row)
    assert '/Spine/Session/orin' in inst.published
    assert ('/Spine/Session/orin', row) in inst.sets
    assert inst.flushes == 1
    assert ('/Spine/Orin/session/state', 5) in inst.sets


def test_log_only_on_state_fault_or_failures_change():
    inst, log = _Inst(), _Log()
    relay = SessionRelay(inst, lambda v, p: None, _NtModule, log)
    relay.on_orin_row(_orin_row(state=2))
    relay.on_orin_row(_orin_row(state=2))
    relay.on_orin_row(_orin_row(state=6, failures=1))
    relay.on_orin_row(_orin_row(state=6, failures=1, fault=1))
    assert [r[1]['state'] for r in log.records] == ['REQUESTING', 'BACKOFF', 'BACKOFF']
    assert log.records[-1][1]['fault'] == 'FAILURES'


def test_malformed_orin_row_has_no_summary():
    assert orin_summary([1, 2, 3]) is None
    bad = _orin_row()
    bad[0] = 2
    assert orin_summary(bad) is None
