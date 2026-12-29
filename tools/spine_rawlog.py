#!/usr/bin/env python3
"""Reader for the Spine raw log that Robuzz writes on the roboRIO (stdlib only, Python 3.8+).

    tools/spine_rawlog.py DIR_OR_FILES...                 summary of the newest session in DIR
    tools/spine_rawlog.py DIR --session 3                 a given session
    tools/spine_rawlog.py DIR --csv out.csv               one row per 200 Hz sample
    tools/spine_rawlog.py DIR --markers                   every text marker, in order
    tools/spine_rawlog.py --selftest

The files are rolling .wpilog segments named spine_s<session>_<segment>.wpilog (Robuzz
SpineLogFiles). The format is in docs/robot-a-kit/rawlog-format.md. Times are SpineClock seconds
(the RIO's FPGA clock) taken from sample_ts inside each Stream 4 datagram; the .wpilog record
timestamps are when the writer thread wrote the record and are not used.

As a library: iter_samples(files) yields one dict per sample (see Sample below); TavSLAM's
converter builds on it.

Exit status: 0 if the log reads cleanly, 1 if a segment other than the last is truncated, samples
were dropped or sample_ts went backwards. A truncated last segment is normal after a power cut and
is only noted.
"""
import argparse
import csv
import math
import os
import re
import struct
import sys
import tempfile

N = 4
RAW_SIZE = 24 + 48 * N + 88 + 56  # 360
OFF_PIG = 24 + 48 * N  # 216
AUX_LEN = 7
MARK_NORMAL_BLOCK = 1
MARK_NORMAL_PRESS = 2
MARK_SKID = 4
MARK_ODD = 8
MARK_IMPACT = 16
EVENT_WINDOW_S = 5.0  # a SKID or ODD press refers to the last few seconds (PLACEHOLDER)
MIN_RATE_HZ = 190.0  # the tick is 200 Hz
MAX_GAP_FRACTION = 0.01  # gaps over 7.5 ms
MAX_TS_ULP_S = 1e-5  # sample_ts must resolve 10 us or better
NAME_RE = re.compile(r'spine_s(\d+)_(\d+)\.wpilog$')


# ----------------------------------------------------------------------------------------------
# .wpilog records

def read_records(path):
    """Yields (entry name, payload bytes) for every data record; returns early on a truncated tail.

    Sets read_records.truncated[path] = True if the file ends inside a record.
    """
    with open(path, 'rb') as f:
        d = f.read()
    if len(d) < 12 or (len(d) < 12 + struct.unpack_from('<I', d, 8)[0]):
        read_records.truncated[path] = True  # empty or cut inside the header (power cut at open)
        return
    if d[:6] != b'WPILOG':
        raise ValueError('%s: not a .wpilog' % path)
    p = 12 + struct.unpack_from('<I', d, 8)[0]
    names = {}
    truncated = False
    while p < len(d):
        b = d[p]
        el, sl, tl = (b & 3) + 1, ((b >> 2) & 3) + 1, ((b >> 4) & 7) + 1
        p += 1
        if p + el + sl + tl > len(d):
            truncated = True
            break
        e = int.from_bytes(d[p:p + el], 'little')
        p += el
        sz = int.from_bytes(d[p:p + sl], 'little')
        p += sl + tl
        if p + sz > len(d):
            truncated = True
            break
        pl = d[p:p + sz]
        p += sz
        if e == 0:
            if pl and pl[0] == 0:
                eid = struct.unpack_from('<I', pl, 1)[0]
                nl = struct.unpack_from('<I', pl, 5)[0]
                names[eid] = pl[9:9 + nl].decode('utf-8', 'replace')
            continue
        yield names.get(e, '?%d' % e), pl
    read_records.truncated[path] = truncated


read_records.truncated = {}


def session_files(args_paths, session=None):
    """The segment files of one session, in order. A directory picks the newest session (or the
    one asked for); explicit files are taken as given, sorted by name."""
    files = []
    for a in args_paths:
        if os.path.isdir(a):
            files += [os.path.join(a, f) for f in os.listdir(a) if NAME_RE.search(f)]
        else:
            files.append(a)
    if not files:
        return []
    sessions = {}
    for f in files:
        m = NAME_RE.search(os.path.basename(f))
        key = (int(m.group(1)), int(m.group(2))) if m else (0, 0)
        sessions.setdefault(key[0], []).append((key[1], f))
    s = session if session is not None else max(sessions)
    return [f for _, f in sorted(sessions.get(s, []))]


# ----------------------------------------------------------------------------------------------
# samples

def decode_stream4(pl):
    """The Stream 4 datagram (N = 4) as a dict of floats/ints."""
    seq, ts, status = struct.unpack_from('<qdq', pl, 0)
    s = {'seq': seq, 'sample_ts': ts, 'status': status, 'enabled': (status >> 20) & 1}
    for i in range(N):
        o = 24 + 48 * i
        pos, vel, cur, _dts, steer, _sts = struct.unpack_from('<6d', pl, o)
        s['drive_pos%d' % i] = pos
        s['drive_vel%d' % i] = vel
        s['drive_current%d' % i] = cur
        s['steer%d' % i] = steer
    g = struct.unpack_from('<11d', pl, OFF_PIG)
    s.update({'gyro_x': g[0], 'gyro_y': g[1], 'gyro_z': g[2], 'accel_x': g[4], 'accel_y': g[5],
              'accel_z': g[6], 'accum_z': g[8], 'yaw': g[9]})
    return s


def iter_samples(files):
    """Yields one dict per sample across the segments, in order, with the aux fields, the current
    magnitudes and the Pigeon frame times merged in. Also yields ('marker', text) tuples in place."""
    for path in files:
        cur = None
        for name, pl in read_records(path):
            if name == 'spine/stream4':
                if cur is not None:
                    yield cur
                cur = decode_stream4(pl) if len(pl) == RAW_SIZE else None
                if cur is not None:
                    cur['_file'] = os.path.basename(path)
                    cur['_raw'] = bytes(pl)  # the exact datagram, for converters
            elif name == 'spine/aux' and cur is not None and len(pl) == 8 * AUX_LEN:
                a = struct.unpack('<%dd' % AUX_LEN, pl)
                cur.update({'cmd_vx': a[0], 'cmd_vy': a[1], 'cmd_omega': a[2],
                            'cmd_field_relative': a[3], 'cmd_ts': a[4], 'battery_v': a[5],
                            'marker_bits': int(a[6]) if a[6] == a[6] else 0})
            elif name == 'spine/driveOutputCurrentMagA' and cur is not None:
                for i, v in enumerate(struct.unpack('<%dd' % (len(pl) // 8), pl)):
                    cur['current_mag%d' % i] = v
            elif name == 'spine/pigeonFrameTsPhoenix' and cur is not None and len(pl) == 24:
                gz, ax, yw = struct.unpack('<3d', pl)
                cur.update({'pig_gz_frame_ts_phoenix': gz, 'pig_ax_frame_ts_phoenix': ax,
                            'pig_yaw_frame_ts_phoenix': yw})
            elif name == 'spine/marker':
                yield ('marker', pl.decode('utf-8', 'replace'))
            elif name == 'spine/logDrops' and len(pl) == 8:
                yield ('drops', struct.unpack('<q', pl)[0])
        if cur is not None:
            yield cur


CSV_COLS = (['seq', 'sample_ts', 'status', 'enabled']
            + ['%s%d' % (k, i) for i in range(N) for k in ('drive_pos', 'drive_vel', 'steer')]
            + ['gyro_x', 'gyro_y', 'gyro_z', 'accel_x', 'accel_y', 'accel_z', 'accum_z', 'yaw',
               'cmd_vx', 'cmd_vy', 'cmd_omega', 'cmd_field_relative', 'cmd_ts', 'battery_v',
               'marker_bits']
            + ['current_mag%d' % i for i in range(N)]
            + ['pig_gz_frame_ts_phoenix', 'pig_ax_frame_ts_phoenix', 'pig_yaw_frame_ts_phoenix'])


# ----------------------------------------------------------------------------------------------
# summary

def summarize(files, out=sys.stdout, csv_path=None, show_markers=False):
    ok = True
    n = 0
    first_ts = last_ts = None
    last_seq = None
    seq_gaps = 0
    backwards = 0
    ts_gaps = 0
    enabled = 0
    with_cmd = 0
    status_hist = {}
    batt = [None, None]
    markers = []
    drops = 0
    events = []  # (sample_ts, kind)
    normal_open = None
    blocks = []
    writer = None
    fcsv = None
    if csv_path:
        fcsv = open(csv_path, 'w', newline='')
        writer = csv.writer(fcsv)
        writer.writerow(CSV_COLS)
    for item in iter_samples(files):
        if isinstance(item, tuple):
            if item[0] == 'marker':
                markers.append((last_ts, item[1]))
            else:
                drops = max(drops, item[1])
            continue
        s = item
        n += 1
        ts = s['sample_ts']
        if first_ts is None:
            first_ts = ts
        if last_ts is not None:
            if ts < last_ts:
                backwards += 1
            elif ts - last_ts > 0.0075:
                ts_gaps += 1
        if last_seq is not None and s['seq'] != last_seq + 1:
            seq_gaps += s['seq'] - last_seq - 1
        last_ts, last_seq = ts, s['seq']
        enabled += s['enabled']
        c = s.get('cmd_vx')
        if c is not None and c == c:
            with_cmd += 1
        status_hist[s['status']] = status_hist.get(s['status'], 0) + 1
        b = s.get('battery_v')
        if b is not None and b == b:
            batt[0] = b if batt[0] is None else min(batt[0], b)
            batt[1] = b if batt[1] is None else max(batt[1], b)
        bits = s.get('marker_bits', 0)
        for bit, kind in ((MARK_SKID, 'SKID'), (MARK_ODD, 'ODD'), (MARK_IMPACT, 'IMPACT')):
            if bits & bit:
                events.append((ts, kind))
        is_open = bool(bits & MARK_NORMAL_BLOCK)
        if is_open and normal_open is None:
            normal_open = ts
        elif not is_open and normal_open is not None:
            blocks.append((normal_open, ts))
            normal_open = None
        if writer:
            writer.writerow([s.get(c, '') for c in CSV_COLS])
    if normal_open is not None:
        blocks.append((normal_open, None))
    if fcsv:
        fcsv.close()

    trunc = [os.path.basename(f) for f in files if read_records.truncated.get(f)]
    print('files: %d (%s .. %s)' % (len(files), os.path.basename(files[0]) if files else '-',
                                    os.path.basename(files[-1]) if files else '-'), file=out)
    if n == 0:
        print('no samples', file=out)
        return False
    dur = last_ts - first_ts
    print('samples: %d over %.1f s of SpineClock, %.2f Hz' % (n, dur, (n - 1) / dur if dur > 0 else 0),
          file=out)
    print('dropped by the logger: %d (seq gaps), logDrops counter %d' % (seq_gaps, drops), file=out)
    print('sample_ts: %d gaps > 7.5 ms, %d backwards' % (ts_gaps, backwards), file=out)
    print('enabled: %.1f %% of samples' % (100.0 * enabled / n), file=out)
    print('commanded speeds present in %d samples (NaN until the first teleop command)' % with_cmd,
          file=out)
    top = sorted(status_hist.items(), key=lambda kv: -kv[1])[:5]
    print('status words: ' + ', '.join('0x%x x%d' % kv for kv in top), file=out)
    if batt[0] is not None:
        print('battery: %.2f .. %.2f V' % (batt[0], batt[1]), file=out)
    print('NORMAL blocks: %d' % len(blocks), file=out)
    for a, b in blocks:
        print('  %.2f .. %s s' % (a, '%.2f' % b if b is not None else 'end of log (never closed)'),
              file=out)
    print('events (window = the %.0f s before the press): %d' % (EVENT_WINDOW_S, len(events)), file=out)
    for t, k in events:
        print('  %-6s press at %.2f s, window %.2f .. %.2f s' % (k, t, t - EVENT_WINDOW_S, t), file=out)
    last = os.path.basename(files[-1])
    early = [t for t in trunc if t != last]
    if last in trunc:
        print('note: the last segment %s ends mid-record (normal after a power cut: the robot is '
              'switched off by its breaker)' % last, file=out)
    if early:
        print('TRUNCATED segments before the last one (data lost mid-session): ' + ', '.join(early),
              file=out)
    if show_markers:
        print('markers:', file=out)
        for t, text in markers:
            print('  [%s] %s' % ('%.2f' % t if t is not None else '-', text), file=out)
    # Rate and clock checks (added 2026-12-08: a robot whose loops all ran at 38 Hz and whose
    # clock read 4.97e12 s passed as clean). The tick is 200 Hz; at most 1 % of gaps over 7.5 ms.
    rate = (n - 1) / dur if dur > 0 else 0.0
    slow = n > 1 and rate < MIN_RATE_HZ
    gappy = n > 1 and ts_gaps > MAX_GAP_FRACTION * (n - 1)
    coarse = math.ulp(max(abs(first_ts), abs(last_ts))) > MAX_TS_ULP_S
    if slow:
        print('SLOW: %.2f Hz, below %.0f Hz (the odometry tick is 200 Hz)' % (rate, MIN_RATE_HZ),
              file=out)
    if gappy:
        print('LATE TICKS: %.1f %% of gaps over 7.5 ms (limit %.0f %%)'
              % (100.0 * ts_gaps / (n - 1), 100 * MAX_GAP_FRACTION), file=out)
    if coarse:
        print('CLOCK: sample_ts near %.6g s only resolves %.3g ms; a roboRIO clock reads seconds '
              'since boot' % (last_ts, 1000 * math.ulp(abs(last_ts))), file=out)
    # The robot's own clock guard (Robuzz ClockGuard, 2026-12-08): identity and clock lines are
    # printed; any CLOCK_BAD marker (startup or a segment header) fails the session.
    clock_bad = [text for _, text in markers if 'CLOCK_BAD' in text]
    for _, text in markers:
        if text.startswith('roboRIO identity:') or text.startswith('clock OK:') \
                or text.startswith('CLOCK_BAD'):
            print(text, file=out)
    if clock_bad:
        print('CLOCK_BAD: %d marker(s); first: %s' % (len(clock_bad), clock_bad[0]), file=out)
    ok = (not early and seq_gaps == 0 and drops == 0 and backwards == 0
          and not slow and not gappy and not coarse and not clock_bad)
    print('RESULT: %s' % ('clean' if ok else 'PROBLEMS (see above)'), file=out)
    return ok


# ----------------------------------------------------------------------------------------------
# self-test: writes two synthetic segments in the robot's layout and reads them back

def _rec(entry, payload, ts=0):
    return bytes([0x00 | (3 << 2) | (7 << 4) | 3]) + struct.pack('<IIQ', entry, len(payload), ts) + payload


def _start(entry, name, typ):
    nb, tb = name.encode(), typ.encode()
    return _rec(0, b'\x00' + struct.pack('<I', entry) + struct.pack('<I', len(nb)) + nb
                + struct.pack('<I', len(tb)) + tb + struct.pack('<I', 0))


def _seg(samples, markers, truncate=False):
    d = b'WPILOG' + struct.pack('<HI', 0x0100, 0)
    d += _start(1, 'spine/stream4', 'raw') + _start(2, 'spine/aux', 'double[]')
    d += _start(3, 'spine/marker', 'string')
    for text in markers:
        d += _rec(3, text.encode())
    for seq, ts, bits in samples:
        raw = struct.pack('<qdq', seq, ts, 0x170f0f) + b'\x00' * (RAW_SIZE - 24)
        d += _rec(1, raw) + _rec(2, struct.pack('<7d', 0.5, 0, 0, 0, ts, 12.5, float(bits)))
    return d[:-5] if truncate else d


def selftest():
    tmp = tempfile.mkdtemp()
    s0 = [(k, k * 0.005, 0) for k in range(100)]
    s1 = [(k, k * 0.005, (MARK_NORMAL_BLOCK if 120 <= k < 160 else 0) | (MARK_SKID if k == 150 else 0))
          for k in range(100, 200)]
    with open(os.path.join(tmp, 'spine_s0002_0000.wpilog'), 'wb') as f:
        f.write(_seg(s0, ['segment 0 of session 2']))
    with open(os.path.join(tmp, 'spine_s0002_0001.wpilog'), 'wb') as f:
        f.write(_seg(s1, ['segment 1 of session 2']))
    with open(os.path.join(tmp, 'spine_s0001_0000.wpilog'), 'wb') as f:
        f.write(_seg(s0[:10], []))
    import io
    buf = io.StringIO()
    files = session_files([tmp])
    good = summarize(files, out=buf, csv_path=os.path.join(tmp, 'x.csv'))
    text = buf.getvalue()
    checks = [
        ('newest session picked', len(files) == 2),
        ('clean', good),
        ('200 samples', 'samples: 200 ' in text),
        ('one NORMAL block', 'NORMAL blocks: 1' in text and '0.60 .. 0.80 s' in text),
        ('one SKID', 'SKID   press at 0.75 s' in text),
        ('csv rows', sum(1 for _ in open(os.path.join(tmp, 'x.csv'))) == 201),
    ]
    with open(os.path.join(tmp, 'spine_s0003_0000.wpilog'), 'wb') as f:
        f.write(_seg(s0, []))
    with open(os.path.join(tmp, 'spine_s0003_0001.wpilog'), 'wb') as f:
        f.write(_seg([(k, k * 0.005, 0) for k in range(100, 150)], [], truncate=True))
    buf3 = io.StringIO()
    last_ok = summarize(session_files([tmp]), out=buf3)
    checks.append(('truncated last: note', last_ok and 'ends mid-record' in buf3.getvalue()))
    with open(os.path.join(tmp, 'spine_s0005_0000.wpilog'), 'wb') as f:
        f.write(_seg(s0, []))
    open(os.path.join(tmp, 'spine_s0005_0001.wpilog'), 'wb').close()  # empty: cut at open
    buf4 = io.StringIO()
    checks.append(('empty last: note', summarize(session_files([tmp], 5), out=buf4)
                   and 'ends mid-record' in buf4.getvalue()))
    with open(os.path.join(tmp, 'spine_s0004_0000.wpilog'), 'wb') as f:
        f.write(_seg(s0, [], truncate=True))
    with open(os.path.join(tmp, 'spine_s0004_0001.wpilog'), 'wb') as f:
        f.write(_seg([(k, k * 0.005, 0) for k in range(100, 150)], []))
    buf2 = io.StringIO()
    bad = summarize(session_files([tmp], 4), out=buf2)
    checks.append(('truncated early: fail', not bad and 'TRUNCATED' in buf2.getvalue()))
    with open(os.path.join(tmp, 'spine_s0006_0000.wpilog'), 'wb') as f:
        f.write(_seg(s0, ['segment 0 of session 6 (x), SpineClock 0.5 s, free 9 MB; clock OK: '
                          'SpineClock 0.5 s, OS uptime 30.0 s, since start 0.0 s (monotonic 0.0 s)',
                          'roboRIO identity: serial 0000, team 10583']))
    with open(os.path.join(tmp, 'spine_s0006_0001.wpilog'), 'wb') as f:
        f.write(_seg([(k, k * 0.005, 0) for k in range(100, 150)],
                     ['segment 1 of session 6 (y), SpineClock 0.6 s, free 9 MB; CLOCK_BAD (rate '
                      '1.5x the OS monotonic clock): SpineClock 0.6 s']))
    buf5 = io.StringIO()
    cb = summarize(session_files([tmp], 6), out=buf5)
    checks.append(('CLOCK_BAD marker: fail', not cb and 'CLOCK_BAD: 1 marker' in buf5.getvalue()
                   and 'roboRIO identity: serial 0000' in buf5.getvalue()))
    for name, passed in checks:
        print('%-22s %s' % (name, 'PASS' if passed else 'FAIL'))
    if not all(p for _, p in checks):
        print(text)
        print(buf3.getvalue())
        print(buf2.getvalue())
    return all(p for _, p in checks)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('paths', nargs='*')
    ap.add_argument('--session', type=int)
    ap.add_argument('--csv')
    ap.add_argument('--markers', action='store_true')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        sys.exit(0 if selftest() else 1)
    if not a.paths:
        ap.error('give a directory or files')
    files = session_files(a.paths, a.session)
    if not files:
        print('no spine_s*_*.wpilog files found')
        sys.exit(1)
    sys.exit(0 if summarize(files, csv_path=a.csv, show_markers=a.markers) else 1)


if __name__ == '__main__':
    main()
