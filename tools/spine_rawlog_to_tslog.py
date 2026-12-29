#!/usr/bin/env python3
"""Converts one Spine raw-log session (Robuzz, rolling .wpilog segments) into TavSLAM's replay input.

    tools/spine_rawlog_to_tslog.py SPINE_LOGS_DIR OUT_DIR [--session N]
    tools/spine_rawlog_to_tslog.py --selftest

Writes, in OUT_DIR (stdlib only):
  s4_records.bin  tslog records of type 10 (SPINE_STREAM4), one per sample, in sample order, as
                  TavSLAM's detector tool reads them (format from TavSLAM 2026-12-07: docs/INTERFACE.md
                  section 1, sim/tavsim/tslog/_v2.py; READ against its reference file
                  runs/r17/data/dev_odo/100/s4_records.bin):
                    u32 record_len (28 + 2 + 360) | u16 type 10 | u16 stream_id 204 | u32 seq
                    | i64 t_arrival_ns | i64 t_stamp_ns | u16 n_modules (4) | the 360 B datagram
                  t_stamp_ns = round(sample_ts * 1e9). There is no Orin in these logs, so
                  t_arrival_ns = t_stamp_ns (TavSLAM's request; stated in meta.json).
                  The datagram is verbatim from the log: drive_current stays NaN exactly as on the
                  wire, and its seq field is the LOGGER's sample count (a jump = a sample the logger
                  dropped), not the wire seq. The record seq is the record index.
  sidecar.csv     keyed by sample_ts (and the datagram seq): commanded speeds, cmd_ts, battery,
                  marker_bits, the SPARK current magnitudes, the Pigeon frame times (Phoenix time).
  meta.json       session, segment list, the startup marker verbatim, the applied CAN rates as the
                  marker states them, "truth": "none", the marker convention, and the reader's
                  summary.
"""
import argparse
import csv
import json
import os
import struct
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import spine_rawlog as rl  # noqa: E402

TYPE_SPINE_STREAM4 = 10
STREAM_ID = 204
HEADER = struct.Struct('<IHHIqq')  # 28 bytes
SIDE_COLS = ['sample_ts', 'datagram_seq', 'cmd_vx', 'cmd_vy', 'cmd_omega', 'cmd_field_relative',
             'cmd_ts', 'battery_v', 'marker_bits'] + ['current_mag%d' % i for i in range(rl.N)] + [
             'pig_gz_frame_ts_phoenix', 'pig_ax_frame_ts_phoenix', 'pig_yaw_frame_ts_phoenix']


def record(seq, sample_ts, datagram):
    ts_ns = int(round(sample_ts * 1e9))
    payload = struct.pack('<H', rl.N) + datagram
    return HEADER.pack(HEADER.size + len(payload), TYPE_SPINE_STREAM4, STREAM_ID, seq, ts_ns, ts_ns) + payload


def convert(files, out_dir, session):
    os.makedirs(out_dir, exist_ok=True)
    markers = []
    n = 0
    first = last = None
    with open(os.path.join(out_dir, 's4_records.bin'), 'wb') as fb, \
            open(os.path.join(out_dir, 'sidecar.csv'), 'w', newline='') as fc:
        w = csv.writer(fc)
        w.writerow(SIDE_COLS)
        for item in rl.iter_samples(files):
            if isinstance(item, tuple):
                if item[0] == 'marker':
                    markers.append({'after_sample_ts': last, 'text': item[1]})
                continue
            ts = item['sample_ts']
            fb.write(record(n, ts, item['_raw']))
            row = dict(item)
            row['datagram_seq'] = item['seq']
            w.writerow([row.get(c, '') for c in SIDE_COLS])
            first = ts if first is None else first
            last = ts
            n += 1
    startup = next((m['text'] for m in markers if m['text'].startswith('start:')), None)
    import io
    buf = io.StringIO()
    clean = rl.summarize(files, out=buf)
    meta = {
        'source': 'Spine raw log (Robuzz SpineRawLogger), converted by tools/spine_rawlog_to_tslog.py',
        'session': session,
        'segments': [os.path.basename(f) for f in files],
        'records': n,
        'sample_ts_first_s': first,
        'sample_ts_last_s': last,
        'truth': 'none',
        't_arrival_ns': 'equal to t_stamp_ns = round(sample_ts * 1e9): no Orin was present',
        'datagram_seq': 'the logger\'s own sample count; a jump is a sample the logger dropped',
        'drive_current': 'NaN on the wire (REV); magnitudes in sidecar.csv current_mag0..3 (FL, FR, RL, RR)',
        'startup_marker': startup,
        'can_rates_note': 'as the startup marker states them: Tier 1 = drive_pos, drive_vel, steer abs, '
                          'gyro_z; Tier 2 = everything else (incl. SPARK output current)',
        'marker_convention': {
            'bits': {'1': 'NORMAL block open (held)', '2': 'NORMAL press', '4': 'SKID press',
                     '8': 'ODD press', '16': 'IMPACT (unused this week)'},
            'event_window_s': rl.EVENT_WINDOW_S,
            'meaning': 'a SKID or ODD press refers to about the 5 s before it; a window, not a stamp. '
                       'Skids are never impacts.',
        },
        'markers': markers,
        'reader_summary': buf.getvalue(),
        'reader_clean': clean,
    }
    with open(os.path.join(out_dir, 'meta.json'), 'w') as f:
        json.dump(meta, f, indent=1)
    return n


def selftest():
    tmp = tempfile.mkdtemp()
    src = os.path.join(tmp, 'logs')
    os.makedirs(src)
    s0 = [(k, 10.0 + k * 0.005, 0) for k in range(50)]
    s1 = [(k, 10.0 + k * 0.005, rl.MARK_SKID if k == 70 else 0) for k in range(50, 100)]
    with open(os.path.join(src, 'spine_s0007_0000.wpilog'), 'wb') as f:
        f.write(rl._seg(s0, ['segment 0 of session 7', 'start: robuzz x spineudp y; CAN Tier 1 200.0 Hz, Tier 2 100.0 Hz']))
    with open(os.path.join(src, 'spine_s0007_0001.wpilog'), 'wb') as f:
        f.write(rl._seg(s1, ['segment 1 of session 7']))
    out = os.path.join(tmp, 'out')
    n = convert(rl.session_files([src]), out, 7)
    d = open(os.path.join(out, 's4_records.bin'), 'rb').read()
    ok = [('100 records', n == 100 and len(d) == 100 * 390)]
    p = 0
    good = True
    for i in range(100):
        ln, typ, sid, seq, ta, ts = HEADER.unpack_from(d, p)
        nm = struct.unpack_from('<H', d, p + 28)[0]
        dseq, sts = struct.unpack_from('<qd', d, p + 30)
        good &= (ln == 390 and typ == 10 and sid == 204 and seq == i and ta == ts
                 and ts == int(round(sts * 1e9)) and nm == 4 and dseq == i)
        p += ln
    ok.append(('headers and datagrams', good))
    meta = json.load(open(os.path.join(out, 'meta.json')))
    ok.append(('meta', meta['truth'] == 'none' and meta['records'] == 100
               and meta['startup_marker'].startswith('start:') and meta['reader_clean']))
    rows = list(csv.DictReader(open(os.path.join(out, 'sidecar.csv'))))
    ok.append(('sidecar', len(rows) == 100 and int(float(rows[70]['marker_bits'])) == rl.MARK_SKID
               and float(rows[0]['battery_v']) == 12.5))
    for name, passed in ok:
        print('%-22s %s' % (name, 'PASS' if passed else 'FAIL'))
    return all(p for _, p in ok)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('logs', nargs='?')
    ap.add_argument('out', nargs='?')
    ap.add_argument('--session', type=int)
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        sys.exit(0 if selftest() else 1)
    if not a.logs or not a.out:
        ap.error('give the spine-logs folder and an output folder')
    files = rl.session_files([a.logs], a.session)
    if not files:
        print('no spine_s*_*.wpilog files found')
        sys.exit(1)
    m = rl.NAME_RE.search(os.path.basename(files[0]))
    n = convert(files, a.out, int(m.group(1)) if m else None)
    print('%d records written to %s' % (n, a.out))


if __name__ == '__main__':
    main()
