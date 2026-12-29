#!/usr/bin/env python3
"""Offline check of a Spine robot capture: a tcpdump pcap and, optionally, the RIO's raw .wpilog.

Runs on the receiving laptop right after a capture, with nothing but Python 3 (stdlib only), so a
10-minute capture can be judged before leaving the robot. It does not need the companion node.

    tools/spine_capture_check.py capture.pcap [raw.wpilog | spine-logs/] [--stream4-port 5804] [--stream3-port 5803]
    tools/spine_capture_check.py --selftest

What it reports:
  Stream 4 (raw odometry): packets, seq gaps and restarts, sample_ts going backwards, the rate,
    the status words seen, and wrong-length datagrams.
  Stream 3 (trigger table): the trigger train rebuilt from the five most-recent-first entries:
    triggerSeq gaps, a stamp that changed between packets (must never happen), and stalls, i.e. a
    gap of more than 0.5 s of RIO time between consecutive triggers (the companion's rule).
  With the .wpilog: whether every captured Stream 4 datagram is in the log's spine/stream4 entry,
    matched by sample_ts and compared byte for byte except the seq field (the log's seq is its own
    count), and which log markers fall inside the capture.

pcap capture times are the laptop's clock and are used for nothing but the capture's length.
Exit status 0 when every check passes, 1 otherwise.
"""
import argparse
import os
import struct
import sys
import tempfile

RAW_N = 4
RAW_SIZE = 24 + 48 * RAW_N + 88 + 56  # 360 at N = 4
TRIG_SIZE = 8 + 5 * 16  # 88
STALL_S = 0.5


# ----------------------------------------------------------------------------------------------
# pcap (classic libpcap format, as tcpdump -w writes it)

def read_pcap_udp(path):
    """Yields (capture_time_s, dst_port, payload) for every IPv4 UDP datagram."""
    with open(path, 'rb') as f:
        data = f.read()
    if len(data) < 24:
        raise ValueError('not a pcap file (too short)')
    magic = data[:4]
    if magic in (b'\xd4\xc3\xb2\xa1', b'\x4d\x3c\xb2\xa1'):
        e = '<'
    elif magic in (b'\xa1\xb2\xc3\xd4', b'\xa1\xb2\x3c\x4d'):
        e = '>'
    elif magic == b'\x0a\x0d\x0d\x0a':
        raise ValueError('pcapng: re-capture with tcpdump -w (classic pcap), or convert with editcap -F pcap')
    else:
        raise ValueError('not a pcap file')
    nano = magic in (b'\x4d\x3c\xb2\xa1', b'\xa1\xb2\x3c\x4d')
    linktype = struct.unpack_from(e + 'I', data, 20)[0]
    p = 24
    while p + 16 <= len(data):
        sec, frac, incl, _orig = struct.unpack_from(e + 'IIII', data, p)
        p += 16
        frame = data[p:p + incl]
        p += incl
        t = sec + frac * (1e-9 if nano else 1e-6)
        ip = None
        if linktype == 1:  # Ethernet
            off = 12
            etype = struct.unpack_from('>H', frame, off)[0]
            off += 2
            while etype in (0x8100, 0x88a8):  # VLAN tags
                etype = struct.unpack_from('>H', frame, off + 2)[0]
                off += 4
            if etype == 0x0800:
                ip = frame[off:]
        elif linktype == 113:  # Linux cooked (tcpdump -i any)
            if struct.unpack_from('>H', frame, 14)[0] == 0x0800:
                ip = frame[16:]
        elif linktype == 276:  # Linux cooked v2
            if struct.unpack_from('>H', frame, 0)[0] == 0x0800:
                ip = frame[20:]
        elif linktype in (101, 228):  # raw IPv4
            ip = frame
        elif linktype == 0:  # BSD loopback
            if struct.unpack_from('<I', frame, 0)[0] == 2:
                ip = frame[4:]
        if ip is None or len(ip) < 20 or ip[0] >> 4 != 4 or ip[9] != 17:
            continue
        ihl = (ip[0] & 15) * 4
        frag = struct.unpack_from('>H', ip, 6)[0]
        if frag & 0x3fff:
            continue  # fragments: Spine datagrams are far below the MTU
        udp = ip[ihl:]
        if len(udp) < 8:
            continue
        dport, ulen = struct.unpack_from('>HH', udp, 2)
        yield t, dport, udp[8:ulen]


# ----------------------------------------------------------------------------------------------
# .wpilog

def read_wpilog_stream4(path):
    """Returns ({sample_ts bits: datagram bytes}, [markers]) from the spine/ entries.

    path may be one .wpilog or a directory of rolling segments (spine_s<session>_<segment>.wpilog);
    a directory reads every segment of every session in it, in name order.
    """
    if os.path.isdir(path):
        by_ts, markers = {}, []
        for f in sorted(os.listdir(path)):
            if f.endswith('.wpilog'):
                b, m = read_wpilog_stream4(os.path.join(path, f))
                by_ts.update(b)
                markers += m
        return by_ts, markers
    with open(path, 'rb') as f:
        d = f.read()
    if d[:6] != b'WPILOG':
        raise ValueError('not a .wpilog')
    p = 12 + struct.unpack_from('<I', d, 8)[0]
    names = {}
    by_ts = {}
    markers = []
    while p < len(d):
        b = d[p]
        el, sl, tl = (b & 3) + 1, ((b >> 2) & 3) + 1, ((b >> 4) & 7) + 1
        p += 1
        if p + el + sl + tl > len(d):
            break
        e = int.from_bytes(d[p:p + el], 'little')
        p += el
        sz = int.from_bytes(d[p:p + sl], 'little')
        p += sl + tl
        pl = d[p:p + sz]
        p += sz
        if e == 0:
            if pl and pl[0] == 0:
                eid = struct.unpack_from('<I', pl, 1)[0]
                nl = struct.unpack_from('<I', pl, 5)[0]
                names[eid] = pl[9:9 + nl].decode('utf-8', 'replace')
            continue
        name = names.get(e)
        if name == 'spine/stream4' and len(pl) >= 16:
            by_ts[pl[8:16]] = pl
        elif name == 'spine/marker':
            markers.append(pl.decode('utf-8', 'replace'))
    return by_ts, markers


# ----------------------------------------------------------------------------------------------

def check(pcap_path, log_path=None, s4_port=5804, s3_port=5803, out=sys.stdout):
    ok = True
    s4 = []
    s3 = []
    bad_len = {s4_port: 0, s3_port: 0}
    first_t = last_t = None
    for t, port, pl in read_pcap_udp(pcap_path):
        if port == s4_port:
            if len(pl) != RAW_SIZE:
                bad_len[port] += 1
                continue
            s4.append(pl)
        elif port == s3_port:
            if len(pl) != TRIG_SIZE:
                bad_len[port] += 1
                continue
            s3.append(pl)
        else:
            continue
        first_t = t if first_t is None else first_t
        last_t = t

    out.write('capture: %s, %.1f s of laptop time\n' % (pcap_path, (last_t - first_t) if s4 or s3 else 0.0))

    # Stream 4
    gaps = restarts = back = 0
    statuses = {}
    prev_seq = prev_ts = None
    ts0 = ts1 = None
    for pl in s4:
        seq, ts, status = struct.unpack_from('<qdq', pl, 0)
        statuses[status] = statuses.get(status, 0) + 1
        if prev_seq is not None:
            if seq < prev_seq:
                restarts += 1
            elif seq != prev_seq + 1:
                gaps += seq - prev_seq - 1
            if ts < prev_ts and seq > prev_seq:
                back += 1
        prev_seq, prev_ts = seq, ts
        ts0 = ts if ts0 is None else ts0
        ts1 = ts
    rate = (len(s4) - 1) / (ts1 - ts0) if len(s4) > 1 and ts1 > ts0 else float('nan')
    out.write('stream4: %d packets, seq gaps %d, restarts %d, sample_ts backwards %d, wrong length %d, '
              'rate %.2f Hz (RIO time)\n' % (len(s4), gaps, restarts, back, bad_len[s4_port], rate))
    top = sorted(statuses.items(), key=lambda kv: -kv[1])[:6]
    out.write('stream4 status words: %s\n' % ', '.join('0x%x x%d' % kv for kv in top))
    ok &= len(s4) > 0 and gaps == 0 and back == 0 and bad_len[s4_port] == 0

    # Stream 3
    seen = {}
    changed = 0
    for pl in s3:
        for i in range(4, -1, -1):  # oldest first
            tseq, = struct.unpack_from('<q', pl, 8 + 16 * i)
            if tseq < 0:
                continue
            bits = pl[16 + 16 * i:24 + 16 * i]
            if tseq in seen and seen[tseq] != bits:
                changed += 1
            seen.setdefault(tseq, bits)
    seqs = sorted(seen)
    tgaps = sum(b - a - 1 for a, b in zip(seqs, seqs[1:]) if b != a + 1)
    times = [struct.unpack('<d', seen[s])[0] for s in seqs]
    stalls = [(seqs[i], times[i + 1] - times[i]) for i in range(len(times) - 1) if times[i + 1] - times[i] > STALL_S]
    trate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else float('nan')
    out.write('stream3: %d packets, %d triggers, seq gaps %d, stamps changed %d, stalls > %.1f s %d, '
              'rate %.2f Hz, wrong length %d\n'
              % (len(s3), len(seqs), tgaps, changed, STALL_S, len(stalls), trate, bad_len[s3_port]))
    for s, dt in stalls[:5]:
        out.write('  stall after triggerSeq %d: %.3f s\n' % (s, dt))
    ok &= changed == 0 and bad_len[s3_port] == 0
    if s3:
        ok &= tgaps == 0 and not stalls
    if s4 and ts0 is not None and seqs:
        if times[0] - ts0 > STALL_S or ts1 - times[-1] > STALL_S:
            out.write('stream3: no trigger within %.1f s of the start or end of Stream 4\n' % STALL_S)
            ok = False
    elif s4:
        out.write('stream3: Stream 4 flowed and no trigger was ever seen (a stall)\n')
        ok = False

    # The raw log
    if log_path:
        by_ts, markers = read_wpilog_stream4(log_path)
        found = same = 0
        for pl in s4:
            rec = by_ts.get(pl[8:16])
            if rec is not None:
                found += 1
                same += rec[8:] == pl[8:]
        out.write('wpilog: %d stream4 records; %d of %d captured datagrams found by sample_ts, '
                  '%d byte-identical after seq\n' % (len(by_ts), found, len(s4), same))
        out.write('wpilog markers: %d; first: %s\n' % (len(markers), markers[0] if markers else '-'))
        ok &= found == len(s4) and same == len(s4)

    out.write('RESULT: %s\n' % ('PASS' if ok else 'FAIL'))
    return ok


# ----------------------------------------------------------------------------------------------
# Self-test: writes a synthetic pcap and .wpilog, then checks them, a good pair and a broken pair.

def _raw(seq, ts, status=0x70f0f):
    pl = bytearray(RAW_SIZE)
    struct.pack_into('<qdq', pl, 0, seq, ts, status)
    struct.pack_into('<d', pl, 24, ts * 3.0)  # something nonzero in module 0
    return bytes(pl)


def _trig(pseq, newest, ts_of):
    pl = bytearray(TRIG_SIZE)
    struct.pack_into('<q', pl, 0, pseq)
    for i in range(5):
        s = newest - i
        struct.pack_into('<qd', pl, 8 + 16 * i, s if s >= 0 else -1, ts_of(s) if s >= 0 else 0.0)
    return bytes(pl)


def _write_pcap(path, datagrams):
    with open(path, 'wb') as f:
        f.write(struct.pack('<IHHiIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 1))
        for i, (port, pl) in enumerate(datagrams):
            udp = struct.pack('>HHHH', 40000, port, 8 + len(pl), 0) + pl
            ip = struct.pack('>BBHHHBBH4s4s', 0x45, 0, 20 + len(udp), i & 0xffff, 0, 64, 17, 0,
                             bytes([10, 105, 83, 2]), bytes([10, 105, 83, 11])) + udp
            eth = b'\x00' * 12 + b'\x08\x00' + ip
            f.write(struct.pack('<IIII', i // 1000, (i % 1000) * 1000, len(eth), len(eth)) + eth)


def _write_wpilog(path, raws, markers):
    def rec(entry, payload):
        return bytes([0x00 | (3 << 2) | (0 << 4)]) + bytes([entry]) + struct.pack('<I', len(payload)) + b'\x00' + payload

    def start(eid, name, typ):
        n, t = name.encode(), typ.encode()
        return rec(0, b'\x00' + struct.pack('<I', eid) + struct.pack('<I', len(n)) + n
                   + struct.pack('<I', len(t)) + t + struct.pack('<I', 0))
    with open(path, 'wb') as f:
        f.write(b'WPILOG' + struct.pack('<H', 0x0100) + struct.pack('<I', 0))
        f.write(start(1, 'spine/stream4', 'raw'))
        f.write(start(2, 'spine/marker', 'string'))
        for m in markers:
            f.write(rec(2, m.encode()))
        for k, pl in enumerate(raws):
            f.write(rec(1, struct.pack('<q', 1000 + k) + pl[8:]))  # the log's own seq


def selftest():
    d = tempfile.mkdtemp(prefix='spine-check-')
    ts_of = lambda s: 100.0 + s / 60.0
    raws = [_raw(k, 100.0 + k / 200.0) for k in range(2000)]  # 10 s at 200 Hz
    trigs = [_trig(k, k, ts_of) for k in range(600)]
    dgrams = []
    ti = 0
    for k, r in enumerate(raws):
        dgrams.append((5804, r))
        while ti < len(trigs) and ts_of(ti) <= 100.0 + k / 200.0:
            dgrams.append((5803, trigs[ti]))
            ti += 1
    good_pcap, good_log = os.path.join(d, 'good.pcap'), os.path.join(d, 'good.wpilog')
    _write_pcap(good_pcap, dgrams)
    _write_wpilog(good_log, raws, ['start: test', 'button A'])
    import io
    buf = io.StringIO()
    r1 = check(good_pcap, good_log, out=buf)
    print(buf.getvalue(), end='')
    # Broken: drop one Stream 4 packet, stop the triggers for 1 s, and alter one logged record.
    bad = [g for g in dgrams if not (g[0] == 5804 and g[1] is raws[500])]
    bad = [g for g in bad if not (g[0] == 5803 and 300 <= struct.unpack_from('<q', g[1], 0)[0] < 360)]
    bad_raws = list(raws)
    bad_raws[700] = raws[700][:24] + b'\x01' + raws[700][25:]
    bad_pcap, bad_log = os.path.join(d, 'bad.pcap'), os.path.join(d, 'bad.wpilog')
    _write_pcap(bad_pcap, bad)
    _write_wpilog(bad_log, bad_raws, [])
    buf = io.StringIO()
    r2 = check(bad_pcap, bad_log, out=buf)
    print(buf.getvalue(), end='')
    text = buf.getvalue()
    expect = r1 and not r2 and 'seq gaps 1,' in text and 'stalls > 0.5 s 1' in text \
        and '1998 byte-identical' in text
    print('SELFTEST: %s' % ('PASS' if expect else 'FAIL'))
    import shutil
    shutil.rmtree(d, ignore_errors=True)
    return expect


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('pcap', nargs='?')
    ap.add_argument('wpilog', nargs='?')
    ap.add_argument('--stream4-port', type=int, default=5804)
    ap.add_argument('--stream3-port', type=int, default=5803)
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return 0 if selftest() else 1
    if not a.pcap:
        ap.error('a pcap file is required')
    return 0 if check(a.pcap, a.wpilog, a.stream4_port, a.stream3_port) else 1


if __name__ == '__main__':
    sys.exit(main())
