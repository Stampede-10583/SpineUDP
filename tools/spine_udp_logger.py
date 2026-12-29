#!/usr/bin/env python3
"""Receives the Spine streams on the Orin (or any Linux PC) and logs them to rolling pcap files.

For Friday's runs without the ROS companion: stdlib Python 3, no root, no tcpdump, no ROS.

    tools/spine_udp_logger.py OUT_DIR [--ports 5801,5803,5804] [--roll 60]
    tools/spine_udp_logger.py --selftest

  - Binds UDP on every interface at the given ports (default: Stream 1, Stream 3 and Stream 4).
    It cannot share a port with the companion node: run one or the other (or tcpdump beside the
    companion).
  - Writes classic pcap files (link type 228, raw IPv4, with the datagram's real source address and
    port), so tools/spine_capture_check.py reads them as it reads a tcpdump capture:
        tools/spine_capture_check.py OUT_DIR/spine_orin_<start>_0000.pcap [<spine-logs folder>]
    The pcap time of each packet is this machine's wall clock at receipt, used for nothing but the
    capture's length (the one-clock rule: protocol time is only ever the RIO's sample_ts).
  - A new file every --roll seconds, synced to disk when closed and every 2 s, so pulling the power
    bank loses at most the last couple of seconds.
  - Prints once a second: packets per port, Stream 4 rate and seq gaps, and the newest sample_ts.
  - Warns at start if a Tailscale interface exists (the Orin must not run Tailscale on the robot).
"""
import argparse
import os
import select
import socket
import struct
import sys
import tempfile
import time

S4_PORT = 5804
RAW_SIZE = 360


class PcapWriter:
    """Rolling classic pcap, link type 228 (IPv4), microsecond timestamps."""

    def __init__(self, out_dir, roll_s, stamp):
        self.out_dir = out_dir
        self.roll_s = roll_s
        self.stamp = stamp
        self.k = 0
        self.f = None
        self.opened = 0.0
        self.last_sync = 0.0
        self.files = []
        self._open()

    def _open(self):
        name = os.path.join(self.out_dir, 'spine_orin_%s_%04d.pcap' % (self.stamp, self.k))
        self.k += 1
        self.f = open(name, 'wb')
        self.f.write(struct.pack('<IHHiIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 228))
        self.opened = self.last_sync = time.monotonic()
        self.files.append(name)

    def write(self, wall, src, dst_port, payload):
        sip = socket.inet_aton(src[0])
        ulen = 8 + len(payload)
        ip = struct.pack('>BBHHHBBH4s4s', 0x45, 0, 20 + ulen, 0, 0, 64, 17, 0, sip, b'\0\0\0\0')
        udp = struct.pack('>HHHH', src[1], dst_port, ulen, 0)
        frame = ip + udp + payload
        sec = int(wall)
        self.f.write(struct.pack('<IIII', sec, int((wall - sec) * 1e6), len(frame), len(frame)))
        self.f.write(frame)

    def tick(self):
        now = time.monotonic()  # for rolling and syncing only
        if now - self.opened >= self.roll_s:
            self.close()
            self._open()
        elif now - self.last_sync >= 2.0:
            self.last_sync = now
            self.f.flush()
            os.fsync(self.f.fileno())

    def close(self):
        if self.f:
            self.f.flush()
            os.fsync(self.f.fileno())
            self.f.close()
            self.f = None


def run(out_dir, ports, roll_s, duration_s=None, out=sys.stdout):
    os.makedirs(out_dir, exist_ok=True)
    if os.path.exists('/sys/class/net/tailscale0'):
        print('WARNING: a tailscale0 interface exists. The Orin must not run Tailscale on the robot.',
              file=out)
    socks = {}
    for p in ports:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        s.bind(('0.0.0.0', p))
        socks[s] = p
    w = PcapWriter(out_dir, roll_s, time.strftime('%Y%m%d-%H%M%S'))
    counts = {p: 0 for p in ports}
    s4 = {'n': 0, 'gaps': 0, 'last_seq': None, 'last_ts': None, 'n_window': 0}
    t_report = time.monotonic()
    t_end = None if duration_s is None else time.monotonic() + duration_s
    print('logging ports %s to %s' % (','.join(map(str, ports)), out_dir), file=out)
    try:
        while t_end is None or time.monotonic() < t_end:
            ready, _, _ = select.select(list(socks), [], [], 0.1)
            for s in ready:
                data, src = s.recvfrom(2048)
                port = socks[s]
                w.write(time.time(), src, port, data)
                counts[port] += 1
                if port == S4_PORT and len(data) == RAW_SIZE:
                    seq, ts = struct.unpack_from('<qd', data, 0)
                    if s4['last_seq'] is not None and seq > s4['last_seq'] + 1:
                        s4['gaps'] += seq - s4['last_seq'] - 1
                    s4['last_seq'], s4['last_ts'] = seq, ts
                    s4['n'] += 1
                    s4['n_window'] += 1
            w.tick()
            now = time.monotonic()
            if now - t_report >= 1.0:
                print('%s  s4 %.0f/s gaps %d sample_ts %s  file %s' % (
                    ' '.join('%d:%d' % (p, counts[p]) for p in ports),
                    s4['n_window'] / (now - t_report), s4['gaps'],
                    '%.3f' % s4['last_ts'] if s4['last_ts'] is not None else '-',
                    os.path.basename(w.files[-1])), file=out)
                s4['n_window'] = 0
                t_report = now
    except KeyboardInterrupt:
        pass
    finally:
        w.close()
        for s in socks:
            s.close()
    print('done: %d Stream 4 packets, %d seq gaps, files: %s' % (
        s4['n'], s4['gaps'], ', '.join(os.path.basename(f) for f in w.files)), file=out)
    return w.files, s4


def selftest():
    import io
    import threading
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import spine_capture_check as cc
    tmp = tempfile.mkdtemp()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    res = {}

    def logger():
        res['files'], res['s4'] = run(tmp, [port], 0.5, duration_s=1.6, out=io.StringIO())

    global S4_PORT
    S4_PORT = port
    t = threading.Thread(target=logger)
    t.start()
    time.sleep(0.3)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for k in range(200):
        if k == 120:
            continue  # one gap
        dg = struct.pack('<qdq', k, 1.0 + k * 0.005, 0x70f0f) + b'\0' * (RAW_SIZE - 24)
        tx.sendto(dg, ('127.0.0.1', port))
        time.sleep(0.002)
    t.join()
    pk = []
    for f in res['files']:
        pk += [p for p in cc.read_pcap_udp(f) if p[1] == port]
    checks = [
        ('199 packets logged', res['s4']['n'] == 199 and len(pk) == 199),
        ('one gap seen', res['s4']['gaps'] == 1),
        ('several files', len(res['files']) >= 2),
        ('pcap readable by checker', all(len(p[2]) == RAW_SIZE for p in pk)),
    ]
    for name, ok in checks:
        print('%-26s %s' % (name, 'PASS' if ok else 'FAIL'))
    return all(ok for _, ok in checks)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('out', nargs='?')
    ap.add_argument('--ports', default='5801,5803,5804')
    ap.add_argument('--roll', type=float, default=60.0)
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        sys.exit(0 if selftest() else 1)
    if not a.out:
        ap.error('give an output folder')
    run(a.out, [int(p) for p in a.ports.split(',')], a.roll)


if __name__ == '__main__':
    main()
