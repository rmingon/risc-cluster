#!/usr/bin/env python3
# client for the master, see mandelbrot/master/User/proto.h
# ./cluster.py scan, ./cluster.py cmd all 0x52 2, ./cluster.py flash 0x11 slave.bin

import argparse
import os
import socket
import struct
import sys
import zlib

PORT = 1000

OP_PING, OP_SCAN = 0x01, 0x02
OP_WRITE, OP_READ, OP_CMD = 0x10, 0x11, 0x12
OP_BOOT, OP_CHUNK, OP_FINISH = 0x20, 0x21, 0x22

STATUS = {0: "ok", 1: "bad request", 2: "i2c error", 3: "timeout", 4: "slave error"}
SLAVE_ERRORS = {1: "bad command", 2: "flash", 3: "crc", 4: "range", 5: "state",
                6: "length", 0x10: "no app"}

CHUNK = 64


class ClusterError(Exception):
    pass


class Master:
    def __init__(self, host, port=PORT, timeout=3.0, retries=3):
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(timeout)
        self.retries = retries
        self.seq = 0

    def request(self, op, addr=0, data=b""):
        self.seq = (self.seq + 1) & 0xFF
        pkt = bytes([self.seq, op, addr]) + bytes(data)
        for _ in range(self.retries):
            self.sock.sendto(pkt, self.addr)
            try:
                while True:
                    reply, _ = self.sock.recvfrom(1024)
                    if len(reply) >= 3 and reply[0] == self.seq and reply[1] == op:
                        break
            except socket.timeout:
                continue
            status, payload = reply[2], reply[3:]
            if status != 0:
                msg = STATUS.get(status, hex(status))
                if status == 4 and payload:
                    msg += " (%s)" % SLAVE_ERRORS.get(payload[0], hex(payload[0]))
                raise ClusterError("0x%02X: %s" % (addr, msg))
            return payload
        raise ClusterError("no answer from %s:%d" % self.addr)

    def ping(self):
        p = self.request(OP_PING)
        return (p[0] << 8 | p[1]), p[2]

    def scan(self):
        return list(self.request(OP_SCAN))

    def read(self, addr, reg, n):
        return self.request(OP_READ, addr, bytes([reg, n]))

    def write(self, addr, reg, data):
        self.request(OP_WRITE, addr, bytes([reg]) + bytes(data))

    def cmd(self, addr, cmd, params=b"", timeout_ms=1000):
        p = self.request(OP_CMD, addr, struct.pack(">BH", cmd, timeout_ms) + bytes(params))
        if addr == 0:
            return [tuple(p[i:i + 3]) for i in range(0, len(p), 3)]
        return p[0], p[1], p[2:18]

    def flash(self, addr, image, progress=None):
        self.request(OP_BOOT, addr)
        for off in range(0, len(image), CHUNK):
            self.request(OP_CHUNK, addr, struct.pack(">H", off) + image[off:off + CHUNK])
            if progress:
                progress(min(off + CHUNK, len(image)), len(image))
        crc = zlib.crc32(image) & 0xFFFFFFFF
        self.request(OP_FINISH, addr, struct.pack(">II", len(image), crc))


def num(s):
    return int(s, 0)


def slave(s):
    return 0 if s == "all" else int(s, 0)


def main():
    ap = argparse.ArgumentParser(description="RISC cluster master client")
    ap.add_argument("--host", default=os.environ.get("CLUSTER_HOST", "192.168.1.194"))
    sub = ap.add_subparsers(dest="what", required=True)

    sub.add_parser("ping")
    sub.add_parser("scan")

    p = sub.add_parser("read")
    p.add_argument("addr", type=num)
    p.add_argument("reg", type=num)
    p.add_argument("len", type=num, nargs="?", default=1)

    p = sub.add_parser("write")
    p.add_argument("addr", type=num)
    p.add_argument("reg", type=num)
    p.add_argument("bytes", type=num, nargs="+")

    p = sub.add_parser("cmd", help="run a slave command (params go to reg 0x10..)")
    p.add_argument("addr", type=slave, help="slave address or 'all'")
    p.add_argument("cmd", type=num)
    p.add_argument("params", type=num, nargs="*")
    p.add_argument("--timeout", type=int, default=1000, help="ms")

    p = sub.add_parser("info")
    p.add_argument("addr", type=num)

    p = sub.add_parser("setaddr", help="change a slave I2C address (saved in flash)")
    p.add_argument("addr", type=num)
    p.add_argument("new", type=num)

    p = sub.add_parser("flash", help="update a slave app over the network (.bin linked at 0x2000)")
    p.add_argument("addr", type=num)
    p.add_argument("file")

    a = ap.parse_args()
    m = Master(a.host)

    try:
        if a.what == "ping":
            ver, n = m.ping()
            print("master v%d.%02d, %d slave(s)" % (ver >> 8, ver & 0xFF, n))

        elif a.what == "scan":
            print(" ".join("0x%02X" % x for x in m.scan()) or "no slave")

        elif a.what == "read":
            print(m.read(a.addr, a.reg, a.len).hex(" "))

        elif a.what == "write":
            m.write(a.addr, a.reg, a.bytes)

        elif a.what == "cmd":
            r = m.cmd(a.addr, a.cmd, bytes(a.params), a.timeout)
            if a.addr == 0:
                for addr, res, err in r:
                    line = "0x%02X %s" % (addr, STATUS.get(res, hex(res)))
                    if res == 4:
                        line += " (%s)" % SLAVE_ERRORS.get(err, hex(err))
                    print(line)
            else:
                st, err, args = r
                print("status 0x%02X  args %s" % (st, bytes(args).hex(" ")))

        elif a.what == "info":
            regs = m.read(a.addr, 0x00, 6)
            mode = "app" if regs[4] == 1 else "bootloader"
            print("0x%02X %s v%d.%02d status 0x%02X heartbeat %d"
                  % (a.addr, mode, regs[2], regs[3], regs[1], regs[5]))

        elif a.what == "setaddr":
            # slave reboot right away so we can get a timeout
            try:
                m.cmd(a.addr, 0x41, bytes([a.new]))
            except ClusterError as e:
                if "timeout" not in str(e):
                    raise
            print("0x%02X -> 0x%02X, run scan to check" % (a.addr, a.new))

        elif a.what == "flash":
            image = open(a.file, "rb").read()
            if len(image) > 0xF800 - 0x2000:
                sys.exit("image too big (%d bytes)" % len(image))

            def progress(done, total):
                print("\r%d / %d" % (done, total), end="", flush=True)

            m.flash(a.addr, image, progress)
            print("\ndone, 0x%02X restarts on the new app" % a.addr)

    except ClusterError as e:
        sys.exit(str(e))


if __name__ == "__main__":
    main()
