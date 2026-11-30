#!/usr/bin/env python3
"""Send a set of probe frames at many baud rates and report anything that comes back.

Usage: sweep.py [servo_id]
"""
import sys
import time

import ubt
from dps150 import DPS150
from servolab import Lab, hexs

BAUDS = [1200, 2400, 4800, 9600, 14400, 19200, 28800, 38400, 56000, 57600, 76800, 100000, 115200, 128000,
         153600, 200000, 230400, 250000, 256000, 312500, 333333, 375000, 400000, 460800, 500000, 576000,
         625000, 750000, 921600, 1000000, 1152000, 1500000, 2000000]


def probes(sid):
    """(name, bytes) for every protocol family worth a first knock."""
    dxl1 = lambda i, ins, p=b"": bytes([0xFF, 0xFF, i, len(p) + 2, ins]) + p + bytes(
        [(~(i + len(p) + 2 + ins + sum(p))) & 0xFF])
    lx = lambda i, cmd, p=b"": bytes([0x55, 0x55, i, len(p) + 3, cmd]) + p + bytes(
        [(~(i + len(p) + 3 + cmd + sum(p))) & 0xFF])
    return [
        ("ubt version", ubt.version_query(sid)),
        ("ubt position", ubt.position_query(sid)),
        ("ubt version id0", ubt.version_query(0)),
        ("dxl1 ping", dxl1(sid, 0x01)),
        ("dxl1 ping bcast", dxl1(0xFE, 0x01)),
        ("lx read id", lx(sid, 14)),
        ("lx read id bcast", lx(0xFE, 14)),
    ]


def main():
    sid = int(sys.argv[1]) if len(sys.argv) > 1 else 11
    hits = 0
    with Lab() as lab, DPS150() as dps:
        base = dps.status()["iout"]
        print(f"idle current {base * 1000:.1f} mA")
        for baud in BAUDS:
            listen = max(25, int(40 * 10 * 1000 / baud))  # room for a 40-byte reply at this baud
            line = []
            for name, data in probes(sid):
                cap = lab.xfer(data, baud=baud, listen_ms=min(listen, 400), quiet_us=max(2500, int(3e7 / baud)))
                echo = bytes(b for b, _, _ in cap.tx())
                if echo != data:
                    line.append(f"[{name}: echo bad {hexs(echo)}]")
                edges = cap.rx_edges()
                if edges:
                    hits += 1
                    est = cap.estimate_baud()
                    print(f"  ** {baud:>7} {name}: {len(edges)} edges, first {(edges[0] - cap.tx_end) * 1e6:.0f} us "
                          f"after TX, rx {hexs(cap.rx_bytes())}, est baud {est}")
            dps.pump(0.05)
            cur = dps.status()["iout"]
            flag = "  <-- current changed" if abs(cur - base) > 0.004 else ""
            print(f"{baud:>8} baud: {cur * 1000:5.1f} mA {' '.join(line)}{flag}")
    print(f"done, {hits} probe(s) drew a response")


if __name__ == "__main__":
    main()
