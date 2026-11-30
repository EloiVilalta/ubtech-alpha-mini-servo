#!/usr/bin/env python3
"""UBTECH single-wire servo protocol, as spoken by the Alpha Mini style servo (ID 11) on the bench.

Link: 1,000,000 baud, 8N1, one wire, half duplex. (Older Alpha 1 / Jimu servos use the
same frames at 115200.)

Frame (10 bytes): header, header, id, cmd, p0, p1, p2, p3, checksum, 0xED
  header   FA AF for commands, FC CF for the version query
  checksum low byte of (id + cmd + p0..p3)
  id 0     broadcast (the servo answers the position read with its real id)

Commands. Source: UBTECH's own uKitExplore Arduino library (its "1M" servo functions).
[ok] = confirmed on the bench servo on 2026-11-30, [--] = not tried.
  [ok] FA AF id 01  angle t  x x     move to `angle` (raw 0..240, one unit per degree, 120 = centre)
                                     in t*20 ms (t = 0: full speed, about 230 deg/s at 7.4 V).
                                     Only byte t is used; the last two bytes are ignored.
                                     Reply: one byte, AA + id (0xB5 for id 11).
  [ok] FA AF id 01  FF 00 00 00      stop; reply AA + id
  [--] FA AF id 01  FD/FE 00 hi lo   continuous rotation, direction FD/FE, speed 0..1000
  [ok] FA AF id 02  0 0 0 0          read position and release torque
  [ok] FA AF id 03  0 0 0 0          read position, torque state unchanged
                                     Reply to both: FA AF id AA tgt_hi tgt_lo pos_hi pos_lo sum ED
                                     (target reads 0 until the first move after power-up)
  [ok] FA AF id 04  00|01 0 0 0      LED on|off: no reply, no visible effect (the status LED ignores it)
  [ok] FA AF id D4  0 0 0 0          read angle offset; reply ... AA 00 00 hi lo (this servo: 0x0010)
  [--] FA AF id D2  00 00 hi lo      write angle offset
  [--] FA AF id CD  00 new 00 00     change id
  [ok] FC CF id 01  0 0 0 0          firmware version; reply FC CF id AA v0 v1 v2 v3 (this servo: 02 18 10 20)
Broadcast id 0: position read and move work (answered with the real id); version does not.

Measured on this servo: replies start 18-41 us after our stop bit; its baud is 1.007 Mbaud;
it never drives the line on its own and has no pull-up, so the host must provide one
(and fast edges: push-pull TX).

Supply voltage: moves are accepted from 5.2 V up. From 4.5 V to 5.1 V a move is refused
with the single reply byte 5A (instead of AA + id) and torque is dropped; it comes back
with the next accepted move, not by itself. At 3.5 V replies are unreliable.

Status LED on the controller board (seen by eye through the case):
  slow, about 1 Hz        idle, torque off
  about 2 Hz              torque on
  fast with extra flashes supply below about 5.2 V; clears when the voltage returns
"""
from servolab import hexs

HDR_CMD = (0xFA, 0xAF)
HDR_VER = (0xFC, 0xCF)
BAUD = 1_000_000


def frame(header, sid, cmd, params=(0, 0, 0, 0)):
    body = bytes([sid, cmd, *params])
    return bytes(header) + body + bytes([sum(body) & 0xFF, 0xED])


def version_query(sid):
    return frame(HDR_VER, sid, 0x01)


def position_query(sid, keep_torque=False):
    return frame(HDR_CMD, sid, 0x03 if keep_torque else 0x02)


def led(sid, on):
    return frame(HDR_CMD, sid, 0x04, (0 if on else 1, 0, 0, 0))


def move(sid, angle, time_20ms):
    """Alpha 1 layout (time repeated in the last byte), used during the first probing."""
    return frame(HDR_CMD, sid, 0x01, (angle & 0xFF, time_20ms & 0xFF, 0, time_20ms & 0xFF))


def checksum_ok(f):
    return len(f) == 10 and f[9] == 0xED and (sum(f[2:8]) & 0xFF) == f[8]


def find_frame(rx):
    """First well-formed 10-byte frame inside rx, or None."""
    for i in range(len(rx) - 9):
        f = rx[i:i + 10]
        if f[1] == ((f[0] << 4) & 0xF0 | f[0] >> 4) and checksum_ok(f):
            return bytes(f)
    return None


def ask(lab, data, baud=115200, listen_ms=15, quiet_us=2500):
    """Send one frame. Returns (reply bytes, capture)."""
    cap = lab.xfer(data, baud=baud, listen_ms=listen_ms, quiet_us=quiet_us)
    return cap.rx_bytes(), cap


def report(tag, data, rx, cap):
    echo = bytes(b for b, _, _ in cap.tx())
    edges = cap.rx_edges()
    delay = f"{(edges[0] - cap.tx_end) * 1e6:.0f} us after TX" if edges else "no reply"
    echo_txt = "n/a" if not cap.tx_end else ("ok" if echo == data else hexs(echo))
    print(f"{tag:22} tx {hexs(data)} | echo {echo_txt} | rx {hexs(rx) or '-'} ({delay}, {len(edges)} edges)")


class Bus:
    """The servo bus at 1 Mbaud through the servo-lab board (push-pull drive for clean edges)."""

    def __init__(self, lab, baud=BAUD):
        self.lab = lab
        self.baud = baud
        lab.cmd("DRV pp")
        lab.cmd("PULL 1")

    def raw(self, data, listen_ms=4, quiet_us=400):
        """Send bytes; return (all reply bytes, capture)."""
        cap = self.lab.xfer(data, baud=self.baud, listen_ms=listen_ms, quiet_us=quiet_us)
        return cap.rx_bytes(self.baud), cap

    def query(self, data, tries=3):
        """Send a frame that is answered with a 10-byte frame. Returns that frame or None."""
        for _ in range(tries):
            rx, _ = self.raw(data)
            f = find_frame(rx)
            if f:
                return f
        return None

    def version(self, sid):
        f = self.query(version_query(sid))
        return f[4:8] if f and f[3] == 0xAA else None

    def position(self, sid, keep_torque=True):
        """Raw position (120 = centre, one unit per degree), or None."""
        f = self.query(position_query(sid, keep_torque))
        return (f[6] << 8 | f[7]) if f and f[3] == 0xAA else None

    def move(self, sid, angle, ms):
        """Go to raw `angle` (0..240) over `ms` milliseconds. True if the servo acknowledged."""
        t = max(0, min(0xFFFF, int(ms / 20)))
        rx, _ = self.raw(frame(HDR_CMD, sid, 0x01, (angle & 0xFF, min(t, 255), t >> 8, t & 0xFF)))
        return (0xAA + sid) & 0xFF in rx

    def stop(self, sid):
        rx, _ = self.raw(frame(HDR_CMD, sid, 0x01, (0xFF, 0, 0, 0)))
        return (0xAA + sid) & 0xFF in rx
