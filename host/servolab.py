#!/usr/bin/env python3
"""Host side of the servo-lab firmware (ideaspark ESP8266 + OLED).

Library:  from servolab import Lab
CLI:      python3 servolab.py INFO          # send one raw command, print the reply
"""
import bisect
import sys
import time

import serial

PORT = "/dev/ttyUSB0"
USB_BAUD = 460800


class LabError(Exception):
    pass


def fields(line):
    """'OK X a=1 b=2' -> {'a': '1', 'b': '2'}"""
    return dict(tok.split("=", 1) for tok in line.split() if "=" in tok)


class Capture:
    """Everything the bus pin did during one X command, as edge timestamps in seconds."""

    def __init__(self, f, baud, sent):
        self.cpu_hz = int(f["cpu"]) * 1_000_000
        self.lvl0 = int(f["lvl0"])
        self.full = f["full"] == "1"
        self.tx_end = int(f["txend"]) / self.cpu_hz
        self.elapsed = int(f["el"]) / self.cpu_hz
        self.baud = baud
        self.sent = bytes(sent)
        self.times = []
        t = 0
        for d in (f.get("e") or "").split(","):
            if d:
                t += int(d)
                self.times.append(t / self.cpu_hz)

    def level_at(self, t):
        return self.lvl0 ^ (bisect.bisect_right(self.times, t) & 1)

    def decode(self, baud=None, t_from=0.0, t_to=None):
        """8N1 decode. Returns [(byte, start_time_s, stop_bit_ok), ...]."""
        bit = 1.0 / (baud or self.baud)
        out = []
        t_next = t_from
        for i, t in enumerate(self.times):
            if t < t_next:
                continue
            if t_to is not None and t >= t_to:
                break
            if self.lvl0 ^ ((i + 1) & 1):  # rising edge, not a start bit
                continue
            val = 0
            for b in range(8):
                if self.level_at(t + (1.5 + b) * bit):
                    val |= 1 << b
            out.append((val, t, self.level_at(t + 9.5 * bit) == 1))
            t_next = t + 9.5 * bit
        return out

    def tx(self, baud=None):
        """Bytes this board put on the wire, as read back from the pin."""
        return self.decode(baud, 0.0, self.tx_end) if self.tx_end else []

    def rx(self, baud=None):
        """Bytes that arrived after our last stop bit."""
        return self.decode(baud, self.tx_end)

    def rx_bytes(self, baud=None):
        return bytes(b for b, _, _ in self.rx(baud))

    def rx_edges(self):
        return [t for t in self.times if t >= self.tx_end]

    def pulses(self, t_from=0.0, t_to=None):
        """[(level, width_s), ...] for every stretch between two edges."""
        out = []
        for i in range(len(self.times) - 1):
            t = self.times[i]
            if t < t_from or (t_to is not None and t >= t_to):
                continue
            out.append((self.lvl0 ^ ((i + 1) & 1), self.times[i + 1] - t))
        return out

    def estimate_baud(self, t_from=None, t_to=None):
        """Bit rate implied by the pulse widths, or None if there are too few edges."""
        if t_from is None:
            t_from = self.tx_end
        widths = sorted(w for _, w in self.pulses(t_from, t_to))
        if len(widths) < 4:
            return None
        unit = widths[len(widths) // 10]  # near-shortest pulse, ignoring a few glitches
        for _ in range(4):
            num = den = 0.0
            for w in widths:
                n = round(w / unit)
                if 1 <= n <= 9:
                    num += w
                    den += n
            if not den:
                return None
            unit = num / den
        return 1.0 / unit


class Lab:
    def __init__(self, port=PORT, verbose=False):
        self.verbose = verbose
        self.events = []
        self._buf = bytearray()
        self.ser = serial.Serial(port, USB_BAUD, timeout=0.02)
        # On this board an asserted DTR holds GPIO0 (the FLASH button pin) low, and
        # DTR released while RTS is still asserted resets the chip. Release RTS first.
        self.ser.rts = False
        self.ser.dtr = False
        self.boot_line = None
        self._sync()

    def close(self):
        self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _readline(self, deadline):
        while True:
            nl = self._buf.find(b"\n")
            if nl >= 0:
                raw = bytes(self._buf[:nl])
                del self._buf[: nl + 1]
                text = raw.decode("ascii", "replace").strip()
                if self.verbose:
                    print("  <", text[:160], file=sys.stderr)
                return text
            if time.monotonic() >= deadline:
                return None
            self._buf += self.ser.read(self.ser.in_waiting or 1)

    def _sync(self):
        """Opening the port can reset the board, so keep pinging until it answers."""
        end = time.monotonic() + 8
        while time.monotonic() < end:
            self.ser.write(b"\nPING\n")
            deadline = time.monotonic() + 0.4
            while (text := self._readline(deadline)) is not None:
                if text.startswith("READY"):
                    self.boot_line = text
                if text == "OK PONG":
                    time.sleep(0.05)
                    self.ser.reset_input_buffer()
                    self._buf.clear()
                    return
        raise LabError("the board did not answer PING; is the servo-lab firmware flashed?")

    def send(self, text):
        """Send a command without waiting; collect its answer later with reply()."""
        if self.verbose:
            print("  >", text[:160], file=sys.stderr)
        self.ser.write(text.encode("ascii") + b"\n")

    def cmd(self, text, timeout=3.0):
        self.send(text)
        return self.reply(timeout, text)

    def reply(self, timeout=3.0, text="command"):
        deadline = time.monotonic() + timeout
        while True:
            reply = self._readline(deadline)
            if reply is None:
                raise LabError(f"timeout waiting for the reply to {text[:40]!r}")
            if reply.startswith("EVT"):
                self.events.append(reply)
            elif reply.startswith("OK"):
                return reply
            elif reply.startswith("ERR"):
                raise LabError(reply)

    def wait_event(self, timeout):
        """Return the next 'EVT ...' line, or None."""
        if self.events:
            return self.events.pop(0)
        deadline = time.monotonic() + timeout
        while (text := self._readline(deadline)) is not None:
            if text.startswith("EVT"):
                return text
        return None

    # ---- bus

    def xfer(self, data=b"", baud=115200, listen_ms=30, quiet_us=3000, gap_bits=0, precise=None):
        """Send `data` on the bus pin, then record edges for up to listen_ms.

        Recording stops early once the line has been quiet for quiet_us after a reply
        edge (0 = always listen for the full window).

        precise=True uses the firmware's tight transmit loop (needed for fast links); our
        own bytes are then not in the recording and Capture.tx() is empty. The default
        picks it automatically from 200 kbaud up.
        """
        data = bytes(data)
        if precise is None:
            precise = baud >= 200000
        tx_s = len(data) * (10 + gap_bits) / baud
        verb = "XP" if precise and data else "X"
        line = self.cmd(f"{verb} {baud} {listen_ms} {quiet_us} {gap_bits} {data.hex()}".rstrip(),
                        timeout=tx_s + listen_ms / 1000 + 4)
        return Capture(fields(line), baud, data)

    def listen(self, ms, baud=115200):
        return self.xfer(b"", baud, listen_ms=ms, quiet_us=0)

    def info(self):
        return fields(self.cmd("INFO"))

    # ---- display

    def text(self, row, s):
        self.cmd(f"T {row} {s}")

    def big(self, s):
        self.cmd(f"BIG {s}")

    def bar(self, pct):
        self.cmd(f"BAR {int(pct)}")

    def cls(self):
        self.cmd("CLS")

    def screen(self, header, *rows):
        self.cls()
        self.text(0, header)
        for i, row in enumerate(rows[:4], start=1):
            self.text(i, row)


def hexs(b):
    return " ".join(f"{x:02X}" for x in b)


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    with Lab() as lab:
        try:
            print(lab.cmd(" ".join(sys.argv[1:])))
        except LabError as e:
            sys.exit(str(e))
