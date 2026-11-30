#!/usr/bin/env python3
"""FNIRSI DPS-150 bench supply over USB (CDC serial).

Protocol as reverse-engineered in https://github.com/cho45/fnirsi-dps-150 :
  frame = header, command, register, length, data..., checksum
  header 0xF1 host->supply, 0xF0 supply->host; checksum = (register + length + sum(data)) & 0xFF

CLI:
  dps150.py status
  dps150.py config <volts> <amps> [ovp_volts] [ocp_amps]   (refused while the output is on)
  dps150.py on | off
  dps150.py log <seconds>
"""
import struct
import sys
import time

import serial

PORT = "/dev/ttyACM0"

HDR_OUT, HDR_IN = 0xF1, 0xF0
CMD_GET, CMD_BAUD, CMD_SET, CMD_SESSION = 0xA1, 0xB0, 0xB1, 0xC1

VOLTAGE_SET, CURRENT_SET = 193, 194
OVP, OCP, OPP, OTP, LVP = 209, 210, 211, 212, 213
METERING_ENABLE, OUTPUT_ENABLE = 216, 219
MODEL_NAME, HARDWARE_VERSION, FIRMWARE_VERSION, ALL = 222, 223, 224, 255
LIVE_INPUT_V, LIVE_OUTPUT, LIVE_TEMP = 192, 195, 196
PROTECTION = ["", "OVP", "OCP", "OPP", "OTP", "LVP", "REP"]

# Project guard rails: the servo is rated 6-10 V, so nothing here may ask for more.
MAX_VOLTS = 10.0
MAX_AMPS = 2.0


class DPSError(Exception):
    pass


class DPS150:
    def __init__(self, port=PORT):
        self.ser = serial.Serial(port, 115200, timeout=0.02)
        self._buf = bytearray()
        self.latest = {}    # register -> (monotonic time, payload)
        self.samples = []   # (time, volts, amps, watts) from the supply's own live stream
        self._send(CMD_SESSION, 0, b"\x01")
        self._send(CMD_BAUD, 0, b"\x05")  # index 5 = 115200
        self.model = self._get_text(MODEL_NAME)
        self.hardware = self._get_text(HARDWARE_VERSION)
        self.firmware = self._get_text(FIRMWARE_VERSION)

    def close(self):
        try:
            self._send(CMD_SESSION, 0, b"\x00")
        finally:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ---- framing

    def _send(self, cmd, reg, data):
        data = bytes(data)
        chk = (reg + len(data) + sum(data)) & 0xFF
        self.ser.write(bytes([HDR_OUT, cmd, reg, len(data)]) + data + bytes([chk]))
        self.pump(0.05)

    def pump(self, seconds):
        """Read and parse whatever the supply sends for `seconds`."""
        end = time.monotonic() + seconds
        while True:
            self._buf += self.ser.read(self.ser.in_waiting or 1)
            self._parse()
            if time.monotonic() >= end:
                return

    def _parse(self):
        buf = self._buf
        while True:
            i = buf.find(bytes([HDR_IN, CMD_GET]))
            if i < 0:
                del buf[: max(0, len(buf) - 1)]
                return
            if i:
                del buf[:i]
            if len(buf) < 5:
                return
            reg, n = buf[2], buf[3]
            if len(buf) < n + 5:
                return
            data = bytes(buf[4 : 4 + n])
            if (reg + n + sum(data)) & 0xFF != buf[4 + n]:
                del buf[:1]  # false header inside other data; rescan
                continue
            del buf[: n + 5]
            now = time.monotonic()
            self.latest[reg] = (now, data)
            if reg == LIVE_OUTPUT and n >= 12:
                self.samples.append((now,) + struct.unpack_from("<fff", data))

    def _get(self, reg, timeout=1.5):
        self.latest.pop(reg, None)
        self._send(CMD_GET, reg, b"\x00")
        end = time.monotonic() + timeout
        while reg not in self.latest:
            if time.monotonic() >= end:
                raise DPSError(f"no answer from the supply for register {reg}")
            self.pump(0.02)
        return self.latest[reg][1]

    def _get_text(self, reg):
        return self._get(reg).decode("ascii", "replace").strip("\x00 ")

    # ---- state

    def status(self):
        p = self._get(ALL)
        if len(p) < 119:
            raise DPSError(f"short status block ({len(p)} bytes)")

        def f(off):
            return struct.unpack_from("<f", p, off)[0]

        return {
            "vin": f(0), "vset": f(4), "iset": f(8),
            "vout": f(12), "iout": f(16), "pout": f(20), "temp": f(24),
            "ovp": f(76), "ocp": f(80), "opp": f(84), "otp": f(88), "lvp": f(92),
            "capacity_ah": f(99), "energy_wh": f(103),
            "output_on": p[107] == 1,
            "protection": PROTECTION[p[108]] if p[108] < len(PROTECTION) else str(p[108]),
            "mode": "CC" if p[109] == 0 else "CV",
            "vmax": f(111), "imax": f(115),
        }

    def _set_float(self, reg, value):
        self._send(CMD_SET, reg, struct.pack("<f", value))

    def configure(self, volts, amps, ovp=None, ocp=None, allow_live=False):
        """Set voltage and current limit (and optionally OVP/OCP), then verify by reading back."""
        if not 0 <= volts <= MAX_VOLTS or not 0 <= amps <= MAX_AMPS:
            raise DPSError(f"refusing {volts} V / {amps} A: outside the project limits "
                           f"({MAX_VOLTS} V, {MAX_AMPS} A)")
        before = self.status()
        if before["output_on"] and not allow_live:
            raise DPSError("output is ON; refusing to change setpoints under a live load")
        self._set_float(VOLTAGE_SET, volts)
        self._set_float(CURRENT_SET, amps)
        if ovp is not None:
            self._set_float(OVP, ovp)
        if ocp is not None:
            self._set_float(OCP, ocp)
        after = self.status()
        want = {"vset": volts, "iset": amps, "ovp": ovp, "ocp": ocp}
        bad = {k: (v, after[k]) for k, v in want.items() if v is not None and abs(after[k] - v) > 0.011}
        if bad:
            raise DPSError(f"readback mismatch (wanted, got): {bad}")
        return after

    def output(self, on):
        if on:
            st = self.status()
            if st["vset"] > MAX_VOLTS + 0.011:
                raise DPSError(f"setpoint is {st['vset']:.2f} V, above the {MAX_VOLTS} V project limit")
        self._send(CMD_SET, OUTPUT_ENABLE, b"\x01" if on else b"\x00")
        self.pump(0.4)
        return self.status()

    def log(self, seconds):
        """Collect the supply's own live V/I/P stream. Returns [(t_s, V, A, W), ...]."""
        self.samples.clear()
        t0 = time.monotonic()
        self.pump(seconds)
        return [(t - t0, v, a, w) for t, v, a, w in self.samples]


def fmt(st):
    return (f"output {'ON ' if st['output_on'] else 'OFF'} {st['mode']}  "
            f"set {st['vset']:.2f} V / {st['iset']:.3f} A   "
            f"out {st['vout']:.3f} V  {st['iout']:.4f} A  {st['pout']:.3f} W   "
            f"in {st['vin']:.2f} V  {st['temp']:.1f} C   "
            f"OVP {st['ovp']:.2f} V  OCP {st['ocp']:.3f} A  OPP {st['opp']:.1f} W  "
            f"protection '{st['protection']}'  limits {st['vmax']:.2f} V / {st['imax']:.3f} A")


def main(argv):
    if not argv:
        sys.exit(__doc__)
    try:
        with DPS150() as dps:
            cmd = argv[0]
            if cmd == "status":
                print(f"{dps.model}  hw {dps.hardware}  fw {dps.firmware}")
                print(fmt(dps.status()))
            elif cmd == "config":
                vals = [float(x) for x in argv[1:]]
                if not 2 <= len(vals) <= 4:
                    sys.exit(__doc__)
                print(fmt(dps.configure(*vals)))
            elif cmd in ("on", "off"):
                print(fmt(dps.output(cmd == "on")))
            elif cmd == "log":
                for t, v, a, w in dps.log(float(argv[1])):
                    print(f"{t:7.3f} s  {v:7.3f} V  {a:7.4f} A  {w:7.3f} W")
            else:
                sys.exit(__doc__)
    except DPSError as e:
        sys.exit(f"DPS-150: {e}")


if __name__ == "__main__":
    main(sys.argv[1:])
