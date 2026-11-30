#!/usr/bin/env python3
"""Both instruments together: the ESP8266 bus bridge and the DPS-150 supply.

CLI:
  bench.py on [volts] [amps]    power the servo up while recording the data line
  bench.py off
"""
import sys
import time

from dps150 import DPS150, fmt
from servolab import Capture, Lab, fields, hexs


def power_on_capture(lab, dps, listen_ms=3000, trip_after_s=1.0):
    """Arm an edge capture on the data line, then switch the supply on while it records.

    The supply is switched straight back off if it is still sitting at its current
    limit `trip_after_s` after power-on, which is what a wiring fault looks like.
    Returns (capture, supply samples [(t_s, V, A, W)], tripped).
    """
    st = dps.status()
    limit = st["iset"]
    lab.send(f"X 115200 {listen_ms} 0 0")
    time.sleep(0.15)  # the board is recording by now
    dps.samples.clear()
    t_on = time.monotonic()
    dps._send(0xB1, 219, b"\x01")
    tripped = False
    while time.monotonic() - t_on < listen_ms / 1000 + 0.2:
        dps.pump(0.05)
        if dps.samples and time.monotonic() - t_on > trip_after_s and dps.samples[-1][2] >= 0.93 * limit:
            dps.output(False)
            tripped = True
            break
    cap = Capture(fields(lab.reply(listen_ms / 1000 + 4, "power-on capture")), 115200, b"")
    return cap, [(t - t_on, v, a, w) for t, v, a, w in dps.samples], tripped


def describe(cap, max_edges=40):
    out = [f"line before: {cap.lvl0}, edges: {len(cap.times)}, recorded {cap.elapsed * 1000:.0f} ms"]
    for i, t in enumerate(cap.times[:max_edges]):
        out.append(f"  {t * 1000:10.3f} ms -> {cap.lvl0 ^ ((i + 1) & 1)}")
    if len(cap.times) > max_edges:
        out.append(f"  ... {len(cap.times) - max_edges} more")
    return "\n".join(out)


def main(argv):
    cmd = argv[0] if argv else ""
    if cmd == "off":
        with DPS150() as dps:
            print(fmt(dps.output(False)))
        return
    if cmd != "on":
        sys.exit(__doc__)
    with Lab() as lab, DPS150() as dps:
        if len(argv) >= 3:
            dps.configure(float(argv[1]), float(argv[2]))
        cap, samples, tripped = power_on_capture(lab, dps)
        print(describe(cap))
        if len(cap.times) >= 4:
            est = cap.estimate_baud(0.0)
            print("bytes @115200:", hexs(b for b, _, _ in cap.decode(115200)), "| baud estimate:", est)
        for t, v, a, w in samples:
            print(f"  supply {t:6.3f} s  {v:6.3f} V  {a * 1000:7.1f} mA")
        print("TRIPPED: supply switched off again" if tripped else fmt(dps.status()))
        print("line now:", lab.cmd("LVL"))


if __name__ == "__main__":
    main(sys.argv[1:])
