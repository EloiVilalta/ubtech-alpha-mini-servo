#!/usr/bin/env python3
"""Move the servo and log position (about 100 Hz) and supply current (about 10 Hz)."""
import struct
import time

from dps150 import LIVE_OUTPUT


def supply_now(dps):
    v, a, _ = struct.unpack_from("<fff", dps._get(LIVE_OUTPUT))
    return v, a


def run_move(bus, dps, sid, target, ms, settle_s=0.6, amps_abort=None):
    """Command one move and record it. Returns dict with samples [(t, pos)], currents [(t, V, A)], ack."""
    start = bus.position(sid)
    samples, currents = [], []
    t0 = time.monotonic()
    ack = bus.move(sid, target, ms)
    end = ms / 1000 + settle_s
    i = 0
    aborted = False
    while (t := time.monotonic() - t0) < end:
        p = bus.position(sid)
        samples.append((time.monotonic() - t0, p))
        i += 1
        if i % 8 == 0:
            v, a = supply_now(dps)
            currents.append((time.monotonic() - t0, v, a))
            if amps_abort is not None and a >= amps_abort:
                bus.stop(sid)
                aborted = True
                break
    return {"start": start, "target": target, "ms": ms, "ack": ack, "samples": samples,
            "currents": currents, "aborted": aborted}


def summarize(r):
    pos = [p for _, p in r["samples"] if p is not None]
    cur = [a for _, _, a in r["currents"]]
    final = pos[-1] if pos else None
    # time at which the position first reaches its final value
    t_arr = next((t for t, p in r["samples"] if p == final), None)
    return (f"{r['start']} -> {r['target']} in {r['ms']} ms: ack={r['ack']} final={final} "
            f"arrived {t_arr:.2f}s" if t_arr is not None else "no position data") + \
           (f"  current peak {max(cur) * 1000:.0f} mA mean {sum(cur) / len(cur) * 1000:.0f} mA" if cur else "") + \
           ("  ABORTED on current" if r["aborted"] else "") + f"  ({len(pos)} position samples)"


def save(r, path):
    with open(path, "w") as f:
        f.write("kind,t_s,value,volts\n")
        for t, p in r["samples"]:
            f.write(f"pos,{t:.4f},{'' if p is None else p},\n")
        for t, v, a in r["currents"]:
            f.write(f"amps,{t:.4f},{a:.4f},{v:.3f}\n")
