#!/usr/bin/env python3
"""Run numbered phases (shown on the OLED) so a person can watch the servo's own LED for changes."""
import sys
import time

import motion
import ubt
from dps150 import DPS150
from servolab import Lab

SID = 11
SECONDS = 8.0


def phase(lab, dps, n, name, work=None, seconds=SECONDS):
    """Show the phase on the OLED, run `work(elapsed)` repeatedly, log the mean supply current."""
    lab.cmd("CLS")
    lab.text(0, f"P{n} {name}"[:18])
    lab.big(str(n))
    t0 = time.monotonic()
    amps = []
    last_bar = -1.0
    while (el := time.monotonic() - t0) < seconds:
        if el - last_bar >= 1.0:
            lab.bar(100 - int(100 * el / seconds))
            amps.append(motion.supply_now(dps)[1])
            last_bar = el
        if work:
            work(el)
        else:
            time.sleep(0.05)
    mean = sum(amps) / len(amps) * 1000 if amps else 0
    print(f"P{n:<2} {name:18} {mean:6.1f} mA mean, {max(amps) * 1000:6.1f} mA peak", flush=True)


def main():
    with Lab() as lab, DPS150() as dps:
        lab.cmd("BTNLED -1")
        bus = ubt.Bus(lab)
        dps.configure(7.4, 0.50, allow_live=True)
        if not dps.status()["output_on"]:
            dps.output(True)
            time.sleep(1.5)

        lab.cmd("CLS"); lab.text(0, "WATCH SERVO LED"); lab.big("READY")
        time.sleep(6)

        bus.query(ubt.position_query(SID, keep_torque=False))
        phase(lab, dps, 1, "IDLE no torque")

        bus.raw(ubt.led(SID, False))
        phase(lab, dps, 2, "LED cmd OFF")

        bus.raw(ubt.led(SID, True))
        phase(lab, dps, 3, "LED cmd ON")

        bus.move(SID, 120, 500)
        phase(lab, dps, 4, "HOLDING at 120")

        state = {"next": 0.0, "i": 0}

        def slow(el):
            if el >= state["next"]:
                bus.move(SID, (100, 140)[state["i"] % 2], 2000)
                state["i"] += 1
                state["next"] = el + 2.0
            time.sleep(0.05)
        phase(lab, dps, 5, "SLOW SWEEP", slow)

        state.update(next=0.0, i=0)

        def fast(el):
            if el >= state["next"]:
                bus.move(SID, (90, 150)[state["i"] % 2], 0)
                state["i"] += 1
                state["next"] = el + 0.6
            time.sleep(0.02)
        phase(lab, dps, 6, "FAST MOVES", fast)

        bus.move(SID, 120, 400)
        time.sleep(0.6)
        phase(lab, dps, 7, "BUS TRAFFIC", lambda el: bus.position(SID))

        bus.query(ubt.position_query(SID, keep_torque=False))
        phase(lab, dps, 8, "TORQUE OFF")

        dps.configure(5.0, 0.50, allow_live=True)
        phase(lab, dps, 9, "SUPPLY 5.0 V")

        ack = bus.move(SID, 150, 0)
        phase(lab, dps, 10, "5V + MOVE CMD")
        print(f"    move at 5.0 V: ack={ack}, position now {bus.position(SID)}")

        bus.query(ubt.position_query(SID, keep_torque=False))
        dps.configure(3.5, 0.50, allow_live=True)
        phase(lab, dps, 11, "SUPPLY 3.5 V")

        dps.output(False)
        dps.configure(7.4, 0.15)
        lab.cmd("CLS"); lab.text(0, "POWER OFF 3 s"); lab.big("...")
        time.sleep(3)
        dps._send(0xB1, 219, b"\x01")
        phase(lab, dps, 12, "POWER-UP (boot)")

        print("after power-up:", bus.position(SID), "| supply",
              f"{motion.supply_now(dps)[0]:.2f} V {motion.supply_now(dps)[1] * 1000:.1f} mA")
        lab.cmd("CLS")
        lab.screen("LED WATCH DONE", "Which phases P1-P12", "changed the 1 Hz", "blinking?", "Tell Claude :)")
        lab.cmd("DRV od")


if __name__ == "__main__":
    sys.exit(main())
