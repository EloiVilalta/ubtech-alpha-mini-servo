#!/usr/bin/env python3
"""Show-off run for the board on its own: info, OLED, LED, animation, button, bus self-test."""
import sys
import time

from servolab import Lab, hexs


def main():
    with Lab() as lab:
        if lab.boot_line:
            print("board rebooted when the port opened:", lab.boot_line)

        info = lab.info()
        print("INFO:")
        for k, v in info.items():
            print(f"  {k:8} {v}")

        lab.screen("HELLO!", "The PC is driving", "this ESP8266 over", "USB serial.", "")
        time.sleep(2.5)

        lab.screen("1/4 LED", "Blinking the blue", "LED on the module", "six times...")
        for _ in range(6):
            lab.cmd("LED 1")
            time.sleep(0.15)
            lab.cmd("LED 0")
            time.sleep(0.15)

        lab.screen("2/4 ANIMATION")
        anim = lab.cmd("DEMO 6000", timeout=10)
        print("animation:", anim)

        lab.screen("3/4 PROGRESS", "Bar driven from", "Python on the PC")
        for pct in range(0, 101, 4):
            lab.bar(pct)
        lab.cmd("BAR -1")

        lab.cmd("BTNOLED 0")
        lab.screen("4/4 BUTTON", "Press the FLASH", "button on the board", "(waiting 20 s)")
        evt = lab.wait_event(20)
        print("button:", evt or "not pressed within 20 s")
        if evt:
            lab.screen("4/4 BUTTON", "Got it! The PC saw", "your button press.")
            time.sleep(2)
        lab.cmd("BTNOLED 1")

        # Bus pin self-test with nothing connected: send a frame and read our own edges back.
        frame = bytes.fromhex("FAAF010200000000 03ED".replace(" ", ""))
        results = []
        for baud in (9600, 115200, 250000, 1000000):
            cap = lab.xfer(frame, baud=baud, listen_ms=5)
            echo = bytes(b for b, _, _ in cap.tx())
            est = cap.estimate_baud(0.0, cap.tx_end)
            ok = echo == frame
            results.append(ok)
            est_txt = f"{est:,.0f}" if est else "n/a"
            print(f"bus self-test @{baud:>7}: idle={cap.lvl0} edges={len(cap.times):3} "
                  f"echo={'OK' if ok else hexs(echo)} measured baud={est_txt} "
                  f"stray rx={hexs(cap.rx_bytes()) or '-'}")
        print("line levels:", lab.cmd("LVL"))
        print("rise time  :", lab.cmd("RISE 1"))

        lab.screen("SERVO LAB READY", "Demo finished",
                   f"Bus pin: D1 (GPIO{info.get('bus', '5')})",
                   "Servo: not wired yet", "FLASH presses: " + lab.info().get("btn", "0"))
        return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
