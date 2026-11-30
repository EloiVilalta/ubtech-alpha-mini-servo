# ubtech-alpha-mini-servo

Tools and notes for the small UBTECH single-wire bus servo that is sold cheaply as
surplus and is believed to come from the Alpha Mini robot.

The servo answers the usual UBTECH `FA AF` frames, but at **1,000,000 baud** instead of
the 115200 baud used by Alpha 1 and Jimu servos, and its data pin has no pull-up of its
own. Those two things are why it stays silent with the usual recipes.

This is an independent hobby project. It is not affiliated with or endorsed by UBTECH;
product names are used only to identify the hardware.

Background: the Hackaday.io project
[Cracking comms for a cheap Chinese servos](https://hackaday.io/project/177800-cracking-comms-for-a-cheap-chinese-servos).

## What is here

| Path | What it is |
| --- | --- |
| `firmware/ubt_servo_tiny/` | Minimal ESP8266 Arduino sketch: read the version, move the servo, read the angle |
| `firmware/servo_lab/` | Bench firmware for an ESP8266 board with an SSD1306 OLED. It sends any bytes at any baud on one pin and returns every edge seen on the wire, with CPU-cycle timestamps |
| `host/servolab.py` | Python driver for the bench firmware, including a UART decoder for the recorded edges |
| `host/ubt.py` | The servo protocol: frame builder, `Bus` class, and the full command table in its docstring |
| `host/dps150.py` | Driver for the FNIRSI DPS-150 bench supply over USB |
| `host/motion.py`, `bench.py`, `sweep.py`, `ledwatch.py`, `demo.py` | The experiments that produced the numbers below |
| `data/` | Logged moves: position at about 65 Hz and supply current at about 10 Hz |
| `tools/setup.sh` | Installs arduino-cli, the ESP8266 core, U8g2 and esptool into `tools/`. No root needed |

## Wiring

| Servo wire | Connects to |
| --- | --- |
| Black (GND) | Supply minus, and a GND pin of the ESP8266 board |
| Red (V+) | Supply plus, 6 to 10 V (7.4 V nominal). Never the ESP8266 board |
| White (data) | D1 (GPIO5) of the ESP8266 board, directly |

## Protocol

1,000,000 baud, 8N1, one wire, half duplex. Every command is 10 bytes:

```
hdr hdr id cmd p0 p1 p2 p3 sum ED
```

- `hdr hdr` is `FA AF` for commands and `FC CF` for the version query.
- `sum` is the low byte of id + cmd + p0 + p1 + p2 + p3.
- ID 0 is broadcast. Position read and move work with it, and the reply carries the
  real ID. The version query does not answer to ID 0.

Confirmed on one servo (label "ID11", firmware bytes `02 18 10 20`):

| Command | Effect | Reply |
| --- | --- | --- |
| `FC CF id 01 00 00 00 00` | Read firmware version | `FC CF id AA v0 v1 v2 v3 sum ED` |
| `FA AF id 03 00 00 00 00` | Read position, torque unchanged | `FA AF id AA tgt_hi tgt_lo pos_hi pos_lo sum ED` |
| `FA AF id 02 00 00 00 00` | Read position and release torque | Same layout |
| `FA AF id 01 angle t 00 00` | Move to `angle` in `t` x 20 ms; `t` = 0 is full speed | One byte, `AA + id` |
| `FA AF id 01 FF 00 00 00` | Stop | One byte, `AA + id` |
| `FA AF id D4 00 00 00 00` | Read the stored angle offset | `FA AF id AA 00 00 hi lo sum ED` |
| `FA AF id 04 00 00 00 00` (on), `04 01` (off) | LED | None, and no visible effect |

- Angles are whole degrees from 0 to 240, with 120 as centre.
- Only byte `t` sets the move time. The last two bytes are ignored.
- The target field of a position reply reads 0 after power-up, until the first move.
- The servo replies 18 to 41 microseconds after the host's stop bit.

The command set comes from UBTECH's own
[uKitExplore Arduino library](https://github.com/UBTEDU/uKitExplore-library), which has
a `ubtServoProtocol1M` routine next to the 115200 baud ones.

## Measurements

| Supply | Answers | Move command |
| --- | --- | --- |
| 7.4 V | Yes | Accepted. Full speed is 205 to 235 deg/s, about 0.26 s per 60 deg |
| 6.0 V | Yes | Accepted. Full speed is about 167 deg/s |
| 5.5 V | Yes | Accepted. Full speed is about 160 deg/s |
| 5.2 V | Yes | Accepted. Lowest voltage at which it moved |
| 4.5 V to 5.1 V | Yes | Refused with the single reply byte `5A`; the servo stays put |
| 3.5 V | Not reliably | No reply to a move |

- Idle current is 10 to 12 mA; holding at 7.4 V takes 13 to 17 mA.
- After power-up the servo is silent and its torque is off.
- Below about 5.2 V the servo drops torque. Torque comes back with the next accepted
  move, not by itself.

The servo has one LED on its controller board, visible through the case. It is a status
light (patterns read by eye):

| LED pattern | Servo state |
| --- | --- |
| Slow, about 1 Hz or a little slower | Idle, torque off |
| About 2 Hz | Torque on |
| Fast, with extra flashes | Supply below about 5.2 V |

## The tiny sketch

`firmware/ubt_servo_tiny/ubt_servo_tiny.ino` needs only the ESP8266 Arduino core. Set
`SERVO_ID`, upload it to any NodeMCU-style board, and open the serial monitor at
115200 baud. It prints the firmware version, then swings the servo between 90 and 150
degrees and prints the angle on the way.

It bit-bangs the wire with the CPU cycle counter. It was tested at the stock 80 MHz
setting and at 160 MHz; a soak version made 4000 position reads without an error.

## The bench

Hardware used: an ideaspark ESP8266 board with a 0.96 inch OLED (CH340 USB serial), and
a FNIRSI DPS-150 supply. Host scripts need Python 3 with `pyserial`.

```
tools/setup.sh
tools/acli compile --fqbn esp8266:esp8266:nodemcuv2:xtal=160 --output-dir firmware/build firmware/servo_lab
tools/esptool/esptool-linux-amd64/esptool --port /dev/ttyUSB0 --baud 460800 write-flash 0x0 firmware/build/servo_lab.ino.bin
```

```python
from servolab import Lab
import ubt

with Lab() as lab:            # /dev/ttyUSB0
    bus = ubt.Bus(lab)        # 1 Mbaud, push-pull drive
    print(bus.version(11))    # b'\x02\x18\x10\x20'
    print(bus.position(11))   # degrees, 120 = centre
    bus.move(11, 150, 1000)   # go to 150 degrees in one second
```

Notes on this particular board:

- The OLED is on GPIO12 (SDA) and GPIO14 (SCL); the firmware finds it by itself.
- An asserted DTR line holds GPIO0 low, and releasing DTR while RTS is asserted resets
  the chip. `servolab.py` releases RTS first, then DTR, right after opening the port.
- `dps150.py` refuses to set more than 10 V or 2 A, as a guard for this servo.

## Not tested yet

- A scan of the unknown command bytes (temperature, voltage or load readings may be
  there). Held back because an unknown command could rewrite stored settings.
- Continuous rotation: UBTECH's library sends `FA AF id 01 FD 00 hi lo`, or `FE` for
  the other direction, with a speed from 0 to 1000.
- Changing the ID (`CD`) and writing the angle offset (`D2`).
- The larger servo with the magnetic encoder from the same Hackaday project.

## Credits

- [UBTEDU/uKitExplore-library](https://github.com/UBTEDU/uKitExplore-library) for the
  command set and the 1 Mbaud hint.
- [cho45/fnirsi-dps-150](https://github.com/cho45/fnirsi-dps-150) for the DPS-150 protocol.
- [clopresti/Arduino-UBTECH](https://github.com/clopresti/Arduino-UBTECH) and
  [alicedodo's notes](https://gitee.com/alicedodo/xaobao_cheap_bus_servo_hack_record)
  for the 115200 baud family.
- The bench work was done with Claude Code, Anthropic's coding agent, driving the
  ESP8266 board and the supply over USB.
