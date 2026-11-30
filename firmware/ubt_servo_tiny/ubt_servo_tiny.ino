// Minimal driver for a UBTECH "Alpha Mini" style bus servo on an ESP8266.
//
// The servo talks 1,000,000 baud, 8N1, half duplex on ONE wire, so this sketch
// bit-bangs the wire with the CPU cycle counter instead of using a UART.
//
// Wiring (NodeMCU-style ESP8266 board):
//   servo black -> GND of the board AND minus of the servo supply
//   servo red   -> +6 to 10 V servo supply (7.4 V nominal). NOT the board's 5 V or 3.3 V.
//   servo white -> D1 (GPIO5)
//
// Frame: FA AF id cmd p0 p1 p2 p3 sum ED      sum = low byte of (id+cmd+p0+p1+p2+p3)

#include <Arduino.h>
#include <ESP8266WiFi.h>

const uint8_t  SERVO_ID = 11;        // printed on the servo; 0 addresses every servo
const uint8_t  BUS_PIN  = 5;         // D1
const uint32_t BUS_MASK = 1UL << BUS_PIN;

uint32_t bitCycles;                  // CPU cycles per bit at 1 Mbaud (80 or 160)

// Send `txLen` bytes, then collect up to `rxMax` reply bytes. Returns how many arrived.
// Kept in RAM and never inlined, so flash cache misses cannot stretch a bit.
IRAM_ATTR __attribute__((noinline))
uint8_t busTransfer(const uint8_t *tx, uint8_t txLen, uint8_t *rx, uint8_t rxMax) {
  const uint32_t bit = bitCycles;    // keep the hot values in registers
  const uint32_t timeout = 2000 * bit;                     // 2 ms of silence ends the reply
  noInterrupts();

  GPOS = BUS_MASK;                   // drive the wire, idle high
  GPES = BUS_MASK;
  uint32_t t = ESP.getCycleCount() + 2 * bit;
  for (uint8_t i = 0; i < txLen; i++) {
    uint16_t bits = (tx[i] << 1) | 0x200;          // start bit, 8 data bits LSB first, stop bit
    for (uint8_t b = 0; b < 10; b++) {
      while ((int32_t)(ESP.getCycleCount() - t) < 0) {}
      if (bits & (1 << b)) GPOS = BUS_MASK; else GPOC = BUS_MASK;
      t += bit;
    }
  }
  while ((int32_t)(ESP.getCycleCount() - t) < 0) {}  // let the last stop bit finish
  GPEC = BUS_MASK;                   // release the wire; the servo answers about 20 us later

  uint8_t n = 0;
  while (n < rxMax) {
    uint32_t waited = ESP.getCycleCount();
    while (GPI & BUS_MASK) {         // wait for a start bit
      if (ESP.getCycleCount() - waited > timeout) goto done;
    }
    t = ESP.getCycleCount() + bit + bit / 4;               // inside data bit 0 (we noticed the edge a little late)
    uint8_t value = 0;
    for (uint8_t b = 0; b < 8; b++) {
      while ((int32_t)(ESP.getCycleCount() - t) < 0) {}
      if (GPI & BUS_MASK) value |= 1 << b;
      t += bit;
    }
    // Stop bit: wait until the wire is high again, so the next start edge is caught fresh.
    while (!(GPI & BUS_MASK) && (int32_t)(ESP.getCycleCount() - t) < 0) {}
    rx[n++] = value;
  }
done:
  interrupts();
  return n;
}

// Build and send one 10-byte frame; returns the number of reply bytes placed in `reply`.
uint8_t servoCommand(uint8_t h1, uint8_t h2, uint8_t cmd, uint8_t p0, uint8_t p1, uint8_t *reply, uint8_t want) {
  uint8_t f[10] = {h1, h2, SERVO_ID, cmd, p0, p1, 0, 0, 0, 0xED};
  f[8] = SERVO_ID + cmd + p0 + p1;
  return busTransfer(f, 10, reply, want);
}

// Go to `angle` (0..240 degrees, 120 = centre), taking `ms` milliseconds (0 = full speed).
bool moveTo(uint8_t angle, uint16_t ms) {
  uint8_t ack;
  return servoCommand(0xFA, 0xAF, 0x01, angle, ms / 20, &ack, 1) == 1 && ack == (uint8_t)(0xAA + SERVO_ID);
}

// Current angle in degrees, or -1 if the servo did not answer correctly.
int readAngle() {
  uint8_t r[10];
  if (servoCommand(0xFA, 0xAF, 0x03, 0, 0, r, 10) != 10) return -1;
  if (r[0] != 0xFA || r[1] != 0xAF || r[9] != 0xED) return -1;
  if ((uint8_t)(r[2] + r[3] + r[4] + r[5] + r[6] + r[7]) != r[8]) return -1;
  return (r[6] << 8) | r[7];
}

void setup() {
  WiFi.mode(WIFI_OFF);               // no radio interrupts while we bit-bang
  WiFi.forceSleepBegin();
  delay(1);
  Serial.begin(115200);
  bitCycles = ESP.getCpuFreqMHz();   // at 1 Mbaud, cycles per bit == CPU clock in MHz
  pinMode(BUS_PIN, INPUT_PULLUP);    // the servo has no pull-up of its own
  delay(1500);                       // give the servo time to boot

  uint8_t v[10];
  if (servoCommand(0xFC, 0xCF, 0x01, 0, 0, v, 10) == 10)
    Serial.printf("\nServo %u firmware %02X.%02X.%02X.%02X\n", v[2], v[4], v[5], v[6], v[7]);
  else
    Serial.println("\nNo answer from the servo");
}

void loop() {
  static const uint8_t targets[] = {90, 150};
  static uint8_t i = 0;
  bool ok = moveTo(targets[i], 1000);
  Serial.printf("move to %u: %s\n", targets[i], ok ? "ack" : "NO ACK");
  for (uint8_t n = 0; n < 6; n++) {
    delay(250);
    Serial.printf("  angle %d\n", readAngle());
  }
  i ^= 1;
}
