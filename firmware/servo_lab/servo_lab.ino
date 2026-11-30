// servo_lab — ideaspark ESP8266 + 0.96" SSD1306 OLED
//
// Two jobs in one image:
//   1. OLED / LED / FLASH-button demo, driven by text commands over USB serial.
//   2. A single-wire half-duplex UART "lab" on one GPIO: transmit arbitrary bytes at an
//      arbitrary baud rate, then record every level change on the wire with CPU-cycle
//      timestamps. The PC decodes the edges, so baud rate, framing and protocol can all
//      be explored from Python without reflashing.
//
// USB serial: 460800 8N1, one command per line, one "OK ..." / "ERR ..." line back.
// Unsolicited lines start with "EVT" (button) or "READY" (boot).

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <Wire.h>
#include <U8g2lib.h>

#define FW_VERSION "1.3"
#define USB_BAUD 460800
#define PIN_LED 2   // blue LED on the ESP-12 module, active low
#define PIN_BTN 0   // FLASH button, active low
#define MAX_EDGES 3000
#define MAX_TX 256
#define LINE_MAX 700

struct XResult {
  uint16_t n;        // edges recorded
  uint8_t lvl0;      // bus level before anything was driven
  uint8_t full;      // edge buffer overflowed
  uint32_t elapsed;  // cycles from start to end of capture
  uint32_t txEnd;    // cycles from start to the end of the last stop bit (0 if nothing sent)
};

static U8G2 *oled = nullptr;
static int8_t oledSda = -1, oledScl = -1;
static uint8_t oledAddr = 0;
static char textLine[5][24];
static char bigText[12];
static int barPct = -1;

static uint8_t busPin = 5;  // D1
static bool busPushPull = false;
static bool busPullup = true;
static uint32_t edges[MAX_EDGES];
static uint8_t txBuf[MAX_TX];

static char line[LINE_MAX];
static uint16_t lineLen = 0;
static uint32_t btnCount = 0;
static bool btnOnOled = true;

static inline __attribute__((always_inline)) uint32_t ccount() {
  uint32_t c;
  __asm__ __volatile__("rsr %0,ccount" : "=a"(c));
  return c;
}

// Transmit `len` bytes (8N1, LSB first) and record every edge seen on the pin, from two
// bit-times before the first start bit until the listen window closes. Runs with
// interrupts off; one pass of the loop is well under a microsecond.
//   cpbQ8    CPU cycles per bit, 24.8 fixed point
//   gapBits  extra idle bit-times after each stop bit
//   totalCyc listen window after the last stop bit (or from the start if len == 0)
//   gapCyc   stop early once the line has been quiet this long after a reply edge (0 = never)
static void IRAM_ATTR __attribute__((noinline)) busTxRx(const uint8_t *data, uint16_t len, uint32_t cpbQ8, uint8_t gapBits, bool pushPull,
                              uint32_t mask, uint32_t totalCyc, uint32_t gapCyc, XResult *r) {
  uint16_t n = 0;
  uint16_t bi = 0;
  uint8_t k = 0;
  bool txActive = len > 0;
  uint16_t frame = txActive ? (uint16_t)(((uint16_t)data[0] << 1) | 0x200) : 0;
  const uint32_t frameCyc = ((uint32_t)(10 + gapBits) * cpbQ8) >> 8;
  uint32_t byteStart = (2 * cpbQ8) >> 8;
  uint32_t nextOff = byteStart;
  uint32_t deadline = totalCyc;
  uint16_t txEdges = 0;
  uint32_t txEnd = 0;
  uint8_t full = 0;

  uint32_t last = GPI & mask;
  r->lvl0 = last ? 1 : 0;
  if (txActive) {
    if (pushPull) {
      GPOS = mask;  // drive idle-high for the whole frame
      GPES = mask;
    } else {
      GPOC = mask;  // latch low; the pin only pulls down while its output is enabled
    }
  }

  const uint32_t start = ccount();
  uint32_t lastEdge = start;

  for (;;) {
    const uint32_t now = ccount();
    const uint32_t lvl = GPI & mask;
    if (lvl != last) {
      edges[n++] = now - lastEdge;
      last = lvl;
      lastEdge = now;
      if (n >= MAX_EDGES) {
        full = 1;
        break;
      }
    }
    const uint32_t off = now - start;
    if (txActive) {
      if (off >= nextOff) {
        if (k < 10) {
          if (frame & (1u << k)) {
            if (pushPull) GPOS = mask; else GPEC = mask;
          } else {
            if (pushPull) GPOC = mask; else GPES = mask;
          }
          k++;
          nextOff = (k < 10) ? byteStart + (((uint32_t)k * cpbQ8) >> 8) : byteStart + frameCyc;
        } else {
          bi++;
          if (bi >= len) {
            txActive = false;
            GPEC = mask;  // release the bus
            txEdges = n;
            txEnd = off;
            deadline = off + totalCyc;
          } else {
            byteStart = nextOff;
            frame = (uint16_t)(((uint16_t)data[bi] << 1) | 0x200);
            k = 0;  // start bit goes out on the next pass
          }
        }
      }
    } else {
      if (off >= deadline) break;
      if (gapCyc && n > txEdges && (now - lastEdge) >= gapCyc) break;
    }
  }
  GPEC = mask;
  r->n = n;
  r->full = full;
  r->txEnd = txEnd;
  r->elapsed = ccount() - start;
}

// Transmit only, with every bit edge placed by a tight busy-wait (a few CPU cycles of
// jitter). Used for fast links, where the combined send-and-record loop is too coarse.
static void IRAM_ATTR __attribute__((noinline)) busTxPrecise(const uint8_t *data, uint16_t len, uint32_t cpbQ8,
                                                             uint8_t gapBits, bool pushPull, uint32_t mask) {
  if (pushPull) {
    GPOS = mask;
    GPES = mask;
  } else {
    GPOC = mask;
  }
  const uint32_t frameCyc = ((uint32_t)(10 + gapBits) * cpbQ8) >> 8;
  uint32_t t0 = ccount() + ((2 * cpbQ8) >> 8);
  for (uint16_t i = 0; i < len; i++) {
    const uint16_t frame = (uint16_t)(((uint16_t)data[i] << 1) | 0x200);
    for (uint8_t k = 0; k < 10; k++) {
      const int32_t target = (int32_t)(((uint32_t)k * cpbQ8) >> 8);
      while ((int32_t)(ccount() - t0) < target) {}
      if (frame & (1u << k)) {
        if (pushPull) GPOS = mask; else GPEC = mask;
      } else {
        if (pushPull) GPOC = mask; else GPES = mask;
      }
    }
    t0 += frameCyc;
  }
  while ((int32_t)(ccount() - t0) < 0) {}
  GPEC = mask;
}

// Pull the line low briefly, release it, and time how long it takes to read high again.
// Returns CPU cycles, or 0xFFFFFFFF if it never came back within the timeout.
static uint32_t IRAM_ATTR __attribute__((noinline)) busRiseTime(uint32_t mask, uint32_t lowCyc, uint32_t timeoutCyc) {
  GPOC = mask;
  GPES = mask;
  uint32_t t = ccount();
  while ((ccount() - t) < lowCyc) {}
  GPEC = mask;
  t = ccount();
  for (;;) {
    const uint32_t now = ccount();
    if (GPI & mask) return now - t;
    if ((now - t) >= timeoutCyc) return 0xFFFFFFFF;
  }
}

static void applyBusPinMode() { pinMode(busPin, busPullup ? INPUT_PULLUP : INPUT); }

// ---------------------------------------------------------------- OLED

static bool probeI2C(uint8_t sda, uint8_t scl, uint8_t addr) {
  Wire.begin(sda, scl);
  Wire.setClock(100000);
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static void detectOled() {
  // The ideaspark board wires the OLED to GPIO12/GPIO14. The D1/D2 pairs are only
  // tried if nothing answers there, because D1 is the default servo bus pin.
  static const uint8_t pairs[][2] = {{12, 14}, {14, 12}, {4, 5}, {5, 4}};
  static const uint8_t addrs[] = {0x3C, 0x3D};
  for (auto &p : pairs) {
    for (uint8_t a : addrs) {
      if (probeI2C(p[0], p[1], a)) {
        oledSda = p[0];
        oledScl = p[1];
        oledAddr = a;
        return;
      }
    }
    pinMode(p[0], INPUT);
    pinMode(p[1], INPUT);
  }
}

static void render() {
  if (!oled) return;
  oled->clearBuffer();
  oled->setFont(u8g2_font_7x13B_tr);
  oled->drawStr(0, 12, textLine[0]);
  if (bigText[0]) {
    oled->setFont(u8g2_font_logisoso24_tr);
    int w = oled->getStrWidth(bigText);
    oled->drawStr(w < 128 ? (128 - w) / 2 : 0, 48, bigText);
  } else {
    oled->setFont(u8g2_font_6x12_tr);
    for (uint8_t i = 1; i <= 4; i++) {
      if (i == 4 && barPct >= 0) break;
      oled->drawStr(0, 15 + 12 * i, textLine[i]);
    }
  }
  if (barPct >= 0) {
    oled->drawFrame(0, 54, 128, 10);
    oled->drawBox(2, 56, (124 * barPct) / 100, 6);
  }
  oled->sendBuffer();
}

static void setLine(uint8_t i, const char *s) {
  if (i > 4) return;
  strncpy(textLine[i], s, sizeof(textLine[i]) - 1);
  textLine[i][sizeof(textLine[i]) - 1] = 0;
}

static uint32_t demoAnim(uint32_t ms) {
  if (!oled) return 0;
  const uint32_t t0 = millis();
  float x = 20, y = 30, vx = 2.6f, vy = 1.9f;
  uint32_t frames = 0;
  while (millis() - t0 < ms) {
    oled->clearBuffer();
    oled->setFont(u8g2_font_7x13B_tr);
    oled->drawStr(0, 12, textLine[0]);
    for (int px = 0; px < 128; px++) {
      int py = 40 + (int)(16.0f * sinf((px + frames * 5) * 0.07f));
      oled->drawPixel(px, py);
    }
    x += vx;
    y += vy;
    if (x < 5 || x > 122) vx = -vx;
    if (y < 22 || y > 58) vy = -vy;
    oled->drawDisc((int)x, (int)y, 5);
    oled->sendBuffer();
    frames++;
    yield();
  }
  render();
  return frames;
}

// ---------------------------------------------------------------- commands

static int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// X  <baud> <listen_ms> <quiet_us> <gap_bits> [hex]   send and record in one loop (TX visible in the edges)
// XP <baud> <listen_ms> <quiet_us> <gap_bits> [hex]   precise TX first, then record (txend=0)
static void cmdX(char *args, bool precise) {
  char *sv = nullptr;
  char *aBaud = strtok_r(args, " ", &sv);
  char *aTotal = strtok_r(nullptr, " ", &sv);
  char *aQuiet = strtok_r(nullptr, " ", &sv);
  char *aGap = strtok_r(nullptr, " ", &sv);
  char *aHex = strtok_r(nullptr, " ", &sv);
  if (!aBaud || !aTotal || !aQuiet || !aGap) {
    Serial.println(F("ERR X usage: X <baud> <listen_ms> <quiet_us> <gap_bits> [hex]"));
    return;
  }
  const uint32_t baud = strtoul(aBaud, nullptr, 10);
  const uint32_t totalMs = strtoul(aTotal, nullptr, 10);
  const uint32_t quietUs = strtoul(aQuiet, nullptr, 10);
  const uint32_t gapBits = strtoul(aGap, nullptr, 10);
  if (baud < 1200 || baud > 2000000 || totalMs > 3000 || quietUs > 2000000 || gapBits > 20) {
    Serial.println(F("ERR X range: baud 1200-2000000, listen_ms <=3000, quiet_us <=2000000, gap_bits <=20"));
    return;
  }
  uint16_t len = 0;
  if (aHex) {
    const size_t hl = strlen(aHex);
    if (hl % 2 || hl / 2 > MAX_TX) {
      Serial.println(F("ERR X hex: need an even number of digits, at most 256 bytes"));
      return;
    }
    for (size_t i = 0; i < hl; i += 2) {
      const int h = hexNibble(aHex[i]), l = hexNibble(aHex[i + 1]);
      if (h < 0 || l < 0) {
        Serial.println(F("ERR X hex: bad digit"));
        return;
      }
      txBuf[len++] = (uint8_t)((h << 4) | l);
    }
  }
  const uint32_t cpuMHz = ESP.getCpuFreqMHz();
  const uint32_t cpu = cpuMHz * 1000000UL;
  const uint32_t cpbQ8 = (uint32_t)(((uint64_t)cpu << 8) / baud);
  // Keep the whole interrupts-off stretch under about 3.5 s.
  const uint64_t txCyc = ((uint64_t)len * (10 + gapBits) * cpbQ8) >> 8;
  if (txCyc / cpu >= 2) {
    Serial.println(F("ERR X too long: that many bytes at that baud would take over 2 s"));
    return;
  }
  XResult r;
  ESP.wdtFeed();
  const uint32_t mask = 1UL << busPin;
  noInterrupts();
  if (precise && len) {
    busTxPrecise(txBuf, len, cpbQ8, (uint8_t)gapBits, busPushPull, mask);
    busTxRx(txBuf, 0, cpbQ8, 0, busPushPull, mask, (cpu / 1000) * totalMs, cpuMHz * quietUs, &r);
  } else {
    busTxRx(txBuf, len, cpbQ8, (uint8_t)gapBits, busPushPull, mask, (cpu / 1000) * totalMs, cpuMHz * quietUs, &r);
  }
  interrupts();
  ESP.wdtFeed();
  Serial.printf("OK X cpu=%u lvl0=%u full=%u txend=%u el=%u n=%u e=", cpuMHz, r.lvl0, r.full, r.txEnd, r.elapsed,
                r.n);
  for (uint16_t i = 0; i < r.n; i++) {
    if (i) Serial.write(',');
    Serial.print(edges[i]);
    if ((i & 63) == 63) {
      ESP.wdtFeed();
      yield();
    }
  }
  Serial.println();
}

static void cmdInfo() {
  String rr = ESP.getResetReason();
  rr.replace(' ', '_');
  Serial.printf("OK INFO fw=%s chip=%06X flashid=%06X flash=%u sketch=%u cpu=%u sdk=%s core=%s reset=%s mac=%s "
                "heap=%u oled=%d/%d@%02X bus=%u drv=%s pull=%u btn=%u up_ms=%lu\n",
                FW_VERSION, ESP.getChipId(), ESP.getFlashChipId(), ESP.getFlashChipRealSize(), ESP.getSketchSize(),
                ESP.getCpuFreqMHz(), ESP.getSdkVersion(), ESP.getCoreVersion().c_str(), rr.c_str(),
                WiFi.macAddress().c_str(), ESP.getFreeHeap(), oledSda, oledScl, oledAddr, busPin,
                busPushPull ? "pp" : "od", busPullup ? 1 : 0, btnCount, millis());
}

static void cmdLvl() {
  pinMode(busPin, INPUT);
  delay(3);
  const int noPull = digitalRead(busPin);
  pinMode(busPin, INPUT_PULLUP);
  delay(3);
  const int withPull = digitalRead(busPin);
  applyBusPinMode();
  Serial.printf("OK LVL nopull=%d pullup=%d a0=%d\n", noPull, withPull, analogRead(A0));
}

// RISE [pull 0|1]: how fast does the line come back up after being pulled low?
static void cmdRise(char *args) {
  const bool pull = args && *args ? atoi(args) != 0 : busPullup;
  pinMode(busPin, pull ? INPUT_PULLUP : INPUT);
  delay(2);
  const uint32_t cpuMHz = ESP.getCpuFreqMHz();
  const int before = digitalRead(busPin);
  noInterrupts();
  const uint32_t c = busRiseTime(1UL << busPin, cpuMHz * 100, cpuMHz * 20000);
  interrupts();
  applyBusPinMode();
  if (c == 0xFFFFFFFF) Serial.printf("OK RISE pull=%d before=%d ns=-1\n", pull, before);
  else Serial.printf("OK RISE pull=%d before=%d ns=%u\n", pull, before, (uint32_t)((uint64_t)c * 1000 / cpuMHz));
}

// ---------------------------------------------------------------- standalone button mode

static int16_t btnLedId = -1;  // >= 0: every FLASH press toggles the LED of that servo
static bool servoLedOn = false;

// Send one frame at 1 Mbaud with push-pull drive, without the PC.
static void sendServoFrame(const uint8_t *f, uint8_t len) {
  const uint32_t cpu = ESP.getCpuFreqMHz() * 1000000UL;
  const uint32_t cpbQ8 = (uint32_t)(((uint64_t)cpu << 8) / 1000000UL);
  noInterrupts();
  busTxPrecise(f, len, cpbQ8, 0, true, 1UL << busPin);
  interrupts();
}

// LED command FA AF id 04 p0: p0 = 00 asks for "on", 01 for "off". The OLED shows what was sent.
static void sendServoLed(bool on) {
  uint8_t f[10] = {0xFA, 0xAF, (uint8_t)btnLedId, 0x04, (uint8_t)(on ? 0 : 1), 0, 0, 0, 0, 0xED};
  f[8] = (uint8_t)(f[2] + f[3] + f[4]);
  sendServoFrame(f, 10);
  servoLedOn = on;
  char b[24];
  snprintf(b, sizeof(b), "LED ID%d  press %u", btnLedId, btnCount);
  setLine(0, b);
  strncpy(bigText, on ? "ON" : "OFF", sizeof(bigText) - 1);
  bigText[sizeof(bigText) - 1] = 0;
  barPct = -1;
  render();
  Serial.printf("EVT LED %u %u\n", on ? 1 : 0, btnCount);
}

// PWM <high_us> <period_us> <count>: RC-servo style pulses (idle low, driven push-pull).
static void cmdPwm(char *args) {
  char *sv = nullptr;
  char *aHigh = strtok_r(args, " ", &sv);
  char *aPeriod = strtok_r(nullptr, " ", &sv);
  char *aCount = strtok_r(nullptr, " ", &sv);
  if (!aHigh || !aPeriod || !aCount) {
    Serial.println(F("ERR PWM usage: PWM <high_us> <period_us> <count>"));
    return;
  }
  const uint32_t highUs = strtoul(aHigh, nullptr, 10);
  const uint32_t periodUs = strtoul(aPeriod, nullptr, 10);
  const uint32_t count = strtoul(aCount, nullptr, 10);
  if (highUs < 50 || highUs > 5000 || periodUs < highUs + 200 || periodUs > 50000 || count < 1 || count > 1000) {
    Serial.println(F("ERR PWM range: high 50-5000 us, period up to 50000 us, count 1-1000"));
    return;
  }
  const uint32_t mask = 1UL << busPin;
  const uint32_t highCyc = ESP.getCpuFreqMHz() * highUs;
  digitalWrite(busPin, LOW);
  pinMode(busPin, OUTPUT);
  for (uint32_t i = 0; i < count; i++) {
    const uint32_t t0 = micros();
    noInterrupts();
    GPOS = mask;
    const uint32_t c = ccount();
    while ((ccount() - c) < highCyc) {}
    GPOC = mask;
    interrupts();
    while ((micros() - t0) < periodUs) yield();
  }
  applyBusPinMode();
  Serial.printf("OK PWM high=%u period=%u count=%u\n", highUs, periodUs, count);
}

static void handle(char *s) {
  char *rest = nullptr;
  char *cmd = strtok_r(s, " ", &rest);
  if (!cmd) return;
  if (!rest) rest = (char *)"";

  if (!strcmp(cmd, "PING")) {
    Serial.println(F("OK PONG"));
  } else if (!strcmp(cmd, "INFO")) {
    cmdInfo();
  } else if (!strcmp(cmd, "X")) {
    cmdX(rest, false);
  } else if (!strcmp(cmd, "XP")) {
    cmdX(rest, true);
  } else if (!strcmp(cmd, "LVL")) {
    cmdLvl();
  } else if (!strcmp(cmd, "RISE")) {
    cmdRise(rest);
  } else if (!strcmp(cmd, "PWM")) {
    cmdPwm(rest);
  } else if (!strcmp(cmd, "ADC")) {
    int n = atoi(rest);
    if (n < 1) n = 1;
    if (n > 256) n = 256;
    uint32_t sum = 0;
    for (int i = 0; i < n; i++) sum += analogRead(A0);
    Serial.printf("OK ADC a0=%u n=%d\n", (unsigned)(sum / n), n);
  } else if (!strcmp(cmd, "PIN")) {
    const int p = atoi(rest);
    if ((p != 4 && p != 5 && p != 13) || p == oledSda || p == oledScl) {
      Serial.println(F("ERR PIN must be 4, 5 or 13 and not an OLED pin"));
      return;
    }
    pinMode(busPin, INPUT);
    busPin = (uint8_t)p;
    applyBusPinMode();
    Serial.printf("OK PIN %u\n", busPin);
  } else if (!strcmp(cmd, "DRV")) {
    if (!strcmp(rest, "pp")) busPushPull = true;
    else if (!strcmp(rest, "od")) busPushPull = false;
    else {
      Serial.println(F("ERR DRV od|pp"));
      return;
    }
    Serial.printf("OK DRV %s\n", busPushPull ? "pp" : "od");
  } else if (!strcmp(cmd, "PULL")) {
    busPullup = atoi(rest) != 0;
    applyBusPinMode();
    Serial.printf("OK PULL %d\n", busPullup ? 1 : 0);
  } else if (!strcmp(cmd, "T")) {
    char *txt = nullptr;
    char *idx = strtok_r(rest, " ", &txt);
    if (!idx || atoi(idx) < 0 || atoi(idx) > 4) {
      Serial.println(F("ERR T <0-4> <text>"));
      return;
    }
    setLine((uint8_t)atoi(idx), txt ? txt : "");
    bigText[0] = 0;
    render();
    Serial.println(F("OK T"));
  } else if (!strcmp(cmd, "BIG")) {
    strncpy(bigText, rest, sizeof(bigText) - 1);
    bigText[sizeof(bigText) - 1] = 0;
    render();
    Serial.println(F("OK BIG"));
  } else if (!strcmp(cmd, "BAR")) {
    barPct = atoi(rest);
    if (barPct > 100) barPct = 100;
    render();
    Serial.println(F("OK BAR"));
  } else if (!strcmp(cmd, "CLS")) {
    for (uint8_t i = 0; i < 5; i++) textLine[i][0] = 0;
    bigText[0] = 0;
    barPct = -1;
    render();
    Serial.println(F("OK CLS"));
  } else if (!strcmp(cmd, "INV")) {
    if (oled) oled->sendF("c", atoi(rest) ? 0xA7 : 0xA6);
    Serial.println(F("OK INV"));
  } else if (!strcmp(cmd, "DEMO")) {
    uint32_t ms = strtoul(rest, nullptr, 10);
    if (ms < 100) ms = 3000;
    if (ms > 30000) ms = 30000;
    const uint32_t frames = demoAnim(ms);
    Serial.printf("OK DEMO frames=%u ms=%u\n", frames, ms);
  } else if (!strcmp(cmd, "LED")) {
    digitalWrite(PIN_LED, atoi(rest) ? LOW : HIGH);
    Serial.println(F("OK LED"));
  } else if (!strcmp(cmd, "BTN")) {
    Serial.printf("OK BTN count=%u down=%d\n", btnCount, digitalRead(PIN_BTN) == LOW);
  } else if (!strcmp(cmd, "BTNOLED")) {
    btnOnOled = atoi(rest) != 0;
    Serial.println(F("OK BTNOLED"));
  } else if (!strcmp(cmd, "BTNLED")) {
    // BTNLED <servo id>: from now on every FLASH press toggles that servo's LED. BTNLED -1 ends it.
    const int id = *rest ? atoi(rest) : -1;
    btnLedId = (id >= 0 && id <= 240) ? (int16_t)id : -1;
    if (btnLedId >= 0) {
      btnCount = 0;
      busPullup = true;
      applyBusPinMode();
      sendServoLed(false);  // start from a known state
    }
    Serial.printf("OK BTNLED %d\n", btnLedId);
  } else if (!strcmp(cmd, "RST")) {
    Serial.println(F("OK RST"));
    Serial.flush();
    ESP.restart();
  } else {
    Serial.printf("ERR unknown command %s\n", cmd);
  }
}

static void pollButton() {
  static uint8_t stable = HIGH, lastRead = HIGH;
  static uint32_t tChange = 0;
  const uint8_t v = digitalRead(PIN_BTN);
  if (v != lastRead) {
    lastRead = v;
    tChange = millis();
  } else if (v != stable && millis() - tChange > 25) {
    stable = v;
    if (v == LOW) {
      btnCount++;
      Serial.printf("EVT BTN %u\n", btnCount);
      if (btnLedId >= 0) {
        sendServoLed(!servoLedOn);
      } else if (btnOnOled) {
        char b[24];
        snprintf(b, sizeof(b), "FLASH presses: %u", btnCount);
        setLine(4, b);
        render();
      }
    }
  }
}

void setup() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_OFF);
  WiFi.forceSleepBegin();
  delay(1);

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);
  pinMode(PIN_BTN, INPUT_PULLUP);

  Serial.setRxBufferSize(1024);
  Serial.begin(USB_BAUD);

  detectOled();
  if (oledSda >= 0) {
    if ((oledSda == 4 || oledSda == 5)) busPin = 13;
    oled = new U8G2_SSD1306_128X64_NONAME_F_HW_I2C(U8G2_R0, U8X8_PIN_NONE, oledScl, oledSda);
    oled->setI2CAddress(oledAddr * 2);
    oled->setBusClock(400000);
    oled->begin();
  }
  applyBusPinMode();

  setLine(0, "SERVO LAB " FW_VERSION);
  setLine(1, "ESP8266 + OLED ready");
  char b[24];
  snprintf(b, sizeof(b), "OLED sda=%d scl=%d", oledSda, oledScl);
  setLine(2, b);
  snprintf(b, sizeof(b), "Bus pin: GPIO%u", busPin);
  setLine(3, b);
  setLine(4, "Waiting for PC...");
  render();

  Serial.printf("\nREADY servo-lab %s oled=%d/%d@%02X bus=%u cpu=%u\n", FW_VERSION, oledSda, oledScl, oledAddr,
                busPin, ESP.getCpuFreqMHz());
}

void loop() {
  pollButton();
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[lineLen] = 0;
      if (lineLen) handle(line);
      lineLen = 0;
    } else if (lineLen < LINE_MAX - 1) {
      line[lineLen++] = c;
    }
  }
}
