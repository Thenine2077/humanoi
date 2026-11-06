/*
 * humanoi_base_mega.ino
 * Arduino MEGA 2560 - 4-wheel mecanum base (8 relays), takes commands from 2 sources
 *   1) ROS 2 over USB serial (relay_bridge node on the Pi, protocol=mecanum4)
 *   2) FlySky FS-ST8 / FS-SR8 RC remote (PWM) — always overrides ROS
 *
 * Wiring is identical to rc_mecanum_mega (no rewiring needed):
 *   receiver CH1, CH2, CH4, CH5 (S pin) -> pin 2, 3, 5, 6
 *   receiver CH6 (SWB), CH8 (SWD)       -> pin 7, 9   (arm trigger switches — see "SW:" below)
 *   relays forward 22, 24, 26, 28 / reverse 23, 25, 27, 29  (FL, FR, RL, RR)
 *   YT3806 360 P/R encoder per wheel (A = green, B = white) -> A8-A15 (all on port K, PCINT2)
 *       E1 A8/A9   E2 A10/A11   E3 A12/A13   E4 A14/A15   (intended E1-E4 = FL FR RL RR
 *       ENC_B_WIRED = false (current): only the A wires -> A8 A10 A12 A14 via a 4-channel opto, white wires not needed
 *       wrong wheel/reversed count needs no rewiring — relay_bridge has encoder_map / encoder_signs; find the values with arm wheel-check)
 *       encoder power 12V from the XL4016 · signals pass through a 4-channel PC817 opto board (OUT -> A pin, using the Mega's pull-ups)
 *       see docs/wiring_encoders.md
 *   Mega USB -> Raspberry Pi (/dev/ttyACM0 inside the container)
 *   pin 13 = LED: fast blink = no RC signal, slow blink = not ARMED,
 *                 solid = RC in control, solid with a brief off-blink every 1 s = ROS in control
 *
 * Who drives the wheels:
 *   no RC signal               -> stop (the RC remote is the e-stop, always keep it on)
 *   SWA up                     -> stop, ignore both RC and ROS
 *   SWA down + sticks moved    -> RC in control (ROS commands ignored)
 *   SWA down + sticks centered -> ROS in control (once the sticks have rested for RC_HOLD_MS)
 *   sticks: right up/down (CH2) = forward/reverse, right left/right (CH1) = strafe, left left/right (CH4) = rotate
 *
 * Serial protocol (115200, one command per line — compatible with the existing relay_bridge):
 *   PC -> MEGA : "W f f f f"  set all 4 wheel directions, f = F|B|S in order FL FR RL RR ("WFBSF" also works)
 *                "S" stop all wheels | "P" ping -> "OK" | "Z" reset encoder counts -> "OK"
 *                "G n"  lidar guard: n = blocked-direction bits 1 fwd 2 back 4 left 8 right 16 turn (0 = clear, 31 = all blocked)
 *                       sent by relay_bridge every 50 ms · "G OFF" = guard disabled (arm base noguard) — see guard.h
 *   MEGA -> PC : "READY humanoi_base_mega enc=a2"  encoder counting mode: a2 = A wire only, direction from the relay command (720 per rev)
 *                                                 x4 = A+B, every edge (1440) · x2 = A+B, counting A edges (720)
 *                "ENC t c1 c2 c3 c4 e1 e2 e3 e4"  every ENC_MS — t = millis() at read time, c = cumulative counts of E1-E4
 *                                            (sign not yet corrected), e = times A/B changed together (missed counts, should be 0)
 *                "STATE:FBSF"                wheel state changed (order FL FR RL RR)
 *                "MODE:ROS" / "MODE:RC" / "MODE:DISARMED" / "MODE:NO_SIGNAL"  controller changed
 *                "WARN:timeout -> STOP"      ROS silent longer than CMD_TIMEOUT
 *                "OK"
 *                "RC CH1 1500 ... | ROS | FL S FR S RL S RR S"  every PRINT_MS
 *                "SW:BxDy"  SWB/SWD switch positions  x,y = U (up) | D (down) | - (unknown/no signal)
 *                           sent immediately on change + every PRINT_MS — the Mega only reports, it decides nothing
 *                           the Pi side (rc_arm_trigger) detects the flick pattern and tells the arm to play/stop its program
 *                "GUARD:ON F---T" / "GUARD:OFF" / "GUARD:LOST"  guard state changed (letters = blocked directions FBLRT)
 *                "GUARD:HOLD F----" / "GUARD:FREE"  started/stopped holding the wheels because the command heads in a blocked direction
 *
 * Safety:
 *   1) SWA must be seen up once after power-on or after signal loss before it can ARM
 *   2) RC signal lost longer than SIGNAL_TIMEOUT_MS, or SWA up -> stop all wheels immediately
 *      the FS-SR8 receiver doesn't stop sending pulses when the remote is off; it sends failsafe ~1490 on every channel
 *      -> SWA not near 1000 or 2000 counts as no signal
 *   3) ROS sends no W/S for longer than CMD_TIMEOUT -> the ROS-driven wheels stop
 *   4) reversing requires a REVERSE_DELAY stop first (also when the controller switches)
 *   5) relays are set "off" before the pins become OUTPUT, so nothing twitches at boot
 *   6) lidar guard (guard.h): directions the Pi blocks = no driving, from RC or ROS — an obstacle entering the path while moving = stop as soon as "G" arrives
 *      after boot, Pi not heard yet = no guard (RC-only driving works as before)
 *      heard before, then silent longer than GUARD_TIMEOUT (Pi/lidar/relay_bridge down) = all directions blocked
 *      -> to keep driving without lidar: flick SWA up and back down once
 */

#include "guard.h"

// ---------------- values you may need to tune ----------------
const uint8_t PIN_CH1 = 2;  // strafe
const uint8_t PIN_CH2 = 3;  // forward/reverse
const uint8_t PIN_CH4 = 5;  // rotate
const uint8_t PIN_CH5 = 6;  // SWA
const uint8_t PIN_CH6 = 7;  // SWB -> arm plays its program (Pi side)
const uint8_t PIN_CH8 = 9;  // SWD -> arm stops (Pi side)
const uint8_t LED_PIN = 13;

const uint8_t NUM_WHEELS = 4;
const char WHEEL_NAME[NUM_WHEELS][3] = {"FL", "FR", "RL", "RR"};
const uint8_t PIN_FWD[NUM_WHEELS] = {22, 24, 26, 28};
const uint8_t PIN_REV[NUM_WHEELS] = {23, 25, 27, 29};
const bool INVERT[NUM_WHEELS] = {false, true, false, false};  // set true for any wheel that spins backwards

const bool RELAY_ACTIVE_LOW = true;  // this project's relay module: LOW = on

// true = ROS can still drive with the RC remote off or disconnected (no e-stop at all) — enable only when sure
const bool ALLOW_ROS_WITHOUT_RC = false;

const float ENGAGE = 0.35;        // wheel mix must exceed this to spin (sticks 0-1 from center to full)
const float RELEASE = 0.20;       // already spinning: must drop below this to stop (prevents flicker at the threshold)
const float STICK_ACTIVE = 0.15;  // any stick above this = someone is holding the remote -> RC in control
const int SWA_DOWN_MAX = 1250;    // SWA down (~1000) must be below this
const int SWA_UP_MIN = 1750;      // SWA up (~2000) must be above this; in between = failsafe
const unsigned long RC_HOLD_MS = 700;         // after the sticks are released, wait this long before handing back to ROS
const unsigned long CMD_TIMEOUT = 500;        // ROS silent longer than this (ms) = stop
const unsigned long REVERSE_DELAY = 500;      // stop time before reversing (ms)
const unsigned long SIGNAL_TIMEOUT_MS = 400;  // no valid pulse for longer than this = no signal
const unsigned long PULSE_TIMEOUT_US = 60000; // must be longer than one frame (see rc_mecanum_mega)
const unsigned long PRINT_MS = 500;
const uint8_t SWITCH_EVERY = 3;   // read SWB/SWD every 3rd loop — switches needn't be fast; keeps the wheel sticks responsive

const uint8_t ENC_PIN_A[NUM_WHEELS] = {A8, A10, A12, A14};  // green wire
const uint8_t ENC_PIN_B[NUM_WHEELS] = {A9, A11, A13, A15};  // white wire
// Is the B (white) wire connected? false = only the A wire on every wheel (one 4-channel opto board covers all 4 wheels):
//   count every A edge = 720 per encoder rev · direction comes from that wheel's relay command (coasting after a stop = same direction)
//   limitations: a wheel pushed/turned by hand while stopped may count the wrong way · no miss counter (e = 0 always)
const bool ENC_B_WIRED = false;
// only with the B wire connected: 4 = catch every A and B edge (1440) · 2 = A edges only (720 — use if e rises at high speed)
const uint8_t ENC_EDGES = 4;
const unsigned long ENC_MS = 50;  // send counts every 50 ms (can be slower while waiting on RC pulses — t gives the real time)

const unsigned long GUARD_TIMEOUT = 500;  // Pi sends no "G" for longer than this (ms) = guard lost
// true = guard lost blocks all directions until SWA is flicked up-down · false = guard lost drives as if there were no lidar
const bool GUARD_LOST_STOPS = true;
// ---------------------------------------------------

enum Dir : int8_t { D_REV = -1, D_STOP = 0, D_FWD = 1 };
enum Mode : uint8_t { M_NO_SIGNAL, M_DISARMED, M_RC, M_ROS };

Dir current[NUM_WHEELS] = {D_STOP, D_STOP, D_STOP, D_STOP};
Dir target[NUM_WHEELS] = {D_STOP, D_STOP, D_STOP, D_STOP};
Dir rosTarget[NUM_WHEELS] = {D_STOP, D_STOP, D_STOP, D_STOP};
unsigned long stoppedAt[NUM_WHEELS] = {0, 0, 0, 0};
bool stateChanged = false;

bool armed = false;
bool sawDisarmed = false;  // safety latch
unsigned long lastGoodSignal = 0;
unsigned long lastStickActive = 0;
unsigned long lastCmdTime = 0;
unsigned long lastPrint = 0;
int ch1 = 0, ch2 = 0, ch4 = 0, ch5 = 0, ch6 = 0, ch8 = 0;
float strafe = 0, drive = 0, rotate = 0;  // last valid stick readings
char swB = '-', swD = '-';                // last reported switch positions
uint8_t loopCount = 0;

Mode mode = M_NO_SIGNAL;
bool modeReported = false;

Guard guard;
uint8_t guardHeld = 0;      // directions of the command the guard is currently holding (0 = not holding)
bool swaPrevDown = false;   // to detect SWA flicked up (releases the guard while LOST)

char buf[24];
uint8_t bufLen = 0;

// ---------- encoders (read in the interrupt, independent of the loop that waits on RC pulses) ----------
// Count change per state transition (prev<<2 | new), state = A<<1 | B  (same as encoder_test_mega)
const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
uint8_t encMaskA[NUM_WHEELS], encMaskB[NUM_WHEELS];
volatile long encCount[NUM_WHEELS];
volatile uint16_t encErr[NUM_WHEELS];
volatile uint8_t encPrev[NUM_WHEELS];
volatile int8_t encDir[NUM_WHEELS] = {1, 1, 1, 1};  // ENC_B_WIRED = false: last commanded wheel direction (+1 forward / -1 reverse)
unsigned long lastEnc = 0;

uint8_t encState(uint8_t pins, uint8_t i) {
  return ((pins & encMaskA[i]) ? 2 : 0) | ((pins & encMaskB[i]) ? 1 : 0);
}

ISR(PCINT2_vect) {
  uint8_t pins = PINK;  // A8-A15 are all on port K, read in one go
  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    uint8_t s = encState(pins, i);
    uint8_t p = encPrev[i];
    if (s == p) continue;
    if (!ENC_B_WIRED) {
      if ((s ^ p) & 2) encCount[i] += encDir[i];  // every A edge, direction from the relay command
    } else if (ENC_EDGES == 4) {
      if ((s ^ p) == 3) encErr[i]++;  // A and B changed together = one edge missed
      encCount[i] += QDEC[(p << 2) | s];
    } else if ((s ^ p) & 2) {         // x2: count only when A changes — A != B = forward (same direction as x4)
      encCount[i] += ((s >> 1) != (s & 1)) ? 1 : -1;
    }
    encPrev[i] = s;
  }
}

void setupEncoders() {
  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    if (portInputRegister(digitalPinToPort(ENC_PIN_A[i])) != &PINK ||
        portInputRegister(digitalPinToPort(ENC_PIN_B[i])) != &PINK) {
      Serial.println(F("WARN:encoder pins must be A8-A15 (port K) -> encoders off"));
      return;
    }
  }
  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    pinMode(ENC_PIN_A[i], INPUT_PULLUP);
    pinMode(ENC_PIN_B[i], INPUT_PULLUP);
    encMaskA[i] = digitalPinToBitMask(ENC_PIN_A[i]);
    encMaskB[i] = digitalPinToBitMask(ENC_PIN_B[i]);
    encPrev[i] = encState(PINK, i);
    PCMSK2 |= encMaskA[i] | ((ENC_B_WIRED && ENC_EDGES == 4) ? encMaskB[i] : 0);  // PCMSK2 bits = port K bits
  }
  PCIFR |= _BV(PCIF2);
  PCICR |= _BV(PCIE2);
}

void reportEncoders(unsigned long now) {
  long c[NUM_WHEELS];
  uint16_t e[NUM_WHEELS];
  noInterrupts();  // read all 4 wheels at the same instant
  for (uint8_t i = 0; i < NUM_WHEELS; i++) { c[i] = encCount[i]; e[i] = encErr[i]; }
  interrupts();
  Serial.print(F("ENC "));
  Serial.print(now);
  for (uint8_t i = 0; i < NUM_WHEELS; i++) { Serial.print(' '); Serial.print(c[i]); }
  for (uint8_t i = 0; i < NUM_WHEELS; i++) { Serial.print(' '); Serial.print(e[i]); }
  Serial.println();
}

void relayWrite(uint8_t pin, bool on) {
  digitalWrite(pin, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void applyWheel(uint8_t i, Dir d) {
  Dir wired = INVERT[i] ? (Dir)(-d) : d;
  relayWrite(PIN_FWD[i], false);  // turn both off first, then switch on the one needed
  relayWrite(PIN_REV[i], false);
  if (wired == D_FWD) relayWrite(PIN_FWD[i], true);
  if (wired == D_REV) relayWrite(PIN_REV[i], true);
  if (current[i] != D_STOP && d == D_STOP) stoppedAt[i] = millis();
  if (current[i] != d) stateChanged = true;
  current[i] = d;
  if (d != D_STOP) encDir[i] = d;  // count direction for A-wire-only encoders (keeps coasting the same way after a stop)
}

// Every wheel goes through STOP before reversing and waits REVERSE_DELAY from the moment it stopped
void updateWheel(uint8_t i, unsigned long now) {
  if (target[i] == current[i]) return;
  if (current[i] != D_STOP) {
    applyWheel(i, D_STOP);
  } else if (now - stoppedAt[i] >= REVERSE_DELAY) {
    applyWheel(i, target[i]);
  }
}

char dirChar(Dir d) {
  return d == D_FWD ? 'F' : (d == D_REV ? 'B' : 'S');
}

void reportState() {
  Serial.print(F("STATE:"));
  for (uint8_t i = 0; i < NUM_WHEELS; i++) Serial.print(dirChar(current[i]));
  Serial.println();
}

void reportMode(Mode m) {
  switch (m) {
    case M_NO_SIGNAL: Serial.println(F("MODE:NO_SIGNAL")); break;
    case M_DISARMED: Serial.println(F("MODE:DISARMED")); break;
    case M_RC: Serial.println(F("MODE:RC")); break;
    case M_ROS: Serial.println(F("MODE:ROS")); break;
  }
}

// ---------- lidar guard ----------
void printGuardDirs(uint8_t m) {
  const char letters[] = "FBLRT";
  for (uint8_t b = 0; b < 5; b++) Serial.print((m & (1 << b)) ? letters[b] : '-');
}

void reportGuard() {
  Serial.print(F("GUARD:"));
  if (guard.state == GUARD_ON) {
    Serial.print(F("ON "));
    printGuardDirs(guard.mask);
    Serial.println();
  } else {
    Serial.println(guard.state == GUARD_LOST ? F("LOST") : F("OFF"));
  }
}

void reportHold(uint8_t held) {
  if (held) {
    Serial.print(F("GUARD:HOLD "));
    printGuardDirs(held);
    Serial.println();
  } else {
    Serial.println(F("GUARD:FREE"));
  }
}

// A spinning wheel heading in a just-blocked direction -> stop now, don't wait for the loop (which may be waiting tens of ms on RC pulses)
void guardStopNow() {
  if (!guard.blocks((const int8_t *)current)) return;
  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    if (current[i] != D_STOP) applyWheel(i, D_STOP);
  }
}

// "G 5" / "G5" / "G OFF" — anything odd drops the whole line
void handleGuardLine(char *s, uint8_t n) {
  uint8_t k = 1;
  while (k < n && s[k] == ' ') k++;
  int v = 0;
  if (k < n && (s[k] == 'O' || s[k] == 'o')) {
    v = -1;
  } else {
    uint8_t digits = 0;
    while (k < n && s[k] >= '0' && s[k] <= '9' && digits < 3) v = v * 10 + (s[k++] - '0'), digits++;
    while (k < n && s[k] == ' ') k++;
    if (digits == 0 || k != n || v > G_ALL) return;
  }
  if (guard.onMessage(v, millis())) reportGuard();
  guardStopNow();
}

// ---------- commands from ROS ----------
Dir parseDir(char c) {
  if (c == 'F' || c == 'f') return D_FWD;
  if (c == 'B' || c == 'b') return D_REV;
  return D_STOP;
}

void handleLine(char *s, uint8_t n) {
  if (n == 0) return;

  if (s[0] == 'P' || s[0] == 'p') {
    Serial.println(F("OK"));
    return;
  }
  if (s[0] == 'Z' || s[0] == 'z') {
    noInterrupts();
    for (uint8_t i = 0; i < NUM_WHEELS; i++) encCount[i] = encErr[i] = 0;
    interrupts();
    Serial.println(F("OK"));
    return;
  }
  if (s[0] == 'G' || s[0] == 'g') {
    handleGuardLine(s, n);
    return;
  }
  if (s[0] == 'S' || s[0] == 's') {
    for (uint8_t i = 0; i < NUM_WHEELS; i++) rosTarget[i] = D_STOP;
    lastCmdTime = millis();
    return;
  }
  if (s[0] == 'W' || s[0] == 'w') {
    Dir tmp[NUM_WHEELS];
    uint8_t w = 0;
    for (uint8_t k = 1; k < n && w < NUM_WHEELS; k++) {
      if (s[k] == ' ') continue;
      if (s[k] != 'F' && s[k] != 'f' && s[k] != 'B' && s[k] != 'b'
          && s[k] != 'S' && s[k] != 's') return;   // invalid character -> drop the whole line
      tmp[w++] = parseDir(s[k]);
    }
    if (w != NUM_WHEELS) return;                    // fewer than 4 -> drop
    for (uint8_t i = 0; i < NUM_WHEELS; i++) rosTarget[i] = tmp[i];
    lastCmdTime = millis();
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufLen > 0) { buf[bufLen] = '\0'; handleLine(buf, bufLen); bufLen = 0; }
    } else if (bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = c;
    }
  }
}

// ---------- RC remote ----------
// pulseIn can wait up to 60 ms per channel, so serial is read before every wait to keep the buffer from overflowing
// Uses pulseInLong (timed with micros) — pulseIn counts loop cycles, so time spent in the encoder interrupt gets lost,
// which shortens pulses when the wheels spin fast: centered sticks look moved and the RC takes control away from ROS
int readPulse(uint8_t pin) {
  pollSerial();
  return pulseInLong(pin, HIGH, PULSE_TIMEOUT_US);
}

// pulse 1000-2000 us -> -1..1, out-of-range values set *ok = false
float stickValue(int us, bool *ok) {
  if (us < 900 || us > 2100) {
    *ok = false;
    return 0;
  }
  float v = (us - 1500) / 500.0;
  return v > 1 ? 1 : (v < -1 ? -1 : v);
}

// wheel mix -> direction, with hysteresis relative to the current direction
Dir toDir(float v, Dir now) {
  if (now == D_FWD && v > RELEASE) return D_FWD;
  if (now == D_REV && v < -RELEASE) return D_REV;
  if (v > ENGAGE) return D_FWD;
  if (v < -ENGAGE) return D_REV;
  return D_STOP;
}

void updateLed(unsigned long now) {
  bool on;
  switch (mode) {
    case M_RC: on = true; break;
    case M_ROS: on = (now % 1000) < 900; break;
    case M_DISARMED: on = (now / 500) % 2; break;
    default: on = (now / 120) % 2; break;
  }
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

// 2-position switch: ~1000 = down, ~2000 = up, around 1500 = failsafe when the remote is off -> unknown
char switchPos(int us) {
  if (us >= 900 && us <= SWA_DOWN_MAX) return 'D';
  if (us >= SWA_UP_MIN && us <= 2100) return 'U';
  return '-';
}

void reportSwitches() {
  Serial.print(F("SW:B"));
  Serial.print(swB);
  Serial.print('D');
  Serial.println(swD);
}

void printStatus() {
  Serial.print(F("RC CH1 ")); Serial.print(ch1);
  Serial.print(F(" CH2 ")); Serial.print(ch2);
  Serial.print(F(" CH4 ")); Serial.print(ch4);
  Serial.print(F(" CH5 ")); Serial.print(ch5);
  Serial.print(F(" CH6 ")); Serial.print(ch6);
  Serial.print(F(" CH8 ")); Serial.print(ch8);
  switch (mode) {
    case M_NO_SIGNAL: Serial.print(F(" | NO SIGNAL |")); break;
    case M_DISARMED: Serial.print(sawDisarmed ? F(" | disarmed  |") : F(" | SWA up first|")); break;
    case M_RC: Serial.print(F(" | RC        |")); break;
    case M_ROS: Serial.print(F(" | ROS       |")); break;
  }
  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    Serial.print(' ');
    Serial.print(WHEEL_NAME[i]);
    Serial.print(' ');
    Serial.print(dirChar(current[i]));
  }
  Serial.print(F(" G:"));
  if (guard.state == GUARD_ON) printGuardDirs(guard.mask);
  else Serial.print(guard.state == GUARD_LOST ? F("LOST") : F("off"));
  Serial.println();
}

void setup() {
  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    relayWrite(PIN_FWD[i], false);  // set the "off" level before pinMode so nothing twitches
    relayWrite(PIN_REV[i], false);
    pinMode(PIN_FWD[i], OUTPUT);
    pinMode(PIN_REV[i], OUTPUT);
  }
  pinMode(LED_PIN, OUTPUT);
  pinMode(PIN_CH1, INPUT);
  pinMode(PIN_CH2, INPUT);
  pinMode(PIN_CH4, INPUT);
  pinMode(PIN_CH5, INPUT);
  pinMode(PIN_CH6, INPUT);
  pinMode(PIN_CH8, INPUT);
  Serial.begin(115200);
  setupEncoders();
  delay(300);
  Serial.print(F("READY humanoi_base_mega enc="));
  Serial.println(!ENC_B_WIRED ? F("a2") : (ENC_EDGES == 4 ? F("x4") : F("x2")));
}

void loop() {
  // read in order CH1 -> CH2 -> CH4 -> CH5, the order the receiver sends pulses (reading CH5 first makes CH1 drop out often)
  // no pulse on CH1 = remote is off: skip the remaining channels so we don't wait 60 ms on each
  bool ok = true;
  ch1 = readPulse(PIN_CH1);
  float s = stickValue(ch1, &ok);
  if (ok) {
    ch2 = readPulse(PIN_CH2);
    ch4 = readPulse(PIN_CH4);
    ch5 = readPulse(PIN_CH5);
    float d = stickValue(ch2, &ok);
    float r = stickValue(ch4, &ok);
    // SWA has only 2 positions (~1000 / ~2000); a value around 1500 = the receiver's failsafe when the remote is off
    // (tested: with the remote off every channel sits at ~1490) -> treat as no signal, otherwise 1490 < 1500 would ARM
    bool swaKnown = (ch5 >= 900 && ch5 <= SWA_DOWN_MAX) || (ch5 >= SWA_UP_MIN && ch5 <= 2100);
    if (!swaKnown) ok = false;
    if (ok) { strafe = s; drive = d; rotate = r; }
    // SWB/SWD are read last (same channel order CH6 -> CH8) but not every loop, so they don't slow down the wheel sticks
    if (ok && ++loopCount >= SWITCH_EVERY) {
      loopCount = 0;
      ch6 = readPulse(PIN_CH6);
      ch8 = readPulse(PIN_CH8);
    }
  } else {
    ch2 = ch4 = ch5 = ch6 = ch8 = 0;
  }
  // no signal (or SWA at the failsafe value) -> every switch "unknown"; the Pi side won't act on these
  char b = ok ? switchPos(ch6) : '-';
  char dd = ok ? switchPos(ch8) : '-';
  if (b != swB || dd != swD) {
    swB = b;
    swD = dd;
    reportSwitches();
  }
  pollSerial();
  unsigned long now = millis();

  if (ok) lastGoodSignal = now;
  bool signal = lastGoodSignal != 0 && now - lastGoodSignal <= SIGNAL_TIMEOUT_MS;

  if (!signal) {
    armed = false;
    sawDisarmed = false;  // signal is back: SWA must be raised once first
    swaPrevDown = false;
  } else if (ok) {
    bool swaDown = ch5 <= SWA_DOWN_MAX;
    if (!swaDown) sawDisarmed = true;
    // guard lost (LOST): flick SWA down -> up = confirm driving on without lidar
    if (!swaDown && swaPrevDown && guard.release()) reportGuard();
    swaPrevDown = swaDown;
    armed = swaDown && sawDisarmed;
  }

  // ---------- ROS watchdog ----------
  bool rosMoving = false;
  for (uint8_t i = 0; i < NUM_WHEELS; i++) if (rosTarget[i] != D_STOP) rosMoving = true;
  if (rosMoving && now - lastCmdTime > CMD_TIMEOUT) {
    for (uint8_t i = 0; i < NUM_WHEELS; i++) rosTarget[i] = D_STOP;
    Serial.println(F("WARN:timeout -> STOP"));
  }

  // ---------- choose controller ----------
  if (armed && (fabs(strafe) > STICK_ACTIVE || fabs(drive) > STICK_ACTIVE
                || fabs(rotate) > STICK_ACTIVE)) {
    lastStickActive = now;
  }
  bool rcHolding = lastStickActive != 0 && now - lastStickActive < RC_HOLD_MS;

  Mode m;
  if (!signal) m = ALLOW_ROS_WITHOUT_RC ? M_ROS : M_NO_SIGNAL;
  else if (!armed) m = M_DISARMED;
  else if (rcHolding) m = M_RC;
  else m = M_ROS;

  if (m != mode || !modeReported) {
    mode = m;
    modeReported = true;
    reportMode(m);
  }

  // mecanum: front/rear wheels on the same side spin in opposite directions when strafing
  float mix[NUM_WHEELS] = {
    drive + strafe + rotate,  // FL
    drive - strafe - rotate,  // FR
    drive - strafe + rotate,  // RL
    drive + strafe - rotate,  // RR
  };
  bool hardStop = mode == M_NO_SIGNAL || mode == M_DISARMED;
  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    if (mode == M_RC) target[i] = toDir(mix[i], current[i]);
    else if (mode == M_ROS) target[i] = rosTarget[i];
    else target[i] = D_STOP;
  }

  // ---------- lidar guard: a command (RC or ROS) heading in a blocked direction = stop all wheels ----------
  if (guard.tick(now, GUARD_TIMEOUT, GUARD_LOST_STOPS)) reportGuard();
  uint8_t held = guard.blocks((const int8_t *)target);
  if (held) {
    for (uint8_t i = 0; i < NUM_WHEELS; i++) target[i] = D_STOP;
  }
  if (held != guardHeld) {
    guardHeld = held;
    reportHold(held);
  }

  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    if (hardStop && current[i] != D_STOP) applyWheel(i, D_STOP);  // disarmed = stop immediately
    updateWheel(i, now);
  }
  if (stateChanged) {
    stateChanged = false;
    reportState();
  }
  updateLed(now);

  if (now - lastEnc >= ENC_MS) {
    lastEnc = now;
    reportEncoders(now);
  }
  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    printStatus();
    reportSwitches();  // resend periodically, in case the Pi side just started or missed the line on change
  }
}
