/*
 * relay_motor_mega_4wd.ino
 * Arduino MEGA 2560 - controls the direction of 4 DC motors (mecanum base) with 8 relays
 * Speed is set with the knob of a separate PWM governor module (same for every wheel)
 *
 * Wheel index:  0=FL(front left)  1=FR(front right)  2=RL(rear left)  3=RR(rear right)
 *
 *   relay forward : pin 22, 24, 26, 28   (FL, FR, RL, RR)
 *   relay reverse : pin 23, 25, 27, 29
 *   pin 13 = LED : slow blink = all stopped, solid = at least 1 wheel turning
 *
 * Relay wiring per wheel (2 SPDT relays as a polarity-reversing H-bridge):
 *   COM -> motor terminal,  NO -> governor OUT+,  NC -> governor OUT-
 *   FWD ON+REV OFF = forward | FWD OFF+REV ON = reverse | both OFF = stop
 *
 * Serial protocol (115200, one command per line, ending in \n):
 *   PC -> MEGA :
 *     W f f f f   set all 4 wheel directions  f = F|B|S  (spaces optional: "W F B S F" or "WFBSF")
 *     S           stop all wheels
 *     P           ping -> replies "OK"
 *   MEGA -> PC :
 *     "READY relay_motor_mega_4wd"
 *     "STATE:FBSF"                (order FL FR RL RR, sent when any wheel changes state)
 *     "WARN:timeout -> STOP"      (watchdog cut)
 *     "OK"
 *
 * Safety:
 *   1) Watchdog - no W/S for longer than CMD_TIMEOUT ms -> stop all wheels
 *   2) Per-wheel dead time - a turning wheel commanded to reverse must first hold STOP for REVERSE_DELAY ms
 *   3) all 8 relays off in setup()
 */

// ---------------- constants you may need to tune ----------------
const uint8_t PIN_FWD[4] = {22, 24, 26, 28};   // FL, FR, RL, RR
const uint8_t PIN_REV[4] = {23, 25, 27, 29};
const uint8_t LED_PIN = 13;

const bool RELAY_ACTIVE_LOW = true;            // most relay modules: LOW = on

const unsigned long CMD_TIMEOUT   = 500;       // no command for longer than this (ms) = stop
const unsigned long REVERSE_DELAY = 500;       // stop time before reversing (ms)
const unsigned long BLINK_MS      = 500;
// ------------------------------------------------------

enum Dir : uint8_t { D_STOP = 0, D_FWD = 1, D_REV = 2 };

Dir current[4] = {D_STOP, D_STOP, D_STOP, D_STOP};
Dir target[4]  = {D_STOP, D_STOP, D_STOP, D_STOP};
unsigned long stopStart[4] = {0, 0, 0, 0};
bool waitingDeadTime[4] = {false, false, false, false};

unsigned long lastCmdTime = 0;
unsigned long lastBlink = 0;
bool blinkState = false;

char buf[24];
uint8_t bufLen = 0;

void relayWrite(uint8_t pin, bool on) {
  digitalWrite(pin, RELAY_ACTIVE_LOW ? (on ? LOW : HIGH)
                                     : (on ? HIGH : LOW));
}

void wheelOff(uint8_t i) {
  relayWrite(PIN_FWD[i], false);
  relayWrite(PIN_REV[i], false);
}

void allOff() {
  for (uint8_t i = 0; i < 4; i++) wheelOff(i);
}

char dirChar(Dir d) {
  return d == D_FWD ? 'F' : (d == D_REV ? 'B' : 'S');
}

void reportState() {
  Serial.print(F("STATE:"));
  for (uint8_t i = 0; i < 4; i++) Serial.print(dirChar(current[i]));
  Serial.println();
}

void applyWheel(uint8_t i, Dir d) {
  if (d == D_FWD) {
    relayWrite(PIN_REV[i], false);
    relayWrite(PIN_FWD[i], true);
  } else if (d == D_REV) {
    relayWrite(PIN_FWD[i], false);
    relayWrite(PIN_REV[i], true);
  } else {
    wheelOff(i);
  }
  current[i] = d;
}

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
  if (s[0] == 'S' || s[0] == 's') {
    for (uint8_t i = 0; i < 4; i++) target[i] = D_STOP;
    lastCmdTime = millis();
    return;
  }
  if (s[0] == 'W' || s[0] == 'w') {
    Dir tmp[4];
    uint8_t w = 0;
    for (uint8_t k = 1; k < n && w < 4; k++) {
      if (s[k] == ' ') continue;
      if (s[k] != 'F' && s[k] != 'f' && s[k] != 'B' && s[k] != 'b'
          && s[k] != 'S' && s[k] != 's') return;   // invalid character -> drop the whole line
      tmp[w++] = parseDir(s[k]);
    }
    if (w != 4) return;                             // fewer than 4 -> drop
    for (uint8_t i = 0; i < 4; i++) target[i] = tmp[i];
    lastCmdTime = millis();
  }
}

void updateLed(unsigned long now) {
  bool moving = false;
  for (uint8_t i = 0; i < 4; i++) if (current[i] != D_STOP) moving = true;

  if (moving) {
    digitalWrite(LED_PIN, HIGH);
  } else if (now - lastBlink >= BLINK_MS) {
    lastBlink = now;
    blinkState = !blinkState;
    digitalWrite(LED_PIN, blinkState);
  }
}

void setup() {
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(PIN_FWD[i], OUTPUT);
    pinMode(PIN_REV[i], OUTPUT);
  }
  pinMode(LED_PIN, OUTPUT);
  allOff();

  Serial.begin(115200);
  while (!Serial) { ; }
  delay(300);
  Serial.println(F("READY relay_motor_mega_4wd"));
  lastCmdTime = millis();
}

void loop() {
  unsigned long now = millis();

  // ---------- read Serial ----------
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufLen > 0) { buf[bufLen] = '\0'; handleLine(buf, bufLen); bufLen = 0; }
    } else if (bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = c;
    }
  }

  // ---------- Watchdog ----------
  bool anyTarget = false;
  for (uint8_t i = 0; i < 4; i++) if (target[i] != D_STOP) anyTarget = true;
  if (now - lastCmdTime > CMD_TIMEOUT && anyTarget) {
    for (uint8_t i = 0; i < 4; i++) target[i] = D_STOP;
    Serial.println(F("WARN:timeout -> STOP"));
  }

  // ---------- per-wheel state machine + dead time ----------
  bool changed = false;
  for (uint8_t i = 0; i < 4; i++) {
    if (waitingDeadTime[i]) {
      if (target[i] == D_STOP) {
        waitingDeadTime[i] = false;
      } else if (now - stopStart[i] >= REVERSE_DELAY) {
        waitingDeadTime[i] = false;
        applyWheel(i, target[i]);
        changed = true;
      }
    }
    else if (target[i] != current[i]) {
      if (current[i] == D_STOP) {
        applyWheel(i, target[i]);            // from stopped -> start right away
      } else {
        applyWheel(i, D_STOP);               // running -> stop first
        if (target[i] != D_STOP) {
          stopStart[i] = now;
          waitingDeadTime[i] = true;
        }
      }
      changed = true;
    }
  }
  if (changed) reportState();

  updateLed(now);
}
