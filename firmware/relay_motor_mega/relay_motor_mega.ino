/*
 * relay_motor_mega.ino
 * Arduino MEGA 2560 - takes commands from ROS 2 over USB Serial to reverse 1 DC motor
 * with 2 relays (H-bridge); speed is set with the knob of a separate PWM module
 *
 * Signal chain (M3 test):
 *   ROS 2 (relay_bridge node) --USB--> MEGA --2 pins--> relay module --> PWM governor module --> DC motor
 *
 *   pin 2  = forward relay (RELAY_FWD)
 *   pin 3  = reverse relay (RELAY_REV)
 *   pin 13 = on-board LED : slow blink = STOP/ready, solid = running
 *            (lets you check the ROS->Serial pipeline before wiring real relays)
 *
 * Relays wired as an H-bridge (each one an SPDT relay):
 *   COM -> motor terminal
 *   NO  -> + output of the PWM module
 *   NC  -> - output of the PWM module
 *   FWD ON  + REV OFF -> motor +/-  = forward
 *   FWD OFF + REV ON  -> motor -/+  = reverse
 *   both OFF          -> both terminals on the same side = stop (motor unpowered)
 *
 * Serial protocol (one command per line, ending in \n, 115200 baud):
 *   PC -> MEGA :  F = forward, B = reverse, S = stop, P = ping
 *   MEGA -> PC :  "READY relay_motor_mega"
 *                 "STATE:FWD" / "STATE:REV" / "STATE:STOP"   (sent when the state changes)
 *                 "WARN:timeout -> STOP"                     (watchdog cut)
 *                 "OK"                                       (ping reply)
 *
 * Safety features:
 *   1) Watchdog  - no command for longer than CMD_TIMEOUT ms -> stops on its own (USB unplugged / ROS dead)
 *   2) Dead time - must stay stopped for REVERSE_DELAY ms before reversing
 *                  prevents current surges and relay contact arcing from back-EMF
 *   3) both relays are always switched off first in setup()
 */

// ---------------- constants you may need to tune ----------------
const uint8_t RELAY_FWD = 2;
const uint8_t RELAY_REV = 3;
const uint8_t LED_PIN   = 13;

// Most relay modules are active LOW (pin LOW = relay on)
// When testing with bare LEDs set false first, then change to true once the real relays are connected
const bool RELAY_ACTIVE_LOW = true;

const unsigned long CMD_TIMEOUT   = 500;   // no command for longer than this (ms) = stop
const unsigned long REVERSE_DELAY = 500;   // stop time before reversing (ms)
const unsigned long BLINK_MS      = 500;   // LED blink period while STOPPED
// ------------------------------------------------------

enum Dir : uint8_t { D_STOP = 0, D_FWD = 1, D_REV = 2 };

Dir current = D_STOP;      // actual relay state right now
Dir target  = D_STOP;      // desired state

unsigned long lastCmdTime = 0;
unsigned long stopStart   = 0;
unsigned long lastBlink   = 0;
bool waitingDeadTime = false;
bool blinkState = false;

char buf[16];
uint8_t bufLen = 0;

void relayWrite(uint8_t pin, bool on) {
  digitalWrite(pin, RELAY_ACTIVE_LOW ? (on ? LOW : HIGH)
                                     : (on ? HIGH : LOW));
}

void allOff() {
  relayWrite(RELAY_FWD, false);
  relayWrite(RELAY_REV, false);
}

void reportState() {
  Serial.print(F("STATE:"));
  if (current == D_FWD)      Serial.println(F("FWD"));
  else if (current == D_REV) Serial.println(F("REV"));
  else                       Serial.println(F("STOP"));
}

void applyDir(Dir d) {
  if (d == D_FWD) {
    relayWrite(RELAY_REV, false);
    relayWrite(RELAY_FWD, true);
  } else if (d == D_REV) {
    relayWrite(RELAY_FWD, false);
    relayWrite(RELAY_REV, true);
  } else {
    allOff();
  }
  current = d;
  reportState();
}

void handleCommand(char c) {
  switch (c) {
    case 'F': case 'f': target = D_FWD;  lastCmdTime = millis(); break;
    case 'B': case 'b': target = D_REV;  lastCmdTime = millis(); break;
    case 'S': case 's': target = D_STOP; lastCmdTime = millis(); break;
    case 'P': case 'p': Serial.println(F("OK"));                 break;
    default: break;
  }
}

void updateLed(unsigned long now) {
  if (current == D_STOP) {
    if (now - lastBlink >= BLINK_MS) {
      lastBlink = now;
      blinkState = !blinkState;
      digitalWrite(LED_PIN, blinkState);
    }
  } else {
    digitalWrite(LED_PIN, HIGH);
  }
}

void setup() {
  pinMode(RELAY_FWD, OUTPUT);
  pinMode(RELAY_REV, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  allOff();                        // always turn both off first

  Serial.begin(115200);
  while (!Serial) { ; }
  delay(300);
  Serial.println(F("READY relay_motor_mega"));
  lastCmdTime = millis();
}

void loop() {
  unsigned long now = millis();

  // ---------- read commands from Serial ----------
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufLen > 0) { handleCommand(buf[0]); bufLen = 0; }
    } else if (bufLen < sizeof(buf) - 1) {
      buf[bufLen++] = c;
    }
  }

  // ---------- Watchdog ----------
  if (now - lastCmdTime > CMD_TIMEOUT && target != D_STOP) {
    target = D_STOP;
    Serial.println(F("WARN:timeout -> STOP"));
  }

  // ---------- State machine + dead time ----------
  if (waitingDeadTime) {
    if (target == D_STOP) {                  // stop requested while waiting -> done
      waitingDeadTime = false;
    } else if (now - stopStart >= REVERSE_DELAY) {
      waitingDeadTime = false;
      applyDir(target);
    }
  }
  else if (target != current) {
    if (current == D_STOP) {
      applyDir(target);                      // from stopped -> can start right away
    } else {
      applyDir(D_STOP);                      // running -> stop first
      if (target != D_STOP) {
        stopStart = now;
        waitingDeadTime = true;              // then wait REVERSE_DELAY before reversing
      }
    }
  }

  updateLed(now);
}
