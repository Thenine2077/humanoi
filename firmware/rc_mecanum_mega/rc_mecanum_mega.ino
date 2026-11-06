/*
 * rc_mecanum_mega.ino
 * Arduino MEGA 2560 - FlySky FS-ST8 / FS-SR8 (PWM) drives a 4-wheel mecanum base through 8 relays
 *
 * Wiring:
 *   receiver CH1..CH8 (S pin) -> pin 2..9   (receiver +/- from any one row to the Mega's 5V/GND)
 *   relays (same as relay_motor_mega_4wd / docs/wiring_relay_motor_4wd.md):
 *     wheel  forward   reverse
 *     FL     22        23
 *     FR     24        25
 *     RL     26        27
 *     RR     28        29
 *     relay wiring per wheel: COM -> motor terminal, NO -> OUT+, NC -> OUT- of the governor
 *   pin 13 = on-board LED: fast blink = no signal, slow blink = not ARMED, solid = ARMED
 *
 * Controls (values from the real remote: sticks 1000-2000, center 1500, SWA up 2000 / down 1000):
 *   SWA (CH5, pin 6) down = ARM, up = stop all wheels
 *   right stick up/down     (CH2, pin 3) = forward / reverse
 *   right stick left/right  (CH1, pin 2) = strafe
 *   left stick left/right   (CH4, pin 5) = rotate
 *   can be mixed, e.g. up+right = diagonal forward-right (FL, RR forward; FR, RL stopped)
 *   relays are on/off only; speed is still set with the governor knob
 *
 * Safety:
 *   1) SWA must be seen up once after power-on or after signal loss before it can ARM
 *   2) signal lost longer than SIGNAL_TIMEOUT_MS -> stop all wheels (set the remote's FAILSAFE to NOT SET / NONE)
 *   3) reversing requires a REVERSE_DELAY stop first; both relays of one wheel are never on together
 *   4) relays are set "off" before the pins become OUTPUT, so nothing twitches at boot
 *
 * Serial 115200 (every 250 ms): "CH1 1500 CH2 1500 CH4 1500 CH5 2000 | ARMED | FL S FR S RL S RR S"
 */

// ---------------- values you may need to tune ----------------
const uint8_t PIN_CH1 = 2;  // strafe
const uint8_t PIN_CH2 = 3;  // forward/reverse
const uint8_t PIN_CH4 = 5;  // rotate
const uint8_t PIN_CH5 = 6;  // SWA
const uint8_t LED_PIN = 13;

const uint8_t NUM_WHEELS = 4;
const char WHEEL_NAME[NUM_WHEELS][3] = {"FL", "FR", "RL", "RR"};
const uint8_t PIN_FWD[NUM_WHEELS] = {22, 24, 26, 28};
const uint8_t PIN_REV[NUM_WHEELS] = {23, 25, 27, 29};
const bool INVERT[NUM_WHEELS] = {false, true, false, false};  // set true for any wheel that spins backwards

const bool RELAY_ACTIVE_LOW = true;  // this project's relay module: LOW = on

const float ENGAGE = 0.35;   // wheel mix must exceed this to spin (sticks 0-1 from center to full)
const float RELEASE = 0.20;  // already spinning: must drop below this to stop (prevents flicker at the threshold)
const unsigned long REVERSE_DELAY = 500;      // stop time before reversing (ms)
const unsigned long SIGNAL_TIMEOUT_MS = 400;  // no valid pulse for longer than this = stop
// The receiver sends every channel's pulse at almost the same time each frame; after reading one channel, the next must wait for a new frame
// so the wait must be longer than one frame (25 ms was too short: it read alternating channels and never got them all)
const unsigned long PULSE_TIMEOUT_US = 60000;
const unsigned long PRINT_MS = 250;
// ---------------------------------------------------

enum Dir : int8_t { D_REV = -1, D_STOP = 0, D_FWD = 1 };

Dir current[NUM_WHEELS] = {D_STOP, D_STOP, D_STOP, D_STOP};
Dir target[NUM_WHEELS] = {D_STOP, D_STOP, D_STOP, D_STOP};
unsigned long stoppedAt[NUM_WHEELS] = {0, 0, 0, 0};

bool armed = false;
bool sawDisarmed = false;  // safety latch
unsigned long lastGoodSignal = 0;
unsigned long lastPrint = 0;
int ch1 = 0, ch2 = 0, ch4 = 0, ch5 = 0;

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
  current[i] = d;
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

char dirChar(Dir d) {
  return d == D_FWD ? 'F' : (d == D_REV ? 'B' : 'S');
}

void updateLed(unsigned long now, bool signal) {
  if (signal && armed) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    unsigned long period = signal ? 500 : 120;
    digitalWrite(LED_PIN, (now / period) % 2 ? HIGH : LOW);
  }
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
  Serial.begin(115200);
  Serial.println(F("READY rc_mecanum_mega (flip SWA up, then down to ARM)"));
}

void loop() {
  ch1 = pulseIn(PIN_CH1, HIGH, PULSE_TIMEOUT_US);
  ch2 = pulseIn(PIN_CH2, HIGH, PULSE_TIMEOUT_US);
  ch4 = pulseIn(PIN_CH4, HIGH, PULSE_TIMEOUT_US);
  ch5 = pulseIn(PIN_CH5, HIGH, PULSE_TIMEOUT_US);
  unsigned long now = millis();

  bool ok = true;
  float strafe = stickValue(ch1, &ok);
  float drive = stickValue(ch2, &ok);
  float rotate = stickValue(ch4, &ok);
  bool swaValid = ch5 >= 900 && ch5 <= 2100;
  if (ok && swaValid) lastGoodSignal = now;
  bool signal = lastGoodSignal != 0 && now - lastGoodSignal <= SIGNAL_TIMEOUT_MS;

  if (!signal) {
    armed = false;
    sawDisarmed = false;  // signal is back: SWA must be raised once first
  } else if (ok && swaValid) {
    bool swaDown = ch5 < 1500;
    if (!swaDown) sawDisarmed = true;
    armed = swaDown && sawDisarmed;
  }

  // mecanum: front/rear wheels on the same side spin in opposite directions when strafing
  float mix[NUM_WHEELS] = {
    drive + strafe + rotate,  // FL
    drive - strafe - rotate,  // FR
    drive - strafe + rotate,  // RL
    drive + strafe - rotate,  // RR
  };
  for (uint8_t i = 0; i < NUM_WHEELS; i++) {
    target[i] = armed ? toDir(mix[i], current[i]) : D_STOP;
    if (!armed && current[i] != D_STOP) applyWheel(i, D_STOP);  // disarmed = stop immediately
    updateWheel(i, now);
  }
  updateLed(now, signal);

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    Serial.print(F("CH1 ")); Serial.print(ch1);
    Serial.print(F(" CH2 ")); Serial.print(ch2);
    Serial.print(F(" CH4 ")); Serial.print(ch4);
    Serial.print(F(" CH5 ")); Serial.print(ch5);
    Serial.print(signal ? (armed ? F(" | ARMED   |") : (sawDisarmed ? F(" | disarmed|") : F(" | SWA up first|")))
                        : F(" | NO SIGNAL|"));
    for (uint8_t i = 0; i < NUM_WHEELS; i++) {
      Serial.print(' ');
      Serial.print(WHEEL_NAME[i]);
      Serial.print(' ');
      Serial.print(dirChar(current[i]));
    }
    Serial.println();
  }
}
