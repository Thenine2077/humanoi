/*
 * rc_relay_motor_mega.ino
 * Arduino MEGA 2560 - FlySky FS-ST8 / FS-SR8 (PWM) controls the direction of 2 DC motors through relays (front wheel test)
 *
 * Wiring:
 *   receiver CH1..CH8 (S pin) -> pin 2..9   (receiver +/- from the Mega's 5V/GND)
 *   relay FL (front left)  : forward pin 10, reverse pin 11
 *   relay FR (front right) : forward pin 12, reverse pin 13
 *   relays wired the same as relay_motor_mega_4wd: COM -> motor terminal, NO -> OUT+, NC -> OUT- of the governor
 *
 * Controls (values measured from the real remote: sticks 1000-2000, center 1500, SWA up 2000 / down 1000):
 *   SWA (CH5, pin 6) down = ARM, up = stop all wheels
 *   right stick up/down    (CH2, pin 3) = forward / reverse
 *   right stick left/right (CH1, pin 2) = turn (spin in place: left wheel reverses, right wheel forward, and vice versa)
 *   relays are on/off only; speed is still set with the governor knob as before
 *
 * Safety:
 *   1) SWA must be seen up (not ARMED) once after power-on or after signal loss before it can ARM
 *   2) signal lost longer than SIGNAL_TIMEOUT_MS -> stop all wheels (set the remote's FAILSAFE to NOT SET / NONE = no pulses)
 *   3) reversing requires a REVERSE_DELAY stop first; both relays of one wheel are never on together
 *   4) relays are set "off" before the pins become OUTPUT, so nothing twitches at boot
 *   !! pin 13 = on-board LED, the bootloader blinks it on reset/upload -> the FR reverse relay may twitch
 *      disconnect motor power while uploading, or move FR reverse to another pin (e.g. 23) and change PIN_REV
 *
 * Serial 115200 (every 250 ms): "CH1 1500 CH2 1500 CH5 2000 | ARMED | FL S FR S"
 */

// ---------------- values you may need to tune ----------------
const uint8_t PIN_CH1 = 2;  // turn
const uint8_t PIN_CH2 = 3;  // forward/reverse
const uint8_t PIN_CH5 = 6;  // SWA

const uint8_t NUM_MOTORS = 2;
const char *MOTOR_NAME[NUM_MOTORS] = {"FL", "FR"};
const uint8_t PIN_FWD[NUM_MOTORS] = {10, 12};
const uint8_t PIN_REV[NUM_MOTORS] = {11, 13};
const bool INVERT[NUM_MOTORS] = {false, false};  // set true for any wheel that spins backwards

const bool RELAY_ACTIVE_LOW = true;  // this project's relay module: LOW = on

const float ENGAGE = 0.35;   // stick must exceed this for the wheel to spin (0-1 from center to full)
const float RELEASE = 0.20;  // already spinning: must drop below this to stop (prevents flicker at the threshold)
const unsigned long REVERSE_DELAY = 500;      // stop time before reversing (ms)
const unsigned long SIGNAL_TIMEOUT_MS = 300;  // no valid pulse for longer than this = stop
// The receiver sends every channel's pulse at almost the same time each frame; after reading one channel, the next must wait for a new frame
// so allow a wait longer than one frame, with margin (25 ms was too short: it read alternating channels and never got them all)
const unsigned long PULSE_TIMEOUT_US = 60000;
const unsigned long PRINT_MS = 250;
// ---------------------------------------------------

enum Dir : int8_t { D_REV = -1, D_STOP = 0, D_FWD = 1 };

Dir current[NUM_MOTORS] = {D_STOP, D_STOP};
Dir target[NUM_MOTORS] = {D_STOP, D_STOP};
unsigned long stoppedAt[NUM_MOTORS] = {0, 0};

bool armed = false;
bool sawDisarmed = false;  // safety latch
unsigned long lastGoodSignal = 0;
unsigned long lastPrint = 0;
int ch1 = 0, ch2 = 0, ch5 = 0;

void relayWrite(uint8_t pin, bool on) {
  digitalWrite(pin, (on != RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void applyMotor(uint8_t i, Dir d) {
  Dir wired = INVERT[i] ? (Dir)(-d) : d;
  relayWrite(PIN_FWD[i], false);  // turn both off first, then switch on the one needed
  relayWrite(PIN_REV[i], false);
  if (wired == D_FWD) relayWrite(PIN_FWD[i], true);
  if (wired == D_REV) relayWrite(PIN_REV[i], true);
  if (current[i] != D_STOP && d == D_STOP) stoppedAt[i] = millis();
  current[i] = d;
}

// Every wheel goes through STOP before reversing and waits REVERSE_DELAY from the moment it stopped
void updateMotor(uint8_t i, unsigned long now) {
  if (target[i] == current[i]) return;
  if (current[i] != D_STOP) {
    applyMotor(i, D_STOP);
  } else if (now - stoppedAt[i] >= REVERSE_DELAY) {
    applyMotor(i, target[i]);
  }
}

// pulse 1000-2000 us -> -1..1, out of range = 0 in *ok
float stickValue(int us, bool *ok) {
  if (us < 900 || us > 2100) {
    *ok = false;
    return 0;
  }
  float v = (us - 1500) / 500.0;
  return v > 1 ? 1 : (v < -1 ? -1 : v);
}

// convert the stick value to a direction, with hysteresis relative to the current direction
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

void setup() {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    relayWrite(PIN_FWD[i], false);  // set the "off" level before pinMode so nothing twitches
    relayWrite(PIN_REV[i], false);
    pinMode(PIN_FWD[i], OUTPUT);
    pinMode(PIN_REV[i], OUTPUT);
  }
  pinMode(PIN_CH1, INPUT);
  pinMode(PIN_CH2, INPUT);
  pinMode(PIN_CH5, INPUT);
  Serial.begin(115200);
  Serial.println(F("READY rc_relay_motor_mega (flip SWA up, then down to ARM)"));
}

void loop() {
  ch1 = pulseIn(PIN_CH1, HIGH, PULSE_TIMEOUT_US);
  ch2 = pulseIn(PIN_CH2, HIGH, PULSE_TIMEOUT_US);
  ch5 = pulseIn(PIN_CH5, HIGH, PULSE_TIMEOUT_US);
  unsigned long now = millis();

  bool ok = true;
  float drive = stickValue(ch2, &ok);
  float turn = stickValue(ch1, &ok);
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

  float mix[NUM_MOTORS] = {drive + turn, drive - turn};  // FL, FR
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    target[i] = armed ? toDir(mix[i], current[i]) : D_STOP;
    if (!armed && current[i] != D_STOP) applyMotor(i, D_STOP);  // disarmed = stop immediately
    updateMotor(i, now);
  }

  if (now - lastPrint >= PRINT_MS) {
    lastPrint = now;
    Serial.print(F("CH1 ")); Serial.print(ch1);
    Serial.print(F(" CH2 ")); Serial.print(ch2);
    Serial.print(F(" CH5 ")); Serial.print(ch5);
    Serial.print(signal ? (armed ? F(" | ARMED   |") : (sawDisarmed ? F(" | disarmed|") : F(" | SWA up first|")))
                        : F(" | NO SIGNAL|"));
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
      Serial.print(' ');
      Serial.print(MOTOR_NAME[i]);
      Serial.print(' ');
      Serial.print(dirChar(current[i]));
    }
    Serial.println();
  }
}
