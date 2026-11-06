/*
 * encoder_test_mega.ino
 * Arduino MEGA 2560 - read 2 encoders (YT3806 / 3806 series, 360 P/R, NPN open collector)
 *
 * Wiring (assuming pairs green 51 + white 50 and green 53 + white 52):
 *   encoder    red      black   green (A)   white (B)
 *   E1         +V       GND     pin 51      pin 50
 *   E2         +V       GND     pin 53      pin 52
 *   encoder GND must be tied to the Mega's GND
 *   pins 50-53 are on PCINT0, so the interrupt catches every edge (x4 = 1440 counts per rev)
 *   internal pull-ups are enabled; with long cables or bad counts, add 2.2k-4.7k resistors from A/B to 5V
 *
 * Serial 115200 (every 200 ms):
 *   "E1 1234 cnt  12.5 rpm  0 err | E2 -56 cnt  -0.6 rpm  0 err"
 *   err = steps where A and B changed together (missed edge or noise); should be 0
 * Commands: r = reset counts
 */

const uint8_t NUM_ENC = 2;
const uint8_t PIN_A[NUM_ENC] = {51, 53};  // green wire
const uint8_t PIN_B[NUM_ENC] = {50, 52};  // white wire
const bool INVERT[NUM_ENC] = {false, false};  // set true for any encoder that counts backwards
const long COUNTS_PER_REV = 360L * 4;  // 360 P/R, decoding all 4 edges
const unsigned long PRINT_MS = 200;

// Count change per state transition (prev<<2 | new), state = A<<1 | B
const int8_t QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

uint8_t maskA[NUM_ENC], maskB[NUM_ENC];
volatile long count[NUM_ENC];
volatile uint16_t errors[NUM_ENC];
volatile uint8_t prevState[NUM_ENC];

uint8_t readState(uint8_t pins, uint8_t i) {
  return ((pins & maskA[i]) ? 2 : 0) | ((pins & maskB[i]) ? 1 : 0);
}

ISR(PCINT0_vect) {
  uint8_t pins = PINB;  // pins 50-53 are all on port B, read in one go
  for (uint8_t i = 0; i < NUM_ENC; i++) {
    uint8_t s = readState(pins, i);
    uint8_t p = prevState[i];
    if (s == p) continue;
    if ((s ^ p) == 3) errors[i]++;  // A and B changed together = one edge missed
    count[i] += QDEC[(p << 2) | s];
    prevState[i] = s;
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < NUM_ENC; i++) {
    if (portInputRegister(digitalPinToPort(PIN_A[i])) != &PINB ||
        portInputRegister(digitalPinToPort(PIN_B[i])) != &PINB) {
      Serial.println(F("ERROR: encoder pins must be on port B (Mega 10-13, 50-53)"));
      while (true) {}
    }
    pinMode(PIN_A[i], INPUT_PULLUP);
    pinMode(PIN_B[i], INPUT_PULLUP);
    maskA[i] = digitalPinToBitMask(PIN_A[i]);
    maskB[i] = digitalPinToBitMask(PIN_B[i]);
    prevState[i] = readState(PINB, i);
    PCMSK0 |= maskA[i] | maskB[i];  // PCMSK0 bits match the port B bits
  }
  PCIFR |= _BV(PCIF0);
  PCICR |= _BV(PCIE0);
  Serial.println(F("READY encoder_test_mega (r = reset counts)"));
}

void loop() {
  static unsigned long lastPrint = 0;
  static long lastCount[NUM_ENC];

  if (Serial.available() && Serial.read() == 'r') {
    noInterrupts();
    for (uint8_t i = 0; i < NUM_ENC; i++) count[i] = errors[i] = 0;
    interrupts();
    for (uint8_t i = 0; i < NUM_ENC; i++) lastCount[i] = 0;
  }

  unsigned long now = millis();
  if (now - lastPrint < PRINT_MS) return;
  float dt = (now - lastPrint) / 1000.0;
  lastPrint = now;

  for (uint8_t i = 0; i < NUM_ENC; i++) {
    noInterrupts();
    long c = count[i];
    uint16_t e = errors[i];
    interrupts();
    if (INVERT[i]) c = -c;
    float rpm = (c - lastCount[i]) / dt * 60.0 / COUNTS_PER_REV;
    lastCount[i] = c;
    if (i) Serial.print(F(" | "));
    Serial.print('E'); Serial.print(i + 1); Serial.print(' ');
    Serial.print(c); Serial.print(F(" cnt  "));
    Serial.print(rpm, 1); Serial.print(F(" rpm  "));
    Serial.print(e); Serial.print(F(" err"));
  }
  Serial.println();
}
