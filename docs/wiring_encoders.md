# 4-wheel encoders → Arduino Mega → ROS

Wheel speed is set by one HW-687 knob per wheel (the relays only handle forward/reverse/stop) — the encoders don't control speed,
they're used to **tune the knobs so all 4 wheels turn at the same speed** and then left alone, and to send **wheel feedback into ROS** (`/wheel_states`, `/wheel_odom`)

```
encoder YT3806 ×4 ──(A/B)──> Mega A8-A15 ──USB "ENC ..."──> relay_bridge (Pi) ──> /wheel_states /wheel_odom /encoder_raw
                                                   <──"W F F F F"──  /cmd_vel or /wheel_cmd (wheel_tune)
```

Firmware: `firmware/humanoi_base_mega` (the existing one + encoders) · nodes: `humanoi_base/relay_bridge.py`, `wheel_tune.py`
Base settings: `ros2_ws/src/humanoi_base/config/base.yaml`

## Wiring — single 4-channel opto board (current setup)

Connect only the **A wire (green)** of each encoder = exactly 4 channels · the white wire (B) isn't connected — tape the wire ends so they can't touch anything
The firmware (`ENC_B_WIRED = false`) counts every edge of A = 720 per revolution and takes the direction from that wheel's own relay command
(commanded forward = count up, commanded reverse = count down, stopped but still coasting = previous direction) — limitation: if a wheel is pushed by hand while stopped, the direction may be wrong

| Opto board | Connects to | | Opto board | Connects to |
|---|---|---|---|---|
| IN1 | E1 (FL) green wire | | OUT1 | Mega A8 |
| IN2 | E2 (FR) green wire | | OUT2 | Mega A10 |
| IN3 | E3 (RL) green wire | | OUT3 | Mega A12 |
| IN4 | E4 (RR) green wire | | OUT4 | Mega A14 |
| G | Encoder black wire (24V negative) | | VCC / GND | Mega 5V / GND |

> Real base (wheel-check 28 Oct): the FL and RR wires are swapped — FL = E4 (A14), FR = E2, RL = E3, RR = E1 (A8)
> → `encoder_map: [3, 1, 2, 0]` is already set in `base.yaml`, no need to move wires

- **The board's input voltage must match the encoder supply** (see the marking on the board): 24V version = power the encoders at 24V ·
  12V version = power the encoders at 12V via an XL4016 · 5V/3.3V versions won't work (the board's LEDs burn out)
- Some opto boards invert the signal (high in, low out) — that's fine, rising and falling edges are counted the same
- To get the real direction from the encoders (e.g. when a wheel is pushed): add another opto board for the white wires -> A9 A11 A13 A15, then set
  `ENC_B_WIRED = true`, reflash, and set `counts_per_rev: 1440` in base.yaml

## Wiring — A+B wires (needs an 8-channel opto)

| Encoder | Wheel (intended) | A (green) | B (white) | Red | Black |
|---|---|---|---|---|---|
| E1 | FL front left | A8 | A9 | +24V | GND |
| E2 | FR front right | A10 | A11 | +24V | GND |
| E3 | RL rear left | A12 | A13 | +24V | GND |
| E4 | RR rear right | A14 | A15 | +24V | GND |

- **Encoder power:** feed 24V straight from the bus (through a fuse) to all 4 — never use the Mega's 5V (the encoders need 8V or more)
  **The encoder GND (black wire), 24V bus (−), and Mega must share a common ground**
- **Signal wires (green/white) must not go through a step-down (e.g. XL4016)** — a step-down outputs a steady voltage, and its internal capacitors swallow the pulses so nothing is counted
  Drop the signal voltage with a resistor divider (or an opto board) instead

### Signal: 10kΩ + 2.2kΩ divider per wire (8 sets)

```
green wire (A) ──[10kΩ]──┬──> Mega pin (E1 = A8)
                         └─[2.2kΩ]──> GND
white wire (B) ──[10kΩ]──┬──> Mega pin (E1 = A9)
                         └─[2.2kΩ]──> GND
```

24V × 2.2k / 12.2k ≈ 4.3V — within the Mega's 5V and high enough to read as HIGH (needs ≥ 3V)

- Voltage-output encoders (signal toggles 0 ↔ 24V) → use this divider
- **NPN open collector** encoders (only pull to GND, never output voltage) → the divider makes the Mega see LOW all the time,
  so nothing counts (no damage) → remove the divider and wire straight into the Mega (the Mega has built-in 5V pull-ups)
- Not sure which type: fit the divider first — it's safe for both
- Wrong wheel or counting backwards: **no need to move wires** — `arm wheel-check` finds the `encoder_map` / `encoder_signs` values for you
- Route signal wires away from motor/relay wires if possible (noise causes miscounts)

### Checking the output type with a meter (if you want to know before wiring)

Power the encoder at 24V **without connecting the green/white wires to the Mega**, measure green ↔ GND while slowly turning the shaft
- ~0V throughout = NPN open collector → wire straight into the Mega, no divider needed
- Toggles 0 ↔ 24V = voltage output → needs the 10k/2.2k divider above

(Alternative to the divider: a 4-channel opto board, 24V-input version — 8 wires need 2 boards, outputs to A8–A15 + the Mega's GND)

### How counting works

The disc inside the encoder has 360 slots; each time light passes through a slot, wires A and B toggle high/low (A and B are offset by half a step)
The Mega counts every rising/falling edge of both A and B = 360 × 4 = 1440 counts per revolution · direction comes from whether A or B changes first
rpm = Δcount / 1440 / Δt(seconds) × 60 · distance = revolutions × π × 0.15 m

## Flashing the firmware

The Mega is currently plugged into the Pi — move its USB to the PC and upload with the Arduino IDE (board: Arduino Mega 2560)
**Switch off motor power before uploading** (relays may twitch on reset), then plug it back into the Pi

Open the Serial Monitor at 115200 right away: the first line is `READY humanoi_base_mega enc=x4`, followed by `ENC ...` every 50 ms
Turn a wheel by hand and that wheel's encoder count must change · the last 4 numbers (missed counts) should be 0

## First-time procedure

1. **Lift the base so the wheels are off the floor** (set it on a box)
2. Window 1: `arm base noguard` — leave it running (with the wheels lifted the lidar isn't needed · plain `arm base` = lidar guard on,
   and without the lidar the wheels won't turn — see docs/BASE_SAFETY.md)
3. Switch on the remote, **SWA down**, release the sticks (the Mega is in ROS mode)
4. Window 2: `arm wheel-check`
   - Spins one wheel at a time FL → FR → RL → RR, 2 s each, and asks whether the wheel turned in the forward direction (check by eye, answer y/n)
   - Produces `encoder_map` / `encoder_signs` → answer y to save to `base.yaml` → **restart `arm base`**
   - Any wheel turning the wrong way → fix `INVERT` in the firmware (the encoder values found can still be used)
5. `arm wheel-tune` — all 4 wheels keep turning forward, printed every second, e.g.
   ```
   [  5s] FL   60.1 ( -0.4% ✓)  FR   64.0 ( +6.0% down)  RL   57.0 ( -5.6% up)  RR   60.5 ( +0.2% ✓)  | mean 60.4 rpm max diff 11.6%
   ```
   Adjust the HW-687 knob of any wheel showing `down` / `up` a little at a time, waiting 2–3 s, until every wheel shows ✓ (within ±1.5%), then Ctrl+C
   - For a specific target speed: `arm wheel-tune 60` (compares against 60 rpm instead of the mean)
6. `arm wheel-tune back` — check in reverse too (some motors run at different speeds forward and reverse)
7. Put it on the floor and do another short check (with weight on the wheels the speed changes): drive straight 2–3 m and watch `/wheel_states`
   or `ros2 run humanoi_base wheel_tune tune --seconds 4` in an open area

### Base too heavy to lift all 4 wheels — one side at a time

Tilt the base onto one side so the other side's 2 wheels are off the floor. Only the named wheels spin; the wheels on the floor
stay stopped (both relays off = motor braked). The lidar tilts too, so use `arm base noguard`.

1. Right side down, left side up: `arm wheel-check left` (optional) → `arm wheel-tune left` → tune FL / RL until ✓, Ctrl+C
   - The summary ends with the command for the other side, carrying this side's speed, e.g. `arm wheel-tune right 59.0`
2. Tilt the other way: run that command → tune FR / RR to the same rpm → all 4 wheels match
- Also: `back` / `both` with a side (`arm wheel-tune both left`, then `both right <rpm>`), `front` / `rear`, or single wheels
  (`arm wheel-tune FL 60` — one wheel needs a target rpm to compare with)
- `arm wheel-check left` keeps the other side's `encoder_map` values from relay_bridge, so each side saves on its own. If encoder
  wires were swapped between sides, the first side's result clashes with the saved values: it's kept and saved once the other side is checked

## Values to know before using odometry (`/wheel_odom`)

- `counts_per_rev` = counts per **wheel revolution** — 1440 if the encoder turns once per wheel turn (direct on the shaft)
  If there's a gear/belt reduction between encoder and wheel, measure it: mark the wheel, `ros2 topic echo /encoder_raw`,
  turn the wheel by hand exactly 1 revolution → the change in count = counts_per_rev
- `track` / `wheelbase` / `wheel_radius` in `base.yaml` = 0.385 / 0.385 / 0.0725 m (measured 28 Oct: 42.5 wide outside the wheels, 53 long, wheels 4 thick, Ø14.5 cm)
- Mecanum wheels slip when strafing/rotating, so wheel-only odometry can drift — later it will be fused with lidar (rf2o) / IMU
  `publish_odom_tf` is off so it doesn't clash with the rf2o TF

## Troubleshooting

| Symptom | Check |
|---|---|
| `wheel-check` says no encoder is counting | Is the wheel turning — not turning = relay/motor power/knob · turning = encoder has no 12V supply / no common GND / loose wire |
| Another encoder counts too | A/B wires crossed between wheels, or noise from the motor wires |
| `missed counts` appears at high speed | Slow signal (opto board) or noise → set `ENC_EDGES = 2` in the firmware (then counts_per_rev = 720) |
| `Mega in RC / DISARMED / NO_SIGNAL mode` | Remote must be on, SWA down, sticks untouched |
| Wheel rpm is negative when driving forward | `encoder_signs` not set yet → `arm wheel-check` |
