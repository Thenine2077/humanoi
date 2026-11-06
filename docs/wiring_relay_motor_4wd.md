# Wiring — 4 mecanum motors (Arduino MEGA + 8 relays + PWM governor)

Builds on `wiring_relay_motor.md` (1 motor) — the same idea repeated 4 times

## Block diagram

```
                      USB
  ROS 2 PC  <=========>  Arduino MEGA 2560
  (relay_bridge             │
   protocol=mecanum4)       │  pin 22,24,26,28 -> IN forward (FL,FR,RL,RR)
                            │  pin 23,25,27,29 -> IN reverse (FL,FR,RL,RR)
                            │  5V,GND -> relay module power
                            └  pin 13 = status LED

  24V supply ──► PWM governor (knob) ──► OUT+ / OUT− bus
                                           │
              OUT+/OUT− bus splits into 2 relays per wheel (8 in total)
              each pair:  NO->OUT+  NC->OUT−  COMx2->that wheel's motor terminals A,B
```

> One governor can feed all 4 motors in parallel (same speed on every wheel, enough for the 8 directions)
> Real per-wheel speed control has to wait for the MDDS10 (roadmap Stage 1)

## Pin ↔ wheel table

| Wheel | index | Relay FWD (pin) | Relay REV (pin) |
|---|:---:|:---:|:---:|
| Front left FL | 0 | 22 | 23 |
| Front right FR | 1 | 24 | 25 |
| Rear left RL | 2 | 26 | 27 |
| Rear right RR | 3 | 28 | 29 |

Adjustable in `PIN_FWD[]` / `PIN_REV[]` at the top of `relay_motor_mega_4wd.ino`

## Serial protocol

| PC → MEGA | Meaning |
|---|---|
| `W f f f f` | Set the 4 wheel directions, `f` = `F`\|`B`\|`S` in order FL FR RL RR (spaces optional) |
| `S` | Stop all wheels |
| `P` | ping → `OK` |

| MEGA → PC | Meaning |
|---|---|
| `READY relay_motor_mega_4wd` | Boot complete |
| `STATE:FBSF` | Current directions FL FR RL RR (sent when any wheel changes) |
| `WARN:timeout -> STOP` | Watchdog cut |

## Mecanum mixing (done in relay_bridge)

From the body twist `(vx, vy, wz)` → target angular velocity per wheel, then take the **sign**:

```
k = (track + wheelbase) / 2
FL = vx - vy - k*wz
FR = vx + vy + k*wz
RL = vx + vy - k*wz
RR = vx - vy + k*wz
```

| Command | FL | FR | RL | RR |
|---|:---:|:---:|:---:|:---:|
| Forward `w` | F | F | F | F |
| Reverse `s` | B | B | B | B |
| Strafe left `a` | B | F | F | B |
| Strafe right `d` | F | B | B | F |
| Rotate left `q` | B | F | B | F |
| Rotate right `e` | F | B | F | B |
| Diagonal front-left | S | F | F | S |
| Diagonal front-right | F | S | S | F |

Live mixing values: `ros2 topic echo /wheel_target` (Float64MultiArray = [FL, FR, RL, RR] rad/s)

## Step-by-step testing

### Step A — firmware alone (relays not connected, set `RELAY_ACTIVE_LOW=false`)

Upload → Serial Monitor at 115200:
- See `READY relay_motor_mega_4wd`
- Type `W F S S S` → `STATE:FSSS` (FL forward only) — test one wheel at a time
- Type `W F F F F` → `STATE:FFFF` + pin 13 LED solid
- Type `S` → `STATE:SSSS` + LED blinking
- Stop typing for 1 s after `W F F F F` → `WARN:timeout -> STOP`

### Step B — ROS-side mixing (no board needed yet)

```bash
ros2 run humanoi_base relay_bridge --ros-args -p port:=/dev/null -p protocol:=mecanum4
ros2 run humanoi_teleop keyboard_teleop
ros2 topic echo /motor_command      # shows "W F B F B" etc. per key
ros2 topic echo /wheel_target       # shows 4 numbers
```
Compare against the table above to check every entry

### Step C — connect the 8 relays (motors not connected yet)

Set `RELAY_ACTIVE_LOW` to match the module, upload again → press keys and listen for the 8 relays clicking per the table

### Step D — connect the governor + 4 motors

Knob at minimum first · wheels lifted off the floor for the first test · press `w` → all 4 wheels turn forward · `a` → mecanum strafe pattern

### Step E — M4 : Gazebo + 4 motors

```bash
ros2 launch humanoi_base sim_and_motor.launch.py
ros2 run humanoi_teleop keyboard_teleop
```
Press keys → the robot in Gazebo and the real wheels move in the same direction
