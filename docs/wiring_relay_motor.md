# Wiring — M3 test (Arduino MEGA + relay ×2 + PWM governor + 1 DC motor)

## Block diagram

```
                 USB
  ROS 2 PC  <========>  Arduino MEGA 2560
  (relay_bridge)         │ pin 2 ──► IN1  relay module FWD channel
                         │ pin 3 ──► IN2  relay module REV channel
                         │ 5V,GND ─► VCC,GND relay module
                         └ pin 13 = onboard LED (status)

  motor supply (5–35 V)  ──►  PWM governor module  ──►  [OUT+ , OUT−]
                              (knob = speed setting)         │
                                                             ▼
                        ┌─────────── relay FWD (SPDT) ───────────┐
              OUT+ ──────┤ NO                                     │
              OUT− ──────┤ NC          COM ──► motor terminal A   │
                        └────────────────────────────────────────┘
                        ┌─────────── relay REV (SPDT) ───────────┐
              OUT+ ──────┤ NO                                     │
              OUT− ──────┤ NC          COM ──► motor terminal B   │
                        └────────────────────────────────────────┘
```

> ⚠️ Ground: connect the motor supply GND to the Arduino GND (common ground)
> but **don't** feed the motor 5V into the Arduino — the Arduino is powered over USB from the PC

## Relay truth table

| Relay FWD | Relay REV | Motor A | Motor B | Result |
|:---:|:---:|:---:|:---:|---|
| OFF | OFF | OUT− | OUT− | **Stop** (both terminals equal, no current) |
| ON  | OFF | OUT+ | OUT− | **Forward** |
| OFF | ON  | OUT− | OUT+ | **Reverse** |
| ON  | ON  | OUT+ | OUT+ | Stop (both terminals equal) — the firmware never commands this state |

The firmware only switches on one relay at a time, and always goes through STOP when reversing

## Firmware constants (`relay_motor_mega.ino`)

| Constant | Default | Notes |
|---|---|---|
| `RELAY_FWD` / `RELAY_REV` | 2 / 3 | Arduino pins wired to IN1 / IN2 |
| `RELAY_ACTIVE_LOW` | `true` | Most relay modules are active LOW · set `false` when testing with bare LEDs |
| `CMD_TIMEOUT` | 500 ms | No command for longer than this → stops by itself |
| `REVERSE_DELAY` | 500 ms | Pause before reversing |

## Step-by-step testing

1. **Relays not connected yet** — upload the sketch (set `RELAY_ACTIVE_LOW=false` temporarily)
   Open the Serial Monitor at 115200; you must see `READY relay_motor_mega`
   Type `F` / `B` / `S`, check the `STATE:*` replies and the pin 13 LED (blinking=STOP, solid=running)
2. **Relays connected, motor not connected yet** — listen for the relays clicking on each command
   Set `RELAY_ACTIVE_LOW` back to the value that matches the module
3. **PWM governor + motor connected** — turn the PWM knob to minimum first
   Send `F` and slowly turn up the knob · test `B` · test unplugging the USB cable while running (must stop within 0.5 s)
4. **Through ROS** — see "Test run" below

## Test run through ROS 2 (in WSL Ubuntu-24.04)

A MEGA plugged into Windows shows up as COMx — forward it into WSL first (PowerShell as admin):

```powershell
winget install usbipd            # once
usbipd list                      # find the MEGA's bus (Arduino Mega 2560)
usbipd bind    --busid <BUSID>
usbipd attach  --wsl --busid <BUSID>
```

WSL will see `/dev/ttyACM0` (check with `ls /dev/ttyACM*`, and the first time run `sudo usermod -aG dialout $USER`, then log in again)

```bash
cd /mnt/c/Users/User/Desktop/Humanoi/ros2_ws && source install/setup.bash

# window 1
ros2 run humanoi_base relay_bridge --ros-args -p port:=/dev/ttyACM0

# window 2
ros2 run humanoi_teleop keyboard_teleop
```

Key `w` = forward, `s` = reverse, `space` = stop (relay_bridge only uses `linear.x`)

Debug: `ros2 topic echo /motor_command` (F/B/S sent) · `ros2 topic echo /motor_state` (lines from the MEGA)

## Cautions specific to this PWM governor module

- The speed knob is **analog** and not controlled by the Arduino — set it by hand
- There's a large capacitor at the input: when a relay switches, a surge may reach the motor → start at low speed
- This type of module does PWM on the **negative** side (low-side); switching the output polarity with relays works,
  but the 500 ms dead-time is critical — don't reduce it
- If the motor doesn't turn but the relays click: check that the PWM knob isn't at zero and that OUT+/OUT− aren't swapped with IN
