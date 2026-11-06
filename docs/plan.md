# Humanoi — ROS / simulation work plan

> For the full project see [`roadmap.html`](roadmap.html) — this document covers the software track done in parallel
> while waiting for the Stage 0–1 hardware (MDDS10, FlySky, battery, etc.) to arrive

## Goal of this phase

Prove the control pipeline works correctly **before** the hardware arrives, and find out what's still missing:

```
keyboard ──> keyboard_teleop ──/cmd_vel(Twist)──> [ destination ]
                                                       ├─ Gazebo (MecanumDrive)   ← first
                                                       └─ serial bridge ──> ESP32  ← next
```

`/cmd_vel` is the common interface — the destination can be swapped without touching teleop
Later, just replacing "keyboard" with "iBUS from the FlySky" gives the same path as the real robot

## Milestones

| # | Deliverable | Pass criteria | Status |
|---|---|---|---|
| M1 | Mecanum robot in Gazebo moves by keyboard | Pressing w/a/s/d/q/e drives forward/strafes/rotates in the right direction for every key · key released for 0.5 s = stop | ✅ Passed (2026-09-07) |
| M2 | Check odometry against commands | Drive a 2×2 m square back to the start, /odom error < 5% | ✅ Passed (2026-09-07, VelocityControl body-frame, odom from true pose) |
| M3 | Serial bridge ↔ Arduino MEGA (relay H-bridge, 1 motor) | Press w/s → motor forward/reverse · key released for 0.5 s = stop · USB cable unplugged = watchdog stops · direction reversal has 0.5 s dead-time | ✅ Passed (2026-09-07) |
| M3b | 4 mecanum motors (8 relays, 8 directions) | Press w/s/a/d/q/e → 4 wheels turn per the mixing table · `/wheel_target` matches the formula · watchdog stops all 4 | ✅ Passed (2026-09-07, all 8 relays respond in every direction) |
| M4 | Gazebo + Arduino together from one keyboard | Press w → the robot in Gazebo and the real motors both drive forward, in agreement | ✅ Passed (2026-09-07) |
| M5 | Simulated LiDAR on the robot | Open `world:=room rviz:=true`, `/scan` draws the room outline + boxes and rotates with the robot | ✅ Passed (2026-09-07) |
| M6 | SLAM mapping | `slam_toolbox` + keyboard driving around the room → occupancy map → `map_saver_cli` | ✅ Passed (2026-09-07, `maps/room.pgm`) |
| M7 | Nav2 to a goal | Load map + AMCL → set goal → robot plans a global path + drives there | ✅ Passed (2026-09-07 via CLI action; RViz goal tool = nav2_rviz_plugins/GoalTool + Navigation 2 panel) |
| M8 | Obstacle avoidance | Place a new box in the path that isn't in the map → local costmap from /scan → robot goes around | 🔶 Ready to test |
| **M9** | Nav2 holonomic | Switch the controller to MPPI with `vy` enabled → robot strafes into the goal / through narrow gaps without turning first | ⬜ |
| **M10** | `humanoi_mission` orchestrator | Node calling Nav2 actions — looping waypoint patrol · skip a waypoint if stuck more than N s · return to start when done | ⬜ |
| **M11** | Real robot odometry | `rf2o` laser odometry → `/odom` + TF `odom→base_footprint` on the real base (no encoders needed yet) | ⬜ |
| **M12** | Real motor driver | Replace relays → ESP32 + Cytron MDDS10 ×2 · `/cmd_vel` → 4 wheel PWM (speed control) · mixing moves into firmware | ⬜ |
| **M13** | Nav2 on the real base | Real LiDAR (LD19/RPLIDAR) + ESP32 + laser odom → full SLAM + Nav2 → real robot drives to a goal in a real room, avoiding obstacles | ⬜ |
| **M14** | Better odometry | Dead-wheel pods ×2–3 + IMU → `robot_localization` EKF fusion → reliable odom when driving fast/strafing (roadmap Stage 2) | ⬜ |
| **M15** | AR4 arm in sim | Add the AR4 URDF on `base_link` · MoveIt 2 · play pre-programmed poses · continuous TF wheels→arm tip · RViz shows base+arm | ⬜ |
| **M16** | Base + arm in one sim | Drive the base to a station → stop → arm plays a pick/place pose → drive on · **interlock**: arm must be stowed before the base moves, base must be still before the arm works | ⬜ |
| **M17** | Real AR4 arm | Teensy 4.1 + `ar4_ros_driver` + MoveIt driving the real arm (base parked) · gripper (Arduino Nano) | ⬜ |
| **M18** | Humanoi working as a whole | Raspberry Pi 5 as the brain · `humanoi_mission` ties Nav2 + MoveIt together · hardware interlock · RC override at all times · Foxglove commands over the web | ⬜ |

> M1–M10 = **software/sim** track (doable now) · M11–M14 ≈ roadmap **Stage 1–2** (waiting for base hardware) · M15–M18 ≈ roadmap **Stage 3** (Pi + AR4)

### M3 — details (in progress)

Chain: `keyboard_teleop → /cmd_vel → relay_bridge → USB serial → MEGA 2560 → relay ×2 → PWM governor (speed knob) → DC motor`

- Serial protocol: one command per line, 115200 · PC→MEGA `F`/`B`/`S`/`P` · MEGA→PC `READY`/`STATE:*`/`WARN:*`/`OK`
- `relay_bridge` maps `linear.x` to `F`/`B`/`S` (ignores `linear.y`, `angular.z` for now — single motor)
- Firmware safety: 500 ms watchdog · 500 ms dead-time on direction reversal · both relays off at boot
- Files: `firmware/relay_motor_mega/relay_motor_mega.ino` · `ros2_ws/src/humanoi_base/`
- Wiring + relay truth table: `docs/wiring_relay_motor.md`
- Firmware logic taken from `~/Downloads/ros2_relay_motor.zip` (proven), adapted to the `/cmd_vel` interface

### M3b — 4 mecanum motors

- `relay_bridge` param `protocol=mecanum4` : mecanum mixing `/cmd_vel` → signs for the 4 wheels → sends `W f f f f`
- firmware `firmware/relay_motor_mega_4wd/` : 8 relays (pins 22–29), state machine + dead-time + watchdog per wheel
- No Gazebo changes needed (VelocityControl takes the twist directly)
- Wiring + mixing table + test steps A–E: `docs/wiring_relay_motor_4wd.md`

### M8 — details (ready to test)

Every mechanism needed is **already in** `nav2.yaml` from the M7 setup (no code changes) :

- `global_costmap` and `local_costmap` have an `obstacle_layer` reading `/scan` (marking+clearing) and an `inflation_layer`
  (`inflation_radius: 0.45`) — new obstacles seen by the scan appear in both costmaps even though the static map doesn't know them
- `bt_navigator` doesn't set `default_nav_to_pose_bt_xml_filename` → uses the Nav2 default BT
  (`navigate_to_pose_w_replanning_and_recovery.xml`), which replans the global path every ~1 s +
  falls back to recovery (`spin`/`backup`/`wait`, configured in `behavior_server`) if the path fails
- `FollowPath` (RPP) already checks for collisions against the local costmap while driving (`use_collision_detection` defaults to true)

Added for testing:

- New world `ros2_ws/src/humanoi_description/worlds/room_obstacle.sdf` = `room.sdf` + a red box `box_new`
  at (2.3, 0.3) blocking the straight line from the spawn point toward +x — **not in `maps/room.pgm`** (the map was built from the original `room.sdf`)
  so it simulates the "new obstacle not in the map" scenario exactly as the pass criteria require
- Full test procedure: `docs/RUN.md` section 9
- **Extra — moving obstacle (a person walking across):** world `room_walker.sdf` has a `walker` model
  (a cylinder standing in for a person, link set to `kinematic` so it doesn't topple when stopped suddenly) driven via `/walker/cmd_vel`
  (new bridge in `config/gz_bridge.yaml`) — the `humanoi_teleop walker_patrol` node makes it cross back and forth
  in a loop automatically (no need to command it by hand each time) while the robot drives to a fixed goal, testing that the costmap marks/clears
  correctly in real time, repeatably over many rounds. Procedure: `docs/RUN.md` section 9b

Waiting for real test results from the user before marking ✅ Passed — if the global path doesn't go around (drives into the box) or the controller hangs,
check "Quick troubleshooting" in RUN.md first, then consider changing `nav2.yaml` (e.g. raise the replanning frequency
in a custom BT xml instead of the default)

## Chosen stack

- **ROS 2 Jazzy** + **Gazebo Harmonic** (gz-sim 8) on **WSL Ubuntu-24.04**
- Sim driving with `VelocityControl` (moves the body directly from `/cmd_vel`, kinematically) + `OdometryPublisher` (odom from the true pose)
  — not `MecanumDrive`, because cylindrical wheels have no 45° rollers so they can't strafe, and its odom is dead-reckoned from commands
- Real mecanum mixing (twist → 4 wheel rpm) will be written in the ESP32 firmware / bridge node when the real hardware is connected
- ROS ↔ ESP32 transport starts with a **custom serial bridge** (easy to debug), with micro-ROS considered at Stage 3 per the roadmap

## Packages

| Package | Role |
|---|---|
| `humanoi_description` | URDF/xacro of the mecanum base + Gazebo worlds + `sim.launch.py` + ros_gz bridge config |
| `humanoi_teleop` | `keyboard_teleop` node — reads the keyboard, publishes `/cmd_vel` |
| `humanoi_base` | `relay_bridge` node — `/cmd_vel` → `F`/`B`/`S` commands → serial to the Arduino + reads status back on `/motor_state` |

## Navigation phase (M5–M8) — in sim

- Simulated 2D LiDAR (`gpu_lidar` 360° 12 m) on `laser_link` → `/scan` (simulates the Stage 3 RPLIDAR/LD19)
- World `room.sdf` : a 10×8 m room + 3 boxes for mapping + avoidance
- SLAM: `slam_toolbox` (async) · Localization: AMCL · Nav stack: `nav2_bringup` + robot-specific params
- The controller starts as diff-drive (vx + wz) to match the preset, with holonomic (vy) enabled later
- Sim odom is perfect (ground-truth) — on the real robot, real navigation has to wait for the dead-wheel pods (Stage 2)
- Extra installs: `ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox`

## AR4 arm phase (M15–M18) — design notes

- **Mounting:** the AR4 mounts on `base_link` (top plate of the base) — add the AR4 `<xacro:include>` to the base URDF, a `fixed` joint from base_link → `ar4_base`
- **Control:** the AR4 uses a Teensy 4.1 + `ar4_ros_driver` (tested directly on Jazzy) · gripper = separate Arduino Nano · plan/play poses through **MoveIt 2**
- **TF:** must be continuous `odom → base_footprint → base_link → ar4_base → …arm joints… → gripper` to know where the arm tip is in the world
- **Power:** the AR4 needs a separate DC-DC, isolated from the base motor circuit (keeps relay/motor noise out of the stepper drivers)
- **Safety (interlock) — most important:**
  - Arm sticking out sideways while the base drives = tip-over risk → force the arm into the **stow** pose (folded, low center of gravity, inside the base outline) before `humanoi_mission` lets Nav2 drive
  - The base must have `/cmd_vel = 0` and actually be still (check `/odom`) before MoveIt starts executing
  - RC (or keyboard) override can stop at any time — both base and arm
- **New packages to add:** `humanoi_moveit` (MoveIt config for AR4+base) · `humanoi_mission` (orchestrator) · maybe `humanoi_arm_bringup`

## Known gaps (updated as we go)

- Real base dimensions (wheel Ø, track, wheelbase) — the xacro currently uses assumed values
- How to measure odometry on the real robot (the motors have no encoders) — the sim uses ground-truth for now
- Serial protocol (F/B/S/P + STATE/WARN) is defined for 1 relay motor — moving to 4 motors
  or ESP32+MDDS10 needs a new frame design (per wheel + speed + direction)
- micro-ROS vs serial bridge for the long-term real robot not decided yet
- Motor speed in the relay phase is set by hand with the PWM knob — can't be controlled from ROS until the MDDS10
