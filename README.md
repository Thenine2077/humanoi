# Humanoi

### A two-armed robot on a mecanum base that sees, grasps, and plays with people · ROS 2 Jazzy on a Raspberry Pi 5

<p align="center">
  <img src="docs/images/arm_hand.jpg" width="31%" alt="AR4 arm with an AmazingHand">
  <img src="docs/images/dual_arms_tray.jpg" width="31%" alt="Two arms on the mast, a tray, and the Astra Pro camera">
  <img src="docs/images/hand_closeup.jpg" width="31%" alt="Five-finger AmazingHand on the left arm">
</p>

Humanoi is a demo robot for exhibitions and customers. It shows how a robot with **two arms, five-finger hands, eyes,
and mobility** can work together as a single system: two small industrial arms mounted on a central mast,
five-finger robot hands at the arm ends, a depth camera under the chin as eyes, and a lidar for awareness of its
surroundings — all on an omnidirectional mecanum base and controlled by ROS 2 on a single-board computer.

The project is built from off-the-shelf parts and open-source software (AR4 arm, AmazingHand, ROS 2, MoveIt),
plus our own code for everything that makes it actually work — from the arm controller firmware to the apps the robot plays with people.

---

## What the robot can do

### ✊✋✌️ Rock-paper-scissors with people
The robot raises its arm to count "rock, paper, scissors", the hand throws a random gesture, and the camera reads the player's hand with MediaPipe
to judge the result — a thumbs-up when it wins, a finger wag when it loses · A HUD in Foxglove counts down 3-2-1 in sync with the arm
so onlookers can follow what the robot is doing · Details: [`docs/RPS_GAME.md`](docs/RPS_GAME.md)

### 👋 Programmed gestures (greeting, waving, etc.)
Teach poses by dragging the arm model in MoveIt, then chain them into a program that drives **both arms + hands** together,
e.g. `move_readyP2/-/rock wait=0.5 helloL1/-/- ...` · Play from a command or by flipping a switch on the FlySky remote

### 📦 Picking a tray the camera sees
<img src="docs/calibration/tray_detector_view.jpg" width="360" align="right" alt="View from the tray detector">

The camera finds the ArUco marker on the tray floor → computes how far the tray has moved since teaching → the arm shifts the hand to match,
moves down in a straight line, the fingers grip the tray handle, and it lifts.

- **No full camera-arm calibration**: touch the tray with a fingertip 5 times + teach one real grasp pose, and it can pick
- Computes IK itself from the arm model, without MoveIt · Refuses on its own if the tray is too far/skewed, or the arm is in a pose at risk of collision
- Measured accuracy: predicting the grasp pose for a tray moved 3 cm is off by **5.5 mm** · First successful real pick on 26 Oct 2026

<br clear="right">

### 🚗 Mecanum base
Drive from the remote or from ROS (`/cmd_vel`) · Map a real room with the lidar (SLAM) · Autonomous navigation with Nav2
in Gazebo sim

### 👁️ Object detection
YOLO runs on a Hailo-10H AI card at ~29 fps, then the depth image gives the 3D position of each detected object

### 🪞 Digital twin
<img src="docs/images/rviz_dual_arms.jpg" width="360" align="right" alt="Dual-arm model in RViz">

A single robot model (mast, head, camera, two arms, hands) is shared by the real robot, MoveIt (motion planning and collision checking),
and Gazebo — teach poses and try programs on a PC with simulated arms before sending them to the real robot.

<br clear="right">

---

## Hardware

| Part | Device | Role |
|---|---|---|
| Brain | Raspberry Pi 5 (8 GB) + Hailo-10H AI HAT | Whole ROS 2 stack in Docker · YOLO on the AI card |
| Arms ×2 | AR4 (Annin Robotics clone) 6-axis, Teensy 4.1 + closed-loop stepper drivers, Arduino Nano | Left/right arms on the same mast, 11 cm apart |
| Hands | AmazingHand (open source by Pollen Robotics) — SCS0009 bus servos ×8 per hand | Five-finger hand, 4 fingers × 2 joints, makes gestures (rock, paper, scissors, like, grip) |
| Eyes | Orbbec Astra Pro (RGB + depth) under the chin | Finds trays, reads the player's hand, detects objects |
| Base | Mecanum wheels ×4, ZKE2032 24 V motors, Arduino Mega 2560 + relays + HW-687 PWM | Omnidirectional motion |
| Awareness | LDRobot STL-19P lidar | Mapping, avoid/stop when a person is in the way |
| Control | FlySky FS-ST8 remote | Drive the base + switches to make the arms play/stop a program |

---

## System architecture

```mermaid
flowchart LR
  subgraph PC["PC (Windows + WSL)"]
    dev["Development<br/>Gazebo sim · RViz · MoveIt"]
  end
  subgraph Pi["Raspberry Pi 5 — Docker: ROS 2 Jazzy"]
    apps["Apps<br/>rock-paper-scissors · tray pick · gesture programs"]
    arm["Arm system<br/>dual-arm ros2_control · program player"]
    hand["Hand controller"]
    vision["Vision<br/>tray finder · hand reading · YOLO"]
    base["Base + navigation<br/>relay_bridge · SLAM · Nav2"]
    fox["Foxglove bridge"]
  end
  teensy["Teensy 4.1 ×2<br/>AR4 arms"]
  servo["Servo bus board<br/>AmazingHand"]
  cam["Astra Pro"]
  hailo["Hailo-10H"]
  mega["Arduino Mega<br/>wheels + remote"]
  lidar["Lidar"]
  viewer["Audience / operator screen"]

  dev -- "code sync" --> Pi
  apps --> arm & hand
  vision --> apps
  arm <--> teensy
  hand <--> servo
  cam --> vision
  hailo <--> vision
  base <--> mega
  lidar --> base
  fox --> viewer
```

**Three layers**

1. **Hardware boards** — each arm's Teensy counts steps and calibrates against limit switches; a servo bus board drives each hand;
   the Mega drives the wheels and reads the remote · The arm firmware is our own modified version (joint-by-joint calibration, arm name and zero trim stored on the board)
2. **ROS 2 on the Pi** — everything runs in one container: ros2_control drives both arms from a combined model, plus the gesture program player,
   hand controller, vision nodes, base and navigation · Foxglove shows images/status in a web browser
3. **Apps** — games/tasks the robot performs, using the lower layers through standard ROS topics and actions

---

## Technical highlights

**Making the arms "know their real position" without encoders** — joint positions come from counting steps after hitting the limit switches,
so the counted values were off from the true angle by several degrees per joint. We measured each joint with a spirit level and had the firmware store the trim in
the board's EEPROM, so the numbers in programs are true angles. Joint limits at every layer shift automatically from a single file,
and the system refuses to start if the board and the file disagree.

**Two arms so identical the computer can't tell them apart** — both Teensys report the same USB serial number,
so each board stores its own arm name (`left` / `right`) and the system asks for it on every start — USB cables can be swapped without reconfiguring.

**A "shortcut" camera-arm calibration** — the arm can't reach across the whole camera view, so full hand-eye calibration isn't accurate.
We use only what the data can actually tell us: touching the tray with the wrist at a fixed angle while moving the tray → gives the camera's "orientation" relative to the arm (Kabsch),
then at pick time the taught grasp pose is shifted by however far the tray moved — no need to know the camera position, and accuracy can be measured from extra taught grasp poses.

**Motion smooth enough for an arm carrying a load** — reaching far and then accelerating hard used to make the J1 belt slip,
so every move is planned as accelerate-cruise-brake (trapezoid), all joints start and finish together, and the grasp phase runs in a slow straight line.

**Hands built for real use** — the hand servos cut their own torque when pushing for too long, so the hand controller detects stuck fingers, backs off,
and re-enables torque by itself · The left/right hand kits have separate calibration values and taught gestures.

**Develop on a PC, run on the Pi** — the same model and controllers work with the real arms, simulated arms, and Gazebo.
Every arm feature is tested end to end with the simulated arms before going onto the real robot.

---

## Status and next steps

| | Work |
|---|---|
| ✅ Working | Base driven by remote/ROS · SLAM · Both arms on ROS + MoveIt · Dual-arm + hand gesture programs · Rock-paper-scissors game + HUD · Camera-guided tray pick (left arm) · YOLO on Hailo · Joint zero trim on both arms |
| 🔧 In progress | Right hand on the right arm (hand controller supports two hands) · Carrying the tray to point B |
| ⏭️ Next | Wheel encoders + following a preset route · Lidar stops the robot when a person is in the way, then avoids · Tasks using both hands together |

---

## Code layout

The project is split into two repos placed side by side.

**[humanoi](https://github.com/Thenine2077/humanoi)** (this repo) — robot body, Pi, apps
```
├── ros2_ws/src/
│   ├── humanoi_description/  full robot model, Gazebo worlds, sim/camera/lidar launch
│   ├── humanoi_base/         /cmd_vel → Mega bridge, remote switches → arms
│   ├── humanoi_nav/          SLAM (slam_toolbox, rf2o) + Nav2
│   ├── humanoi_vision/       YOLO (Hailo), tray finder (ArUco), tray teach/pick, arm IK, camera calibration
│   ├── humanoi_games/        rock-paper-scissors game + HUD, player hand reading, AmazingHand controller + hand gesture teaching tool
│   ├── humanoi_teleop/       keyboard driving + test nodes
│   └── ldlidar_ros2/, rf2o_laser_odometry/   third-party (see THIRD_PARTY.md)
├── firmware/humanoi_base_mega/   base Arduino Mega (ROS + FlySky remote + arm switches)
├── docker/, docker-compose.yml   ROS 2 Jazzy image for the Pi
├── scripts/                      `arm` shortcut CLI, code sync to the Pi, setup
└── docs/                         manuals, plans, wiring, power budget
```

**[humanoi-ar4-arm](https://github.com/Thenine2077/humanoi-ar4-arm)** — AR4 arms
```
├── ar4_ws/src/
│   ├── ar_dual/       two arms on the mast: combined model + hands, ros2_control for two boards, MoveIt, zero trim, board tools
│   ├── ar_program/    gesture program player + pose teaching (poses/programs in programs.yaml)
│   ├── ar_gz_bringup/, ar_mirror/   Gazebo sim / real arm paired with sim
│   └── ar_description/, ar_hardware_interface/, ar_moveit_config/   from the vendor (unmodified)
└── firmware/AR4_ROS2_seq/   our Teensy firmware (v3)
```

---

## Getting started

```bash
# On the Raspberry Pi
cd ~/Humanoi && docker compose up -d     # start the ROS 2 container
arm help                                 # shortcuts for arms, hands, camera, games
arm start                                # window 1: start both arms (leave it running)
arm player                               # window 2: program player + hand controller
arm run hello_pose                       # play a gesture program
arm rps                                  # rock-paper-scissors game (close arm player first · start a round with arm rps play)
```

Send code from the PC to the Pi: `bash scripts/sync_to_pi.sh` (clone the arm repo alongside, in a folder named `ar4`) ·
Sim on the PC (WSL Ubuntu-24.04): double-click `run_humanoi_gz.bat` or see [`docs/RUN.md`](docs/RUN.md)

## Documentation

| File | Contents |
|---|---|
| [`docs/AR4_ARM_MANUAL.pdf`](docs/AR4_ARM_MANUAL.pdf) · [`AR4_ARM_COMMANDS.md`](docs/AR4_ARM_COMMANDS.md) | Arm manual: `arm` commands, MoveIt, remote, calibrate, troubleshooting |
| [`docs/ARM_TRAY_PICK.md`](docs/ARM_TRAY_PICK.md) | Joint zero trim, tray teaching and picking, measured results |
| [`docs/RPS_GAME.md`](docs/RPS_GAME.md) | Rock-paper-scissors game |
| [`docs/SHOW.md`](docs/SHOW.md) · [`docs/MISSION.md`](docs/MISSION.md) | Tray A → B show, one round at a time (`arm show`, `arm up`) · On-site setup · Event network |
| [`docs/AMAZINGHAND.md`](docs/AMAZINGHAND.md) | AmazingHand |
| [`docs/PI_DOCKER.md`](docs/PI_DOCKER.md) | ROS 2 on the Raspberry Pi (Docker) |
| [`docs/plan.md`](docs/plan.md) · [`docs/roadmap.html`](docs/roadmap.html) | Plan / roadmap |
| [`docs/power_budget.xlsx`](docs/power_budget.xlsx) · [`docs/wiring_relay_motor_4wd.md`](docs/wiring_relay_motor_4wd.md) | Power budget / base wiring |
| [`docs/SYSTEM_WIRING.pdf`](docs/SYSTEM_WIRING.pdf) · [`.png`](docs/SYSTEM_WIRING.png) | Full system wiring diagram: Pi 5 + USB hub, arms, hands, camera, lidar, Mega, remote, relays, motors, encoders, 5 V (hands) / 24 V (base) power |
