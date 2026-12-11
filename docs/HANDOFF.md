# Handoff notes

What someone (a person or an AI assistant) taking over Humanoi needs to know: where things live, how code and robot data
move, the hardware state, the safety rules learned the hard way, known gotchas, and the open work.

Last recorded work: **11 Dec 2026** (section 0 below — the Pi's USB fix found on the PC side, and the notebook period)
· the rest was written 11 Nov 2026. Hardware changes faster than these notes — confirm anything marked "as of" with the
owner before relying on it.

---

## 0. Where things stand (11 Dec 2026)

Two machines worked in parallel until 11 Dec: the PC side tracked down the Pi's USB drops, while the robot itself ran on
the Ubuntu notebook at the event. Both parts are below; the merged to-do list is at the end of this section.

**The Pi's USB drops are solved: it was the USB cables.** From 13 Nov the rebuilt Pi dropped the arm boards within 0–3 s
or never enumerated them, while the same boards and cables stayed connected to the PC. On 11 Dec a short, known-good data
cable fixed it: a bare ESP32 and then the left Teensy stayed connected to the Pi (`arm ports`: seq4 · left). The Pi 5's
ports tolerate a weak signal from a long or poor cable much less than the PC's do.

Ruled out on the way (all tested): the Pi's power (official adapter, 5.15 V, never throttled, no over-current), software on
the Pi (nothing opens the ports, no udev rule, ModemManager / brltty off, new devices authorized), the arm loading the USB
5 V (drops with the arm supply unplugged from the wall, and the PC powers the same board fine), leakage from the arm's
24 V adapter (same test), dead Pi ports (a wireless-mouse dongle works on all four).

**What this means**

- Use short, good cables (thick, shielded) for every board on the Pi. If the arms sit far from the Pi, put a self-powered
  USB hub near them, short cables from the hub to each board, and one good cable from the hub to the Pi.
- The Pi can drive the robot again — the notebook ([`NOTEBOOK_HOST.md`](NOTEBOOK_HOST.md)) is no longer required, only an
  alternative. Re-check each board on its new cable: right Teensy, Nano, Mega, lidar, Astra camera, both hand boards.
- The Pi got a new address from DHCP after a restart; find it with `hostname -I` on the Pi or the router's list.
- **Still open — J6 runs away when the USB link is lost with the arm powered** (seen on the PC and on the Pi, and the arm
  "moved by itself" when the first Pi died on 19 Oct). Most likely the Teensy is powered from USB only, so without USB
  its STEP/DIR lines float (not measured yet). Fix before shows: power the Teensy from the arm's 5 V (VIN) and cut its VUSB–VIN pad, or pull the J6 driver's
  enable off when the Teensy is unpowered. Reproduce it safely by switching the arm on with the USB already unplugged —
  never unplug USB from a powered arm.

**Ways to run the robot**

| Way | Covers | Guide |
|---|---|---|
| Raspberry Pi (as designed), short USB cables | everything, YOLO on the Hailo card | this file, [`PI_REBUILD.md`](PI_REBUILD.md) |
| Ubuntu 24.04 notebook, same Docker image + `arm` CLI | everything except YOLO (no Hailo) | [`NOTEBOOK_HOST.md`](NOTEBOOK_HOST.md) |
| Windows + WSL (`scripts/arm_pc.sh`) | arms with RViz/MoveIt/teach/calibrate; hands simulated; no base, lidar, camera | header of `arm_pc.sh` |
| Windows Python only (`tools/pc_demo/pc_demo.py`) | arms (wiggle, taught poses, programs, keyboard teach) + wheels; no hands, no lidar guard | header of `pc_demo.py` |

### The notebook period (17 Nov – 11 Dec) — the robot ran on the notebook

**Setup:** the Ubuntu 24.04 notebook (RTX 2050) drives everything and holds the robot data. Code lives in `~/src/Humanoi`
and `~/src/ar4` (these repos); the deployed copy `~/Humanoi` is what runs. Edit in `~/src`, copy to `~/Humanoi`
(`sync_to_pi.sh $USER@localhost`, or file by file), rebuild the package in the container. Taught data goes the other way:
`pull_site_data.sh $USER@localhost`, then commit. The `arm` alias is in both `~/.bashrc` and `~/.zshrc` (shell is zsh now).

**New since 16 Nov** (all deployed and committed 11 Dec)
- `arm help quick` — the everyday commands at the event. `arm start sim` — both arms simulated (MoveIt / preview, robot still).
- Left arm programs: `greeting` (more finger moves: ripple, count, beckon, rockon, two, three), `greeting_simple` (old),
  `bye_bye` (waves with poses bye1/bye2 from move_readyP2). `greet_wave` / show `greet_turn` need pose
  **`greet_stow_L`, never taught** → `arm teach left greet_stow_L`.
- Right arm without calibration: `arm raw right <program> [N] --joints 2346` (`right_dance` ~41 s, `right_h`), poses are
  board numbers (`raw_programs.yaml`) — **valid only if the arm was powered on at its rest pose**; `arm raw right teach`,
  `arm raw right list` (shows numbers), `arm raw right limit 3 -89 100` (the vendor range is too tight when uncalibrated).
- Right J1 (SERVO42C + 139:1 gearbox, board JG 139): driver fixed 1 Dec — menu **En = Hold** (nothing drives EN) and
  **MStep = 2** (firmware counts 400 pulses/turn); its own Cal must be done on the bare motor (fitting the gearbox once
  disturbed the magnet gap). **Speed:** 11.25°/s at the joint = ~1040 motor rpm, and calibrate runs J1 at that speed too
  → if the motor lags, the closed-loop driver keeps turning after the board stops (past the switch). Planned fix, not done:
  a lower right-arm-only J1 cap in `joint_speed.yaml` (calibrate's switch search is clamped by the board's speed cap).
  `arm speed-test right 1 [deg] [5,10,15] [accel=]` measures what the motor follows (stops in place on Ctrl+C).
  The skip list on the robot was cleared to `right: []` on 1 Dec — check J5 before calibrating all right joints.
- Hands: both on one board (`5B91030501`) at different bauds (left 250000, right 1000000). Right hand servo ID 8 doesn't
  answer. `arm hand <gesture> left` fails for a few seconds right after `arm player` starts — not a fault.
- Rock-paper-scissors: the player is the nearest hand (depth); hands beyond `max_distance:=1.5` m are ignored.
  YOLO runs on the notebook GPU (`scripts/setup_gpu_yolo.sh`, `gpu_yolo_server.py`); `yolo_node` now logs a bad frame and
  carries on instead of going silent. Start the game first, then `arm yolo` (the game owns the camera).
- Base: `arm wheel-speed [FL] [150]` (live rpm + m/s while driving with the remote), `arm wheel-tune left|right` (one side
  lifted). **Rotation stalls on the floor** (all 4 wheels 0 rpm while the relays are on; forward and lifted wheels fine) —
  suspect the mecanum roller pattern (square base) or torque; next test: strafe right and see which way it goes.
  The lidar guard blocked every direction on 20 Nov because of a thin object ~4 cm off the left-rear side.
  `base.yaml` wheel Ø is 145 mm (the owner uses 150).
- `arm loop` fixes: no false "stop received", Ctrl+C no longer hangs when the game isn't running.
  Open: the program player sits at ~60% CPU idle, and one loop round never started (cause unknown) — restart `arm player`.

**Done 12–16 Nov**

- Pi rebuilt on a new SD card (trixie, image, workspace, camera rules, Hailo 75 fps) — [`PI_REBUILD.md`](PI_REBUILD.md);
  `scripts/setup_pi_host.sh` also sets up an Ubuntu 24.04 host; the image and workspace build on x86-64.
- Arm firmware `AR4_ROS2_seq` v4 (answers `JVseq4`): J1 gearbox ratio in EEPROM (`JG`, `ar_ports.py --gear`) for the right
  arm's new 139:1 J1 motor; J6 may search 1.6× its range for its switch (`CAL_TRAVEL_MULT`, was 1.15 for every joint —
  the left J6 stopped short). **Left Teensy: flashed 16 Nov** (name, directions, trims kept; JG 10) and fully calibrated
  afterwards. **Right Teensy: v4 from 12 Nov** (JG 139) without the J6 change — flash
  `C:\ar4_fw\AR4_ROS2_seq\AR4_ROS2_seq_v4b.hex` (PC only) or rebuild from the repo if its J6 stops short too.
- `ar_calibrate.py` / `ar_ports.py`: the move to the after-calibrate pose and long jogs timed out although the joint had
  arrived — the firmware reports positions ×1.024 but drives the motor unscaled, so one MT leaves the reported angle
  2.4 % of the travel past the target. They now resend the target until it settles, as ROS does.
- Greet show: a face looking at the robot plays a random program; SWB opens rock-paper-scissors (raised open hand = a
  round); SWD stops — [`GREET_SHOW.md`](GREET_SHOW.md). Passed on simulated arms (15 checks), **not yet on the robot**.
- Commits are authored as the GitHub account's noreply address (`git config user.name` / `user.email` in both repos).

**Next, in order**

1. Short cables for every board on the Pi, then `arm check` — every USB line should pass.
2. Fix the J6 runaway (above) before running shows.
3. Sync the code to the Pi and rebuild its image once (`opencv-data` for the greeter is new), then calibrate left →
   `arm up greet left <programs>` and tune the greeter with people in front of the camera.
4. Right arm J1 (new SERVO42C, JG 139): **driver fixed 1 Dec** — it ignored the pulses because its menu had `En` = L
   (nothing drives EN — the firmware only sends STEP/DIR → must be **Hold**) and `MStep` = 32 (the firmware counts
   400 pulses/turn → must be **2**). Its own Cal had failed after the gearbox was fitted (magnet gap) — passes again.
   Still to do: mount it, `arm jog right 1 1` (1st move toward the switch, else `arm dir right 100000`),
   `arm calibrate-skip right 5`, calibrate J1, then `arm speed-test right 1` (11.25°/s = ~1040 motor rpm at 139:1).
   Before calibrating it: give the right arm a lower J1 speed cap (see the notebook period above).
5. Base: rotation stalls on the floor — strafe test (roller pattern?); teach `greet_stow_L`; right hand servo ID 8;
   program player ~60% CPU when idle.
6. After every teaching session pull the robot data back and commit it (it lives on whichever machine drives the arms).

---

## 1. Repos and machines

| | Where | Notes |
|---|---|---|
| **humanoi** (this repo) | PC `Desktop\Humanoi` | Base, Pi/Docker, vision, hands, games, missions/shows, docs, the `arm` CLI (`scripts/arm.sh`) |
| **[humanoi-ar4-arm](https://github.com/Thenine2077/humanoi-ar4-arm)** | PC `Desktop\ar4` | Arm model, ros2_control, MoveIt, program player, Teensy firmware. The folder **must** be named `ar4` and sit next to `Humanoi` (the sync script reads `../ar4`) |
| **PC** | Windows 11 + WSL `Ubuntu-24.04` | ROS 2 Jazzy + Gazebo Harmonic for sim and tests. Always open WSL with `wsl -d Ubuntu-24.04` — the default WSL distro is a newer Ubuntu without ROS. In WSL, `arm` = `scripts/arm_pc.sh` (simulated arms: `arm start sim`) |
| **Raspberry Pi 5 (8 GB) + Hailo-10H** | On the robot; hostname is the default in `scripts/sync_to_pi.sh` | Raspberry Pi OS (Debian 13), **not** Ubuntu, because the Hailo stack needs it. ROS 2 runs in the Docker container `humanoi_ros` (image `humanoi-ros:jazzy`). `~/Humanoi` on the Pi is **not a git clone** |

Access: SSH key login from the PC; Raspberry Pi Connect (screen sharing) for the Pi desktop, which is where RViz/MoveIt windows
appear. No credentials are kept in the repos — get them from the owner.

## 2. Daily workflow

1. Edit on the PC and commit in the right repo (arm packages → `ar4`, everything else → `Humanoi`).
2. `bash scripts/sync_to_pi.sh` (Git Bash or WSL) copies `docker/`, `scripts/`, `ros2_ws/src` and the arm packages to the Pi.
   It **never overwrites a robot-data file** (`scripts/site_data.txt`) that changed on the Pi since the last sync; replaced
   copies are kept in `~/Humanoi/backups/sync-*`. Use `--dry-run` to preview.
3. Build in the container with the command the sync script prints at the end (`colcon build --symlink-install` in `/humanoi_ws`).
4. Data created on the robot (taught poses, joint zero trims, hand calibration, camera/tray calibration, routes) →
   `bash scripts/pull_site_data.sh` → check `git diff` in **both** repos → commit.
5. On the Pi, operators only use the `arm` CLI (`arm help`, `arm help <topic>`). It runs on the host and calls into the container.

Running ROS by hand: non-interactive `docker exec` needs `/entrypoint.sh` in front, e.g.
`docker exec humanoi_ros /entrypoint.sh ros2 topic list` — otherwise `ros2` is not found.

## 3. Hardware state (as of 6 Nov 2026 — newer items are in section 0)

- **12 Nov 2026: the Pi's SD card died** and nothing could be recovered from it. Rebuild with [`PI_REBUILD.md`](PI_REBUILD.md).
  The robot data in the repos is from the last pull (26–29 Oct); anything taught on the Pi after that is lost.
- **13 Nov – 11 Dec 2026: the rebuilt Pi dropped the arm boards' USB** — caused by the USB cables; short good cables fix
  it (section 0).

- **Left arm = the working show arm.** Calibrated, zero trims set, camera/tray grasp taught, rock-paper-scissors poses taught.
  Some poses load J1 more than the calibration sweep does (`arm j1-load`): rps_ready ~101 %, lose_pose / wave ~105–107 %,
  cam_ca1 ~118 % — re-teach them lower.
- **Right arm is down.** Its J1 closed-loop driver (MKS SERVO42C) died on 29 Oct. A new SERVO42C arrived 6 Nov; the motor was
  still awaited (original: SUMTOR 42HS40 + 42XG10 10:1 gearbox, belt 4:1; a 42HB40 replacement needs its shaft cut to ~11 mm).
  After fitting: `arm jog right 1` to check the direction (fix with `arm dir`), calibrate, then re-trim J5 — its limit switch
  was moved — with `arm trim right 5`, answering **n** to keep pose numbers, then re-teach the right-arm poses (only 4 exist).
  Until then calibrate it without J1: `arm calibrate right 2 6 5 4 3`; the show config skips the right arm (`stow: right: skip`).
  Its J4 planetary gearbox was replaced earlier — don't fit much stronger motors without knowing the gearbox ratings.
- **Hands:** two AmazingHand kits, each on its own Waveshare bus board, bound by board serial in
  `humanoi_games/config/hand_boards.yaml` (left arm ↔ left kit, right arm ↔ right kit). Both kits were calibrated on 27 Oct.
  Own 5 V supply; the servos accept 4.8–7.4 V. Open question: the right kit's ring finger "close" value (46.5) looks too low.
- **Base:** relays (forward/reverse per wheel) + one HW-687 speed knob per wheel — constant speed, no proportional control.
  Encoders use the A channel only, through a PC817 opto board. Forward speeds are balanced; reverse is not, so routes are
  planned forward-first. The guard's stopping distance (`stop_dist`) has not been checked against a measured stop.
- **Lidar** STL-19P: 17.5 cm ahead of the base centre, 23.5 cm high (`humanoi_base/config/lidar_mount.yaml`). The yaw /
  mirrored-scan check (`arm lidar-check`) is not recorded as run on the robot.
- **Camera** Orbbec Astra Pro under the chin. YOLO runs on the Hailo card in a host service (`hailo-yolo-server`, local
  socket 127.0.0.1:5555) feeding a node in the container.
- **Docker image** last built 14 Oct. MoveIt, RViz, rustypot, mediapipe, teensy_loader_cli and avrdude were installed into
  the running container and **are lost if the container is recreated**. `scripts/rebuild_image.sh check|build|switch|rollback`
  fixes that, but a build is a full rebuild (~3.6 GB, 40–60 min) and needs ≥ 8 GB free — free space first (ask the owner what
  may go) or use a bigger SD card.

## 4. Safety rules

- **Never plug or unplug an arm's USB while the arm power is on.** The first Pi 5 died doing exactly that (19 Oct 2026).
  Before connecting the arms to a new computer, measure 0 V between USB 5 V and GND on the arm's cable with the arm powered and
  the computer disconnected.
- Cutting arm power lets J1 drop — support the arm or park it first.
- Losing the USB link with the arm powered makes J6 spin by itself (Teensy powered from USB only) — keep the arm USB
  cables secured, and see section 0 for the fix.
- `arm run` / `arm goto` don't check collisions (not even arm against arm); only Plan in MoveIt does. Try new programs slowly.
- J1 belt slip comes from load (arm stretched out), not speed. Arm speed is capped at 0.19 rad/s; the board's J1 cap comes from
  `ar_dual/config/joint_speed.yaml`. Record any slip or hit with `arm broke ...` so it can be analysed later.
- Calibration with the hands on: default order `2 6 5 4 3 1`, one joint per Enter. J1 sweeps to −170° — clear the area.
- Hand servos: never above 7.4 V.
- Base: the Mega enforces the lidar guard for both the remote and ROS. If the guard goes silent (Pi or lidar dead), every
  direction stays blocked until SWA is cycled. The `noguard` options are for bench work only. Details: `docs/BASE_SAFETY.md`.

## 5. Gotchas

- Both Teensys report the same USB serial number, so each board stores its own name (`arm identify` / `arm name`) and
  `arm start` finds them by name on any port.
- Joint zero trims live in the board EEPROM **and** `ar_dual/config/zero_trims.yaml`; `arm start` refuses if they differ.
  Changing a trim changes what taught pose numbers mean (`arm trim` asks whether to shift them).
- Hand servos cut their own torque after a long overload. The controller detects stuck fingers and re-enables torque, but
  don't teach poses that push fingers into the palm.
- The hand bus baud once reverted to 250000; the Pi tools auto-detect it, Windows tools need `--baud 250000`.
- The Pi has no RTC: right after boot the clock is wrong until NTP syncs, and apt inside a Docker build then fails with
  "Release file not valid yet". Check `timedatectl` first.
- USB cables matter on the Pi 5: a long or poor cable that works on a PC can make a board drop within seconds or never
  enumerate on the Pi (Dec 2026). Use short shielded cables or a powered hub near the arms.
- The SD card fills up easily. Core dumps are off (`ulimits: core: 0` in compose); guvcview with a dropped Astra camera writes
  GBs into `~/.xsession-errors`; `sudo apt-get clean` frees `/var/cache/apt`.
- Files written from inside the container are root-owned on the Pi; the sync script chowns them before copying.
- `pkill -f <pattern>` inside `docker exec ... bash -c "..."` matches and kills its own shell — kill by PID.
- Gazebo's Reset button deletes the robot (it is spawned at runtime) — restart the launch instead. Edited world files need a
  full restart too. The sim base uses VelocityControl because Gazebo's MecanumDrive can't strafe with plain wheels.
- RViz on the Pi runs inside the container and draws on the Pi desktop (`DISPLAY=:0`), so the desktop must be logged in.
- `.gitattributes` forces LF line endings — a `.sh` file with CRLF breaks on the Pi.
- On Windows, set `PYTHONIOENCODING=utf-8` before Python scripts that print Thai (e.g. the manual build).
- Vendored third-party code: `ldlidar_ros2` (with a pthread patch) and `rf2o_laser_odometry` — see `THIRD_PARTY.md`. The
  vendor arm packages (`ar_description`, `ar_hardware_interface`, `ar_moveit_config`) are unmodified — put fixes in our packages.

## 6. Open work, roughly in priority order

1. Right arm: fit the J1 motor → direction check → calibrate → re-trim J5 → re-teach poses → two-arm demos.
2. Pi rebuilt (Nov 2026); its USB drops were the cables (Dec 2026) — move every board to a short cable, `arm check`, and
   pull robot data back after every teaching session. Fix the J6 runaway on USB loss (section 0).
3. Run demo mode (`arm up demo ...`) on the real arms. `arm up` needs tmux (`arm check` reports it; install with
   `sudo apt install tmux`). Set up the event network with `scripts/show-net.sh` (needs the owner's Wi-Fi and sudo).
4. Re-teach the left-arm poses above the J1 load reference.
5. Printable manual (`docs/manual`): 6 open "to check" items (yellow, `class="todo"`), empty photo slots (Appendix C), and the
   source is part Thai, part English after the 6 Nov translation. Rebuild with `python docs/manual/src/build_manual.py`.
6. Base: balance reverse wheel speeds (`arm wheel-tune`), measure the real stopping distance, run `arm lidar-check`.
   The A → B driving show is on hold since 6 Nov; the next show is arm + hand demos.
7. Power: a battery pack is planned but not built. The AR4 accepts only 19.6–25.2 V, and any step-down on the 24 V bus needs
   an input rating of ≥ 40 V.

## 7. Tests

| Suite | Command | Runs on |
|---|---|---|
| Mega lidar guard (real firmware built for Linux + real relay_bridge) | `bash tools/mega_sim/run_tests.sh` | WSL Ubuntu-24.04 with ROS, or the Pi container |
| Show controller (mock robot, ~8 min) | `bash tools/show_sim/run_show_tests.sh` | same |
| Demo playlist | `python3 tools/demo_test/test_demo_playlist.py` · `ROS_DOMAIN_ID=77 python3 tools/demo_test/test_rc_trigger_ros.py` | Python / ROS |
| Site-data sync | `python tools/site_data_test/test_site_data.py` | Python |
| Greet show (show modes, greeter logic, raised-hand start · end-to-end on simulated arms) | `python3 tools/demo_test/test_show_modes.py` · `ROS_DOMAIN_ID=77 python3 tools/demo_test/test_greet_show_ros.py <programs.yaml>` | Python / ROS (+ opencv-data) |

The test suites use their own `ROS_DOMAIN_ID`, so they can't reach a real robot. Try arm features with simulated arms
(`arm start sim` on the PC) before the real robot.

## 8. Notes for an AI assistant

- The owner chats in Thai. Repo text (code comments, docs, CLI messages) has been English since 6 Nov 2026, except the
  printable manual (Thai).
- Both repos are **public** and linked from the owner's CV: no secrets, passwords, email addresses or IP addresses in commits.
- Commit and push only when the owner asks. Commit messages end with a `Co-Authored-By:` line for the assistant.
- Anything that moves hardware (calibrate, jog, run, flashing firmware) — confirm with the owner first; they are at the robot,
  you are not. Never ask them to unplug an arm's USB with the arm powered.
- Taught data lives on the Pi. Before overwriting any file there, compare it with the PC copy.
