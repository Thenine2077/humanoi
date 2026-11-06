# Base safety — lidar guard in the Mega layer

The base can stop itself at 4 layers; the lowest layer (Mega) works even if the Pi hangs

| Layer | Active when | Stops when |
|---|---|---|
| Mega | Always | SWA up · remote off/lost · ROS silent for more than 0.5 s |
| **Mega + lidar guard** | `arm base` (default) | A **remote or ROS** command heading toward an obstacle closer than 0.30 m · Pi/relay_bridge silent |
| relay_bridge | `arm base` | No command for 0.5 s · no lidar = all directions blocked |
| base_motion | `arm drive` / `arm mission` | Obstacle in the path within 0.35 m = stop and wait (clear for 1 s → continue, 15 s → give up) |

## How the lidar guard works

1. relay_bridge listens to `/scan` → for every direction (forward, back, left, right, rotate) it checks for points inside the box along the path
   - Forward/back/strafe: a box 5 cm wider than the robot on each side, extending `stop_dist` 0.30 m from the body edge
   - Rotate: the circle swept by the robot's corners + 5 cm
2. Sends `G <bits>` to the Mega every 50 ms (1 forward, 2 back, 4 left, 8 right, 16 rotate)
3. The Mega works out which way the current wheel command (from the remote or ROS) moves the robot — a blocked direction = all wheels stop immediately
   - **Backing away/strafing away from an obstacle is always allowed**; only the direction with the obstacle is blocked
   - Released only once the obstacle is beyond 0.35 m for 0.5 s straight (prevents relay chatter when the obstacle sits right at the edge)

| Situation | What the Mega does |
|---|---|
| Mega just booted, hasn't heard from the Pi yet | No guard — driving by remote alone works as before |
| `arm base` running but `arm lidar` not started | **All directions blocked** (wheels don't turn at all) |
| Lidar drops out mid-drive | All directions blocked within ~0.5 s |
| Pi hangs / relay_bridge dies / Mega USB cable unplugged / Ctrl+C on `arm base` | The Mega blocks all directions by itself within 0.5 s (`GUARD:LOST`) |
| Need to keep driving while LOST (no lidar) | **Flip SWA up and back down once** → drive without the guard until the Pi starts sending again |
| `arm base noguard` | No guard (sends `G OFF`) — only for tuning/testing with the wheels lifted |

Status: the `arm base` window shows `guard: blocked F---T` on every change · topic `/base_guard` · the Mega sends
`GUARD:ON F----` / `GUARD:HOLD F----` (holding the wheels stopped) / `GUARD:FREE` / `GUARD:LOST` / `GUARD:OFF` in `/motor_state`

Settings: `ros2_ws/src/humanoi_base/config/base.yaml`, `guard:` section · Mega: `GUARD_TIMEOUT`, `GUARD_LOST_STOPS`
in `firmware/humanoi_base_mega/humanoi_base_mega.ino` (`GUARD_LOST_STOPS = false` = can drive right away when LOST, no SWA flip needed)

## Lidar position (first time + every time the lidar is removed/moved)

The guard computes distances from the base edge using the lidar position — stored in one place, `ros2_ws/src/humanoi_base/config/lidar_mount.yaml`
(x forward from base center · y to the left · z height above the floor · yaw_deg mounting yaw) after editing, restart `arm lidar`

- x / y / z: tape measure (lidar head center to the front/back/left/right edge of the base plate) — 29 Oct: x = 17.5 cm, z = 23.5 cm
- Yaw + left/right orientation: `arm lidar`, then in another window `arm lidar-check`
  1. Stand a bottle/can/chair leg upright in front of the robot on the center line, ~1 m away (equal distance from the front-left and front-right corners of the base plate)
     press Enter, then walk more than 1.5 m away (you have 5 s) → it reports the yaw
  2. Move the bottle 30–50 cm to the robot's left → it must show "left/right correct"
     If it shows "reversed" = the guard blocks the wrong side; don't use it until `laser_scan_dir` in lidar.launch.py is fixed
  3. Answer y to save the angle → restart `arm lidar`

## Testing before flashing (no hardware)

```bash
bash tools/mega_sim/run_tests.sh
```
Builds the real Mega firmware as a Linux program (`tools/mega_sim`), connects it to the real relay_bridge through a virtual port,
feeds fake lidar/remote input, and plays through every case in the table above (needs g++ + ROS 2 Jazzy: WSL Ubuntu-24.04 or the container on the Pi)

## Flashing + testing on the real robot

Flash as before (docs/wiring_encoders.md §Flashing the firmware) — **switch off motor power first**; `guard.h` must be in the same folder as the .ino
and relay_bridge on the Pi must be updated at the same time (old firmware doesn't know `G` — nothing breaks, but there's no guard)

1. Wheels lifted: `arm base noguard` → `arm wheel-check` still passes as before
2. `arm base` (lidar not started) → push the remote stick; the wheels must not turn · the base window shows "no lidar data"
3. On the floor, `arm lidar` + `arm base` → a person stands 1.5 m away, drive slowly toward them by remote → it must stop by itself
   **Measure the actual remaining distance** (coasting after the relays cut) → adjust `stop_dist` so it stops far enough away
4. While stopped, pull the stick back → it must be able to reverse
5. Someone walks across the front while driving → stops · once they've passed → release the stick and push again, it drives on
6. Unplug the lidar USB while driving → stops within ~0.5 s · Ctrl+C on `arm base` → the remote can't drive → flip SWA up-down → can drive

## Limitations (not fixed yet)

- The lidar sees only one plane, **23.5 cm above the floor** (shins, table legs, walls are seen)
  - Not seen: anything lower than 23.5 cm (boxes/cables on the floor, a child sitting on the floor) · table edges/signs that overhang above the plane
  - A standing person: the lidar sees the shins, but the toes stick out another ~15–20 cm toward the robot → stopping 0.30 m from the shins = ~10 cm left to the toes
    Coasting after the relays cut must be less than that (measured in step 3 above)
  - Table at the tray drop-off point: the guard won't let the base get closer than 0.30 m to the table legs — the docking distance at point B must allow for this
- There's a blind spot behind the mast at the rear — reversing into that zone isn't guarded
- The box is computed from the base size (53 × 42.5 cm) — if folded arms stick out beyond the base, enlarge `guard.footprint` (and `scan_mask`)
- Real stopping distance (relays + coasting) hasn't been measured yet — the sim only tests the logic, not the motors
- No E-stop button that cuts motor power yet
