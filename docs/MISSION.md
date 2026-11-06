# A → B mission and autonomous base driving

The robot works through steps defined in `ros2_ws/src/humanoi_mission/config/missions.yaml` — pick the tray at A using the camera,
fold the arms, **wait for the operator to confirm from the remote**, drive the base to B, place, then return · the operator holds the remote throughout and can stop at any time

```
arm start · arm player · arm tray          arms / hands / tray-finding camera (same as for tray picking)
arm base · arm lidar                       base (Mega + encoders) / lidar guard
arm mission demo_ab                        run the mission (separate window, leave running)
```

## Safety (exhibition, crowded)

| Layer | How it works |
|---|---|
| Confirm before the base moves | The `confirm` step = waits for the operator to **flip SWB** (or press Enter in the mission window) — put one before every stretch where the base drives |
| Arms folded before the base moves | The base refuses to move unless the arms are in the `stow` poses (within 5° on every joint) |
| Lidar guard | Obstacle in the current path closer than 0.35 m = stop and wait until clear (no detour) · waiting more than 15 s = abort the mission · no lidar = base won't move |
| Emergency stop | **Flip SWD** or Ctrl+C = stop the base + stop the arms (hold pose, power stays on — cutting power makes J1 drop) + end the mission |
| Remote takeover | Moving a stick / releasing SWA / remote off = the Mega cuts the base immediately, and the mission stops too |
| Pre-start check | Pose/program/hand gesture names, the grasp file, and the programs that must be running — if anything is wrong or missing = it doesn't start at all, and tells you what to do |

## First-time preparation

1. **Teach the arm poses** the mission uses (the names in the file can be changed):
   ```
   arm teach left carry_L     left arm folded in toward the body, holding the tray (after picking) — low center of gravity, nothing sticking out past the base
   arm teach left stow_L      left arm folded, hand empty
   arm teach right stow_R     right arm folded
   arm teach left place_B     left arm placing the tray on table B (dock the base at B first, then set the pose)
   ```
2. **Distance-based base driving** — try one command at a time and see how far it really goes:
   ```
   arm drive forward 0.5      → "forward 0.512 m of 0.500 m (over by 1.2 cm) · sideways drift +0.8 cm · heading +0.4°"
   arm drive turn 90
   ```
   Overshoots every time (wheels coast after the relays cut) → increase `base.stop_early` / `base.stop_early_deg`
   Large sideways drift/heading change → tune the wheel knobs to match first (`arm wheel-tune`)
3. **Measure the real route** A → B, then fix the distances/angles in the `move` steps of `demo_ab`
4. Rehearse in parts: `arm mission test_pick` (pick and put back, no base), `arm mission test_drive` (base out and back 0.5 m)

The mission file is reread on every command, so edits play right away — no build needed

## Available steps

| Step | Example | Action |
|---|---|---|
| `confirm` | `confirm: "Path to B is clear"` | Wait for an SWB flip / Enter |
| `program` | `program: ready_pose` · `program: "@left:carry_L"` | Play an arm program / go to a single pose |
| `hand` | `hand: {left: tray_grip0}` | Hand gesture |
| `pick` | `pick: left` | Camera-guided tray pick (grasp pose from `arm tray-teach`) |
| `place_back` | `place_back: left` | Put it back where it was picked from |
| `move` | `move: {forward: 1.5}` · `move: {turn: -90}` | Base forward back left right (m) · turn (degrees, positive = left) |
| `wait` | `wait: 2` | Wait (seconds) |

## Base settings (`base.*` parameters of base_move / mission)

| Setting | Default | Meaning |
|---|---|---|
| `stop_early` / `stop_early_deg` | 0.03 m / 3° | Cut this far before the target (the wheels coast on) |
| `stop_dist` | 0.35 m | Obstacle in the path closer than this (from the robot's edge) = stop and wait — lower it when approaching table B |
| `footprint` | front/back 0.265, left/right 0.2125 m | Robot outline (53 long × 42.5 cm wide overall); lidar points inside it are ignored |
| `block_timeout` | 15 s | Longest wait for the path to clear |
| `odom_topic` | `/wheel_odom` | Distance from the encoders (sim uses `/odom`) |

Tested in Gazebo sim: drives/strafes/turns as commanded, stops at 0.34 m when a box blocks the way, arms not folded = base won't move,
SWB confirm works, SWD mid-route = immediate stop, Ctrl+C = stop · not yet tested on the real base (waiting for the encoder opto board)
