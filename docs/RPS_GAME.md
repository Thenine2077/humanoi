# Rock-paper-scissors game (humanoi_games)

The robot plays rock-paper-scissors with people: left arm (with the AmazingHand) + Astra camera on the mast

1. The arm goes to the ready pose `rps_ready` (a taught pose), hand in a loose fist with fingers spread (gesture `windup`)
2. J1 lifts up and down 3 times = the "rock - paper - scissors" count (about 8.6 seconds at 5°)
3. On the "shoot" beat the hand throws its randomly chosen gesture: rock (full fist) / paper / scissors
4. The camera watches the player's hand for 1.2 seconds after "shoot", then judges — the arm reaches the show pose first, then the hand makes its gesture
   - Player wins → arm to `victory_pose` → hand gives a thumbs-up (like)
   - Player loses → arm to `lose_pose` → hand wags a finger (nonono)
   - Draw → play again (at most 2 times)
   - No hand seen → finger wag
   - A show pose that hasn't been taught = the arm stays at the ready pose, the hand gestures as usual
5. Holds the pose 3 seconds, opens the hand, then **the arm returns to the ready pose via move_readyP1 → move_readyP2 → rps_ready**
   (`return_moves`) — it doesn't swing straight back, because J1 can't handle the whole arm's weight that way
   (at game start, if the arm is more than 5° from the ready pose, it takes this route first too)
6. **Player holds up one index finger for about 1 second = new round** — waits 1 second, then starts the count, and so on
   (it waits 60 seconds for the index finger after a game ends; after that, run `arm rps play` again · a quick flash doesn't count)

## First-time setup

**Teach the poses** (start `arm start` + `arm moveit`, set the pose, then teach):

```bash
arm teach left rps_ready    # required — ready pose before the count, hand in front of the camera, reaching forward
arm teach left victory_pose # optional — arm pose when the player wins (thumbs-up); missing = arm stays at the ready pose
arm teach left lose_pose    # optional — arm pose when the player loses (finger wag)
```

The game works out J1's "up" direction itself from the ready pose (the arm is mounted on the side of the mast with the J1 axis horizontal, so "up" depends on the pose)
— the log shows it, e.g. `lift = J1 +8° (hand rises ~4.6 cm)`; if it rises less than 2 cm the hand is almost on the J1 axis,
so reteach the ready pose with the hand reaching further forward

**AmazingHand → Pi:** Waveshare Bus Servo Adapter (A) plugged into the Pi via USB (the game finds it: CH343 `1a86:55d3`)
- Servo power **must not exceed 7.4 V** — the hand node checks before enabling torque every time: IDs 1-8 must all be present with 4.8-7.4 V supply
  Failing = no motion, with the reason in the log
- Close any other program using the hand port first (tools\\*.py, robot_hand.py) — only one program can open the port at a time

**Finger calibration (first time / gestures look odd):** one finger at a time, only 3 values — fully open, fully closed, tilt

```bash
arm hand-calibrate           # close the game first (Ctrl+C in the arm rps window) — same hand port
arm hand-calibrate --reset   # start over from the demo values (old file renamed to .bak-<time>, not deleted)
```

1. Start at the **fully open pose**: `+` / `-` open more/less · `l` / `r` tilt until the finger is straight, not leaning sideways
2. Press `c` for the **fully closed pose**: `+` / `-` close more/less until the fingertip just touches the palm (servo keeps whining = too far, press `-`)
3. Press `n` for the next finger (saves for you) — index → middle → ring → thumb · `o` back to fully open · `q` save and quit · `x` quit without saving

You can append a number (`+5`, `l3`) · the other fingers stay closed while adjusting
The game uses these values for every gesture: rock = fully closed, paper = fully open, wind-up = half, fingers folded in other gestures = fully closed,
V / pointing = fully open + extra spread · values are stored in `ros2_ws/src/humanoi_games/config/middle_pos.json` on the Pi
(this file exists only on the Pi; pull it back to the PC before committing, like programs.yaml) · loose fingers/free play: tighten them before calibrating

**Libraries in the container on the Pi** (already in `docker/Dockerfile` — the next image rebuild will include them;
until then, install them into the running container; they're lost when the container is recreated):

```bash
docker exec humanoi_ros bash -c 'apt-get update && apt-get install -y --no-install-recommends python3-pip python3-matplotlib \
  && pip3 install --break-system-packages rustypot==1.13.1 \
  && pip3 install --break-system-packages --no-deps mediapipe==1.1.1 "absl-py~=2.3" "flatbuffers~=25.9" certifi'
```

`--no-deps` matters: without it mediapipe pulls in numpy 2 over ROS's copy and other nodes break
(the running container on the Pi was fully installed on 20 Oct — numpy 1.26.4 / cv2 4.6.0 unchanged)

## Playing

```bash
arm start                 # window 1 — arm system (never run arm player at the same time: same arm)
arm rps                   # window 2 — start the game (game + hand + vision + camera if it isn't running)
arm rps play              # window 3 — play the first round, waits until done and reports the result (next rounds: player holds up an index finger)
arm rps stop              # stop mid-game · emergency stop = switch off arm power
```

The player holds a hand where the mast camera can see it (above the table in front of the robot) and throws on "shoot", holding it for about 2 seconds
- Scissors = index + middle extended, ring + pinky folded (thumb doesn't count)
- Index finger only = play again (the Foxglove image shows `ONE (play again)`)
- See what the camera sees: Foxglove → Image panel → `/rps/vision/image/compressed`
- **Screen for players/audience:** Foxglove → Image panel → `/rps/hud/image/compressed` (the `rps_hud` node starts with `arm rps`)
  ROUND BEGIN → 3-2-1 count in time with the real arm (+ time bar) → SHOOT! + robot's gesture → YOU WIN! / YOU LOSE / DRAW! / NO HAND SEEN
  (robot vs player) → PLAY AGAIN? counting down the remaining seconds (also shows when an index finger is seen) → TIME OUT · running score in the top right
  (since the game started) · English text (the container has no Thai font) · drawn only while someone is viewing
  - Recommended: open 2 panels in Foxglove — the HUD full-screen on the player side, and the camera image (`/rps/vision/...`) to check the hand is read correctly
- **Several hands in view:** the player = the hand **nearest the camera** (distance from the depth camera at the wrist + knuckles;
  closer than ~55-60 cm depth reads nothing, so the distance is guessed from palm size — shown with `~` on the camera image)
  - Camera image: player yellow with its distance, hands about as close as the player red, hands farther back grey
  - Hands farther than `max_distance` (1.5 m) are ignored — people walking past behind (`arm rps max_distance:=2.0`, `0` = off)
  - Another hand within `rival_gap` (25 cm) of the player's distance = red "ONE PLAYER ONLY" bar on the game screen

**Testing without the camera/hand:**

```bash
arm rps random            # random gestures in place of the player
arm rps camera pump_deg:=4   # values can be set when starting the game (name:=value from the table below, for launch args)
arm rps random nohand     # + no hand attached (logs the gesture instead)
arm rps topic             # send the player's gesture yourself (another window):
ros2 topic pub -r 10 /rps/player_gesture std_msgs/msg/String "{data: paper}"
```

**On a PC (WSL):** `arm start sim`, then `arm rps random` / `arm rps topic` — the hand is always simulated
(the real camera and hand connect on the Windows side, which WSL can't see). Build first the first time:
`cd /mnt/c/Users/User/Desktop/Humanoi/ros2_ws && colcon build --symlink-install --packages-select humanoi_games`

## Triggering a round from elsewhere (method not chosen yet)

Anything that can send a `/rps/play` message (`std_msgs/msg/Empty`):

| Method | How |
|---|---|
| Command | `arm rps play` or `ros2 topic pub --once /rps/play std_msgs/msg/Empty "{}"` |
| Foxglove | Publish panel → topic `/rps/play`, schema `std_msgs/msg/Empty`, message `{}` → press the button |
| FlySky remote switch | Have `rc_arm_trigger` send `/rps/play` instead of `/arm/run` (not done yet) |
| Button / voice / web page | A small node that publishes `/rps/play` |

Results: `/rps/result` = `"<robot gesture>:<player gesture|none>:<outcome>"` (outcome = `player_win` `robot_win` `draw` `no_player`
`stopped` `error:...`) · in-game timing: `/rps/state` = `ready` `pump:<round>:<beat times,...>` `beat:1..3` `reveal:<gesture>` `result:<outcome>:<robot>:<player>` `pose:<pose>` `return:<pose>` `waiting_replay:<seconds>` `idle`
— for hooking up a spoken "rock, paper, scissors" or a display in the future

## Tuning (rps_game parameters)

| Parameter | Default | Meaning |
|---|---|---|
| `pump_deg` | 5.0 | How many degrees J1 lifts — 8° = 11.6 seconds, 5° = 8.6, 4° = 7.7, 3° = 6.7 (hand rises about 0.6 cm/degree) |
| `pump_count` | 3 | How many up-down beats (also a launch arg) |
| `pump_speed` / `pump_accel` | 0.19 / 0.17 | rad/s, rad/s² — capped by the firmware (max acceleration 10°/s² = 0.1745); commanding more doesn't go faster, the arm just lags |
| `auto_up` | true | Pick J1's direction so the hand goes up automatically (false = use the sign of pump_deg) |
| `hand_lead` | 0.4 | How many seconds before "shoot" to command the hand gesture |
| `settle` / `player_window` | 0.2 / 1.2 | Wait for the player's hand to settle / how many seconds to count the gesture |
| `windup_gesture` | windup | Hand gesture during the wind-up (loose fist — unlike rock, which is a full fist) |
| `min_votes` | 4 | How many frames the hand must be seen in |
| `max_draws` | 2 | How many replays after a draw |
| `react_hold` | 3.0 | How many seconds to hold the show pose |
| `player_win_moves` | `victory_pose` | Arm poses when the player wins (thumbs-up) — space-separated pose names, visited in order (untaught poses are skipped) |
| `robot_win_moves` | `lose_pose` | Arm poses when the player loses (finger wag) |
| `show_speed` / `show_accel` | 0.19 / 0.17 | Show poses no more than `show_fast_max_deg` (45°) apart move at the 0.19 cap = J1's calibration speed (a 39° swing takes ~4.7 s · was 0.22 before the board limited J1 to 11.25°/s) |
| `return_moves` | `move_readyP1 move_readyP2` | Poses passed through before entering the ready pose (space-separated, all must be taught) |
| `near_deg` | 5.0 | Within this distance of the ready pose, go straight there without passing through return_moves |
| `start_delay` | 1.0 | Seconds to wait at the ready pose before the count |
| `replay_hold` | 0.8 | How many seconds the index finger must be held up to play again |
| `replay_timeout` | 60 | Seconds to wait for the index finger after a game ends, 0 = wait forever (also a launch arg) |
| `robot_choice` | random | Force the robot's gesture rock/paper/scissors (testing/show — also a launch arg) |

Hand gestures (servo degrees per finger) are edited in `humanoi_games/hand_poses.py` — the same system as the Pollen demo
(each finger = (curl label, extra spread): `C` fully closed, `O` fully open, `L` half — each finger's values come from `arm hand-calibrate`) · MiddlePos is still the demo values (this hand isn't calibrated yet)

## Notes

- Long moves use the soft profile (0.19 rad/s, 0.08 rad/s²) like `arm run` — from the ready pose to a show pose (~106° on J1)
  it still goes directly; if you want the outbound leg to pass through intermediate poses too, ask (same approach as return_moves)

- Count speed is limited by the firmware (`JOINT_MAX_ACCEL` 10°/s² on every joint in AR4_ROS2_seq); time falls with the square root of the distance
  — going faster means raising the firmware value and reflashing; watch the J1 belt (it carries the whole arm's weight and has slipped before)

- The arm is commanded directly through `left_arm_controller` like `arm run` — no MoveIt, no collision checking
- J1 speed/acceleration are lower than the firmware allows (the J1 belt slipped once when the arm was reaching far and jerked)
  — try it the first time with a ready pose that doesn't reach far
- The hand node releases torque when it shuts down (fingers go limp into a fist)
- The player's gesture is classified by counting extended fingers (same as `Fun thing\robot_hand.py`) — a sideways or overlapping hand may be misread;
  the game votes over several frames, and if it's unclear it counts as "no hand seen"
