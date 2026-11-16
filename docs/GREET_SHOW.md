# Greet show: face greeting + rock-paper-scissors from the RC remote

The robot stands at its spot. When someone comes close and looks at it, the arm plays a greeting program (random from
a list). Flick SWB on the remote and it switches to rock-paper-scissors: the arm goes to its ready pose and waits; a
player raises an open hand and a round starts. Flick SWB back and it greets again. SWD stops everything.

Runs where ROS runs: the Pi, or an Ubuntu notebook standing in for it ([`NOTEBOOK_HOST.md`](NOTEBOOK_HOST.md)). No YOLO
or Hailo needed: faces come from OpenCV's frontal-face detector on the CPU, distances from the Astra depth image.

## Remote

| Switch | Mode | What happens |
|---|---|---|
| SWD up | **greet** | A face within 2 m looking at the camera for 1 s → random program from the list, then a 20 s cooldown |
| SWB down (SWD up) | **rps** | Greeting program stopped, arm goes to `rps_ready`, hand winds up, waits. Raised open hand held 0.8 s → one round. After a round it waits again, as long as you like |
| SWB up | **greet** | Game session ends (a running round is stopped), greeting resumes |
| SWD down | **stopped** | Arm and game stopped. While SWD stays down nothing starts |
| remote off / lost | **stopped** | Comes back to greet when SWD is seen up again |

SWB must be seen up once before a flick down counts (a remote switched on with SWB already down doesn't start the
game). SWA and the sticks drive the base as before, with the lidar guard.

A hand that is still up from the last round doesn't start the next one: the player has to lower it and raise it again.

## Start

```bash
arm up greet left hello_pose wave2
# tmux set: lidar → base → arm start left → player → rps game (camera) → greeter → remote (show modes)
```

Needs: left arm calibrated, poses `rps_ready`, `move_readyP1`, `move_readyP2` and the greeting programs taught
(`arm list`), the hand board and the camera plugged in, the remote on. `arm check` first. Stop everything: `arm down`.

Pieces on their own (each keeps running in its window):

```bash
arm greet hello_pose wave2 max_dist:=1.5 cooldown:=30
# greeter alone (starts the camera if needed) — tune distance / cooldown / hold
```

```bash
arm rps camera replay_gesture:=paper replay_timeout:=0
# game with "open hand = play" and no wait limit (what arm up greet uses)
```

```bash
arm remote session
# RC switches in show-mode (instead of a playlist)
```

Status: `ros2 topic echo /show/mode` (greet | rps | stopped), `/greeter/state`, `/rps/state`.

## Tuning (greeter parameters)

| Parameter | Default | |
|---|---|---|
| `max_dist` | 2.0 m | farther faces are passers-by |
| `min_dist` | 0.4 m | |
| `hold` | 1.0 s | how long a face has to look before greeting |
| `cooldown` | 20 s | after a greeting ends |
| `min_face_px` | 40 | smallest face in the colour image (bigger = must be closer) |

Set them as `name:=value` after the program names (`arm greet` / parameters of `humanoi_vision/greeter`).
The game's own tuning (`pump_deg`, show poses) is in [`RPS_GAME.md`](RPS_GAME.md).

## How it works

- `humanoi_base/show_modes.py` — switch positions → mode + actions (pure logic, tests in `tools/demo_test/test_show_modes.py`)
- `humanoi_base/rc_arm_trigger.py` with `swb_action:=rps_session` — publishes `/show/mode` (latched) and `/rps/session`
  start / end, `/arm/stop`, `/rps/stop`
- `humanoi_games/rps_game.py` — `/rps/session start`: arm to the ready pose, then waits for the `replay_gesture`
  (`rps_logic.fresh_hold`: lowered after the wait began, then held); `end` = stop
- `humanoi_vision/greeter.py` — Haar cascade faces + depth → `/arm/run <program>` (greet mode only, never during the
  game); `greet_logic.py` decides when (tests in the same file as above)
- ROS end-to-end on simulated arms: `tools/demo_test/test_greet_show_ros.py` (15 checks; ran in the x86 image)

Not done yet on the real robot: the face distance threshold and the cooldown feel are untested with people in front
of the camera; the Dockerfile gained `opencv-data`, so the Pi/notebook image has to be rebuilt once.
