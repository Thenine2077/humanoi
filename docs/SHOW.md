# Shows

## Arm + hand demo (`arm up demo`) — no driving

The operator plays a list of arm programs (with hand gestures) and rock-paper-scissors rounds from the RC remote, one per flip.

```
arm calibrate left                     (and right) — after every arm power-on
arm check hello wave rps               Pi, container, USB, robot data + the playlist: programs exist, poses inside limits
arm up demo left hello wave rps        start everything in tmux: lidar, base (RC switches), arm, player, game, remote
SWB flip down                          play the next item · ignored while one is playing
SWD flip down                          stop arm + game — the next SWB plays the same item again
arm down                               stop the set
```

- The list moves on only when an item finishes OK; after a stop or an error, SWB replays that item
- `rps` = one game round (the game shares the player's hand controller — start order: player, then `arm rps`)
- Both arms: `arm up demo both ...` (programs drive both arms + both hands) · status topic `/demo/state`
- Something went wrong: `arm report "what happened"` → one file with logs, tmux windows and robot data
- Without `arm up`: `arm player` → `arm rps` (optional) → `arm remote hello wave rps`

# Tray A → B show (`arm show`)

The operator runs the show **one round at a time from the remote**: the robot picks the tray at table A using the camera → folds the arm holding the tray → waits for the operator to confirm →
the base drives to table B → docks → places the tray → (show pose) → returns and docks at A · uses the **left arm** (the arm with camera calibration done)

```
arm up left ab          start everything in tmux (lidar, base, arms, player, camera, show) — survives a network drop
SWB flip down           start a round · confirm a waiting step · continue after a stop / retry after a failure
SWD flip down           stop immediately (base + arm hold pose, power stays on) · flip again while stopped = end this round
arm down                shut down the whole stack
```

Builds on `arm mission` (docs/MISSION.md) — all the same safety (arm must be folded before the base drives · two-layer lidar
guard · the remote can take over at any time) plus: one round at a time, stop and continue, routes taught on site, lidar docking, every round logged

## One round of the `ab` show

| # | Step | What the robot does | On failure |
|---|---|---|---|
| 1 | `say` | Shows a message to the audience (`/show/say`) | — |
| 2 | `pick: left` | Raises the arm to `pick_ready_L` → finds the tray with the camera → picks | Retries once by itself, then waits for the operator |
| 3 | `program` | Arm folds holding the tray, `carry_L` | Waits for the operator |
| 4 | `confirm` | **Waits for SWB** — the operator checks the path to B is clear | — |
| 5 | `undock: A` | Backs away from table A to the start of the route | Waits for the operator |
| 6 | `route: A_to_B` | Drives the taught route | Someone in the way = stop and wait (over 15 s, waits for the operator) |
| 7 | `dock: B` | Drives forward until the lidar sees table B at the recorded distance | Waits for the operator |
| 8–10 | `program` `hand` `program` | Place `place_B` → hand releases → fold `stow_L` | Waits for the operator |
| 11–13 | `say` `program: show_B` | Show pose (no program yet = skipped automatically) | Skip |
| 14–17 | `confirm` `undock: B` `route: B_to_A` `dock: A` | Wait for SWB → return and dock at A | Same as the outbound leg |

End of round: the robot is docked at A and the tray is at B — **a person carries the tray back to A** before the next round
(once rehearsals show few failures, add a show where the robot picks it back itself — just edit `shows.yaml`, no build needed)

Rehearsal shows for parts: `arm show pick_only` (pick and put back at A, no base) · `arm show drive_only` (base out and back, arm folded)

## Running the show

| State | SWB / Enter | SWD / `s` | `q` |
|---|---|---|---|
| Waiting to start | System check → start round | — | Quit |
| Running a step | — | **Stop immediately** | Stop + quit |
| Waiting for confirmation (`confirm`) | Continue | Stop | Quit |
| Stopped (after SWD) | Continue this step (the base drives **only the remaining distance**) | End this round | Quit |
| Step failed | Retry this step | End this round | Quit |

- Starting a round = a system check every time (poses, routes, dock distances, required programs running, odometry, lidar, Mega mode, camera sees the tray)
  Fails = no motion, and it tells you what to fix; fix it, then flip SWB again
- **Ending mid-round** → the next round always starts from the first step: drive the robot back by remote and dock it in front of table A, arm empty/folded, tray placed at A first
- The remote can take over at any time (move a stick / release SWA) — the base stops, that step fails, then it waits for the operator (flip SWA up then down, release the stick → SWB = retry)
- Switches count only a "flip down from up" — holding one down doesn't repeat · to see the show screen: `tmux attach -t humanoi`

## Before the event day (at the office — needs internet)

1. **Install tmux** (once): `sudo apt install tmux`
2. **Network** — set up everything under [Event network](#event-network), then try every option at the office
3. **Fix the camera firmly in place**, then recalibrate the camera: `arm tray-teach left` (if the camera moves even slightly = redo it)
4. **Teach the left arm poses** (names as in `config/shows.yaml`):
   ```
   arm teach left pick_ready_L    arm raised high above the tray (before every pick, so the approach doesn't sweep into the tray)
   arm teach left carry_L         holding the tray close to the body, low center of gravity, nothing sticking out past the base (the base drives in this pose)
   arm teach left stow_L          arm folded, hand empty (the base drives in this pose)
   arm teach left place_B         place the tray on table B — reteach on site (table height unknown)
   ```
   Check `arm j1-load left` — poses used every round should not exceed 100% (over = risk of J1 slipping)
   Show pose after placing: program `show_B` (`arm program show_B ...`) — the show runs without it
5. **Rehearse the whole thing at the office** with two tables, following every step of [On-site setup](#on-site-setup-12-hours), and time it
6. **Test the software** (no real motion, ~8 minutes): `arm show test` — every test must pass

## On-site setup (1–2 hours)

| Time | Task | Command |
|---|---|---|
| 0:00 | Place tables A / B · path between the tables ≥ 1 m wide · power on the robot · find a way into the Pi | `bash ~/Humanoi/scripts/show-net.sh status` |
| 0:10 | Calibrate the left arm (area around the arm clear, step by step — press Enter for each joint, safe with the hand attached) | `arm calibrate left` |
| 0:20 | Start everything **except the show** | `arm up left none` |
| 0:25 | **Dock at A**: drive by remote until the arm can comfortably pick the tray → check camera vs arm → record the dock distance | `arm show verify left` · `arm show dock-save A` |
| 0:40 | **Teach the route**: back away from A ~0.3 m (where it can turn without hitting the table) → record → drive to B one leg at a time → stop **facing table B, 0.45–0.7 m away** → Enter | `arm drive back 0.3` · `arm show route-record A_to_B` |
| 0:55 | **Dock at B**: drive forward slowly by remote to the placing spot → record the distance | `arm show dock-save B` |
| 1:00 | Teach the place pose at B, then fold | `arm moveit` → `arm teach left place_B` |
| 1:10 | Check → rehearse the base 2 rounds → rehearse the pick → full rehearsal 2–3 rounds | `arm show check ab` · `arm show drive_only` · `arm show pick_only` · `arm show ab` |
| 1:40 | Start the real show | `arm up left ab` |

The return route `B_to_A` is generated for you when teaching `A_to_B` (turn 180° → legs reversed → turn 180°) · the back-away distance from each table (`undock`)
is recorded for you too = how far the route start is from table A / how far the route end is from table B — so the return leg starts exactly at the same spot

### Route rules

- **Drive one motion at a time**: straight (forward / back / strafe) **or** rotate in place — stand still for ~1 s = end of leg
  The program prints each recorded leg · `u` = delete the last leg and drive it again · `q` = cancel
  Any leg marked ⚠ (heading changed during a straight run / large sideways drift) = delete it and drive it again
- **Mainly use forward and rotate** — the base doesn't reverse straight yet (the return route is built entirely from forward legs)
- **End the route 0.45–0.7 m from the table, facing it** — closer than 0.35 m and the guard stops and waits until it times out ·
  farther than 0.6 m + the dock distance and the dock step refuses to drive (prevents overshooting if the lidar sees the wrong thing)
- Long routes / many legs = accumulated error (~1–3 cm per leg, ~1–3° per turn) — the dock step corrects front-back distance but not left-right,
  so place the tables for the shortest, straightest path possible
- **The front of the table must have something the lidar can see** at 23.5 cm height (lidar level) — with an open-legged table the lidar sees only the legs ·
  use a tablecloth down to the floor, or put a box / board in front of the table
- You can also type a route yourself (measured with a tape measure): `arm show route-set A_to_B "turn 90, forward 1.5, turn -90"`
  (without route-record's back-away distance = undock backs off as far as dock drove in / 0.25 m)
- Set a dock distance yourself: `arm show dock-set B 0.12` · or edit `config/routes.yaml` by hand — the show rereads the file every round

## Event network

**The show needs no network at all** — start `arm up` and you can run it all day with just the remote; the network is only needed for on-site setup / viewing the screen / troubleshooting
Pi Connect needs internet — at the event use the other options, in this order:

| Priority | Option | Reach the Pi | Preparation |
|---|---|---|---|
| 1 | **Portable router (2.4 GHz)**, no internet needed | `ssh eitlaser@EIT-Raspberry-Pi-5.local` (or the IP from the router page) | `show-net.sh router "<SSID>"` — the Pi joins this before any other WiFi |
| 2 | **The Pi's own hotspot** (90 s after boot without finding a known WiFi = starts by itself) | WiFi `Humanoi-Show` → `ssh eitlaser@10.42.0.1` | `show-net.sh hotspot-setup` + `show-net.sh fallback-install` |
| 3 | **LAN cable straight to a laptop** | `ssh eitlaser@169.254.77.1` (wait ~1 minute after plugging in) | `show-net.sh direct-setup` |
| 4 | HDMI monitor + keyboard on the Pi | — | Bring a monitor / micro-HDMI cable |

Script `scripts/show-net.sh` (runs on the Pi outside the container — prompts for the sudo password and WiFi password itself, nothing shown on screen):
```
bash ~/Humanoi/scripts/show-net.sh status
bash ~/Humanoi/scripts/show-net.sh router "<router SSID>"
bash ~/Humanoi/scripts/show-net.sh hotspot-setup
bash ~/Humanoi/scripts/show-net.sh fallback-install
bash ~/Humanoi/scripts/show-net.sh direct-setup
```
- The portable router is 2.4 GHz — the Pi 5 connects fine · at events the 2.4 GHz band is very crowded: put the router near the robot and pick whichever of channel 1 / 6 / 11 is free
- Hotspot on = the Pi drops off other WiFi (same wlan0) · off: `show-net.sh hotspot off`
- After `direct-setup`, a LAN cable into a router won't get an IP from the router — to undo: `show-net.sh direct-remove`
- **Always start the show with `arm up`** — starting it in a plain SSH window and losing the network = the window dies (and the programs may keep running in the background
  with no way to control them) · in tmux a network drop is fine; reconnect and `tmux attach -t humanoi`

## Troubleshooting

| Symptom | Action |
|---|---|
| System check fails | Read the ✗ items — usually some window has closed (`tmux attach -t humanoi`, go through the windows with Ctrl+B then n) |
| Camera doesn't see the tray | The whole marker must be visible, with no glare · move the tray toward the center of the image · SWB to retry |
| Pick misses / fingertips don't line up with the tray handle | `arm show verify left` — off by more than ~5 mm = the camera moved: `arm tray-teach left` |
| Base stops and waits mid-route | The lidar sees something in the path (a person / table edge) — continues by itself once clear · over 15 s = waits for SWB |
| dock: "nothing seen ahead" | Route ended too far / at an angle / the lidar can't see the table front — drive by remote to face the table, then SWB to retry |
| Docks at B offset left-right every round | Reteach the route (shorter legs, square turns) · tune the wheels with `arm wheel-tune` |
| J1 slip / arm collision | SWD → `arm broke slipped left j1` → `arm recal left 1` — run it in tmux (`tmux attach -t humanoi`, then Ctrl+B c = new window) because the arm controller stays running in that window |
| Mega not in ROS mode | Flip SWA up then down, release the sticks |
| Need to cut arm power | Support the arm first — J1 drops when power is cut · after power-on, recalibrate |

## Logs and status

- Every round is written to `~/Humanoi/ros2_ws/arm_logs/show-YYYY-MM-DD.jsonl`: round number, time, result (`done` / `ended` / `quit`),
  how many times each step ran, how many stops, how long it took, errors — for reviewing after the event which steps fail most
- `/show/state` (JSON every 1 s): `phase` (idle / running / confirm / paused / error), round, step, latest message — a display can be hooked up later
- `/show/say` (String): messages from `say` steps · `/show/cmd` (String): `go` / `stop` / `quit`, can be sent from other programs

## Steps and options (`config/shows.yaml`)

Mission steps (`confirm` `program` `hand` `pick` `place_back` `move` `wait`) + show steps:

| Step | Example | Action |
|---|---|---|
| `say` | `say: "Tray placed"` | Message for the audience |
| `route` | `route: A_to_B` | Drive a route from `routes.yaml` |
| `dock` | `dock: B` · `dock: {front: 0.12}` | Drive forward until the space ahead is this distance (m from the robot's front edge) |
| `undock` | `undock: B` · `undock: 0.3` | Back away from the table to the route end / back off by a distance |

Options for any step: `retry: 2` (how many automatic retries on failure) · `optional: true` (skip on failure) ·
`prep: "@left:pick_ready_L"` (played before every run of that step) · `note:` (comment, no effect)

`stow:` = poses the base may drive in — the right arm is set to `skip` while under repair (can't be checked; fold / support it yourself) ·
once repaired, teach `arm teach right stow_R` and change it to `right: [stow_R]`

## Testing without real hardware

`arm show test` (or `bash tools/show_sim/run_show_tests.sh` in WSL) — simulated arms + simulated base (`show_mock`:
odometry, lidar raycasting against tables in the simulated world `tools/show_sim/world.yaml`, the real lidar guard, simulated remote), using
a separate `ROS_DOMAIN_ID` so it doesn't interfere with the real system if it's running · tests: full round back to A · camera can't find the tray → retry ·
person walking across · SWD then continue (drives only the remaining distance) · SWD twice · teaching a route by driving

Play with the simulation yourself (3 windows, in the container or WSL):
```
ros2 launch ar_dual dual_hardware.launch.py left_hw:=mock right_hw:=mock   (+ arm_program, amazinghand_node dry_run)
ros2 run humanoi_mission show_mock --ros-args -p world_file:=tools/show_sim/world.yaml
ros2 run humanoi_mission show run ab --ros-args -p mock:=true
ros2 topic pub --once /show_mock/cmd std_msgs/msg/String "data: 'obstacle front 0.5'"   (rc B=D · pick fail 2 · reset)
```

## Files

| File | What |
|---|---|
| `humanoi_mission/config/shows.yaml` | Shows, round steps, stow poses |
| `humanoi_mission/config/routes.yaml` | Routes, dock distances, back-away distances (written by `arm show route-record / dock-save`) |
| `humanoi_mission/show.py` | Show controller |
| `humanoi_mission/show_setup.py` | Route teaching, dock distance recording, camera check |
| `humanoi_mission/show_routes.py` | Route read/write, return-route generation |
| `humanoi_mission/show_mock.py` | Simulated base + lidar + remote |
| `humanoi_base/base_motion.py` | Distance-based base driving + docking (`approach`) |
| `humanoi_base/guard.py` | Lidar guard to the Mega (temporarily shrinks the blocking distance while docking, `/base_guard/dock`) |
| `scripts/show-net.sh` | Event network |
| `tools/show_sim/` | Simulation test suite |
