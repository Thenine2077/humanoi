# AR4 dual-arm command guide on the Raspberry Pi

The robot has two AR4 arms on a mast, named by side **as seen from the robot**:

- **left** = arm 1 (left arm) — type `left`, `l`, `1` or `ซ้าย`
- **right** = arm 2 (right arm) — type `right`, `r`, `2` or `ขวา`

All commands are typed in a **terminal on the Pi** (outside the container) — two ways to open one:

- **Raspberry Pi Connect** → Terminal on the Pi desktop (required if you'll open MoveIt)
- **From the PC:** `ssh eitlaser@EIT-Raspberry-Pi-5.local`

Type `arm help` any time to see the full command list · **the same commands work on a PC (WSL)** — see section 6

> **Never unplug or plug in an arm's USB cable while arm power is on** — always switch off arm power first
> (the first Pi 5 died after a Teensy cable was unplugged with arm power on, 19 Oct 2026)
>
> **Emergency stop:** switch off arm power (fastest) — `arm stop` and the Stop button in RViz are software stops and are no substitute

---

## 0. First-time setup (new Pi / board replaced / firmware reflashed)

One-time only — the arm name and motor directions are stored on each arm's Teensy board (firmware AR4_ROS2_seq v2),
so the arms are found whichever Pi USB port the cables are moved to.

1. **Check for back-feed before connecting the arms to a new Pi:** with arm power on and USB not plugged into the Pi, measure the voltage at the USB-A plug on the cable end
   between the 5V pin (outer pin) and GND (the other outer pin) on every cable (Teensy + Nano, both arms) — **must read 0V**.
   If you get ~5V, don't plug it in: the arm is back-feeding power into the Pi and must be fixed first (or put a USB isolator in between)
2. Switch off arm power → plug every USB cable into the Pi → switch on arm power
3. `arm ports` — lists every Teensy board: port, firmware (`seq2`), arm name, reversed joints
4. `arm identify` — name the boards:
   - J6 (wrist) of each board rotates back and forth 10°, one board at a time
   - Watch which arm moves, then answer `l` (left) / `r` (right) / `a` (move again) / `s` (skip)
   - It finishes with `left=... right=...` = ready · recheck later with `arm identify left` (rotates only that arm)
   - Nothing moves = arm power is off
5. **calibrate** (section 4) — `arm calibrate left` runs step by step in the configured order (`LEFT_CAL_ORDER` / `RIGHT_CAL_ORDER`
   in `~/Humanoi/scripts/arm.sh`), safe with the hand attached, and waits for Enter before every step
6. A joint that shows `✗ ... FAIL` after calibration = that joint's motor turns the wrong way → `arm dir <arm> <6 digits>`
   e.g. `arm dir right 000010` (J5 reversed), then recalibrate that joint
7. After the first calibration the arm is in the rest pose → `arm start`, then save the rest pose for any arm that doesn't have one yet: `arm teach right rest`

---

## 1. Getting started

Commands that "stay running" need **one window each**, and those windows must stay open while in use

| Step | Window | Command | Notes |
|---|---|---|---|
| 0 | Any | `arm status` | Shows what's running + the arm boards — the arm system must be ✗ before starting |
| 1 | Window 1 | `arm calibrate left` then `arm calibrate right` | **Only when needed** (section 4) — one arm at a time, exits by itself when done |
| 2 | Window 1 | `arm start` | Starts the dual-arm system — **leave it running** (`arm start left` = real left arm, simulated right arm) |
| 3 | Window 2 | `arm player` | Starts the program player — **leave it running** (default speed 0.19) |
| 4 | Window 3 (on the Pi desktop) | `arm moveit` | MoveIt + RViz for both arms — only when setting poses (section 2) |

### Full sequence, with calibration

```text
Window 1:  arm calibrate left    → read the warning → Enter → wait for "all requested joints calibrated"
Window 1:  arm calibrate right   → same
Window 1:  arm start             → leave running
Window 2:  arm player            → leave running
Window 3:  arm run <program>     → test (or arm moveit on the Pi desktop to set poses)
```

### Full sequence, without calibration

```text
Window 1:  arm start
Window 2:  arm player
Window 3:  arm run <program>
```

`arm start` finds each arm's port from the name stored on the board and shows which port it uses (`left=real @ ... · right=real @ ...`)

---

## 2. Teach poses / build programs / play (any window)

| Task | Command (example) |
|---|---|
| Save one arm's current pose | `arm teach left pick_above` |
| Create a dual-arm program | `arm program pick2 rest/rest act1/act1 act2/- wait=1.0 rest/rest` |
| Show a program as a table | `arm show pick2` |
| List every arm's poses and all programs | `arm list` |
| Play a program (waits until done, then reports ✓/✗) | `arm run pick2` |
| Stop a program mid-run (all arms) | `arm stop` |
| Move one arm to one pose | `arm goto right pick_above` |
| Delete a pose (must not be used by any program) | `arm delete left pick_above` |
| Delete a program (its poses are kept) | `arm delete-program pick2` |

Poses are stored **per arm** — the same pose name can exist on both arms (e.g. the left arm's `rest` and the right arm's `rest` are different poses)
Name poses and programs with English letters or digits

### Writing dual-arm programs

Each step is written as **`<left arm pose>/<right arm pose>`**:

| Write | Meaning |
|---|---|
| `act1/act2` | Left arm to `act1`, right arm to `act2` — **start together and arrive together** |
| `act1/-` | Left arm to `act1`, right arm **stays still** (`-` or `still`) |
| `-/act3` | Left arm stays still, right arm to `act3` |
| `wait=1.0` | Wait 1 second (both arms) |

- The next step starts once **all arms have arrived**
- `-` (stay still) doesn't remember a position — the arm stays wherever the previous step left it; it doesn't go back anywhere
- The first step of a program should be a pose where both arms' positions are known for sure (e.g. `rest/rest`)
- Old-style programs (pose names only, no `/`, e.g. `demo`) = left arm only, still playable

Example `arm show pick2`:

```text
program 'pick2' (5 steps)
  step  left arm (1)  right arm (2)
     1  rest          rest
     2  act1          act1
     3  act2          still
     4  wait 1 s
     5  rest          rest
```

**There is no collision checking during `arm run` / `arm goto`** (including the two arms hitting each other) — arms move directly from one pose to the next,
not along the path MoveIt planned while you set the pose. Test new programs at low speed first; if anything comes close, add an intermediate pose

### Editing poses / programs

| Want to | How |
|---|---|
| **Edit an existing pose** | `arm goto <arm> <pose>` → adjust in MoveIt (Joints tab → Plan & Execute) → `arm teach <arm> <same name>` (overwrites it and shows the old/new values) |
| **Change a program's steps** | Just run `arm program <same name> <all new steps...>` to overwrite it |
| **Delete a pose a program still uses** | The system refuses and tells you which program uses it — edit/delete that program first, then `arm delete` |
| **Rename a pose** | `arm goto <arm> <old name>` → `arm teach <arm> <new name>` → update programs to use the new name → `arm delete <arm> <old name>` |

No restart needed after editing the pose file — the program player rereads it on every command

### Setting poses with MoveIt (RViz on the Pi screen)

**Opening MoveIt**

1. Start the arm system first (`arm start` in window 1) — MoveIt commands the arms through it
2. Open **Raspberry Pi Connect → Screen sharing** to see the Pi desktop
3. On the Pi desktop, click the **Terminal** icon (black screen `>_` in the top-left bar) to open a new window
4. Type `arm moveit` and press Enter — after 20–30 seconds the **RViz** window appears with the model of both arms, the mast, head, and camera
5. Leave this Terminal window open (to close MoveIt, press `Ctrl+C` in this window)

If it shows `✗ start the arm system first` = you haven't run `arm start` · If RViz doesn't appear = the Pi desktop isn't logged in
(you must see the screen in Pi Connect first)

**Setting and saving poses**

1. MotionPlanning panel → **Planning Group** field: choose `left_arm`, `right_arm` or `both_arms`
2. **Joints** tab: move one axis at a time (or drag the ball at the arm tip) — the translucent orange arm previews the move; the real arm doesn't move yet
3. **Planning** tab → Velocity Scaling is already set to **1.0** (the real cap is in `ar_dual/config/joint_limits.yaml` — J1 never exceeds its calibration speed) → click **Plan & Execute** → **the real arm moves**
   - During Plan, MoveIt checks for collisions: arm vs arm, and arm vs mast/head/camera — if they collide, planning fails
4. Once the arm reaches the pose, in another window: `arm teach <arm> <pose name>`
5. Repeat for every pose, then `arm program ...` → test with `arm run <program name>` (`arm player` must be running)

The **Stop** button in the Planning panel stops the arm mid-move · in an emergency, switch off arm power

**Full sequence while setting poses**

```text
Window 1:                    arm start       → leave running
Window 2:                    arm player      → leave running
Window 3 (Pi desktop):       arm moveit      → leave running (RViz opens on the Pi screen)
Window 4:                    arm teach ...   / arm program ... / arm run ...
```

### Commanding from the FlySky remote

| Switch | Action |
|---|---|
| **CH6** (currently **SWC**, 3-position) top → bottom | Plays program `1` (once per flip) — the middle position doesn't count |
| **CH8** (**SWD**) up → down | Stops the arms immediately (all arms) — and while SWD stays down, nothing can be played |

**Requires:** Mega plugged into the Pi via USB · remote switched on · `arm start` and `arm player` running, then open another window:

```text
Window 4:  arm remote        → leave running (change program: arm remote pick2)
```

This window shows every switch flip (`switches SWB=U SWD=U`) and the result from the arm (`arm reports: 1:ok`)
You can run it before `arm player` to test the switches — you'll see the results on screen but the arm won't move

**Guarding against accidental commands:**

- Commands fire only on the up → down flip · a switch left down doesn't repeat; to play again, flip it up and back down
- Starting the system with the switch already down = no command (the switch must be seen up first)
- Remote off/signal lost = no command, and after the signal returns the switch must be flipped up first
- Flipping again while the arm is already playing a program = rejected (`rejected:busy`), no stacking

`arm remote` also starts `relay_bridge` (talks to the Mega) if it isn't running — `Ctrl+C` closes both
The remote still drives the base as usual (SWA = arms the wheels, unrelated to the robot arms)

---

## 3. Shutting down

1. Return the arms to the rest pose first: `arm goto left rest` and `arm goto right rest` (or create a program `arm program park rest/rest` and `arm run park`)
2. `arm off` (shuts down everything arm-related — or press `Ctrl+C` in each window)
3. Switch off arm power

---

## 4. Calibrate

### When to calibrate

- After arm power has been off (including every time you unplug/replug USB — since arm power must be off first)
- After flashing new Teensy firmware or changing motor direction with `arm dir`
- After the arm hits something or a belt slips (the position the system remembers no longer matches the real arm)

If none of these happened, skip calibration and go straight to `arm start` · `arm calibrate` is used while the arm system is off
(if the system is running, use `arm recal` as in the next section)

### One arm slipped — calibrate it while the other keeps working (`arm recal`)

The arm system runs a separate controller process per arm (`left_controller_manager` / `right_controller_manager`), so each arm can be stopped/started on its own
without `arm off` for the whole system — open a new window (leave the `arm start` window running) and run:

```text
arm recal right                 stop the right arm controller → calibrate every joint step by step (RIGHT_CAL_ORDER) → restart the right arm controller
arm recal right 1               calibrate only J1 (the joint that slipped), then restart
arm reconnect right             stop and restart the right arm controller (no calibration) — when only one arm's controller dropped/closed
```

- The left arm keeps working meanwhile · the right arm holds its pose (the Teensy holds it) — in RViz the right arm stays frozen until it comes back
- After calibration the right arm controller keeps running in that window — `Ctrl+C` in that window = stops only the right arm
- It uses the port `arm start` found, and checks the name on the board before moving (wrong board name = no calibration)
- Programs that command the right arm meanwhile will fail (the left arm works normally) · J1 calibration sweeps to −170° — the other arm must be out of the way
- `arm off` closes every arm window, including the one started by `arm recal`

### Logging incidents for analysis (`arm broke`) — do this before recal

The system logs every move automatically from `arm start` (start pose → target pose, J1 load along the way, speed, who commanded it, controller result)
When something happens, type this right away — it shows the latest moves so you can pick when it happened (Enter = the latest)

```text
arm broke slipped right          right arm belt slipped (symptoms: slipped hit stuck dropped noise other)
arm broke slipped right j1 clunk going down   name the joint + add a note
arm broke list                   show the log
arm broke report                 summary: which poses/paths had incidents, J1 load, which poses to fix
arm j1-load [left|right]         J1 load for every pose (100% = during calibration, which has never slipped)
```

- Files are on the Pi in `~/Humanoi/ros2_ws/arm_logs/` (`moves-<date>.jsonl` + `incidents.jsonl`) — can be sent off for analysis
- Logged positions are the board's step counts (the motors have no encoders); when a belt slips the numbers still show the commanded pose — that's why you must recal after every slip
- `arm teach` reports the J1 load every time a pose is saved; over 100% = the arm reaches farther from the J1 axis than during calibration

### How to run it (one arm at a time)

```text
arm calibrate left              all joints, step by step in LEFT_CAL_ORDER (= arm calibrate left all) — safe with the hand attached
arm calibrate left 1            a single joint (e.g. the one that slipped)
arm calibrate left 2 6 5 4 3 1  one joint at a time, in your own order
arm calibrate left 456 123      several joints per group at once — never group J5 with J6 when the hand is attached
```

**Step by step:** before each step it tells you which joint will move which way and what angle it will return to, then waits for Enter
(check the path is clear before pressing · `Ctrl+C` while waiting = stop right there, the arm won't move further · while a joint is turning, Ctrl+C can't stop the arm — switch off arm power)
Each joint that finishes calibrating moves to the after-calibration pose (`after_calibrate` in `ar_dual/config/zero_trims.yaml`, e.g. wrist straight at 0°)
**immediately**, before the next joint turns

**Why the order 2 6 5 4 3 1** — we simulated each joint's sweep on the arm + hand + mast model, starting from every taught pose (and the pose J1 sags into when power is cut):

- All 6 joints at once (the original `all`): J5 and J6 reach their switch ends together and the hand folds into its own arm — `all` now means step by step instead
- J2 first: if power was lost with the arm raised toward the body (upper arm raised, elbow bent, hand near the mast/head) and the wrist turns first, the hand hits the mast — J2 swings the upper arm away from the body first
- J6 before J5: on the right arm J5 folds toward its switch; if J6 is left at its end (e.g. poses cal1/cal2 with J6 = 170°) the hand hits link 4
- Wrist straightened immediately: if J5 is still at the firmware rest pose (bent ~52°) while J4 turns, the hand sweeps into the arm base/mast
- J2 before J3: on the left arm, from poses with the arm raised toward the body (move_readyP3, helloL2, cam_ca1), J3 runs to its +52° end and the hand hits the mast
- J1 last: all other joints are straight by then, so the J1 load during the sweep = 100%, the reference `arm j1-load` compares against (minimum reach)

Simulation result: no collisions from any taught pose · from 300 random poses per arm across the joint range, 4–5% collide (order 6 5 4 2 3 1: 8–9%)
The rest are poses where the **wrist is already sharply bent with the hand folded close to its own arm** — the J6/J5 steps swing the hand into the arm

The model is approximate (hand = 3 boxes, mast = a box) **and has no table, tray, people or walls** — the last step (J1) sweeps the whole arm ~176°
Keep the area around the robot clear (on site: move away from the table before calibrating) · the first time, watch each step; if any step comes close to a collision, note that step and report it

**Power lost while the arm was in an odd pose** (collision / slip / emergency stop / dead battery): look at every step before pressing Enter — if a step would turn the hand into the arm/mast,
press `Ctrl+C` and run your own order with that joint last, e.g. `arm calibrate left 2 5 6 4 3 1` · planned power-off = park the arm in a normal pose first
(don't switch off with the wrist fully folded or the hand near the head)

Progress is shown joint by joint:

- `✓ J5 found the switch` — that joint passed
- `✗ J5 ... FAIL` — rotated the full range without finding the switch; the board stops that joint itself (it doesn't keep turning into a crash) and the program exits with a message
  Usually that joint's motor turns the wrong way → `arm dir <arm> <6 digits>`, then recalibrate that joint · or a switch/wire is loose
- `USB dropped during calibration` — normal while the motors turn; the arm carries on and the program waits to reconnect
- Done when it shows `all requested joints calibrated` — **no need to press Ctrl+C**

**During calibration:**

- The first time after moving cables, make sure the arm that moves is the one you commanded — if not, or the hand is about to collide, switch off arm power immediately
- Keep the area around the arm clear, with the USB cable slack outside the arm's reach (the J1 base rotates to −170°); the other arm must be out of the way
- Joints you didn't specify don't move — but right after arm power-on, all 6 joints must be calibrated before use
- Until calibration is complete, don't `arm goto` / `arm run` that arm — the uncalibrated joints' numbers aren't real positions
  (MoveIt refuses to plan if any joint is out of range, but direct commands don't check)

### Motor direction (`arm dir`)

`arm dir <left|right> <J1..J6>` — 6 digits 0/1 in order J1..J6, `1` = that joint's motor turns opposite to normal
e.g. `arm dir right 000010` = right arm J5 reversed · `arm dir right 000000` = all joints normal
Stored on that arm's board and used both during calibration and in motion — after setting it, recalibrate that joint

**Check the direction before calibrating with `arm jog`** (no calibration needed; the arm system must be off):
```bash
arm jog right 1        # right arm J1: 5° toward the switch → back → 5° the other way → back (press Enter before it moves)
```
The first leg must turn **toward** that joint's limit switch; if it turns away = motor reversed — **do not calibrate**
(that joint would run away from the switch for the full range +15% before stopping — for J1 that's ~390°, more than a full turn, enough to crash or rip cables)
The program prints the `arm dir` command you need (flipping only that joint's digit) → set it, then `arm jog` again; it must go toward the switch before you calibrate
`JD` reverses both calibration and motion together — whichever way the first jog leg goes, calibration goes the same way

### Zero trim — fix it yourself (`arm trim`)

A joint is truly straight (checked with a spirit level) but its reading isn't 0 → fix it yourself without opening the file (new trim = old trim − measured angle)
```bash
arm trim                   # show the trims for both arms
arm trim right 5           # right arm J5 is truly straight right now (arm system on + posed in MoveIt) — reads the angle itself
arm trim right 5 3.2       # or type the angle you see when the joint is truly straight (degrees)
arm trim right 5 =-17      # or set the trim directly
```
- Asks for confirmation before changing · changes over 20° ask again (typo / joint not calibrated?) · backs up the file + writes a history line into it every time
- If that arm has taught poses → asks "Do the poses currently go to the right place?": **y** = shift that joint's value in every pose so they go to the same place as before ·
  **n** = keep the values (poses taught while the trim was still correct, e.g. before a switch was moved, will go back to the right place)
- Arm system off → writes to the board right away · running → `arm off` → `arm zero <arm>` → `arm start` (no recalibration needed)
  Until then `arm teach` / `goto` / `run` are blocked, because the board still uses the old value and positions would be off by the change
- Changed the left arm by more than ~0.5° → if tray picks miss, redo `arm tray-teach` (the camera values were computed from the old numbers)
- After changing it on the Pi, ask Claude to pull the file back into the repo on the PC

### Replacing the J1 motor / driver (MKS SERVO42C)

J1 = NEMA17 motor + 10:1 gearbox + 4:1 belt · SERVO42C driver mounted on the back of the motor · the Teensy sends STEP/DIR at 400 pulses per motor revolution
No firmware / ROS changes needed if the driver is set up as below

**On the bench (before fitting to the arm)**
1. A new motor with a longer shaft than the original (e.g. 42HB40, 24 mm shaft): cut the shaft to ~11 mm from the shoulder (same as the original 11.1), tape over the motor face to keep metal filings out
2. Fit the magnet supplied with the SERVO42C on the **rear end of the motor shaft** (diametrically magnetized — use only the MKS one)
3. Mount the board on the back of the motor with the center chip on the shaft axis, ~1–2 mm from the magnet · after power-on `Magnet loss` must disappear
   (with the board away from the motor it always shows Magnet loss — that's normal)
4. Motor wires: one coil pair to A+/A−, the other to B+/B− (find the pairs with a multimeter, a few ohms) — wrong pairing = motor vibrates without turning / Cal fails
5. Set the menu to match the left arm: **Mstep 2 · Ma 1200 · En Hold · Dir CW · Mplyer Enable** · Protect / AutoSDO / UART / 0_Mode Disable
6. Run **Cal** from the menu with the motor unloaded (on the bench, or with the J1 belt off and the arm supported) — don't press Cal while the board isn't mounted on the motor

**Fitting to the arm** (arm power off · support the arm — J1 drops without power)
7. Signal wires STP / DIR / COM / EN from the Teensy connect the same way as on the old board · same 24V supply wire
8. Fit the motor to the gearbox, install the belt, set the tension
9. Switch on arm power: J1 must lock firmly, with no error on the display

**Testing** (arm system off · area around the arm clear · hand ready on the arm power switch)
```bash
arm jog right 1            # first leg must turn toward the J1 switch — away = arm dir right 100000, then jog again
arm jog right 1 20 2       # rotate ±20°, 2 cycles — listen / check the display shows no error · must end where it started
arm calibrate right        # step by step 2 6 5 4 3 1 (J1 last)
arm start right            # then arm moveit: at J1 0° the arm must be straight — if not: straighten it with a spirit level, then arm trim right 1
arm j1-load right          # poses you'll use should not exceed 100%
```
The J1 zero trim (`zero_trims.yaml`) is tied to the limit switch position, not the motor — if the switch wasn't moved the old value still applies, but always check "0° = arm straight"

---

## 5. Known issues

| Symptom | Cause | Fix |
|---|---|---|
| `Waiting for at least 1 matching subscription(s)` | Program player isn't running | `arm player` in another window |
| `arm system is already running — don't start a second one` | An arm system is already running | Use the existing one, or `arm off` and start again |
| `Controller already loaded`, `Unknown header C1/P0/JA` | Two arm systems started at once | `arm off` → recalibrate |
| `Teensy board for arm ... not found` | Board not named yet / arm power off / stuck in calibration | Check `arm ports` first · no name → `arm identify` · stuck → power-cycle the arm |
| `arm ports` shows `no response` | Board is calibrating, or the arm system has the port open | Wait for calibration to finish / `arm off` |
| `two boards named 'left'` | Duplicate name | Run `arm identify` again |
| calibrate shows `✗ J... FAIL` | That joint's motor turns the wrong way, or a switch/wire is loose | `arm jog <arm> <joint>` to see if the first leg goes toward the switch → away = `arm dir` as jog suggests → recalibrate that joint |
| `zero trim for the ... arm was just changed (arm trim)` during teach / goto / run | Trim was changed while the arm system was running; the board still uses the old value | `arm off` → `arm zero <arm>` → `arm start` |
| SERVO42C shows `Magnet loss!` | Board not mounted on the back of the motor / no magnet on the shaft end / too far or off-center | Fit the magnet, mount the board with the chip on the shaft axis ~1–2 mm away, then Cal again |
| Hand collides during calibration | Several joints turning at once / a joint turning while the wrist is still bent | `arm calibrate <arm>` (step by step, configured order) — note which step collided and report it |
| Jogging in MoveIt doesn't move the arm, but calibration does | Other joints not calibrated yet (e.g. after a power cut); values out of range so MoveIt refuses to plan | Calibrate all joints (`arm recal <arm>`) |
| Moving in RViz turns the real arm opposite to the model | That joint's direction on the board doesn't match the model | Check that joint with calibration first, then report it for a fix (don't edit the model files yourself) |
| `path tolerance violation` | Commanded too fast, the motors can't keep up | Use the normal speed 0.19 (the cap — the board limits J1 to 11.25°/s) |
| Belt slip / poses off | Arm reaching far from the J1 axis (J1 load over 100%) or a loose belt | Log it first with `arm broke slipped <arm>` → `arm recal <arm> 1` · find heavy poses: `arm j1-load` |
| `right arm has no pose '...'` | That pose hasn't been taught for that arm (poses are per arm) | `arm list` to see each arm's poses → `arm teach <arm> <pose>` |
| Flipping the remote switch doesn't move the arm | Switch wasn't flipped up first / SWD is down / program player not running | Check what the `arm remote` window shows — flip the switch up, then down again |
| `arm remote` shows `Mega not found` | Mega isn't plugged into the Pi | Switch off arm power → plug the Mega's USB into the Pi |
| RViz doesn't appear | Pi desktop isn't logged in | Open Pi Connect so you can see the screen first, then `arm moveit` again |

---

## 6. Using it on a PC (real arm on the PC's USB / sim, no Pi needed)

The same `arm` commands as on the Pi — type them in a **WSL (Ubuntu-24.04) window**, not PowerShell
(open it from Windows Terminal → Ubuntu-24.04 or type `wsl -d Ubuntu-24.04` in PowerShell)
The command is `Humanoi/scripts/arm_pc.sh` (the `arm` alias is already in WSL's `~/.bashrc`)

Differences from the Pi:

- **Ports are Windows COM ports** (e.g. `COM9`) — `arm ports` shows COM ports, `arm name COM9 left`
  Found automatically from the arm name on the board, as on the Pi · unnamed boards: `arm identify` or `arm name COMx left|right`
  or force a port: `LEFT_TEENSY=COM9 arm start left`
- `arm start` starts a **serial bridge** for you: Windows opens the COM port directly → TCP → WSL sees it as `/tmp/ttyV_left` `/tmp/ttyV_right`
  (~1.3 ms latency per cycle) — closing `arm start` with Ctrl+C closes the bridge too · if a window hangs/was killed, run `arm off`
- `arm start sim` = both arms simulated (no boards needed) — for trying programs/setting poses, replaces `run_dual_sim.bat`
- `arm moveit` opens RViz **empty** (on purpose — loading the config at startup on WSLg stops mouse clicks from working) →
  **File > Open Config** → `/mnt/c/Users/User/Desktop/ar4/ar4_ws/install/ar_dual/share/ar_dual/config/dual_moveit.rviz`
  · RViz minimized and won't reopen / shows `[WARN:COPY MODE]` → close all WSL windows and run `wsl --shutdown` in PowerShell
- No `arm remote` (the remote connects to the Mega on the Pi)
- `arm calibrate` runs step by step, in the same order as on the Pi (`LEFT_CAL_ORDER` / `RIGHT_CAL_ORDER` in `scripts/arm.sh`)

```bash
# WSL window 1
arm ports
arm calibrate left
arm start              # or arm start left / arm start sim
# WSL window 2
arm player
# WSL window 3
arm moveit
arm teach left act1
arm run pick2
```

The pose file on the PC (`ar4\ar4_ws\src\ar_program\config\programs.yaml`) is a different file from the one on the Pi —
`scripts/sync_to_pi.sh` won't overwrite the Pi's file once poses were taught there — it lists it instead; bring it back with
`bash scripts/pull_site_data.sh`, commit, then sync (details: docs/PI_DOCKER.md)

Old-style sim (without `arm`): double-click `C:\Users\User\Desktop\ar4\run_dual_sim.bat` — it opens 3 windows for you

---

## 7. Full commands (if the `arm` command doesn't work)

Enter the container first in every window: `docker exec -it humanoi_ros bash`

```bash
# find ports / name boards (the arm system must be off)
ros2 run ar_dual ar_ports.py --list
ros2 run ar_dual ar_ports.py                 # prints left=<port> right=<port>
ros2 run ar_dual ar_ports.py --identify
ros2 run ar_dual ar_ports.py --dir <port> 000010
# calibrate (one arm at a time)
ros2 run ar_dual ar_calibrate.py <arm_port> --arm left --step 2 6 5 4 3 1
# start the dual-arm system (left_hw/right_hw = real | mock)
ros2 launch ar_dual dual_hardware.launch.py left_port:=<left_port> right_port:=<right_port> left_hw:=real right_hw:=real
# program player
ros2 launch ar_program arm_program.launch.py speed:=0.19
# send commands
ros2 topic pub --once /arm/run std_msgs/msg/String "{data: pick2}"
ros2 topic pub --once /arm/run std_msgs/msg/String "{data: '@right:rest'}"   # = arm goto right rest
ros2 topic pub --once /arm/stop std_msgs/msg/Empty "{}"
ros2 run ar_program teach --list
ros2 run ar_program teach --show pick2
ros2 run ar_program teach <pose_name> --arm left
ros2 run ar_program teach --program pick2 rest/rest act1/- wait=1.0 -/act2
ros2 run ar_program teach --delete <pose_name> --arm right
ros2 run ar_program teach --delete-program pick2
```

MoveIt (outside the container, on the Pi desktop): `bash ~/Humanoi/scripts/arm_moveit.sh`

The `arm` command is `~/Humanoi/scripts/arm.sh` (alias in the Pi's `~/.bashrc`)
