# AmazingHand — operation guide and status

Updated 21 Oct 2026 · 8-servo right hand mounted on the end of the left arm (left_link_6), used in the rock-paper-scissors game ([RPS_GAME.md](RPS_GAME.md))

## Summary

| | |
|---|---|
| **Working** | Hand control from ROS on the Pi, power check before moving, baud auto-detect, all game gestures (rock, paper, scissors, wind-up, thumbs-up, two fingers, finger wag), finger-by-finger calibration tool, **custom hand gesture teaching** (`arm hand-teach`: jog / bend by hand, then save) usable in `arm program` / `arm hand` / games |
| **Blocked** | Finger free play, servo horns probably mounted several teeth off (close/open may hit the servo end stop), calibration not finished, servo limits read from EEPROM not yet verified against the real hand |
| **Now** | Hand board plugged into the Pi (21 Oct afternoon — left arm + Nano + hand) |

---

## 1. Hardware

| Part | Details |
|---|---|
| Hand | AmazingHand (AliExpress kit) **right hand**, 4 fingers |
| Servos | Feetech SCS0009 × 8 (model 1284), factory limits raw 20–1003 ≈ ±144° |
| IDs | Index 1-2 · middle 3-4 · ring 5-6 · thumb 7-8 (first of each pair = a, second = b) |
| Adapter board | Waveshare Bus Servo Adapter (A) — CH343 USB `1a86:55d3` serial `5B91044327` · jumper on **B** (USB) |
| Port on the Pi | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B91044327-if00` (the game finds it from the USB ID) |
| Baud | Currently **250000** (vendor default) — was set to 1 Mbps on 29 Sep, but on 20 Oct it was found back at 250000 by itself |
| Power | **6 V ≥3 A** supply into the board's power input → 5.1–5.4 V at the servos (the board drops ~0.8–1 V) |

**Power rules:** servos **must not exceed 7.4 V** · the board is labeled for 9–12.6 V but passes power straight to the servos, so **don't use that** · 5 V is not enough
(servos only get 3.9–4.3 V, below the 4.5 V they need to run) · measure the board's V–G terminals with a meter before plugging in the hand every time you change the supply

**Connection:** 6 V supply → board · jumper B · board USB → Pi · only one program can open the port at a time (game / calibration tool / Windows tools)

---

## 2. How the software works

Package `ros2_ws/src/humanoi_games` (runs in the `humanoi_ros` container on the Pi)

### amazinghand_node — hand controller (the only thing that opens the hand port)

On connect it runs these steps in order; if any step fails = **no torque, no motion**, and the reason is logged:

1. Find the port from the board's USB ID
2. Auto-detect baud (try 1 Mbps first, then the others — read-only)
3. All 8 servos must respond, each with **4.8–7.4 V** supply
4. Read the angle limits from each servo's EEPROM (unreadable/odd values = use ±144° and warn)
5. Command each servo to hold its current position first, then enable torque (no finger jerk)

ROS topics:
- `/hand/gesture` (sub) gesture name, or `relax` = release torque · a new command immediately interrupts any animated gesture in progress
- `/hand/status` (pub) `ready` · `gesture:<gesture>` · `relaxed` · `error:<reason>`

Targets beyond a servo's limits are clamped to the limit (with a log warning) · stopping the node = torque off on all servos (fingers go limp into a fist)

### How finger angles work

Each finger has 2 servos: **counter-rotating = curl/extend**, **co-rotating = tilt/spread**

```
servo a = curl + tilt + extra spread        servo b = -curl + tilt + extra spread      (degrees)
```

Per-finger calibration values: **fully open** (curl when open), **fully closed** (curl when closed), **tilt** (to make the finger straight)

### Hand gestures (`hand_poses.py`)

| Gesture | Index | Middle | Ring | Thumb | Used when |
|---|---|---|---|---|---|
| `rock` | fully closed | fully closed | fully closed | fully closed | Robot throws rock |
| `paper` | fully open | fully open | fully open | fully open | Robot throws paper / game ends |
| `scissors` | open + spread 25° | open − spread 25° | fully closed | fully closed | Robot throws scissors |
| `windup` wind-up | half | half | half | half | During "rock, paper..." |
| `like` thumbs-up | fully closed | fully closed | fully closed | fully open | Robot loses |
| `point` | fully open | fully closed | fully closed | fully closed | Finger wag |
| `victory` (animated) | scissors ↔ closed 3 times | | | | — (no longer used by the game) |
| `nonono` (animated) | point, then wag ±35° 3 times | | | | Robot wins / player's hand not seen |
| `rockon` 🤘 | open + spread 15° | fully closed | open − spread 15° | fully closed | Programs (greeting) |
| `two` / `three` | fully open | fully open | closed / open | fully closed | Counting |
| `count` (animated) | fist → 1 → 2 → 3 → 4 (thumb last), 0.45 s each | | | | Programs (greeting) |
| `ripple` (animated) | open hand, each finger dips half way in turn index → thumb → index | | | | Programs (greeting) — while the arm waves |
| `beckon` (animated) | point, then index curls in and out 3 times ("come here") | | | | Programs (greeting) |

### hand_calibrate — finger-by-finger calibration

```bash
arm hand-calibrate            # close the game first (same port)
arm hand-calibrate --reset    # start over from the demo values (old file is renamed to .bak-<time>)
```

On start it prints the baud and the limits read from every servo, then goes one finger at a time (the other fingers stay closed):

1. **Fully open pose** (start here): `+` / `-` open more/less · `l` / `r` tilt until the finger is straight
2. Press `c` → **fully closed pose**: `+` / `-` until the fingertip just touches the palm (servo keeps whining = too far, press `-`)
3. Press `n` → next finger (saves for you) · `q` save and quit · `x` quit without saving · numbers work too, e.g. `+5`

The prompt shows the current values and the actual servo angles, e.g. `[index · fully closed] open -94 · close +112 · tilt -20 · servo ID1 +92 ID2 -132`
If a change is refused it shows the numbers, e.g. `servo ID2 needs -150° but can only turn -144..+144°`

Values are stored in `/humanoi_ws/src/humanoi_games/config/middle_pos.json` (on the Pi = `~/Humanoi/ros2_ws/src/...`)
— the game loads it on start (restart the game after calibrating) · old-format files (middle_pos) are converted automatically without changing the gestures · no file = gestures match the Pollen demo

### hand_teach — teach your own hand gestures (`arm hand-teach`)

If the gestures computed from the calibration don't look good → set each finger yourself, like teaching a robot, then save it under a gesture name

```bash
arm hand-teach                # on the Pi · close arm player / arm rps / arm hand-calibrate first (same hand port)
```

| Type | Action |
|---|---|
| `1` `2` `3` `4` | Select finger index / middle / ring / thumb · `0` = all fingers |
| `+` / `-` | Close / open the selected finger 5° (`+10` = 10°) |
| `l` / `r` | Tilt the selected finger 5° (`l10` = 10°) |
| `free` | Release the selected finger so it goes limp — **bend it by hand** |
| `hold` | Lock released fingers where you bent them (`save` / jogging also lock them) |
| `load <name>` | Load a gesture (built-in or taught) to keep editing — moves at playback speed, so you see how it will look in `arm hand` / the game |
| `save <name>` | Save the current gesture · names use a-z 0-9 _ |
| `list` · `del <name>` · `q` | List taught gestures · delete · quit (fingers go limp) |

- Starts from whatever gesture the hand is holding at launch · the prompt shows `index curl +20 tilt +4` for the selected finger (`(free)` = finger is limp)
- **Same name as a built-in gesture** (`rock` `paper` `scissors` `point` `like` `windup` `victory` `nonono` `fist` `rockon` `two` `three` `count` `ripple` `beckon`) = **replaces the built-in** everywhere, including the rock-paper-scissors game · `del` that name = back to the computed gesture · taught `victory` / `nonono` / `count` / `ripple` / `beckon` are static gestures
- New names (e.g. `ok`, `wave1`) can be used in `arm program` / `arm hand` right away · a gesture still used in a program can't be deleted
- Stored in `programs.yaml` (`hand_poses` section — raw servo degrees for IDs 1-8), the same file as the arm poses · `arm list` shows them too
- The hand controller rereads the file on every command — after teaching more gestures there's **no need to restart** `arm player` / the game
- Taught gestures are servo degrees for **this particular hand** — if you remount a servo horn or swap hands, reteach them (independent of the calibration values)
- At the servo's travel limit (±143) = stops at the limit and warns
- **Finger can't go further** (hits the palm / another finger / mechanical end) = warns `! finger blocked: ring ID5 stuck at +70 (commanded +90)` and holds where it got to — so a `save`d gesture is one the finger can really reach; once you see the warning, **don't keep pushing**
- Why stop pushing: the servo is configured so that load above 80% for a long time = **it cuts its own torque** (unloading condition — read from the servo on 21 Oct); that finger then stays limp for every gesture after that, so gestures look random · the hand controller (`arm player` / game) checks the same thing on every gesture: it re-enables torque before each gesture, and any finger that can't reach is held where it is, with a warning naming the gesture in the player window
- Fingers hit the palm at about index 106, middle 116, ring 98, thumb 122 (measured 29 Sep relative to the demo center values) — the `curl` numbers shown are raw servo angles, not finger angles, and each finger's zero is different, so go by the real finger

### Using the hand in arm programs (`arm program`)

`arm player` also starts the hand controller (never run it together with `arm rps` — they use the same arm and hand port), and program steps can include hand gestures:

```
arm program <name> <left arm>/<right arm>[/<left hand>[/<right hand>]] ...     (- = don't move, wait=seconds = wait)
```

Hand gestures: `rock` `paper` `scissors` `point` `like` `windup` `victory` `nonono` `fist` `rockon` `two` `three` `count` `ripple` `beckon` `relax` + your taught gestures (`arm hand-teach`)

```bash
arm player                                       # window 2 (includes the hand controller) · nohand = no real hand attached
arm hand rock                                    # try a hand gesture directly
arm program grab act1/- -/-/rock act2/-/paper    # arm to act1 → hand closes → arm to act2 while opening the hand
arm show grab                                    # table has left hand / right hand columns
arm run grab
```

- Arm and hand in the same step **move together** — if you want the arm to arrive first and then the hand to close, split it into two steps (`act1/-` then `-/-/rock`)
- The next step waits until the arm arrives and the hand gesture finishes (static gestures 0.6 s, `victory` / `nonono` 1.8 s, `ripple` 1.9 s, `count` 2.0 s, `beckon` 2.4 s)
- The **right hand** slot is ready for a second hand (topic `/right_hand/gesture`) — there's no second hand yet, so it warns and skips
- Old programs (`<left arm>/<right arm>`) work as before · in `programs.yaml` a step looks like `{left: act1, right: still, left_hand: rock}`

### Commanding the hand directly (testing)

```bash
docker exec -it humanoi_ros /entrypoint.sh ros2 run humanoi_games amazinghand_node
docker exec humanoi_ros /entrypoint.sh ros2 topic pub --once /hand/gesture std_msgs/msg/String "{data: paper}"
```

Windows tools (`Desktop\AmazingHand\tools\`, used when the hand is plugged into the PC): `scan_servos.py` (read-only, checks power),
`relax.py`, `find_limits.py`, `finger_test.py` — they default to 1 Mbps, so **you currently need `--baud 250000`**

---

## 3. Open issues

| # | Issue | Effect | Fix / status |
|---|---|---|---|
| 1 | **Finger free play** (found 20 Oct) | Finger positions aren't repeatable; still unstable after calibration | Tighten the servo horn screws and finger linkage joints (hand power off) **before** calibrating — software can't fix this |
| 2 | **Servo horns probably mounted several teeth off** | This hand's straight pose differs a lot from the reference hand (middle finger needs ~57° back-curl, index needs over 30° of tilt), leaving little servo travel — close/open may hit the end stop before the finger gets there, e.g. index tilt −20 → servo ID2 hits its limit at about close +123 | Permanent fix: remount the horns on the right tooth (18° per tooth), and the calibration values will return to near 0 · compensated in software for now |
| 3 | **Calibration not finished** | Latest file (20 Oct 16:26) = straight pose for all fingers + fully closed for the index only · values from the later round (index open −94 / close +112 / tilt −20) were **not saved** | Fix item 1 first, then recalibrate all 4 fingers (`--reset` is fine) |
| 4 | ~~Servo limits read from EEPROM not yet verified~~ | 21 Oct: read −144..+144 on every servo of the real hand (rustypot 1.13.1 reads correctly) | ✓ Closed · but these are servo limits, not finger limits — the fingers always hit something before the limit (see hand_teach) |
| 5 | **Baud reverts by itself** (1 Mbps → 250000) | Windows tools set to 1 Mbps can't connect | Node/tools on the Pi auto-detect · on Windows pass `--baud 250000` · cause still unknown |
| 6 | **Scissors/point/finger-wag gestures use the demo's fixed spread angles** (±25°, ±15°, ±35°) | May not look good on this hand | Tune in `hand_poses.py` after calibration is done |
| 7 | **Calibration file exists only on the Pi**, owned by root, not in git | Lost if the SD card dies | Back it up yourself / pull it back to the PC before committing (like programs.yaml) — syncing from the PC doesn't overwrite this file |
| 8 | **Libraries installed into the running container** (rustypot 1.13.1, mediapipe) | Lost when the container is recreated | `docker/Dockerfile` already has this layer — rebuild the image when there's time (manual install commands are in RPS_GAME.md) |
| 9 | **Pi USB ports are full** (4 ports) | Can't use both arms + hand + camera at once | Powered USB hub · during the game: left arm + Nano + camera + hand = exactly 4 ports |
| 10 | Hand mount position/angle in the URDF is still a guess | Only affects the RViz view / MoveIt collision checks | Measure it and fix in `ar_dual/urdf` |

---

## 4. Progress

| Date | |
|---|---|
| 25 Sep | Unboxed: servos are SCS0009 (the bundled YB-MFV02 board can't be used — it's a PWM board) |
| 29 Sep | Got the Waveshare adapter · all 8 servos, IDs 1–8 · fixed voltage drop (new supply) · set baud to 1 Mbps · wrote tools (scan, relax, wiggle, finger_test, find_limits, calibrate, rc_jog) · ran the Pollen demo · measured finger-to-palm angles (index 106, middle 116, ring 98, thumb 122 relative to the demo center values) · hooked up a phone camera so the hand mirrors gestures (`Fun thing\robot_hand.py`) |
| 20 Oct | Moved the hand to the Pi · wrote `amazinghand_node` (power check, baud auto-detect — found 250000) · rock-paper-scissors game works with the real hand · loose fist for wind-up, full fist for rock · calibration tool on the Pi (revised several times from real use: range widened to ±60°, reset option, reduced to fully open/fully closed/tilt, limits read from the servos, actual servo angles shown) |
| 21 Oct | Hand gestures in arm programs (`arm program` slots 3-4, `arm hand`) · hand in RViz + right hand (mirrored left) · **`arm hand-teach`** custom gesture teaching (jog / release fingers to bend by hand), a name matching a built-in = replaces it · first teaching round (wave rock scissors point like) looked random afterwards: gestures pushed fingers past where they could go (middle/ring reached ±143 = servo limit) → servos cut their own torque · added blocked-finger detection (stop pushing + warn) both while teaching and during playback, `load` at playback speed, torque re-enabled on every gesture |
| Next | Reteach the 5 first-round gestures (`load` one at a time → edit → `save` under the same name), then teach `paper` `windup` too · tighten loose fingers → plug the hand back into the Pi → open `arm hand-calibrate` and check the limits line → calibrate all 4 fingers → try it in the game → tune scissors/point if needed · long term: remount the servo horns |

---

## 5. Related files

| File | |
|---|---|
| `ros2_ws/src/humanoi_games/humanoi_games/amazinghand_node.py` | Hand controller |
| `ros2_ws/src/humanoi_games/humanoi_games/hand_poses.py` | Hand gesture table + angle formulas |
| `ros2_ws/src/humanoi_games/humanoi_games/hand_calibrate.py` | Calibration tool |
| `ros2_ws/src/humanoi_games/humanoi_games/hand_teach.py` | Custom hand gesture teaching |
| `ar_program/config/programs.yaml` (on the Pi), `hand_poses` section | Taught hand gestures |
| `ros2_ws/src/humanoi_games/config/middle_pos.json` (on the Pi) | Calibration values |
| `docs/RPS_GAME.md` | Rock-paper-scissors game |
| `Desktop\AmazingHand\HANDOFF.md`, `Desktop\AmazingHand\tools\` | September work on Windows + tools |
| `Desktop\AmazingHand\repo\` (cad, PythonExample) | Original Pollen material |
