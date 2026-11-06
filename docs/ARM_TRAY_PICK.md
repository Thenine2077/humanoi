# AR4 arm + camera-guided tray pick — status 26 Oct 2026

Summary of the system currently in use: joint zero trim (numbers in programs = true angles), shortcut grasp-pose teaching for the tray,
and a tray picker driven by what the camera sees — all running on the Pi (`arm ...`), code in this repo + `humanoi-ar4-arm`

## 1. Joint zero trim (zero trims)

Joint positions come from counting steps from the limit switches (no encoders), so the counted values were off from the true angle by several degrees per joint
Fixed on the board: firmware **AR4_ROS2_seq v3** stores the trims in EEPROM — reported angle = counted angle + trim,
commanded angles have the trim subtracted before moving · calibration / rest pose / actual range of motion are unchanged

| Arm | Reading when leveled with a spirit level (J1..J6) | Trim on the board |
|---|---|---|
| Left | 7, 2, 0, 7, −19, −15 | −7, −2, 0, −7, +19, +15 |
| Right | 6, 12, 0, 3, 14, −15 | −6, −12, 0, −3, −14, +15 |

How to measure: level the joint with a spirit level and read the value r in the program → trim = **−r**

- All values live in one place: `ar4_ws/src/ar_dual/config/zero_trims.yaml` (repo `humanoi-ar4-arm`)
  - Joint limits in the model / ros2_control / `ar_program` shift by these values (actual range of motion stays the same)
  - `after_calibrate`: after `arm calibrate`, J1, J2, J4, J5, J6 continue to the straight pose (0°) — the rest pose in MoveIt is this pose too
- `arm zero <left|right>` writes the values from the file to the board · `arm start` refuses to start if the board doesn't match the file
- **Reflashing a board = EEPROM wiped** (arm name, motor directions, trims) → restore the name (`ar_ports.py --name <port> left`)
  then `arm zero <arm>` · no recalibration needed if the board wasn't rebooted
- Changing a trim = that arm's taught poses must shift to match (all joints together, saved once), otherwise existing poses go to the wrong place

## 2. Camera-guided tray pick

Tray 26.5×23.5×10 cm, 1×1 cm handles on the long sides · ArUco marker id 1, 120 mm, stuck in the middle of the tray floor
(`docs/calibration/aruco_tray_id1_120mm.pdf`) · Astra Pro camera under the chin

![View from arm tray: tray + marker, position, stability](calibration/tray_detector_view.jpg)

```
arm start left        arm system
arm player            hand controller (fingers tray_grip0 / tray_grip)
arm tray              camera + tray finder (/tray/pose)
arm tray-teach        teach (once)
arm tray-pick         pick
```

### Teach — `arm tray-teach` (the "shortcut" method)

No need to know the camera position: it uses only the camera's orientation relative to the arm + real taught grasp poses, then shifts the hand by however far the tray moved

1. **Touch poses, 4–6 times (Enter)**: the fingertip touches the same spot on the tray, **with the wrist at the same angle every time** (in RViz drag only the translation arrows)
   Between touches, move the tray 3–7 cm in two directions without rotating it → gives the camera orientation relative to the arm (touches where the wrist/tray rotated are dropped automatically)
2. **Real grasp pose (g)**: tray in its normal position, fingers in `tray_grip` holding the tray handle · teaching more with the tray moved = wider coverage,
   and shows how many mm pose 2 predicted from pose 1 is off (the real accuracy)
3. **w** saves `humanoi_description/config/tray_grasp_left.yaml`

Current result: 5 touch poses, camera orientation varies ±3.9° · 2 grasp poses — pose 2 predicted from pose 1 is off by **5.5 mm** (tray moved 32 mm, rotated 3°)

### Pick — `arm tray-pick`

`Enter` shows the plan (no motion yet) → `y` pick · `r` put it back where it was · `h <cm>` raise/lower the grasp point (saved to the file) · `q` quit ·
Ctrl+C while the arm is moving = stop

1. Fingers `tray_grip0` → 2. wrist moves to wait 8 cm above the grasp point → 3. straight-line descent perpendicular to the tray floor → 4. fingers `tray_grip`
→ 5. straight-line lift, then hold

- Grasp point = taught grasp pose (the one whose tray position is closest) + camera orientation × (marker now − marker at teach time), wrist at the same angle
- IK is computed in-house from the arm model the system uses (`humanoi_vision/arm_chain.py`), no MoveIt needed · FK is checked against TF every time
- Won't pick when: the tray is more than 8 cm from the taught pose / rotated more than 4° · the wrist starts below the approach point · the program player is playing · no hand controller
- Lifts straight up with the wrist angle fixed; J5 folds until it hits its limit → lift/approach only as far as it can reach (currently ~9–10 cm); below 4 cm it won't pick
- `grasp_offset_up` = 0.5 cm (the first real pick gripped slightly too low) — saving again with `tray-teach` doesn't clear this value

Tested on the PC with simulated arms (ar_dual mock + real controllers): wrist reaches the computed grasp point within 0.05 mm,
straight-line descent deviates < 0.1 mm · first real pick on 26 Oct succeeded

## 3. Not done yet / notes

- **Can't compensate for a rotated tray** (the shortcut method doesn't know the camera position) — place the tray square (make a stop/tape marks on the table)
- `camera_to_left_arm.yaml` on the Pi is an old, wrong result (22 Oct) — the picker doesn't use it, but `/tray/pose_arm` and the camera position in RViz
  still use this file
- Right arm: v3 flashed + trims set, grasp pose not taught yet · right hand (board 5B91030501): the hand controller still supports only one hand
- Point B (carry and place) is on hold — limited space
- The arm is heavily loaded when reaching far (the J1 belt has slipped before) — speeds are set low: joints 0.15 rad/s, straight lines 0.06 rad/s, acceleration 0.08 rad/s²

## Key files

| Where | File |
|---|---|
| Humanoi | `ros2_ws/src/humanoi_vision/humanoi_vision/{tray.py, tray_detector.py, tray_teach.py, tray_pick.py, arm_chain.py}` |
| Humanoi | `ros2_ws/src/humanoi_description/config/{tray_grasp_left.yaml, tray_teach_left.captures.npz}` (teaching data from the Pi) |
| Humanoi | `scripts/arm.sh` (`tray`, `tray-teach`, `tray-pick`, `zero`, `calibrate --arm`) |
| ar4 | `firmware/AR4_ROS2_seq/AR4_ROS2_seq.ino` (v3, `JZ` command) · hex: `C:\ar4_fw\AR4_ROS2_seq\AR4_ROS2_seq_v3.hex` |
| ar4 | `ar4_ws/src/ar_dual/config/zero_trims.yaml`, `scripts/{ar_zero.py, ar_calibrate.py}`, `urdf/*.xacro` |
| ar4 | `ar4_ws/src/ar_program/config/programs.yaml` (taught poses/programs — the live copy is on the Pi, copy it back before committing) |
