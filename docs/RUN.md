# RUN — test commands (cheat sheet)

Every WSL window starts with:
```bash
wsl -d Ubuntu-24.04
cd /mnt/c/Users/User/Desktop/Humanoi/ros2_ws && source install/setup.bash
```

---

## 1. Sim only (M1 / M2)

**WSL 1**
```bash
ros2 launch humanoi_description sim.launch.py
```
**WSL 2**
```bash
ros2 run humanoi_teleop keyboard_teleop
```
(measure odom: `ros2 run humanoi_teleop square_drive --ros-args -p use_sim_time:=true`)

---

## 2. Attach the Arduino to WSL (required every time before talking to the Mega)

**PowerShell (Windows):**
```
usbipd list
usbipd bind --busid 1-8      # once is enough, skip if already done
usbipd attach --wsl --busid 1-8
```
- `not shared` → run `usbipd bind --busid 1-8` first
- To upload a new sketch from the Arduino IDE → `usbipd detach --busid 1-8` first, then attach again after uploading
- Check in WSL: `ls /dev/ttyACM*`

---

## 3. Motor only — 1 motor (M3)

sketch: `firmware/relay_motor_mega/` · `RELAY_ACTIVE_LOW = true`

**WSL 1**
```bash
ros2 run humanoi_base relay_bridge --ros-args -p port:=/dev/ttyACM0 -p protocol:=single
```
**WSL 2**
```bash
ros2 run humanoi_teleop keyboard_teleop
```

---

## 4. Motors only — 4 mecanum wheels (M3b / Step D)

sketch: `firmware/relay_motor_mega_4wd/` · `RELAY_ACTIVE_LOW = true`

**WSL 1**
```bash
ros2 run humanoi_base relay_bridge --ros-args -p port:=/dev/ttyACM0 -p protocol:=mecanum4
```
**WSL 2**
```bash
ros2 run humanoi_teleop keyboard_teleop
```
**WSL 3 (watch the commands)**
```bash
ros2 topic echo /motor_command
```

---

## 5. Gazebo + 4 motors together (M4 / Step E)

**WSL 1**
```bash
ros2 launch humanoi_base sim_and_motor.launch.py
```
**WSL 2**
```bash
ros2 run humanoi_teleop keyboard_teleop
```

---

## 6. Check mecanum mixing without a board (dry-run)

**WSL 1**
```bash
ros2 run humanoi_base relay_bridge --ros-args -p port:=none -p protocol:=mecanum4
```
**WSL 2** `keyboard_teleop` · **WSL 3** `ros2 topic echo /motor_command`

---

## 7. SLAM mapping (M6)

**WSL 1** `ros2 launch humanoi_description sim.launch.py world:=room rviz:=true`
**WSL 2** `ros2 launch humanoi_nav slam.launch.py`
**WSL 3** `ros2 run humanoi_teleop keyboard_teleop`  → drive around the whole room
**WSL 4** `ros2 run nav2_map_server map_saver_cli -f src/humanoi_nav/maps/room --ros-args -p use_sim_time:=true`

---

## 8. Nav2 to a goal — sim only (M7)

**WSL 1** `ros2 launch humanoi_description sim.launch.py world:=room rviz:=true`
**WSL 2** `ros2 launch humanoi_nav nav2.launch.py`
RViz: Fixed Frame → `map` → **2D Goal Pose**, click the destination

---

## 9. Avoiding obstacles not in the map — sim only (M8)

New world `room_obstacle` = the original `room.sdf` + a red box `box_new` at (2.3, 0.3) that is **not in `maps/room.pgm`**
(the map was built from `room.sdf` before this box was added), blocking the straight line from the spawn point (0,0) toward +x

**WSL 1**
```bash
ros2 launch humanoi_description sim.launch.py world:=room_obstacle rviz:=true
```
**WSL 2** (still uses the original map — no need to redo SLAM)
```bash
ros2 launch humanoi_nav nav2.launch.py
```
RViz: Fixed Frame → `map` → if the position is off, confirm it at (0,0) with **2D Pose Estimate** first →
**2D Goal Pose**, click a point on the far side of the box (e.g. x≈3.5, y≈0)

What you should see:
- The first global path heads straight at the box (because the static map doesn't know about it)
- Once `/scan` sees the box → the global costmap marks that spot as an obstacle (black/purple inflation in RViz) →
  the planner replans (every ~1 s per the default BT) → the path bends around the box
- The robot follows the new path around the box to the goal without hitting it

If the path doesn't go around (drives straight into it), check:
- Is `/scan` actually showing in RViz (topic `LaserScan` → `/scan`, Fixed Frame must have no error)
- Local/global costmap displays are enabled in `view.rviz`
- inflation_layer/obstacle_layer loaded from `nav2.yaml` successfully (see the log when controller_server/planner_server start)

**Don't** run `map_saver_cli` over `maps/room.pgm` in this world — the new box must not be in the map, or the M8 test is meaningless

---

## 9b. A person walking across the path while the robot drives to a fixed goal (M8 extra — dynamic obstacle)

Unlike section 9, the obstacle isn't there from the start — it simulates a "person" (orange cylinder `walker`)
standing off the path, then commanded to walk across the path mid-route while the robot drives to a goal that's already set
New world `room_walker` — the original obstacles (box_1/box_2/pillar) match the map exactly, so the original map works as is

**WSL 1**
```bash
ros2 launch humanoi_description sim.launch.py world:=room_walker rviz:=true
```
**WSL 2**
```bash
ros2 launch humanoi_nav nav2.launch.py
```

**In RViz:** Fixed Frame → `map` → (if the position is off) 2D Pose Estimate at (0,0) → **2D Goal Pose**,
click a fixed goal, e.g. x≈4.0, y≈0 (the robot starts driving along the still-clear path)

**WSL 3** — make the walker cross back and forth automatically with the `walker_patrol` node
(walks north along +y across the path at x≈2.0, then back along -y, alternating in a loop — no need to command it by hand each time):
```bash
ros2 run humanoi_teleop walker_patrol
```
Loops forever until Ctrl-C (it stops the walker automatically before exiting), or set the number of loops/speed/distance yourself:
```bash
ros2 run humanoi_teleop walker_patrol --ros-args -p loops:=3 -p speed:=0.6 -p pause:=1.5
```

What you should see: at first the robot drives straight to the goal along the original path; when `/scan` sees the walker step into the way,
the local/global costmaps update immediately (marking where the walker is at that moment as an obstacle) → the robot slows/stops, or
the BT replans around it; once the walker has passed, the costmap clears that spot (clearing from the scan) → the robot goes back to
its normal path and continues to the original goal (no new goal needed) — this repeats every time the walker crosses

**Note:** the `walker` link is now `kinematic` (fixes the old problem of it toppling over when stopped suddenly,
because it's tall and thin and was a full dynamic rigid body); if you just updated the file, run `colcon build` again first

---

## 10. Nav2 + real motors following along (extra — connecting real hardware to the already-tested Nav2)

sketch: `firmware/relay_motor_mega_4wd/` · usbipd attach first

**PowerShell** `usbipd list` → `usbipd attach --wsl --busid <X>`
**WSL 1** `ros2 launch humanoi_description sim.launch.py world:=room rviz:=true`
**WSL 2** `ros2 launch humanoi_nav nav2.launch.py`
**WSL 3** `ros2 run humanoi_base relay_bridge --ros-args -p port:=/dev/ttyACM0 -p protocol:=mecanum4`
RViz: Fixed Frame → `map` → **2D Goal Pose**

Nav2 → `/cmd_vel` → both the robot in Gazebo and the 4 real motors (lift the wheels off the floor!)

---

## Keyboard keys

`w`/`s` forward-back · `a`/`d` strafe left-right · `q`/`e` rotate · `space` stop · `z`/`c` adjust speed

## Quick troubleshooting

| Symptom | Fix |
|---|---|
| `Package not found` | You haven't run `source install/setup.bash` |
| `/dev/ttyACM0` permission denied | `sudo usermod -aG dialout $USER`, then `wsl --shutdown` and reopen |
| All relays on while idle | `RELAY_ACTIVE_LOW = true` in the sketch |
| Can't upload the sketch | `usbipd detach --busid 1-8` to give the port back to Windows first |
| After `wsl --shutdown` | Run `usbipd attach` again |
| Robot disappears after pressing Reset in Gazebo | Normal — the robot is spawned afterwards (it's not in the world sdf), so Reset deletes it. Run `ros2 run ros_gz_sim create -topic robot_description -name humanoi -z 0.0` to spawn it back (no relaunch needed), then set 2D Pose Estimate again |
