# ROS 2 on the Raspberry Pi 5 (Raspberry Pi OS + Docker)

The Pi 5 (8GB) still runs its original Raspberry Pi OS (Debian 13 trixie), because the Hailo / YOLO work lives there
So ROS 2 Jazzy runs in a Docker container named `humanoi_ros` (Ubuntu 24.04 inside, same as WSL on the PC)

- Pi: `eitlaser@EIT-Raspberry-Pi-5.local` (use the hostname — the IP can change, e.g. after a board swap · log in with the SSH key from the PC)
- Code on the Pi: `~/Humanoi` (sent from the PC with `scripts/sync_to_pi.sh`)
- The container uses the host network (`network_mode: host`) and sees every USB port (`privileged` + `/dev`)
- The workspace `~/Humanoi/ros2_ws` is mounted as `/humanoi_ws` in the container: build once and it stays on the Pi permanently

## Daily use (on the Pi)

```bash
cd ~/Humanoi
docker compose up -d            # start the container (already set to start automatically after reboot)
docker exec -it humanoi_ros bash  # enter the container to use ros2
docker compose down             # stop
```

Inside the container:

```bash
cd /humanoi_ws
colcon build --symlink-install   # build after code changes
source install/setup.bash
ros2 topic list
```

## Edit code on the PC, then send it to the Pi

```bash
bash scripts/sync_to_pi.sh --dry-run             # on the PC (Git Bash / WSL): what would change, nothing sent
bash scripts/sync_to_pi.sh                       # send
ssh eitlaser@EIT-Raspberry-Pi-5.local 'docker exec humanoi_ros /entrypoint.sh bash -c "cd /humanoi_ws && colcon build --symlink-install"'
```

**Robot data is protected.** Files written or tuned on the robot — taught poses, zero trims, hand and camera
calibration, routes (list: `scripts/site_data.txt`) — are never overwritten if they changed on the Pi since the last sync.
The sync lists them instead. Bring them back to the PC and commit, then sync again:

```bash
bash scripts/pull_site_data.sh                   # Pi -> PC (Humanoi + ../ar4), then git diff / commit
bash scripts/sync_to_pi.sh --push-data           # only if the PC copy should win (Pi copies saved in ~/Humanoi/backups/sync-*)
```

- The sync writes `~/Humanoi/DEPLOYED_VERSION` (commit of both repos) — `arm status` / `arm check` show it
- On the Pi: `arm backup` = snapshot of those files (`~/Humanoi/backups/site-*.tar.gz`) · `arm report "what happened"` =
  one file with check, status, logs, tmux windows and robot data, to copy to the PC when something goes wrong
- Tests: `python tools/site_data_test/test_site_data.py`

## Driving the real base from ROS (Mega plugged into the Pi)

The Mega must run `firmware/humanoi_base_mega` (ROS + remote can take over at any time) — the remote must be on and ARMed (SWA up, then down) before the wheels listen to ROS

```bash
# in the container — opening the port by its by-id name avoids mixing it up with the hand board (the CH343 also shows up as ttyACM)
ros2 run humanoi_base relay_bridge --ros-args -p port:=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0042_858303033393517150C0-if00
# another window in the container
ros2 run humanoi_teleop keyboard_teleop
ros2 topic echo /motor_state --field data   # see the STATE:/MODE: replies from the Mega
```

Tested 2026-10-12 (motor power disconnected, listening to the relays): w/s/a/d/q/e gave `FFFF` `BBBB` `BFFB` `FBBF` `BFBF` `FBFB`, matching the formula ·
remote off/SWA up = ROS can't command · moving a stick = the remote takes over, released for 0.7 s = control returns to ROS

## Mapping with the real lidar (no encoders yet)

```bash
# in the container — lidar + rf2o (laser odometry) + slam_toolbox in one command
ros2 launch humanoi_nav real_slam.launch.py
# save the map
ros2 run nav2_map_server map_saver_cli -f /humanoi_ws/src/humanoi_nav/maps/real_room
```

- rf2o has no apt package for Jazzy — cloned `MAPIRlab/rf2o_laser_odometry` (branch ros2) into `ros2_ws/src` and it builds (uses ~18% of one CPU core)
- Foxglove: Display frame = `map`, enable `/map` + `/scan`
- STL-19P lidar on the Pi = `/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0`

## AR4 arm: playing preset poses (Teensy plugged into the Pi)

> For daily use, use the `arm` shortcut CLI (e.g. `arm start`, `arm run demo`) — guide: [AR4_ARM_COMMANDS.md](AR4_ARM_COMMANDS.md)

The source of the `ar_description` `ar_hardware_interface` `ar_program` packages is on the PC at `Desktop\ar4\ar4_ws\src`
`scripts/sync_to_pi.sh` copies them into `ros2_ws/src` for you (including ar_moveit_config + ar_gz_bringup for posing with MoveIt on the Pi screen — ar_mirror is not sent)
The image already includes ros2_control + ros2_controllers (added 2026-10-14)

Before use: the Teensy must run the ROS firmware (`C:\ar4_fw\AR4_ROS2\AR4_ROS2.ino`) — the HMI firmware doesn't work with ROS
Plug the USB straight into the Pi; no usbipd / TCP bridge needed as when running on WSL

```bash
# in the container — find the Teensy path first (starts with usb-Teensyduino)
ls /dev/serial/by-id/
# window 1: arm control (calibrate:=True if arm power was just switched on)
ros2 launch ar_hardware_interface ar_hardware.launch.py serial_port:=/dev/serial/by-id/<Teensy> calibrate:=True
# window 2: program player
ros2 launch ar_program arm_program.launch.py
# send a command / see the result / stop
ros2 topic pub --once /arm/run std_msgs/msg/String "{data: demo}"
ros2 topic echo /arm/done
ros2 topic pub --once /arm/stop std_msgs/msg/Empty "{}"
```

- Poses and programs are in `ros2_ws/src/ar_program/config/programs.yaml` — set poses in the sim on the PC, then sync them over
  (sync backs up the existing file on the Pi as `programs.yaml.bak` before every overwrite)
- No collision checking (like Move J in the HMI), but joint limits are checked for every pose before moving
- Tested on the Pi 2026-10-14 without an arm: build passes, teach finds the pose file, plugin registers,
  URDF generates, arm_program returns a clear error when there's no controller yet
- **Tested with the real arm on the Pi 2026-10-14:** `calibrate:=False` (arm already calibrated) + `speed:=0.2` → `demo:ok`,
  arm returned to the rest pose correctly. The Teensy is at `/dev/serial/by-id/usb-Teensyduino_USB_Serial_13173040-if00`

### Posing with MoveIt on the Pi screen (Raspberry Pi Connect)

RViz in the container can draw on the Pi's screen (network_mode: host + the `~/.Xauthority` cookie the script copies over)
Start the arm system first, then run this in a terminal on the Pi desktop (outside the container):

```bash
bash ~/Humanoi/scripts/arm_moveit.sh
```

In RViz: Joints tab to move the angles (or drag the ball at the arm tip) → Planning → **Plan & Execute = the real arm moves**
then `ros2 run ar_program teach <pose_name>` in the container — poses are stored in programs.yaml on the Pi
(pull it back to the PC before running sync_to_pi.sh, or it gets overwritten) · runs at ~31 fps on the Pi 5

### Calibration with the vendor launch — must know

- Calibrating all axes at once takes **~2 minutes** and the log stays silent throughout (`Failed to acquire lock` / `Could not contact
  service` during that time is normal) — the vendor launch's spawner waits only 60 seconds and then dies, so run them yourself after the arm returns to the rest pose:
  `ros2 run controller_manager spawner joint_state_broadcaster` and `... spawner joint_trajectory_controller`
- **Never Ctrl+C during calibration** — the Teensy carries on to the end and then sends back the `JC…` result; if a new launch is running at that moment,
  the vendor driver segfaults (it receives JC while waiting for ST). Wait for the arm to stop at the rest pose before starting again
- J1 rotates all the way to −170° during calibration — route the USB cables with slack and outside the arm's reach (both cables once came out at the same time mid-calibration)
- The Teensy remembers its position as long as it has power — next time `calibrate:=False` is fine; if arm power was off/USB was unplugged, recalibrate
- Teensy firmware can be flashed from the Pi (no need to move cables): `teensy_loader_cli --mcu=TEENSY41 -w -v file.hex` in the container
  (installed with apt in the container — lost if the container is recreated); if it shows `error writing to Teensy`, run it again

## Astra Pro camera + YOLO on the Hailo-10H card (object detection)

```bash
# in the container: camera + yolo_node + Foxglove (the inference server on the Hailo card already starts at boot)
ros2 launch humanoi_vision yolo.launch.py
ros2 launch humanoi_vision yolo.launch.py classes:=bottle,cup conf:=0.5   # only some classes
```

There's an image window on the Pi screen (boxes + an X Y Z list + straight-line distance `dist` that you can check against a tape measure): on the Pi, outside the container,
`bash ~/Humanoi/scripts/yolo_view.sh` (quit: Ctrl+C) — drawing slows it down to ~17 fps

`depth_offset` (default 0.03 m) is added to the depth distance: the Astra Pro reads a constant ~3 cm shorter than the distance from the color lens
(tested 15 Oct: a bottle at 3 spots matched the tape measure within 1 cm, two tape strips 20 cm apart measured 19.7) — disable with `depth_offset:=0.0`
Coordinates in `/yolo/detections_3d` are in the `camera_color_optical_frame` frame (X right, Y down, Z forward)

Objects closer than ~60 cm (the arm's reach) can't be measured by depth → `table_mode:=auto` (default) finds the table surface from the farther depth
every 2 seconds, then computes the position of objects on the table from the YOLO box (treated as a cylinder: center + width + height), shown as `[table]`
in the list · `table_mode:=always` uses this method for every object (for comparing against depth) · works only for objects standing on the table

The inference server on the Hailo card (`scripts/hailo_yolo_server.py`, yolov11m ~27 ms/frame) is a systemd service on the Pi host (outside the container)
It holds the card only while `yolo_node` is connected — HailoRT allows only one program to open the card at a time; when yolo_node isn't running, other Hailo work
(hailo-apps etc.) can use the card as normal. If another program holds the card, yolo_node warns "Hailo unavailable" and reconnects by itself when the card is free

```bash
systemctl status hailo-yolo-server          # status
journalctl -u hailo-yolo-server -f          # log (frames/s, client connect/disconnect)
sudo systemctl restart hailo-yolo-server    # after editing the script / changing the model
sudo systemctl disable --now hailo-yolo-server   # stop it starting at boot
# first install / after editing the .service file
sudo cp ~/Humanoi/scripts/hailo-yolo-server.service /etc/systemd/system/ && sudo systemctl daemon-reload && sudo systemctl enable --now hailo-yolo-server
```

View in Foxglove: Image panel on `/yolo/image/compressed` · detected boxes (pixels) are on `/yolo/detections`
HailoRT must match the card firmware (5.1.1 is installed on Raspberry Pi OS), so the container sends images to the server over
`127.0.0.1:5555` instead of calling the card itself · the camera must be plugged into the Pi, and guvcview must not be open at the same time

### Calibrating the color camera lens (once — this camera has no factory values)

Print `docs/calibration/checkerboard_9x6_25mm.pdf` on A4 at **100%**, stick it to a flat rigid board, then in the container:

```bash
ros2 launch humanoi_vision calibrate_color.launch.py
```

Hold the sheet ~0.4-1.2 m from the camera and slowly move it across the whole image, near/far and tilted in several directions, holding still at each pose — watch progress in
Foxglove on `/calibration/image/compressed` (it captures 30-40 images by itself, then computes). This produces
`ros2_ws/src/humanoi_description/config/astra_color.yaml`; then run
`colcon build --symlink-install --packages-select humanoi_description` once — `camera.launch.py` loads this file automatically
(before the file exists the log shows ERROR "Unable to open camera calibration file" — normal, the driver uses default values instead)
The yaml file is created on the Pi — copy it back to the PC to commit it to git (sync_to_pi.sh doesn't delete this file on the Pi)

- **Measure the printed square size** and pass `square:=` accordingly, because printers often shrink it (a 30 mm grid printed as 28.2 mm)
  The square size doesn't affect the lens values, but the depth cross-check uses it directly — 6% off is enough to show `REJECTED`
- There's an image window on the Pi screen: `bash ~/Humanoi/scripts/calibrate_camera.sh square:=0.0282 cols:=8 rows:=5`
- Lens values still disagree with depth (over 4%) even though the square size is right → use a tape measure to decide whether depth or the lens values are off:
  `bash ~/Humanoi/scripts/check_depth_scale.sh` — stand the sheet (rigid board, upright) at ~60 cm, then move it straight back to ~100 cm,
  type the measured distance both times, and it tells you how many % depth is off and what the correct fx should be (it uses the difference of 2 distances, so you don't need to know
  how deep the camera's center point is behind its front face)
- Values in use (15 Oct): fx 632 fy 633 cx 322 cy 230 — the driver's default 570 is ~10% off
  The Astra Pro's depth reads a constant ~3 cm **shorter** than the distance from the color lens center (same scale), so the calibration checks
  with the slope across several distances, not a ratio — hand-eye calibration absorbs this offset automatically

### Hand-eye calibration: where the camera is relative to the left arm base (do this after mounting the camera on the mast, and every time the camera moves)

Stick an ArUco 4x4_50 id 0 marker, 40 mm (chev.me/arucogen, printed at 100% with a white border, on a rigid board) on the hand
Start `arm start` + `arm moveit`, then run on the Pi desktop: `bash ~/Humanoi/scripts/hand_eye_calibrate.sh`
Move the arm through 15 poses with MoveIt (marker distance comes from the marker's size in the image — works at any distance; the left arm can only reach ~52 cm from the camera,
which is closer than depth can measure; `measure:=depth` uses depth instead when the marker is > 0.6 m away), spread left/right/near/far/high/low
with the wrist rotated to several angles, holding each pose ~2 seconds until CAPTURED appears → produces `humanoi_description/config/camera_to_left_arm.yaml`
→ `colcon build --symlink-install --packages-select humanoi_description` → `yolo.launch.py` publishes the TF
`base_link -> camera_link` by itself (no file = skipped) · the result is rejected if the mean error exceeds 10 mm or the wrist rotations differ by less than 30°

## Viewing the robot from the PC

In the container run `ros2 launch foxglove_bridge foxglove_bridge_launch.xml`
then open Foxglove on the PC and connect to `ws://EIT-Raspberry-Pi-5.local:8765`

## Notes

- The `Dockerfile` doesn't install Gazebo (heavy, and the Pi doesn't need it) — RViz + MoveIt are installed for posing the arms on the Pi screen — don't run `rosdep install`, because `humanoi_description` references ros_gz / rviz2 for the sim
- Hailo always runs on the host outside the container (`scripts/hailo_yolo_server.py`) — `humanoi_vision yolo_node` in the container talks to it over a socket
- USB devices: the Mega shows up as `/dev/ttyACM*`, the lidar is usually `/dev/ttyUSB*`
- For non-interactive commands from outside (`docker exec humanoi_ros ...`) always prefix with `/entrypoint.sh`, otherwise `ros2` isn't found (`bash -lc` doesn't load ROS)
- The 29G card has little free space (the ROS image takes 3.6G) — if guvcview is open with the Orbbec camera and the camera drops out, it writes errors to `~/.xsession-errors` until the card is full (it once grew to 6G); close the program and clear it with `truncate -s 0 ~/.xsession-errors`
