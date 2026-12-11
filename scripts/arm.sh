#!/usr/bin/env bash
# arm — shortcut commands for the two AR4 arms (left = arm 1, right = arm 2) on the Raspberry Pi (runs outside the container)
# Installed as the `arm` command via an alias in ~/.bashrc:  alias arm='bash ~/Humanoi/scripts/arm.sh'
# All commands:  arm help      Full manual: docs/AR4_ARM_COMMANDS.md
# Dual-arm system = package ar_dual (combined model of both arms + mast, ros2_control for two Teensys, MoveIt collision checking)
set -uo pipefail

C=humanoi_ros
# Teensy ports: found every time by asking each board for the arm name stored in it (firmware AR4_ROS2_seq v2 + ar_dual/scripts/ar_ports.py)
# — USB cables can use any Pi port (always cut arm power before unplugging/plugging) · name the boards first time / after a swap: arm identify
# (both Teensys report the same USB serial number 13173040, so /dev/serial/by-id can't tell them apart, and by-path is tied to the port)
# Force the ports manually: LEFT_TEENSY=/dev/serial/by-path/... RIGHT_TEENSY=... arm start
# The Nano (CH340) has no unique serial either — not used in ROS yet (gripper), no auto-detect yet
LEFT_TEENSY="${LEFT_TEENSY:-}"
RIGHT_TEENSY="${RIGHT_TEENSY:-}"
MEGA=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0042_858303033393517150C0-if00
# Base settings for relay_bridge (encoder_map/signs, wheel size) — arm wheel-check saves to this file
BASE_PARAMS=/humanoi_ws/install/humanoi_base/share/humanoi_base/config/base.yaml
# Joint order for calibrating all joints (arm calibrate <arm> / all · arm recal) — one at a time; each finished joint goes to the after-calibration pose
# (ar_dual/config/zero_trims.yaml) right away, before the next joint · chosen by simulating every order in the arm+hand+mast model (6 Nov 2026)
# from every taught pose + the pose J1 sags to when power is cut (no collisions) + 300 random poses/arm (4-5% collide vs 8-9% for 6 5 4 2 3 1):
# 2 first (power cut with the arm raised toward the body: wrist first = hand hits the mast) · 6 before 5 (right: J5 folds while J6 is at its end, hand hits
# link 4) · 3 after 2 (J3 goes to its +52° end while the arm is raised, hand hits the mast) · 1 last (J1 load = 100% in arm j1-load)
# Never group joints 5 and 6 together (adjacent digits "56" = simultaneously) while the hand is mounted
LEFT_CAL_ORDER="2 6 5 4 3 1"
RIGHT_CAL_ORDER="2 6 5 4 3 1"

ros() { docker exec "$C" /entrypoint.sh "$@"; }          # short commands, no interaction
ros_tty() { docker exec -it "$C" /entrypoint.sh "$@"; }  # commands that keep running, Ctrl+C works
is_running() { docker exec "$C" pgrep -f "$1" >/dev/null 2>&1; }

# lidar guard at the Mega level (relay_bridge tells the Mega which directions are blocked) — $1 = noguard or empty
guard_note() {
  if [ "${1:-}" = noguard ]; then
    echo "! lidar guard OFF (noguard) — RC remote and ROS can drive into things; only for wheels-up tuning/tests"
  else
    echo "lidar guard: Mega won't drive toward obstacles (RC + ROS) — needs arm lidar running, else no wheel turns"
    echo "  Without lidar (wheels-up tuning/tests): Ctrl+C, then restart with noguard, e.g. arm base noguard"
    is_running "ldlidar" || echo "  ! lidar not running — open another window: arm lidar"
  fi
}

need_container() {
  if ! docker ps --format '{{.Names}}' | grep -qx "$C"; then
    echo "✗ container $C is not running — run: cd ~/Humanoi && docker compose up -d"
    exit 1
  fi
}

need_no_system() {  # stops a 2nd arm system / calibrate while the arm system holds the ports (this once made the arms move erratically)
  if is_running ros2_control_node; then
    echo "✗ arm system already running — no second copy; close its window (Ctrl+C) or run: arm off"
    exit 1
  fi
}

resolve_ports() {  # fill LEFT_TEENSY / RIGHT_TEENSY from the arm names in the boards (boards only answer while the arm system is off)
  [ -n "$LEFT_TEENSY" ] && [ -n "$RIGHT_TEENSY" ] && return
  local out
  out=$(ros ros2 run ar_dual ar_ports.py) || true
  [ -n "$LEFT_TEENSY" ] || LEFT_TEENSY=$(sed -n 's/.*left=\([^ ]*\).*/\1/p' <<< "$out")
  [ -n "$RIGHT_TEENSY" ] || RIGHT_TEENSY=$(sed -n 's/.*right=\([^ ]*\).*/\1/p' <<< "$out")
}

# Port of each arm as found by arm start (inside the container) — while the other arm is running, never query names on every board
# (the board ros2_control is using would get stray messages — this once made the arm move erratically), so use the saved port + check its name only
PORTS_CACHE=/tmp/humanoi_arm_ports

save_ports() {
  ros sh -c "printf 'LEFT_TEENSY=%s\nRIGHT_TEENSY=%s\n' '$LEFT_TEENSY' '$RIGHT_TEENSY' > $PORTS_CACHE"
}

cached_port() {  # cached_port <left|right>
  ros cat "$PORTS_CACHE" 2>/dev/null | sed -n "s/^$(echo "$1" | tr a-z A-Z)_TEENSY=//p"
}

cm_running() { is_running "__node:=$1_controller_manager"; }  # that arm's controller (one process per arm)

# arm trim changes trims in the file while the arm system runs -> the board keeps the old ones: teach / goto angles are off by the change
# This flag (in the container) blocks teach / goto / run until the board matches the file (arm zero / arm start / recal check it)
TRIM_FLAG=/tmp/humanoi_trim_pending_
trim_ok() { ros rm -f "$TRIM_FLAG$1"; }
trim_pending() {  # trim_pending [arm] — print the arm names still pending (none = exit 1)
  local out
  out=$(ros sh -c "ls $TRIM_FLAG${1:-}* 2>/dev/null" | sed "s#^$TRIM_FLAG##" | tr '\n' ' ')
  [ -n "$out" ] && echo "${out% }"
}
need_no_trim_pending() {  # need_no_trim_pending [arm]
  local p
  p=$(trim_pending "${1:-}") || return 0
  echo "✗ zero trim of arm $p changed (arm trim) but the board still has the old value — joint angles are off"
  echo "  Apply the new values first: arm off → arm zero <arm> → arm start"
  exit 1
}

stop_arm() {  # stop_arm <left|right> — stop only that arm's controller (frees the port) · Teensy holds the pose, arm won't drop, other arm runs on
  cm_running "$1" || return 0
  for n in "$1_controller_manager" "$1_description_publisher"; do
    docker exec "$C" pkill -INT -f "__node:=$n" 2>/dev/null
  done
  for _ in $(seq 1 10); do cm_running "$1" || break; sleep 1; done
  for n in "$1_controller_manager" "$1_description_publisher"; do
    docker exec "$C" pkill -9 -f "__node:=$n" 2>/dev/null
  done
  echo "Stopped the $1 arm controller (arm holds its pose)"
}

need_port() {  # need_port <port> <arm name>
  if [ -z "$1" ] || [ ! -e "$1" ]; then
    echo "✗ Teensy board for the $2 arm not found — plug in USB + switch arm power on, then check: arm ports"
    echo "  (unnamed board: arm identify · a board stuck in calibrate needs arm power off-on first)"
    exit 1
  fi
}

arm_name() {  # left|1|ซ้าย -> left · right|2|ขวา -> right
  case "${1:-}" in
    left|l|1|ซ้าย) echo left ;;
    right|r|2|ขวา) echo right ;;
    *) echo "" ;;
  esac
}

need_player() {
  if ! is_running "lib/ar_program/arm_program"; then
    echo "✗ program player not running — open another window and run: arm player"
    exit 1
  fi
}

show() { if is_running "$1"; then echo "  ✓ $2"; else echo "  ✗ $2"; fi; }

# Site data = files written / tuned on the robot (scripts/site_data.txt) — arm backup / arm report / arm check
SITE_LIST="$HOME/Humanoi/scripts/site_data.txt"
site_files() { grep -vE '^[[:space:]]*(#|$)' "$SITE_LIST" | tr -d '\r'; }

# cal_skip_get <arm> — joints arm calibrate skips on that arm, as digits (e.g. "15"), from ar_dual/config/calibrate_skip.yaml
cal_skip_get() {
  sed -nE "s/^$1: *\[([0-9, ]*)\].*/\1/p" "$HOME/Humanoi/ros2_ws/src/ar_dual/config/calibrate_skip.yaml" 2>/dev/null | tr -cd '1-6'
}

# check_items <item...> — programs exist and every pose is inside the limits (rps = the game) · ✓/✗ per item, exit 1 if any fails
check_items() {
  docker exec -i "$C" /entrypoint.sh python3 - "$@" <<'PY'  # -i: the script comes on stdin
import sys
from ar_program import programs as P
data, bad = P.load(P.DEFAULT_FILE), 0
for item in sys.argv[1:]:
    if item == "rps":
        ok = "rps_ready" in data["poses"]["left"]
        print(f"  {'✓' if ok else '✗'} rps — game" + ("" if ok else ": pose rps_ready not taught (arm teach left rps_ready)"))
        bad += not ok
        continue
    try:
        steps = P.resolve(data, item)
        print(f"  ✓ {item} — {len(steps)} steps")
    except P.ProgramError as exc:
        print(f"  ✗ {item} — {exc}")
        bad += 1
sys.exit(1 if bad else 0)
PY
}

rps_result() {  # read "<robot>:<player>:<result>" from /rps/result and print it in plain words
  local line robot player result
  read -r line || { echo "  ? no result within 3 minutes — check the arm rps window"; return; }
  IFS=: read -r robot player result <<< "$line"
  declare -A th=([rock]=rock [paper]=paper [scissors]=scissors [none]="no hand")
  case "$result" in
    player_win) result="player wins (robot gives a thumbs-up)" ;;
    robot_win) result="robot wins (robot wags its finger)" ;;
    draw) result="draw (all replays used up)" ;;
    no_player) result="player's hand not seen — show your hand to the camera on 'shoot'" ;;
    stopped) result="stopped midway" ;;
  esac
  echo "  robot: ${th[$robot]:-$robot} · player: ${th[$player]:-$player} → $result"
}

# ---------- arm help ----------
# Lines "## <topic> <other names...> | <heading>" = topic header · "   arm ..." = command · "   ! ..." = warning
HELP_TOPICS="quick setup arm teach play log hand tray base lidar mission show rps"
help_text() {
  cat <<'EOF'
## quick ใช้บ่อย event งาน | Everyday commands at the event (arm help play / rps / base for the full lists)
   arm run greeting                  Left arm greeting + lots of finger moves (ripple, count, beckon, rockon, victory, like)
                                     greeting_simple = the older, shorter version
   arm loop greeting forever         Over and over until Ctrl+C / arm stop / SWD · arm loop greeting 10 wait=3 = 10 rounds, 3 s apart
   arm raw right right_dance [N]  --joints 2346   Right arm only, no hand, no calibrate (J1/J5 broken) — ~41 s per round
                                     N rounds back to back · Ctrl+C = stop, the arm goes back to where it started
                                     right_h = h1 h2 h3 h4 · same --joints 2346 (the poses use J4/J6 too)
   ! raw right: the board counts from where the arm was at power-on — power on/off only with the arm at its rest (supported)
   !   before Enter, "start position (board numbers)" should match pose 'rest' (numbers: arm raw right list); otherwise cancel
   arm raw right teach --joints 2346   Re-teach after the poses drifted: power on at rest → save rest → jog (2+ 3- 4 +10 6=15)
                                     → save start / shake1 / shake2 / h1..h4 (same names = right_dance, right_h use them) → q
   arm raw right limit 3 -60 110     "outside its range" but the joint can really go further (uncalibrated) = widen J3
                                     arm raw right limit = show all · limit 3 reset = vendor range · also inside teach: limit 3 -60 110
   arm teach left greet_stow_L       Needed once before greet_wave / show greet_turn (left arm alongside the body, hand closed)
   arm rps camera                    Rock-paper-scissors (keeps running) — player = nearest hand · then arm yolo in another
                                     window = YOLO beside the game (start the game first: it owns the camera)
   arm base + arm lidar              Wheel base with the lidar guard (two windows) · arm base noguard = wheels-up tuning only
   arm wheel-speed FL                Front-left wheel rpm + robot speed while driving straight with the remote (needs arm base)

## setup ตั้งค่า | Arm board setup (first time / after a board swap — port found by board name, any USB port)
   arm ports                         List all Teensy boards: port, arm name, reversed joints
   arm identify                      Name boards: J6 wiggles ±10° per board — answer l / r for the arm that moves
   arm identify <left|right>         Wiggle J6 of that arm to check the name matches the real arm
   arm name <port> <left|right>      Set a board's arm name directly (if you already know the port)
   arm dir <left|right> <J1..J6>     Set which joints' motors are reversed, e.g. arm dir right 000010
   arm jog <left|right> <joint> [deg]  Jog ±5°, no calibrate — check direction after a motor swap (1st move = to switch)
   arm speed-test <left|right> <joint> [deg] [5,10,15] [accel=20]   Raise one joint's speed step by step, ± moves,
                                     you say if it followed → fastest usable °/s (J1: + motor rpm) · nothing saved
   arm zero <left|right>             Write zero trims (ar_dual/config/zero_trims.yaml) to the board
   arm trim                          Show the joint zero trims of both arms
   arm trim <left|right> <joint> [deg]  Manual trim: level the joint (spirit level), then run; [deg] = angle you read
   ! Never unplug/plug arm USB with arm power on — switch it off first (a Pi 5 died this way)

## arm แขน | Starting the arms
   arm status                        Show what is running
   arm calibrate <left|right> [joint...]  Step by step, Enter per joint (hand may stay on) · joints given = only those
                                     Needed after arm power off / USB unplug / arm crash / belt slip
                                     skip 1 5 (or -1 -5) = leave those joints out · noskip = ignore the saved skip list
   arm calibrate-skip <left|right> <joints|none>   Joints calibrate always skips on that arm (broken motor/switch)
   arm start [left|right]            Start the arm system (keeps running); none given = both arms
   arm start sim                     Both arms simulated (no board, robot doesn't move) — then arm moveit / arm run to preview
   arm player [speed] [nohand]       Program player + hand controller (keeps running) default 0.19 · nohand = no hand
   arm recal <left|right> [joint...]  One arm slipped: stop its controller -> calibrate -> restart (other arm runs on)
   arm reconnect <left|right>        Restart one arm's controller, no calibrate (one controller dropped out)
   arm moveit                        MoveIt + RViz on the Pi — Planning Group: left_arm / right_arm / both_arms
   arm off                           Stop everything arm-related (including the game)
   arm check [program|rps ...]       Before a show: Pi, container/image, USB devices, robot data, what runs (nothing moves)
                                     + programs given = check those exist and every pose is inside the limits
   arm report ["what happened"]      Bundle check/status/logs/tmux windows/robot data -> ~/Humanoi/reports/*.tar.gz
   arm backup [list]                 Snapshot taught poses, trims, hand/camera calibration -> ~/Humanoi/backups/
   ! Cutting arm power = J1 drops — support the arm before switching off

## teach สอน | Teach poses / build programs (any window)
   arm teach <left|right> <pose>     Save that arm's current pose (same name may exist on both arms)
   arm program <name> <steps...>     Each step <L arm>/<R arm>[/<L hand>[/<R hand>]], - = no move, wait=seconds
                                     e.g. arm program pick2 act1/act1 act2/- act3/act2 -/act3
                                     Hand gestures: rock paper scissors point like windup victory nonono relax · fun: rockon count ripple beckon two three
   arm show <program>                Table: step | left arm | right arm · show name = start the show (arm help show)
   arm list                          List the poses of every arm and all programs
   arm delete <left|right> <pose>    Delete a pose (no program may be using it)
   arm delete-program <name>         Delete a program (its poses stay)
   arm j1-load [left|right]          J1 weight load of every pose (over 100% of calibrate-time load = belt slip risk)
   ! teach shows the J1 load on every save — arm reaching far from the J1 axis = J1 belt slips easily

## play เล่น | Playing programs
   arm run <program> [N]             Play a program, report the result (each step: arms start and arrive together)
                                     N rounds = same as arm loop <program> N
   arm loop <program|rps> ... <N> [wait=s]   Play over and over, N rounds (forever = until Ctrl+C) — stops at a failure
   arm raw <left|right> <program> [N]   Raw: only J2/J3 (+ hand) straight on the board, no arm system/MoveIt
                                     (arm with broken joints) · programs: ar_dual/config/raw_programs.yaml
                                     --joints 2346 = J4/J6 may move too (right_dance, right_h need it)
   arm raw <left|right> teach        Raw teach: jog J2/J3 from the keyboard, h paper, save <name> (calibrate first)
   arm raw <left|right> program <name> <pose> wait=1 <pose> ...   Raw program from saved poses
   arm raw <left|right> limit [j min max]   Raw: show / widen a joint's allowed range (board numbers) · limit 3 reset
   arm goto <left|right> <pose>      One arm to one pose (to edit: goto -> adjust in MoveIt -> teach the same name)
   arm stop                          Stop the program midway (all arms)
   arm remote [item ...] [noguard]   RC remote (keeps running): SWB down = play the next item · SWD down = stop all
                                     item = program name or rps (game round) · moves on only after an item finishes OK
   arm remote session                Show modes instead: SWD up = greeting · SWB down = rock-paper-scissors · SWB up = greeting
   arm greet <program> ... [k:=v]    Greeter (keeps running): someone within 2 m facing the camera = random program from the list
                                     tune: max_dist:=1.5 cooldown:=30 hold:=1.0 · state: ros2 topic echo /greeter/state
   ! No collision check in run / goto (arms can hit each other too) — try new programs at low speed first

## log บันทึก debug | Event log (arm slip / crash) — to find which pose causes trouble
   arm broke <symptom> [left|right] [j1..j6] [note]
                                     Log what happened + previous/target pose (pick from a list, Enter = latest)
                                     Symptoms: slipped · hit · stuck · dropped · noise (sound/shaking) · other
   arm broke list                    List the logged events
   arm broke report                  Summary: poses/moves that fail often, J1 load at the time, which pose to fix
   ! Every move is logged from arm start on (motion_log) — files in ~/Humanoi/ros2_ws/arm_logs/
   ! After a slip that joint's position is wrong (no motor encoders) — arm recal <arm> <joint> first

## hand มือ | AmazingHand hands
   arm hand <gesture> [left|right]   Try a hand gesture (arm player must be running), e.g. arm hand rock
   arm hand-scan                     Check hand boards: which servos answer, baud, voltage (no movement)
   arm hand-side [left|right]        Hand/board per arm (hand_boards.yaml) · single hand: set the hand kit
   arm hand-teach [left|right]       Pose the hand (1-4 finger, +/- close/open, l/r tilt, free = by hand), save <name>
                                     Same name as a built-in (rock paper ...) = overrides it · close arm player first
   arm hand-calibrate [left|right]   Set finger middle positions (close game/player first) — applies on next start
   ! Hand servo power must not exceed 7.4V — check with arm hand-scan before moving anything

## tray กล่อง | Picking the tray with the camera
   arm yolo [classes:=cup,bottle] [conf:=0.5]   Camera + YOLO objects with 3D position · view /yolo/image/compressed
                                     (Pi: Hailo card · notebook: own GPU, install once: bash scripts/setup_gpu_yolo.sh)
   arm tray [marker_size:=0.12]      Camera + tray locator (marker id 1 on tray floor) · view /tray/image/compressed
   arm tray-teach [left|right]       Teach pick: 4-6 touches, same wrist angle, + real grasp g (start + tray first)
   arm tray-pick [left|right]        Pick via camera (Enter = plan -> y pick · r put back), needs start + player + tray

## base ฐาน ล้อ | Wheel base (Mega: 8 relays + 4 wheel encoders — docs/wiring_encoders.md)
   arm base [noguard]                Start base relay_bridge (keeps running) + lidar guard — needs arm lidar too
                                     noguard = no guard, only for wheels-up tuning/tests
   arm wheel-check [left|right]      One wheel at a time: check encoder wheel/direction, then save (lift wheels first)
   arm wheel-tune [back] [rpm] [3s]  Spin 4 wheels, rpm + which knob to turn (Ctrl+C stops · 3s = auto-stop, on floor)
   arm wheel-tune both [rpm] [3s]    Measure fwd+back, tune fwd per wheel to target (both 3s = measure only, out+back)
   arm wheel-tune left [rpm]         Only that side spins (base tilted, other side on the floor stays stopped), then
                                     arm wheel-tune right <same rpm> · also right / front / rear / FL FR RL RR, with back/both
   arm wheel-speed [FL ...] [150]    Live rpm + robot speed (m/s, km/h) while you drive with the remote — read-only
                                     wheels to show (default all 4) · wheel Ø in mm (default 150) · Ctrl+C = summary
   arm drive <dir> <dist>            Drive a distance and stop: forward back left right (m) · turn 90 (deg, + = left)
                                     Obstacle = stop and wait · move a stick / SWA off / Ctrl+C = stop at once
   ! Guard: no driving toward objects < 30 cm (RC or ROS) · lidar/Pi down = all blocked until SWA up-down
   ! Details + test steps: docs/BASE_SAFETY.md

## lidar แผนที่ map | lidar / maps
   arm lidar                         Start lidar (/scan), keeps running — needed by the guard and arm drive
   arm lidar-check                   Check lidar yaw + left/right side (bottle 1 m in front) -> save yaw offset
                                     Position: humanoi_base/config/lidar_mount.yaml · after editing restart arm lidar
   arm map                           Build a map (keeps running, starts lidar), drive with RC remote, view in Foxglove
   arm map-save <name>               Save the map -> humanoi_nav/maps/<name>.pgm/.yaml

## mission ภารกิจ | Missions (pick -> fold arm -> confirm -> drive -> place) — humanoi_mission/config/missions.yaml
   arm mission                       List the missions
   arm mission <name>                Run (keeps running) · checks poses/programs first · base moves only with arm folded
                                     Confirm = flip SWB · SWD / Ctrl+C = stop base + arm + end the mission

## show โชว์ | Shows, one round at a time: pick the tray A → B (docs/SHOW.md — config/shows.yaml, routes.yaml)
   arm show                          List shows, routes, dock distances
   arm show check <show>             Check poses, routes, dock distances, needed systems (no movement)
   arm show <show>                   Start a show (keeps running), operator triggers each round — e.g. arm show ab
                                     SWB/Enter = start · confirm · go on  SWD/s = stop (again = end round)  q = quit
   arm show route-record <A_to_B>    Record route: RC-drive each leg (straight / spin), Enter = save, u = delete leg
                                     Makes B_to_A too · end 0.45–0.7 m from the table, then dock drives the rest
   arm show route-set <name> "forward 1.2, turn 90"  Type a route (m / degrees, + = left)
   arm show dock-save <B>            Park at the right spot at the table, save the lidar distance (needs base + lidar)
   arm show dock-set <B> <m>         Set the dock distance by hand (m from the robot's front edge)
   arm show verify [left]            Camera check: the arm hovers above the tray grasp point (no grasp), then returns
   arm show test                     Full simulated test of the show controller (nothing real moves, ~8 min)
   arm up [left] [show]              Start the full set in tmux: lidar base arm player camera show (default left ab)
                                     none = no show yet (on-site setup) · rerun with a show name = add the show window
                                     Show survives SSH/network drops, RC still works · view: tmux attach -t humanoi
   arm up demo [left|right|both] <program|rps> ...   Arm + hand demo set in tmux: lidar base arms player (rps) remote
                                     SWB = next item · SWD = stop (SWB then replays it) · checks the playlist first
   arm up greet [left|right|both] <program> ...   Greet show in tmux: lidar base arms player rps greeter remote(show modes)
                                     SWD up = greeting · SWB down = rock-paper-scissors (raised open hand = a round)
                                     SWB up = back to greeting · SWD down = stop everything
   arm down                          Stop the set started by arm up (arms hold pose, power stays on)
   ! Show needs: arm start left + player + tray + base + lidar · base moves only with the arm folded
   ! Shows: always use arm up — in a plain SSH window a network drop kills it and you lose control

## rps เกม game | Rock-paper-scissors game (docs/RPS_GAME.md — teach the ready pose first: arm teach left rps_ready)
   arm rps [camera|random] [nohand]  Game (keeps running) — player's hand from camera / random · started after
                                     arm player it shares the player's hand (programs + game from one RC playlist)
                                     Wind-up size: arm rps camera pump_deg:=4 (default 5°)
                                     Player = nearest hand (depth); hands > 1.5 m ignored: max_distance:=2.0 (0 = off)
   arm rps play                      Round 1: J1 pumps 3× → throw → show pose → robot lost: thumbs-up, won: finger wag
                                     Next rounds: player holds up an index finger = play again (as often as you like)
                                     Show poses (optional): arm teach left victory_pose / arm teach left lose_pose
   arm rps stop                      Stop the game midway
EOF
}

show_help() {  # $1 = topic (empty = all) — colors only on a terminal (piped/redirected = no color)
  local H="" G="" Y="" D="" N=""
  if [ -t 1 ] && [ -z "${NO_COLOR:-}" ]; then
    H=$'\e[1;36m' G=$'\e[1;32m' Y=$'\e[1;33m' D=$'\e[2m' N=$'\e[0m'
  fi
  if [ -z "${1:-}" ]; then
    echo "${H}arm${N} — Humanoi robot commands on the Pi (outside the container) · left = arm 1 (robot's left), right = arm 2"
    echo "${D}One topic: arm help <topic>   ($HELP_TOPICS) · \"keeps running\" = one window each${N}"
  fi
  help_text | awk -v topic="${1:-}" -v H="$H" -v G="$G" -v Y="$Y" -v D="$D" -v N="$N" '
    /^## / {
      split(substr($0, 4), part, / \| /)
      nk = split(part[1], key, " ")
      show = (topic == "")
      for (i = 1; i <= nk; i++) if (key[i] == topic) show = 1
      if (show) { found = 1; printf "\n%s■ %s%s  %s(arm help %s)%s\n", H, part[2], N, D, key[1], N }
      next
    }
    !show || /^$/ { next }
    /^   ! / { print Y $0 N; next }
    /^   arm / { match($0, /^   arm [^ ]+/); print "   " G substr($0, 4, RLENGTH - 3) N substr($0, RLENGTH + 1); next }
    { print }
    END { if (!found) exit 3 }'
  if [ "${PIPESTATUS[1]}" = 3 ]; then
    echo "✗ No topic '$1' — available: $HELP_TOPICS (or a Thai alias such as ฐาน แขน มือ)"
    return 1
  fi
}

cmd="${1:-help}"
shift || true
case "$cmd" in help|-h|--help|check|report|backup) ;; *) need_container ;; esac  # these work without the container

case "$cmd" in
  status)
    [ -f "$HOME/Humanoi/DEPLOYED_VERSION" ] && { echo "Code on this Pi:"; sed 's/^/  /' "$HOME/Humanoi/DEPLOYED_VERSION"; }
    echo "Status:"
    if is_running ros2_control_node || is_running ar_calibrate.py; then
      echo "  (the arm system / calibrate is using the Teensy ports — see the boards with arm ports after arm off)"
    else
      ros ros2 run ar_dual ar_ports.py --list | sed 's/^/  /'
    fi
    show "ar_dual.*dual_hardware" "Dual-arm system    (arm start)"
    show "__node:=left_controller_manager" "  Left controller  (arm recal/reconnect left)"
    show "__node:=right_controller_manager" "  Right controller (arm recal/reconnect right)"
    show "ar_hardware_interface ar_hardware.launch" "Old single-arm system (should be off: arm off)"
    show "lib/ar_program/motion_log" "  Motion log       (arm broke)"
    show "lib/ar_program/arm_program" "Program player     (arm player)"
    show move_group "MoveIt + RViz      (arm moveit)"
    show "lib/humanoi_base/rc_arm_trigger" "RC switches        (arm remote)"
    show "lib/humanoi_games/rps_game" "RPS game           (arm rps)"
    show "lib/humanoi_vision/greeter" "Greeter            (arm greet)"
    show "lib/humanoi_games/amazinghand_node" "Hand controller    (arm player / arm rps)"
    show "lib/humanoi_base/relay_bridge" "relay_bridge (Mega)"
    show "lib/humanoi_mission/show run" "Show               (arm show / arm up)"
    command -v tmux >/dev/null && tmux has-session -t humanoi 2>/dev/null \
      && echo "  ✓ show set in tmux 'humanoi' ($(tmux list-windows -t humanoi -F '#W' | tr '\n' ' ')) — tmux attach -t humanoi"
    if is_running ros2_control_node; then
      echo "Controllers:"
      for a in left right; do  # one per arm (the old system used a single /controller_manager)
        cm_running "$a" && ros timeout 10 ros2 control list_controllers -c "/${a}_controller_manager" 2>/dev/null | sed 's/^/  /'
      done
      cm_running left || cm_running right || ros timeout 10 ros2 control list_controllers 2>/dev/null | sed 's/^/  /'
    fi
    ;;

  ports)
    need_no_system
    ros ros2 run ar_dual ar_ports.py --list
    ;;

  name)
    arm=$(arm_name "${2:-}")
    [ $# -ge 2 ] && [ -n "$arm" ] || { echo "Usage: arm name <port from arm ports> <left|right>   (stores the arm name in the board, one-time)"; exit 1; }
    need_no_system
    ros ros2 run ar_dual ar_ports.py --name "$1" "$arm"
    ;;

  identify)  # name the boards by watching which arm moves — instead of unplugging USB (never unplug/plug with arm power on)
    need_no_system
    if [ $# -ge 1 ]; then
      ros_tty ros2 run ar_dual ar_ports.py --wiggle "$1"
    else
      ros_tty ros2 run ar_dual ar_ports.py --identify
    fi
    ;;

  dir)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [ $# -ge 2 ] || { cat <<'EOF'
Usage: arm dir <left|right> <6 digits J1..J6>   mark motors that turn reversed (1 = reversed), stored in the board
  e.g.  arm dir right 000010   = right arm J5 reversed · arm dir right 000000 = all joints normal
  Use when calibrate makes a joint turn away from its switch (shows FAIL) — then calibrate that joint again
EOF
      exit 1; }
    need_no_system
    resolve_ports
    port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    need_port "$port" "$arm"
    ros ros2 run ar_dual ar_ports.py --dir "$port" "$2"
    ;;

  jog)  # turn one joint back and forth, no calibrate needed — check motor direction after a motor/driver swap (ar_ports.py --jog)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [[ "${2:-}" =~ ^[1-6]$ ]] || { cat <<'EOF'
Usage: arm jog <left|right> <joint 1-6> [deg=5] [rounds=1]   to the switch -> back -> other way -> back
  No calibrate needed · 1st move must go toward the switch; away = motor reversed, do NOT calibrate (fix: arm dir)
  e.g.  arm jog right 1   = right arm J1 ±5° (after a J1 motor swap)
EOF
      exit 1; }
    need_no_system
    resolve_ports
    port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    need_port "$port" "$arm"
    ros_tty ros2 run ar_dual ar_ports.py --jog "$port" "$2" "${3:-5}" "${4:-1}"
    ;;

  speed-test)  # one joint back and forth at rising speeds — find the fastest the motor/driver really follow (ar_speedtest.py)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [[ "${2:-}" =~ ^[1-6]$ ]] || { cat <<'EOF'
Usage: arm speed-test <left|right> <joint 1-6> [deg=10] [speeds=5,10,15,20,25,30] [accel=°/s²]
  e.g.  arm speed-test right 1 30 5,10,15,20 accel=20   right J1 ±30°, four speeds (a short move at low accel
        never reaches the top speed — the test says so) · no calibrate needed · speed caps go back to normal at the end
EOF
      exit 1; }
    need_no_system
    resolve_ports
    port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    need_port "$port" "$arm"
    ros_tty ros2 run ar_dual ar_speedtest.py "$port" "${@:2}"
    ;;

  zero)  # write the joint zero trims (ar_dual/config/zero_trims.yaml) to the board — firmware AR4_ROS2_seq v3
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] || { echo "Usage: arm zero <left|right>   write the zero trims from ar_dual/config/zero_trims.yaml to the board"; exit 1; }
    need_no_system
    resolve_ports
    port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    need_port "$port" "$arm"
    ros ros2 run ar_dual ar_zero.py "$port" "$arm" --apply && trim_ok "$arm"
    ;;

  trim)  # joint zero trims: view / set by hand from a measured angle — ar_dual/scripts/ar_trim.py
    arm=""
    if [ $# -ge 1 ]; then
      arm=$(arm_name "$1")
      if [ -z "$arm" ] || { [ $# -ge 2 ] && ! [[ "$2" =~ ^[1-6]$ ]]; } || [ $# -gt 3 ]; then
        cat <<'EOF'
Usage: arm trim                             show the joint zero trims of both arms
     arm trim <left|right> <joint>          joint truly level now (spirit level, via MoveIt) — reads the angle, fixes the trim
     arm trim <left|right> <joint> <deg>    type the angle shown while the joint is truly level, e.g. arm trim right 5 3.2
     arm trim <left|right> <joint> =<val>   set that joint's trim directly, e.g. arm trim right 5 =-17
EOF
        exit 1
      fi
      shift
    fi
    mark=/tmp/humanoi_trim_changed   # ar_trim.py writes this file when it actually changes a value (view / cancel = no file)
    ros rm -f "$mark"
    tty=-i; [ -t 0 ] && tty=-it
    docker exec $tty -e AR_TRIM_MARK="$mark" "$C" /entrypoint.sh ros2 run ar_dual ar_trim.py ${arm:+"$arm"} "$@" || exit $?
    ros test -f "$mark" || exit 0
    ros rm -f "$mark"
    if is_running ros2_control_node; then
      ros touch "$TRIM_FLAG$arm"
      echo "New values aren't in the board yet (the running system uses the old ones) — teach / goto / run blocked until:"
      echo "  arm off  →  arm zero $arm  →  arm start   (then restart arm moveit — the MoveIt limits shift with the new values)"
    else
      resolve_ports
      port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
      if [ -z "$port" ]; then
        ros touch "$TRIM_FLAG$arm"
        echo "Board for arm $arm not found (arm power off?) — switch arm power on, then: arm zero $arm"; exit 1
      fi
      ros ros2 run ar_dual ar_zero.py "$port" "$arm" --apply && trim_ok "$arm" \
        && echo "Written to the board — start the system: arm start (no need to calibrate again)"
    fi
    ;;

  calibrate-skip)  # joints arm calibrate skips on each arm (broken motor/driver/switch) — ar_dual/config/calibrate_skip.yaml
    f="$HOME/Humanoi/ros2_ws/src/ar_dual/config/calibrate_skip.yaml"
    arm=$(arm_name "${1:-}")
    if [ -z "$arm" ] || [ $# -lt 2 ]; then
      for a in left right; do
        s=$(cal_skip_get "$a")
        [ -z "$arm" ] || [ "$arm" = "$a" ] || continue
        echo "  $a arm: $([ -n "$s" ] && printf '%s' "$s" | grep -o . | sed 's/^/J/' | tr '\n' ' ' || echo 'nothing skipped')"
      done
      echo "Change: arm calibrate-skip <left|right> <joints, e.g. 1 5 | none>"
      exit 0
    fi
    shift
    if [ "$1" = none ] || [ "$1" = ไม่มี ]; then
      js=""
    else
      js=$(printf '%s' "$*" | tr -cd '0-9')
      [[ "$js" =~ ^[1-6]+$ ]] && [ "$js" = "$(printf '%s' "$*" | tr -cd '0-9 ,' | tr -cd '0-9')" ] \
        || { echo "✗ joint numbers 1-6, e.g. arm calibrate-skip $arm 1 5  (or none)"; exit 1; }
      js=$(printf '%s' "$js" | grep -o . | sort -u | tr -d '\n')
    fi
    val="[$(printf '%s' "$js" | sed 's/./&, /g; s/, $//')]"
    [ -f "$f" ] || printf '# Joints that arm calibrate / arm recal skip on each arm\nleft: []\nright: []\n' > "$f"
    if grep -q "^$arm:" "$f"; then sed -i "s/^$arm:.*/$arm: $val/" "$f"; else echo "$arm: $val" >> "$f"; fi
    echo "✓ $arm arm calibrate skips: $([ -n "$js" ] && printf '%s' "$js" | grep -o . | sed 's/^/J/' | tr '\n' ' ' || echo nothing) ($f)"
    ;;

  calibrate)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] || { echo "Usage: arm calibrate <left|right> [all | joint, e.g. 1 | own order, e.g. 2 6 5 4 3 1] [skip 1 5 | -5] [noskip]"; exit 1; }
    shift
    th=left; [ "$arm" = right ] && th=right
    if is_running ros2_control_node; then
      # the other arm can keep working, but this arm's controller must be off, and never query names on all boards -> use the port saved by arm start
      # (ar_calibrate checks the board name on that port before moving)
      if cm_running "$arm" || ! { cm_running left || cm_running right; }; then
        echo "✗ $th arm controller running — to calibrate while the other arm works: arm recal $arm · or stop all: arm off"
        exit 1
      fi
      port=$(cached_port "$arm")
    else
      resolve_ports
      port=$LEFT_TEENSY; [ "$arm" = right ] && port=$RIGHT_TEENSY
    fi
    # joints to skip: saved per arm (arm calibrate-skip) + "skip 1 5" / "-5" on this run · "noskip" = ignore the saved list once
    order=(); skip=""; mode=order; use_saved=1
    for a in "$@"; do
      case "$a" in
        skip|ข้าม) mode=skip ;;
        noskip|ไม่ข้าม) use_saved=0 ;;
        -[1-6]) skip+="${a#-}" ;;
        *)
          if [ "$mode" = skip ]; then
            [[ "$a" =~ ^[1-6]+$ ]] || { echo "✗ skip: joint numbers 1-6, e.g. arm calibrate $arm skip 1 5"; exit 1; }
            skip+="$a"
          else
            order+=("$a")
          fi ;;
      esac
    done
    saved=$(cal_skip_get "$arm")
    [ "$use_saved" = 1 ] && skip+="$saved"
    if [ ${#order[@]} -eq 0 ] || [ "${order[*]}" = all ]; then  # all joints = the order checked so the hand doesn't collide
      default=$LEFT_CAL_ORDER; [ "$arm" = right ] && default=$RIGHT_CAL_ORDER
      read -r -a order <<< "$default"
    fi
    if [ -n "$skip" ]; then
      [ "${order[*]}" = together ] && { echo "✗ 'together' calibrates all 6 joints — list the joints instead, or use noskip"; exit 1; }
      kept=()
      for g in "${order[@]}"; do g2=$(printf '%s' "$g" | tr -d "$skip"); [ -n "$g2" ] && kept+=("$g2"); done
      order=("${kept[@]}")
      list=$(printf '%s' "$skip" | grep -o . | sort -u | sed 's/^/J/' | tr '\n' ' ')
      echo "Skipping ${list}— $([ -n "$saved" ] && [ "$use_saved" = 1 ] && echo "saved for the $th arm (arm calibrate-skip $arm none = clear · noskip = this run only)" || echo "this run only")"
      echo "  skipped joints keep whatever number the board has — not a real angle until they are calibrated"
      [ ${#order[@]} -gt 0 ] || { echo "✗ nothing left to calibrate"; exit 1; }
    fi
    need_port "$port" "$th"
    cat <<EOF
=== CALIBRATE $th arm — order: ${order[*]} (step by step, waits for Enter before every step) ===
 • Each joint hits its switch, backs off, then goes right to the after-calibration pose (ar_dual/config/zero_trims.yaml)
   before the next joint turns — wrist straight before J4 turns, so the hand won't sweep in · other joints don't move
 • Make sure the $th arm is the one moving (1st time after re-cabling) — if not, or the hand will hit: cut arm power
 • Clear the area around the arm, USB slack out of reach (J1 swings to −170°), other arm out of the way
 • Ctrl+C at an Enter prompt = stop before that step · while a joint turns Ctrl+C can't stop it — cut arm power
 • If USB drops midway it's fine — the arm carries on by itself, the program waits until it's done
EOF
    ros_tty ros2 run ar_dual ar_calibrate.py "$port" --arm "$arm" --step "${order[@]}" \
      && echo "Done — calibrate other joints/the other arm, or start the system: arm start"
    ;;

  start)
    need_no_system
    left_hw=real; right_hw=real
    case "${1:-}" in
      "") ;;
      left|l|1|ซ้าย) right_hw=mock ;;
      right|r|2|ขวา) left_hw=mock ;;
      sim|mock|จำลอง) left_hw=mock; right_hw=mock ;;  # both simulated: MoveIt / programs without moving the robot
      *) echo "Usage: arm start [left|right|sim]   (none = both arms, left/right = one arm, the other is simulated · sim = both simulated)"; exit 1 ;;
    esac
    if [ "$left_hw" = mock ] && [ "$right_hw" = mock ]; then
      echo "Simulation only — no arm board is used, nothing on the robot moves (arm moveit / arm run move the simulated arms)"
      echo "Simulated arms start at the rest pose, not where the real arms are · real arms later: Ctrl+C here, then arm start"
      LEFT_TEENSY=""; RIGHT_TEENSY=""
    else
      resolve_ports
    fi
    [ "$left_hw" = real ] && need_port "$LEFT_TEENSY" left
    [ "$right_hw" = real ] && need_port "$RIGHT_TEENSY" right
    # the zero trims in the board must match the file, or taught poses go to the wrong place (e.g. a reflashed board and a forgotten arm zero)
    [ "$left_hw" = real ] && { ros ros2 run ar_dual ar_zero.py "$LEFT_TEENSY" left || exit 1; trim_ok left; }
    [ "$right_hw" = real ] && { ros ros2 run ar_dual ar_zero.py "$RIGHT_TEENSY" right || exit 1; trim_ok right; }
    [ "$left_hw" = real ] || [ "$right_hw" = real ] && save_ports  # for arm recal / reconnect while the other arm is running
    echo "Starting arm system (left=$left_hw ${LEFT_TEENSY:+@ $LEFT_TEENSY} · right=$right_hw ${RIGHT_TEENSY:+@ $RIGHT_TEENSY})"
    echo "Keep this window open, Ctrl+C stops · arms must be calibrated, or the system sees wrong positions"
    echo "One arm slipped/dropped: arm recal <arm> (recalibrate) or arm reconnect <arm> — the other arm keeps working"
    echo "Slip/crash? type arm broke slipped right away — logs the previous/target pose for analysis"
    ros_tty ros2 launch ar_dual dual_hardware.launch.py left_port:="${LEFT_TEENSY:-none}" \
      right_port:="${RIGHT_TEENSY:-none}" left_hw:=$left_hw right_hw:=$right_hw
    ;;

  recal|reconnect)  # one arm: stop that arm's controller -> (recal = calibrate) -> restart that arm's controller in this window · the other arm keeps working
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] || { echo "Usage: arm $cmd <left|right>$([ "$cmd" = recal ] && echo ' [all | joint, e.g. 1]')"; exit 1; }
    shift
    th=left; [ "$arm" = right ] && th=right
    if ! is_running "lib/joint_state_publisher/joint_state_publisher"; then
      echo "✗ arm system not running (or the old style that can't split the arms) — arm off, then arm start"; exit 1
    fi
    port=$(cached_port "$arm")
    need_port "$port" "$th"
    if is_running "lib/ar_program/arm_program"; then
      echo "Note: program player running — programs using the $th arm fail until it's back (the other arm works normally)"
    fi
    stop_arm "$arm"
    trap 'echo; echo "✗ Cancelled — the $th arm controller is still off, restart it: arm reconnect $arm"; exit 130' INT
    if [ "$cmd" = recal ]; then
      bash "$0" calibrate "$arm" "$@" || { echo "✗ Calibration failed — the $th arm controller is still off (start: arm reconnect $arm)"; exit 1; }
    fi
    trap - INT
    ros ros2 run ar_dual ar_zero.py "$port" "$arm" || exit 1  # check the board name + trims before starting
    trim_ok "$arm"
    echo "Starting the $th arm controller @ $port — keep this window open · Ctrl+C = stop only the $th arm"
    ros_tty ros2 launch ar_dual arm_hardware.launch.py arm:="$arm" hw:=real port:="$port"
    ;;

  player)
    if is_running "lib/ar_program/arm_program"; then
      echo "✗ program player already running"; exit 1
    fi
    if is_running "lib/humanoi_games/amazinghand_node"; then  # arm rps started its own hand controller (same hand port)
      echo "✗ a hand controller is already running (arm rps started alone) — close the arm rps window first,"
      echo "  then start arm player first and arm rps after it (the game then shares the player's hand controller)"; exit 1
    fi
    speed=0.19; hand=true
    for a in "$@"; do case "$a" in nohand) hand=false ;; *) speed=$a ;; esac; done
    if [ "$hand" = true ] && { is_running "lib/humanoi_games/hand_calibrate" || is_running "lib/humanoi_games/hand_teach"; }; then
      echo "✗ arm hand-calibrate / hand-teach is running (uses the hand port) — close it first, or arm player $speed nohand"; exit 1
    fi
    echo "Starting program player speed=$speed rad/s + hand controller (real hand: $hand) — keep this window open, Ctrl+C stops"
    ros_tty ros2 launch humanoi_games player.launch.py speed:="$speed" hand:="$hand"
    ;;

  hand)  # try a hand gesture directly — needs a hand controller running (arm player or arm rps)
    names=$(ros ros2 run ar_program teach --hand-names 2>/dev/null | tr '\n' ' ')  # built-in gestures + taught ones
    g="${1:-}"; arm=$(arm_name "${2:-left}")
    if [ -z "$g" ] || [[ " $names " != *" $g "* ]] || [ -z "$arm" ]; then
      echo "Usage: arm hand <gesture> [left|right]   gestures: $names"; exit 1
    fi
    topic=/hand/gesture; th=left
    [ "$arm" = right ] && topic=/right_hand/gesture && th=right
    # is a hand controller listening? (no hand on the right arm yet — this topic is for a second hand)
    if ! ros ros2 topic info "$topic" 2>/dev/null | grep -q "Subscription count: [1-9]"; then
      echo "✗ no hand controller on the $th arm ($topic) — start arm player first"; exit 1
    fi
    ros timeout 10 ros2 topic pub --once -w 1 "$topic" std_msgs/msg/String "{data: $g}" >/dev/null 2>&1 \
      && echo "$th hand -> $g" || echo "✗ couldn't reach the hand controller ($topic)"
    ;;

  moveit)
    if ! is_running ros2_control_node; then
      echo "✗ start the arm system first (arm start)"; exit 1
    fi
    exec bash "$HOME/Humanoi/scripts/arm_moveit.sh"
    ;;

  remote)
    # SWB down = play the next playlist item (program name or rps), SWD down = stop (see humanoi_base/rc_arm_trigger.py)
    # arm remote session = show modes (arm up greet): SWB down = rock-paper-scissors, SWB up = greeting, SWD down = stop
    items=(); noguard=""; session=0
    for a in "$@"; do
      case "$a" in noguard) noguard=noguard ;; session) session=1 ;; *) items+=("$a") ;; esac
    done
    [ ${#items[@]} -gt 0 ] || items=(1)
    list="${items[*]}"
    rparams="-p 'playlist:=$list'"
    [ $session = 1 ] && rparams="-p swb_action:=rps_session" && list="(show modes)"
    if is_running "lib/humanoi_base/rc_arm_trigger"; then
      echo "✗ RC switch listener already running"; exit 1
    fi
    if ! is_running "lib/ar_program/arm_program"; then
      echo "! program player not running — switches show on screen but the arm won't move (start: arm player)"
    fi
    if [[ " $list " == *" rps "* ]] && ! is_running "lib/humanoi_games/rps_game"; then
      echo "! 'rps' is in the list but the game isn't running — start it after the player: arm rps"
    fi
    if [ $session = 1 ]; then
      echo "Show modes: SWD up = greeting · SWB down = rock-paper-scissors · SWB up = greeting · SWD down = stop · Ctrl+C quits"
    else
      echo "SWB down = play the next of: $list (moves on only after an item finishes OK) · SWD down = stop · Ctrl+C quits"
    fi
    if is_running "lib/humanoi_base/relay_bridge"; then
      ros_tty bash -c "ros2 run humanoi_base rc_arm_trigger --ros-args $rparams"
    else
      [ -e "$MEGA" ] || { echo "✗ Mega not found ($MEGA) — plug the Mega's USB into the Pi"; exit 1; }
      guard_note "$noguard"
      gp=""; [ -n "$noguard" ] && gp="-p guard.enabled:=false"
      # also start relay_bridge (talks to the Mega) alongside; Ctrl+C stops both
      ros_tty bash -c "ros2 run humanoi_base relay_bridge --ros-args --params-file $BASE_PARAMS -p port:=$MEGA $gp &         ros2 run humanoi_base rc_arm_trigger --ros-args $rparams; kill %1 2>/dev/null"
    fi
    ;;

  base)  # base: relay_bridge talks to the Mega (8 relays + 4 wheel encoders) — /cmd_vel -> wheels, /wheel_states, /wheel_odom
    if is_running "lib/humanoi_base/relay_bridge"; then
      echo "✗ relay_bridge already running (arm base or arm remote) — just use that one"; exit 1
    fi
    [ -e "$MEGA" ] || { echo "✗ Mega not found ($MEGA) — plug the Mega's USB into the Pi"; exit 1; }
    guard_args=(); [ "${1:-}" = noguard ] && guard_args=(-p guard.enabled:=false)
    echo "Starting the base (relay_bridge) — keep this window open, Ctrl+C stops"
    echo "ROS drives the wheels when the RC remote is on + SWA down + sticks centered · touching a stick = RC takes over"
    guard_note "${1:-}"
    ros_tty ros2 run humanoi_base relay_bridge --ros-args --params-file "$BASE_PARAMS" -p port:="$MEGA" "${guard_args[@]}"
    ;;

  lidar)  # lidar STL-19P (/scan) + TF base_footprint -> laser_link (the arm model has no base, so we publish the TF ourselves)
    if is_running "ldlidar"; then echo "✗ lidar already running (arm lidar / arm map)"; exit 1; fi
    port=$(ros sh -c 'ls /dev/serial/by-id/ 2>/dev/null | grep -i cp210 | head -1')
    [ -n "$port" ] || { echo "✗ lidar not found (CP2102 chip) — plug in the lidar's USB"; exit 1; }
    echo "Starting lidar @ /dev/serial/by-id/$port — keep this window open, Ctrl+C stops"
    ros_tty ros2 launch humanoi_description lidar.launch.py standalone:=true port:="/dev/serial/by-id/$port"
    ;;

  lidar-check)  # is the lidar straight + left/right on the correct side -> yaw offset to humanoi_base/config/lidar_mount.yaml
    is_running "ldlidar" || { echo "✗ start the lidar first: arm lidar (another window)"; exit 1; }
    ros_tty ros2 run humanoi_base lidar_check
    ros chown 1000:1000 /humanoi_ws/src/humanoi_base/config/lidar_mount.yaml 2>/dev/null || true
    ;;

  map)  # mapping: lidar -> scan_mask -> rf2o (motion estimated from the lidar, no encoders needed) + slam_toolbox
    if is_running "ldlidar"; then echo "✗ lidar already running (arm lidar / arm map) — close that window first"; exit 1; fi
    port=$(ros sh -c 'ls /dev/serial/by-id/ 2>/dev/null | grep -i cp210 | head -1')
    [ -n "$port" ] || { echo "✗ lidar not found (CP2102 chip) — plug the lidar's USB into the Pi"; exit 1; }
    fox=true; is_running "foxglove_bridge" && fox=false
    cat <<EOF
Mapping — drive the robot slowly with the RC remote over the whole area (keep this window open)
 • Live view: Foxglove on the PC -> ws://$(hostname -I | cut -d' ' -f1):8765 · 3D panel, Display frame = map, enable /map /scan
 • Straight runs, small turns (fast turns = lost) · follow walls · end at the start to close the loop
 • Map with few people around (passers-by = smudges) · done: arm map-save <name> in another window, then Ctrl+C here
EOF
    ros_tty ros2 launch humanoi_nav real_slam.launch.py lidar_port:="/dev/serial/by-id/$port" foxglove:=$fox
    ;;

  map-save)
    [ $# -eq 1 ] && [[ "$1" =~ ^[A-Za-z0-9_-]+$ ]] || { echo "Usage: arm map-save <name, e.g. office>   (a-z 0-9 _ -)"; exit 1; }
    is_running "slam_toolbox" || { echo "✗ no map in progress — run arm map first"; exit 1; }
    out=/humanoi_ws/src/humanoi_nav/maps/$1
    ros ros2 run nav2_map_server map_saver_cli -f "$out" --ros-args -p save_map_timeout:=10.0 \
      && echo "✓ Saved: ~/Humanoi/ros2_ws/src/humanoi_nav/maps/$1.pgm + $1.yaml"
    ;;

  drive)  # the base drives a distance / turns an angle, then stops (encoders measure distance + lidar guard) — humanoi_base/base_move.py
    [ $# -eq 2 ] || { echo "Usage: arm drive <forward|back|left|right> <m>  or  arm drive turn <degrees, positive = left>"; exit 1; }
    if ! is_running "lib/humanoi_base/relay_bridge"; then
      echo "✗ start the base first: arm base (another window)"; exit 1
    fi
    ros_tty ros2 run humanoi_base base_move "$1" "$2"
    ;;

  wheel-speed)  # live wheel rpm + robot speed from the encoders while driving with the remote — humanoi_base/wheel_speed.py
    if ! is_running "lib/humanoi_base/relay_bridge"; then
      echo "✗ start the base first: arm base (another window, + arm lidar to drive on the floor)"; exit 1
    fi
    wheels=""; diam=0.150
    for a in "$@"; do
      case "$a" in
        [FfRr][LlRr]) wheels+="${a^^}," ;;
        [0-9]*) if [[ "$a" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
                  diam=$(awk -v d="$a" 'BEGIN { printf "%.4f", (d > 1 ? d / 1000 : d) }')  # 150 (mm) or 0.15 (m)
                else echo "Usage: arm wheel-speed [FL FR RL RR] [wheel diameter mm, default 150]"; exit 1; fi ;;
        *) echo "Usage: arm wheel-speed [FL FR RL RR] [wheel diameter mm, default 150]"; exit 1 ;;
      esac
    done
    ros_tty ros2 run humanoi_base wheel_speed --diameter "$diam" ${wheels:+--wheels "${wheels%,}"}
    ;;

  mission)  # task sequence: pick -> fold arm -> wait for confirm (SWB) -> base drives -> place — humanoi_mission (config/missions.yaml)
    if is_running "lib/humanoi_base/rc_arm_trigger"; then
      echo "✗ arm remote is running (SWB would trigger a second program) — close that window first"; exit 1
    fi
    ros_tty ros2 run humanoi_mission mission "$@"
    ;;

  wheel-check|wheel-tune)  # check the encoders wheel by wheel / tune the speed knobs of all 4 wheels — humanoi_base/wheel_tune.py
    if ! is_running "lib/humanoi_base/relay_bridge"; then
      echo "✗ start the base first: arm base (another window)"; exit 1
    fi
    if ! is_running "guard.enabled:=false" && ! is_running "ldlidar"; then
      echo "✗ lidar guard is on but there's no lidar — the Mega blocks the wheels in every direction"
      echo "  Wheels lifted: restart as arm base noguard · on the floor: run arm lidar in another window"; exit 1
    fi
    sides="left|right|front|rear|FL FR RL RR"
    if [ "$cmd" = wheel-check ]; then usage="Usage: arm wheel-check [$sides]"
    else usage="Usage: arm wheel-tune [back|both] [$sides] [target rpm] [seconds, e.g. 3s]"; fi
    extra=()
    wheels=""  # only these wheels spin, the rest stay stopped (base tilted onto one side)
    for a in "$@"; do
      case "$a" in
        left|ซ้าย) wheels+="left," ;;
        right|ขวา) wheels+="right," ;;
        front|หน้า) wheels+="front," ;;
        rear|หลัง) wheels+="rear," ;;
        [FfRr][LlRr]) wheels+="${a^^}," ;;
        *) [ "$cmd" = wheel-tune ] || { echo "$usage"; exit 1; }
           case "$a" in
             back|ถอย) extra+=(--back) ;;
             both|สองทาง) extra+=(--both) ;;  # measure both directions once, then tune forward per wheel to the target
             [0-9]*s) extra+=(--seconds "${a%s}") ;;  # e.g. 3s = spin 3 s then stop by itself (floor tuning) · both 3s = 3 out, 3 back
             *[0-9]*) extra+=(--target "$a") ;;
             *) echo "$usage"; exit 1 ;;
           esac ;;
      esac
    done
    [ -n "$wheels" ] && extra+=(--wheels "${wheels%,}")
    if [ "$cmd" = wheel-check ]; then
      ros_tty ros2 run humanoi_base wheel_tune check "${extra[@]}"
      ros chown 1000:1000 /humanoi_ws/src/humanoi_base/config/base.yaml 2>/dev/null || true  # saved from the container = owned by root
    else
      ros_tty ros2 run humanoi_base wheel_tune tune "${extra[@]}"
    fi
    ;;

  run|goto)
    if [ "$cmd" = goto ]; then
      arm=$(arm_name "${1:-}")
      [ -n "$arm" ] && [ $# -ge 2 ] || { echo "Usage: arm goto <left|right> <pose name>   (list the names with arm list)"; exit 1; }
      target="@$arm:$2"; what="$arm arm to pose '$2'"
    else
      [ $# -ge 1 ] || { echo "Usage: arm run <program name> [rounds | forever] [wait=s]   (list the names with arm list)"; exit 1; }
      if [ $# -ge 2 ] && [[ "$2" =~ ^([0-9]+|forever)$ ]]; then  # arm run hello_pose 5 = arm loop hello_pose 5
        exec bash "$0" loop "$@"
      fi
      target="$1"; what="Playing program '$1'"
    fi
    need_player
    need_no_trim_pending
    echo "$what ... (emergency stop: arm stop or switch off arm power)"
    ros bash -c "timeout 600 ros2 topic echo /arm/done --once --field data 2>/dev/null & E=\$!; sleep 1.5; \
      ros2 topic pub --once /arm/run std_msgs/msg/String \"{data: '$target'}\" >/dev/null; wait \$E" \
      | sed -n 's/^\(.*:ok\)$/  ✓ \1/p; s/^\(.*:\(error\|stopped\|rejected\).*\)$/  ✗ \1/p' \
      | grep . || echo "  ? no result within 10 minutes — check the arm player window"
    ;;

  raw)  # move only some joints straight on the Teensy, no arm system / calibration (ar_dual/scripts/ar_raw.py, config/raw_programs.yaml)
    arm=$(arm_name "${1:-}")
    if [ -z "$arm" ]; then
      echo "Usage: arm raw <left|right> teach | program <name> <pose> wait=1 <pose> ... | list | <program> [rounds]"
      echo "                                  | j2=20 j3=-30 hand=paper (offsets, or real angles with --abs)   [--joints 23]"
      echo "  only J2/J3 by default · back to where the arm started at the end · poses = real angles: calibrate first"; exit 1
    fi
    shift
    ros_tty ros2 run ar_dual ar_raw.py "$arm" "$@"
    ;;

  loop)  # play programs (and/or rps rounds) over and over, a set number of rounds — stops at the first failure / arm stop / SWD
    items=(); rounds=""; pause=2
    for a in "$@"; do
      case "$a" in
        wait=*) pause="${a#wait=}" ;;
        forever|ไม่หยุด) rounds=0 ;;
        *[!0-9]*) items+=("$a") ;;
        *) rounds="$a" ;;
      esac
    done
    if [ ${#items[@]} -eq 0 ] || [ -z "$rounds" ] || ! [[ "$pause" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
      cat <<'EOF'
Usage: arm loop <program|rps> [more ...] <rounds> [wait=seconds]
  arm loop hello_pose 5                play hello_pose 5 times, 2 s apart
  arm loop greet_wave rps 3 wait=5     each round: greet_wave, then one rock-paper-scissors round · 3 rounds, 5 s apart
  arm loop hello_pose forever          until Ctrl+C / arm stop / SWD on the remote
Stops by itself at the first item that doesn't finish OK (error, stopped, rejected) — nothing piles up
EOF
      exit 1
    fi
    need_player
    need_no_trim_pending
    check_items "${items[@]}" || { echo "✗ fix the items above first"; exit 1; }
    if [[ " ${items[*]} " == *" rps "* ]] && ! is_running "lib/humanoi_games/rps_game"; then
      echo "✗ 'rps' is in the loop but the game isn't running — start it first (another window): arm rps"; exit 1
    fi
    total=$([ "$rounds" = 0 ] && echo "∞" || echo "$rounds")
    echo "Loop: ${items[*]} · $total rounds · ${pause} s between rounds — Ctrl+C / arm stop / SWD = stop"
    # stop listener: an /arm/stop (arm stop, SWD on the remote) between two items has no program to cancel — catch it here
    stopflag=/tmp/arm_loop_stop.$$; pidf=/tmp/arm_loop_stop_$$.pid; rm -f "$stopflag"
    # flag only on a real message (echo exits 0): a listener that errors out / is killed must not stop the loop
    ( ros bash -c "ros2 topic echo /arm/stop std_msgs/msg/Empty --once >/dev/null 2>&1 & P=\$!; echo \$P > $pidf; wait \$P" \
        >/dev/null 2>&1 && touch "$stopflag" ) &
    loop_cleanup() { ros bash -c "[ -f $pidf ] && kill \$(cat $pidf) 2>/dev/null; rm -f $pidf" >/dev/null 2>&1; rm -f "$stopflag"; }
    # timeout: pub --once waits for a listener — no game running = /rps/stop would wait forever and Ctrl+C would hang here
    trap 'echo; echo "Ctrl+C — stopping the arm + game"; ros timeout 3 ros2 topic pub --once /arm/stop std_msgs/msg/Empty "{}" >/dev/null 2>&1; \
          ros timeout 3 ros2 topic pub --once /rps/stop std_msgs/msg/Empty "{}" >/dev/null 2>&1; loop_cleanup; \
          echo "Done $done_rounds of $total rounds"; exit 130' INT
    sleep 1.5  # listener subscribed before the first item
    done_rounds=0; n=0
    while [ "$rounds" = 0 ] || [ "$n" -lt "$rounds" ]; do
      n=$((n + 1))
      echo "── round $n/$total"
      for item in "${items[@]}"; do
        if [ -e "$stopflag" ]; then echo "✗ stop received (arm stop / SWD) — loop stopped"; break 2; fi
        if [ "$item" = rps ]; then
          line=$(ros bash -c "timeout 180 ros2 topic echo /rps/result --once --field data 2>/dev/null & E=\$!; sleep 1.5; \
            ros2 topic pub --once /rps/play std_msgs/msg/Empty '{}' >/dev/null; wait \$E" | head -n1 | tr -d '\r')
          echo "$line" | rps_result
          case "${line##*:}" in ""|stopped|error*) echo "✗ rps didn't finish — loop stopped"; break 2 ;; esac
        else
          res=$(ros bash -c "timeout 600 ros2 topic echo /arm/done --once --field data 2>/dev/null & E=\$!; sleep 1.5; \
            ros2 topic pub --once /arm/run std_msgs/msg/String \"{data: '$item'}\" >/dev/null; wait \$E" | head -n1 | tr -d '\r')
          if [ "$res" = "$item:ok" ]; then echo "  ✓ $item"
          else echo "  ✗ ${res:-$item: no result within 10 minutes} — loop stopped"; break 2; fi
        fi
      done
      done_rounds=$n
      if [ "$rounds" = 0 ] || [ "$n" -lt "$rounds" ]; then
        end=$(( $(date +%s%3N) + $(awk "BEGIN { print int($pause * 1000) }") ))
        while [ "$(date +%s%3N)" -lt "$end" ]; do
          [ -e "$stopflag" ] && { echo "✗ stop received (arm stop / SWD) — loop stopped"; break 3; }
          sleep 0.2
        done
      fi
    done
    trap - INT
    loop_cleanup
    echo "Done $done_rounds of $total rounds"
    [ "$done_rounds" = "$rounds" ] || [ "$rounds" = 0 ] || exit 1
    ;;

  greet)  # greeter: someone facing the robot up close -> play a random program from the list (humanoi_vision/greeter)
    progs=(); extra=()
    for a in "$@"; do case "$a" in *:=*) extra+=("-p" "$a") ;; *) progs+=("$a") ;; esac; done
    if [ ${#progs[@]} -eq 0 ]; then
      echo "Usage: arm greet <program> ... [name:=value ...]   e.g. arm greet hello_pose wave2 max_dist:=1.5 cooldown:=30"
      echo "  random program each time someone within max_dist (2 m) faces the camera · program names: arm list"; exit 1
    fi
    is_running "lib/humanoi_vision/greeter" && { echo "✗ greeter already running"; exit 1; }
    check_items "${progs[@]}" || { echo "✗ fix the programs above first"; exit 1; }
    is_running "lib/ar_program/arm_program" || echo "! program player not running — faces are seen but nothing plays (arm player)"
    echo "Greeter: ${progs[*]} — keep this window open, Ctrl+C stops · state: ros2 topic echo /greeter/state"
    run="ros2 run humanoi_vision greeter --ros-args -p 'programs:=${progs[*]}' ${extra[*]}"
    if is_running astra_camera; then
      ros_tty bash -c "$run"
    else  # start the camera too (Ctrl+C stops both)
      ros_tty bash -c "ros2 launch humanoi_description camera.launch.py > /tmp/greet_camera.log 2>&1 & sleep 6; $run; kill %1 2>/dev/null"
    fi
    ;;

  rps)  # rock-paper-scissors game (ros2_ws/src/humanoi_games) — manual: docs/RPS_GAME.md
    case "${1:-}" in
      play)
        is_running "lib/humanoi_games/rps_game" || { echo "✗ start the game first (another window): arm rps"; exit 1; }
        echo "Rock-paper-scissors! ... (stop: arm rps stop or switch off arm power)"
        ros bash -c "timeout 180 ros2 topic echo /rps/result --once --field data 2>/dev/null & E=\$!; sleep 1.5; \
          ros2 topic pub --once /rps/play std_msgs/msg/Empty '{}' >/dev/null; wait \$E" | rps_result
        ;;
      stop)
        ros timeout 5 ros2 topic pub --once /rps/stop std_msgs/msg/Empty "{}" >/dev/null && echo "Game stop sent" \
          || echo "✗ nothing listening on /rps/stop — the game isn't running"
        ;;
      ""|camera|random|topic|nohand|*:=*)
        player=camera; hand=true; extra=()
        for a in "$@"; do
          case "$a" in
            camera|random|topic) player=$a ;;
            nohand) hand=false ;;
            *:=*) extra+=("$a") ;;  # passed on to rps.launch.py, e.g. pump_deg:=4
            *) echo "✗ unknown '$a' — see: arm rps help"; exit 1 ;;
          esac
        done
        is_running ros2_control_node || { echo "✗ start the arm system first (arm start left)"; exit 1; }
        if is_running "lib/humanoi_games/rps_game"; then echo "✗ game already running — play: arm rps play"; exit 1; fi
        share=""
        if is_running "lib/ar_program/arm_program"; then  # player owns the hand port -> the game uses its hand controller
          share="hand_node:=false"
          echo "Program player is running → the game shares its hand controller. One thing at a time: don't run a program"
          echo "  during a game (arm remote / arm up demo take turns for you)"
        fi
        camera=true; is_running astra_camera && camera=false  # camera already running (e.g. from yolo), don't start it again
        echo "Starting rock-paper-scissors (player: $player · hand: $hand ${extra[*]}) — keep this window open, Ctrl+C stops"
        echo "Play 1 round: arm rps play (another window) · teach the ready pose first: arm teach left rps_ready"
        ros_tty ros2 launch humanoi_games rps.launch.py player:="$player" hand:="$hand" camera:="$camera" $share "${extra[@]}"
        ;;
      *)
        cat <<'EOF'
Usage: arm rps [camera|random|topic] [nohand] [name:=value ...]   start the game (keeps running)
       camera = read the player's hand by camera (default) · random = random player (test) · nohand = no real hand
       Tunable, e.g. pump_deg:=4 (joint 1 wind-up: 5° = 8.6 s, 4° = 7.7, 3° = 6.7) · robot_choice:=rock
       Player = the hand nearest the camera (depth) · max_distance:=1.5 hands farther away (m) are ignored, 0 = off
       · rival_gap:=0.25 another hand this close to the player's distance = "one player only" warning on the game screen
     arm rps play                           play 1 round, wait for the end and report the result
     arm rps stop                           stop the game midway
EOF
        exit 1 ;;
    esac
    ;;

  tray)  # camera + locate the tray from ArUco marker id 1 (humanoi_vision tray.launch.py) — view /tray/image/compressed
    if is_running "lib/humanoi_vision/tray_detector"; then
      echo "✗ tray locator already running"; exit 1
    fi
    if is_running "lib/astra_camera/astra_camera_node"; then  # only one program at a time can open the camera
      echo "✗ camera already in use (hand_eye_calibrate / yolo / arm rps) — close that window first"
      echo "  or use the camera that's already open: arm tray camera:=false"; exit 1
    fi
    ros_tty ros2 launch humanoi_vision tray.launch.py "$@"
    ;;

  yolo)  # camera + YOLO object detection + 3D position from depth (humanoi_vision yolo.launch.py) — view /yolo/image/compressed
    # Pi: the Hailo card's server (systemd hailo-yolo-server) is already running · notebook/PC: start scripts/gpu_yolo_server.py
    # on this machine's GPU (one-time install: bash ~/Humanoi/scripts/setup_gpu_yolo.sh) — stops again when this window closes
    if is_running "lib/humanoi_vision/yolo_node"; then
      echo "✗ YOLO already running"; exit 1
    fi
    extra=()
    if is_running "lib/astra_camera/astra_camera_node"; then  # camera already open (arm rps / tray) — share it, don't open it twice
      echo "Camera already running — using it (camera:=false)"; extra=(camera:=false)
    fi
    srv_pid=""
    if [ ! -e /dev/hailo0 ] && ! (exec 3<>/dev/tcp/127.0.0.1/5555) 2>/dev/null; then
      py="$HOME/humanoi-yolo/bin/python"
      [ -x "$py" ] && "$py" -c 'import ultralytics' 2>/dev/null \
        || { echo "✗ no Hailo card and YOLO isn't installed on this machine — once: bash ~/Humanoi/scripts/setup_gpu_yolo.sh"; exit 1; }
      model="${YOLO_MODEL:-yolo11m.pt}"
      echo "No Hailo card — YOLO on this machine's GPU ($model) · log: /tmp/gpu_yolo_server.log"
      "$py" "$HOME/Humanoi/scripts/gpu_yolo_server.py" --model "$model" > /tmp/gpu_yolo_server.log 2>&1 &
      srv_pid=$!
      trap '[ -n "$srv_pid" ] && kill "$srv_pid" 2>/dev/null' EXIT
      for _ in $(seq 60); do
        grep -q "^Ready" /tmp/gpu_yolo_server.log 2>/dev/null && break
        kill -0 "$srv_pid" 2>/dev/null || { echo "✗ YOLO server stopped:"; tail -5 /tmp/gpu_yolo_server.log; exit 1; }
        sleep 1
      done
      grep -E "^(Model loaded|Ready)" /tmp/gpu_yolo_server.log
    fi
    docker exec -it "$C" /entrypoint.sh ros2 launch humanoi_vision yolo.launch.py "${extra[@]}" "$@"
    ;;

  tray-teach)  # shortcut tray-pick teaching: touch poses to find the camera direction + the real grasp pose (humanoi_vision tray_teach)
    if ! is_running "lib/humanoi_vision/tray_detector"; then
      echo "✗ start the tray locator first (another window): arm tray"; exit 1
    fi
    arm=$(arm_name "${1:-left}")
    [ -n "$arm" ] || { echo "Usage: arm tray-teach [left|right]"; exit 1; }
    ros_tty ros2 run humanoi_vision tray_teach --ros-args -p arm:="$arm"
    ;;

  tray-pick)  # pick the tray using the camera with the taught grasp pose (humanoi_vision tray_pick) — shows the plan first, moves after confirm
    if ! is_running "lib/humanoi_vision/tray_detector"; then
      echo "✗ start the tray locator first (another window): arm tray"; exit 1
    fi
    if ! is_running ros2_control_node; then
      echo "✗ arm system not running — arm start left first"; exit 1
    fi
    if ! is_running "lib/humanoi_games/amazinghand_node"; then
      echo "✗ hand controller not running — arm player first (drives the fingers for tray_grip0 / tray_grip)"; exit 1
    fi
    arm=$(arm_name "${1:-left}")
    [ -n "$arm" ] || { echo "Usage: arm tray-pick [left|right]"; exit 1; }
    ros_tty ros2 run humanoi_vision tray_pick --ros-args -p arm:="$arm"
    ;;

  hand-side)  # hand kit fitted (right = the first right-hand kit, left = the left-hand kit) — both use IDs 1-8, can't be told apart automatically
    f=/humanoi_ws/src/humanoi_games/config/hand_side
    boards=/humanoi_ws/src/humanoi_games/config/hand_boards.yaml
    if ros test -f "$boards"; then  # two hands: each arm's board/hand kit is in this file — hand-side is no longer used
      echo "Each arm's hand is set in $boards (bound by board serial number):"
      ros grep -E "^(left|right):" "$boards" | sed 's/^/  /'
      echo "  edit that file if you move a hand kit/board · serials of the plugged-in boards: arm hand-scan"
      exit 0
    fi
    case "${1:-}" in
      "")
        side=$(ros cat "$f" 2>/dev/null || echo right)
        echo "Current hand kit: $side   (change: arm hand-side left|right)" ;;
      left|right)
        if is_running "lib/humanoi_games/amazinghand_node" || is_running "lib/humanoi_games/hand_teach" \
          || is_running "lib/humanoi_games/hand_calibrate"; then
          echo "✗ hand in use (arm player / arm rps / hand-teach / hand-calibrate) — close it, then change"; exit 1
        fi
        ros sh -c "mkdir -p ${f%/*} && echo $1 > $f" && echo "Set to the $([ "$1" = left ] && echo left || echo right) hand kit" \
          "— calibration values and taught gestures are per hand kit" ;;
      *) echo "Usage: arm hand-side [left|right]"; exit 1 ;;
    esac
    ;;

  hand-scan)  # check all hand boards: which servo IDs answer, which baud, what voltage (read-only) — humanoi_games/hand_scan.py
    if is_running "lib/humanoi_games/amazinghand_node" || is_running "lib/humanoi_games/hand_teach"       || is_running "lib/humanoi_games/hand_calibrate"; then
      echo "✗ hand port in use (arm player / arm rps / hand-teach / hand-calibrate) — close it first"; exit 1
    fi
    ros_tty ros2 run humanoi_games hand_scan
    ;;

  hand-teach)  # pose the hand yourself (jog finger by finger / go limp to bend by hand), then save — humanoi_games/hand_teach.py
    if is_running "lib/humanoi_games/amazinghand_node" || is_running "lib/humanoi_games/hand_calibrate"; then
      echo "✗ hand port in use (arm player / arm rps / arm hand-calibrate) — close it first"; exit 1
    fi
    arm=$(arm_name "${1:-left}")
    [ -n "$arm" ] || { echo "Usage: arm hand-teach [left|right]   (which arm the hand is on)"; exit 1; }
    ros_tty ros2 run humanoi_games hand_teach --arm "$arm"
    ;;

  hand-calibrate)  # set the finger middle positions (MiddlePos) of the AmazingHand by eye — humanoi_games/hand_calibrate.py
    if is_running "lib/humanoi_games/amazinghand_node" || is_running "lib/humanoi_games/hand_teach"; then
      echo "✗ hand port in use (arm player / arm rps / arm hand-teach) — close it first"; exit 1
    fi
    arm=left
    case "${1:-}" in left|l|1|ซ้าย|right|r|2|ขวา) arm=$(arm_name "$1"); shift ;; esac
    ros_tty ros2 run humanoi_games hand_calibrate --arm "$arm" "$@"
    ;;

  stop)
    ros timeout 5 ros2 topic pub --once /arm/stop std_msgs/msg/Empty "{}" >/dev/null && echo "Stop sent (all arms)" \
      || echo "✗ nothing listening on /arm/stop — the program player isn't running (arm player)"
    ;;

  list)
    ros ros2 run ar_program teach --list
    ;;

  show)  # show round by round (humanoi_mission show / show_setup — config/shows.yaml, routes.yaml) · a program name = program table (old behavior)
    sub="${1:-}"
    case "$sub" in
      "")
        ros ros2 run humanoi_mission show list
        echo "View an arm program as a table: arm show <program name> · all commands: arm help show"
        ;;
      check)
        [ $# -ge 2 ] || { echo "Usage: arm show check <show name>"; exit 1; }
        ros ros2 run humanoi_mission show check "$2"
        ;;
      route-record|route-set|dock-save|dock-set|verify)
        case "$sub" in
          route-record|dock-save)
            is_running "lib/humanoi_base/relay_bridge" || { echo "✗ start the base first: arm base (another window)"; exit 1; } ;;
        esac
        if [ "$sub" = dock-save ] && ! is_running "ldlidar"; then
          echo "✗ start the lidar first: arm lidar (another window)"; exit 1
        fi
        ros_tty ros2 run humanoi_mission show_setup "$@"
        docker exec "$C" chown 1000:1000 /humanoi_ws/src/humanoi_mission/config/routes.yaml 2>/dev/null
        ;;
      test)  # test the show controller in full simulation (separate ROS_DOMAIN_ID, doesn't disturb the real system) — tools/show_sim
        [ -d "$HOME/Humanoi/tools/show_sim" ] || { echo "✗ ~/Humanoi/tools/show_sim not found"; exit 1; }
        docker exec "$C" rm -rf /tmp/show_sim && docker cp "$HOME/Humanoi/tools/show_sim" "$C:/tmp/show_sim" >/dev/null \
          && ros_tty bash /tmp/show_sim/run_show_tests.sh
        ;;
      *)
        if docker exec "$C" python3 -c 'import sys, yaml
d = yaml.safe_load(open(sys.argv[1])) or {}
sys.exit(0 if sys.argv[2] in (d.get("shows") or {}) else 1)' \
             /humanoi_ws/src/humanoi_mission/config/shows.yaml "$sub" 2>/dev/null; then
          if is_running "lib/humanoi_base/rc_arm_trigger"; then
            echo "✗ arm remote is running (SWB would trigger a second program) — close that window first"; exit 1
          fi
          if is_running "lib/humanoi_mission/show run" || is_running "lib/humanoi_mission/mission"; then
            echo "✗ a show / mission is running in another window — close it first (q or Ctrl+C)"; exit 1
          fi
          ros_tty ros2 run humanoi_mission show run "$sub"
          docker exec "$C" chown -R 1000:1000 /humanoi_ws/arm_logs 2>/dev/null
        else
          ros ros2 run ar_program teach --show "$sub"  # not a show name = show the program as a table (old command)
        fi
        ;;
    esac
    ;;

  teach)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [ $# -ge 2 ] || { echo "Usage: arm teach <left|right> <pose name>   (saves that arm's current pose)"; exit 1; }
    need_no_trim_pending "$arm"
    ros ros2 run ar_program teach "$2" --arm "$arm"
    ;;

  program)
    [ $# -ge 2 ] || { cat <<'EOF'
Usage: arm program <program name> <step1> <step2> ...
  Each step = <left arm>/<right arm>[/<left hand>[/<right hand>]]   use - for no move   wait=seconds = wait
  Hand gestures: rock paper scissors point like windup victory nonono relax · fun: rockon count ripple beckon two three
  Arm and hand in one step move together — arm first, then close the hand: split into act1/- then -/-/rock
  e.g.  arm program pick2 act1/act1 act2/- act3/act2 -/act3 wait=1.0 rest/rest
        arm program grab act1/- -/-/rock act2/-/paper
EOF
      exit 1; }
    ros ros2 run ar_program teach --program "$@"
    ;;

  delete)
    arm=$(arm_name "${1:-}")
    [ -n "$arm" ] && [ $# -ge 2 ] || { echo "Usage: arm delete <left|right> <pose name>"; exit 1; }
    ros ros2 run ar_program teach --delete "$2" --arm "$arm"
    ;;

  delete-program)
    [ $# -ge 1 ] || { echo "Usage: arm delete-program <program name>"; exit 1; }
    ros ros2 run ar_program teach --delete-program "$1"
    ;;

  j1-load)  # arm weight load on J1 for every pose, compared with calibrate time — ar_program/j1_load.py
    arm=$(arm_name "${1:-}")
    ros ros2 run ar_program teach --j1-load ${arm:+--arm "$arm"}
    ;;

  broke)  # log an event (slip/crash/...) + the related moves from motion_log — ar_program/broke.py
    [ $# -ge 1 ] || { ros ros2 run ar_program broke --help; exit 1; }
    if [ -t 0 ]; then ros_tty ros2 run ar_program broke "$@"; else ros ros2 run ar_program broke "$@"; fi
    docker exec "$C" chown -R 1000:1000 /humanoi_ws/arm_logs 2>/dev/null  # files from the container are owned by root
    ;;

  off)
    echo "Stopping everything arm-related (arms hold their current pose)..."
    for p in "ros2 launch ar_program" "ros2 launch ar_dual" "ros2 launch ar_gz_bringup" \
             "ros2 launch ar_hardware_interface" "lib/humanoi_base/rc_arm_trigger" "ar_calibrate.py" \
             "ros2 launch humanoi_games"; do
      docker exec "$C" pkill -INT -f "$p" 2>/dev/null
    done
    for _ in $(seq 1 15); do
      is_running ros2_control_node || is_running move_group || is_running "lib/ar_program/arm_program" \
        || is_running "lib/humanoi_games" || break
      sleep 1
    done
    for p in ros2_control_node move_group lib/ar_program/arm_program lib/ar_program/motion_log spawner rviz2 \
             lib/humanoi_games \
             "__node:=left_description_publisher" "__node:=right_description_publisher" \
             lib/joint_state_publisher/joint_state_publisher; do
      docker exec "$C" pkill -9 -f "$p" 2>/dev/null
    done
    bash "$0" status
    ;;

  up)  # start the show set in tmux (lidar base arm player camera show) — network / SSH drops don't kill programs, RC control continues
    command -v tmux >/dev/null || { echo "✗ tmux not installed — install once (needs internet): sudo apt install tmux"; exit 1; }
    S=humanoi
    me="bash $(realpath "$0")"
    win() {  # win <name> <arm command...> — when it ends/crashes, the window stays open to read
      local name=$1; shift
      local cmdline="$me $*; echo; read -r -p '[$name] finished — Enter = close this window' _"
      if tmux has-session -t "$S" 2>/dev/null; then tmux new-window -t "$S" -n "$name" "$cmdline"
      else tmux new-session -d -s "$S" -n "$name" "$cmdline"; fi
    }
    wait_for() {  # wait_for <pattern> <name> <seconds>
      for _ in $(seq 1 "$3"); do is_running "$1" && return 0; sleep 1; done
      echo "✗ $2 didn't come up within $3 seconds — check that window: tmux attach -t $S"; return 1
    }
    if [ "${1:-}" = greet ]; then  # show set: greeting by face + rock-paper-scissors from the RC remote (show modes)
      shift
      which=left; case "${1:-}" in left|right|both) which=$1; shift ;; esac
      progs=("$@")
      if [ ${#progs[@]} -eq 0 ]; then
        echo "Usage: arm up greet [left|right|both] <greeting program> ...   e.g. arm up greet left hello_pose wave2"
        echo "  SWD up = greeting (someone facing the robot = random program) · SWB down = rock-paper-scissors"
        echo "  (raised open hand = play a round) · SWB up = back to greeting · SWD down = stop everything"; exit 1
      fi
      if tmux has-session -t "$S" 2>/dev/null; then echo "Set already running — view: tmux attach -t $S · stop: arm down"; exit 0; fi
      echo "Checking..."; check_items "${progs[@]}" rps || { echo "✗ fix the items above first (nothing started)"; exit 1; }
      [ -e "$MEGA" ] || { echo "✗ Mega not found ($MEGA) — the RC switches come through the Mega"; exit 1; }
      echo "Starting the greet show in tmux '$S' (arms: $which · greetings: ${progs[*]}):"
      echo "  lidar → base (RC switches + guard) → arm start → player → rps game (camera) → greeter → remote (show modes)"
      echo " • Arms calibrated (no arm power cut since) · space around the arms clear · RC remote on"
      echo " • SWD up = greeting · SWB down = rock-paper-scissors (raised open hand = a round) · SWB up = greeting · SWD down = stop"
      echo " • Watch: tmux attach -t $S (Ctrl+B then n = next window · Ctrl+B then d = detach, keeps running)"
      read -r -p "Ready? Press Enter (cancel: Ctrl+C) " _
      win lidar lidar
      wait_for ldlidar "lidar" 20 || echo "  ! no lidar — the guard then blocks all wheel moves (arms + hands still work)"
      win base base; wait_for "lib/humanoi_base/relay_bridge" "base" 20 || exit 1
      if [ "$which" = both ]; then win arms start; else win arms start "$which"; fi
      for a in left right; do
        [ "$which" = both ] || [ "$which" = "$a" ] || continue
        wait_for "__node:=${a}_controller_manager" "$a arm" 40 || exit 1
      done
      sleep 8  # the arm controllers load their controllers
      win player player; wait_for "lib/ar_program/arm_program" "program player" 30 || exit 1
      sleep 3; win rps rps camera replay_gesture:=paper replay_timeout:=0
      wait_for "lib/humanoi_games/rps_game" "rps game" 40 || exit 1
      wait_for astra_camera "camera" 30 || exit 1
      win greet greet "${progs[@]}"; wait_for "lib/humanoi_vision/greeter" "greeter" 30 || exit 1
      win remote remote session; wait_for "lib/humanoi_base/rc_arm_trigger" "RC switches" 20 || exit 1
      tmux select-window -t "$S:remote"
      echo "✓ All up — flick SWD up to start greeting · view: tmux attach -t $S · stop the whole set: arm down"
      exit 0
    fi
    if [ "${1:-}" = demo ]; then  # arm + hand demo set: programs (+ the game) played one by one from the RC remote
      shift
      which=both; case "${1:-}" in left|right|both) which=$1; shift ;; esac
      items=("$@")
      if [ ${#items[@]} -eq 0 ]; then
        echo "Usage: arm up demo [left|right|both] <program|rps> ...   e.g. arm up demo left hello rps wave"
        echo "  SWB = next item (moves on only after it finishes OK) · SWD = stop · program names: arm list"; exit 1
      fi
      if tmux has-session -t "$S" 2>/dev/null; then echo "Set already running — view: tmux attach -t $S · stop: arm down"; exit 0; fi
      echo "Checking the playlist..."; check_items "${items[@]}" || { echo "✗ fix the items above first (nothing started)"; exit 1; }
      [ -e "$MEGA" ] || { echo "✗ Mega not found ($MEGA) — the RC switches come through the Mega"; exit 1; }
      rps=0; [[ " ${items[*]} " == *" rps "* ]] && rps=1
      echo "Starting the demo set in tmux '$S' (arms: $which · playlist: ${items[*]}):"
      echo "  lidar → base (RC switches + guard) → arm start → player$([ $rps = 1 ] && echo " → rps game (camera)") → remote"
      echo " • Arms calibrated (no arm power cut since) · space around the arms clear"
      echo " • SWB = play the next item · SWD = stop (then SWB plays the same item again) · RC sticks still drive the base"
      echo " • Watch: tmux attach -t $S (Ctrl+B then n = next window · Ctrl+B then d = detach, keeps running)"
      read -r -p "Ready? Press Enter (cancel: Ctrl+C) " _
      win lidar lidar
      wait_for ldlidar "lidar" 20 || echo "  ! no lidar — the guard then blocks all wheel moves (arms + hands still work)"
      win base base; wait_for "lib/humanoi_base/relay_bridge" "base" 20 || exit 1
      if [ "$which" = both ]; then win arms start; else win arms start "$which"; fi
      for a in left right; do
        [ "$which" = both ] || [ "$which" = "$a" ] || continue
        wait_for "__node:=${a}_controller_manager" "$a arm" 40 || exit 1
      done
      sleep 8  # the arm controllers load their controllers
      win player player; wait_for "lib/ar_program/arm_program" "program player" 30 || exit 1
      if [ $rps = 1 ]; then
        sleep 3; win rps rps camera; wait_for "lib/humanoi_games/rps_game" "rps game" 40 || exit 1
      fi
      win remote remote "${items[@]}"; wait_for "lib/humanoi_base/rc_arm_trigger" "RC switches" 20 || exit 1
      tmux select-window -t "$S:remote"
      echo "✓ All up — SWB plays: ${items[*]} · view: tmux attach -t $S · stop the whole set: arm down"
      exit 0
    fi
    arm=$(arm_name "${1:-left}"); show_name="${2:-ab}"
    [ -n "$arm" ] || { echo "Usage: arm up [left|right] [show name | none]   (default: left ab · none = don't start the show yet)"
                       echo "       arm up demo [left|right|both] <program|rps> ...   (arm + hand demos from the RC remote)"; exit 1; }
    if tmux has-session -t "$S" 2>/dev/null; then  # already running (e.g. arm up left none during on-site setup) -> add the show
      if [ "$show_name" != none ] && ! tmux list-windows -t "$S" -F '#W' | grep -qx show; then
        win show show "$show_name"
        tmux select-window -t "$S:show"
        echo "✓ Added show window $show_name — waiting for SWB · view: tmux attach -t $S"
      else
        echo "Show set already running — view: tmux attach -t $S · stop: arm down"
      fi
      exit 0
    fi
    cat <<EOF
Starting the show set in tmux '$S' ($([ "$arm" = left ] && echo left || echo right) arm · show $show_name):
  lidar → base → arm start $arm → player → tray$([ "$show_name" != none ] && echo " → show $show_name")
 • Arm calibrated (no arm power cut since) · tray at A · robot parked in front of table A
 • Once up, control with the RC remote (SWB start/confirm · SWD stop), no laptop needed
 • Watch: tmux attach -t $S (Ctrl+B then n = next window · Ctrl+B then d = detach, keeps running)
EOF
    read -r -p "Ready? Press Enter (cancel: Ctrl+C) " _
    win lidar lidar;  wait_for ldlidar "lidar" 20 || exit 1
    win base base;    wait_for "lib/humanoi_base/relay_bridge" "base" 20 || exit 1
    win arms start "$arm"; wait_for "__node:=${arm}_controller_manager" "arm system" 40 || exit 1
    sleep 8  # the arm controller loads its controllers
    win player player; wait_for "lib/ar_program/arm_program" "program player" 30 || exit 1
    win tray tray;    wait_for "lib/humanoi_vision/tray_detector" "camera/tray locator" 40 || exit 1
    if [ "$show_name" = none ]; then
      echo "✓ All up (show not started) — carry on with on-site setup · start the show later: arm up $arm <show name>"; exit 0
    fi
    sleep 5
    win show show "$show_name"
    tmux select-window -t "$S:show"
    echo "✓ All up — show waiting for SWB · view: tmux attach -t $S · stop the whole set: arm down"
    ;;

  down)  # stop the show set started with arm up (Ctrl+C per window, reverse order) — arms hold their pose, power stays on
    S=humanoi
    command -v tmux >/dev/null && tmux has-session -t "$S" 2>/dev/null || { echo "No show set running (arm up)"; exit 0; }
    for w in show remote greet rps tray player arms base lidar; do
      tmux list-windows -t "$S" -F '#W' | grep -qx "$w" || continue
      echo "Stopping $w ..."
      tmux send-keys -t "$S:$w" C-c
      sleep 3
    done
    tmux kill-session -t "$S" 2>/dev/null
    bash "$0" status
    ;;

  check)  # before a show: everything that has to be right, nothing moves · arm check <program|rps ...> also checks a demo playlist
    bad=0; H=$HOME/Humanoi
    pass() { echo "  ✓ $*"; }; fail() { echo "  ✗ $*"; bad=1; }; note() { echo "  ! $*"; }
    echo "Pi"
    free=$(df -BG --output=avail / | tail -1 | tr -dc 0-9)
    if [ "$free" -ge 2 ]; then pass "disk: ${free} GB free"
    else fail "disk: only ${free} GB free — see what grew: du -sh ~/Humanoi/* ~/.xsession-errors"; fi
    if [ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ]; then pass "clock synced ($(date '+%F %H:%M'))"
    else note "clock not synced (no internet?) — the Pi has no RTC, so log times may be off"; fi
    thr=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)
    case "$thr" in
      0x0) pass "power: no under-voltage / throttling since boot" ;;
      "") ;;
      *) note "power: throttled=$thr since boot (under-voltage?) — check the Pi's PSU and cable" ;;
    esac
    temp=$(vcgencmd measure_temp 2>/dev/null | tr -dc 0-9.)
    if [ -n "$temp" ]; then
      if awk "BEGIN { exit !($temp < 75) }"; then pass "CPU ${temp}°C"; else note "CPU ${temp}°C — hot, check the fan"; fi
    fi
    if command -v tmux >/dev/null; then pass "tmux installed (arm up)"; else fail "tmux missing — sudo apt install tmux (needs internet)"; fi
    if [ -f "$H/DEPLOYED_VERSION" ]; then pass "code: $(head -1 "$H/DEPLOYED_VERSION" | cut -c1-90)"
    else note "no DEPLOYED_VERSION — code wasn't sent with the current sync_to_pi.sh yet (version unknown)"; fi
    if nmcli -t -f NAME connection show 2>/dev/null | grep -qx humanoi-hotspot; then
      pass "event hotspot set up (Humanoi-Show)"
    else note "event hotspot not set up — venue WiFi fails = no way in: bash ~/Humanoi/scripts/show-net.sh hotspot-setup"; fi

    echo "Container"
    cont=0
    if ! docker ps --format '{{.Names}}' | grep -qx "$C"; then
      fail "container $C not running — cd ~/Humanoi && docker compose up -d"
    else
      cont=1
      img=$(docker inspect -f '{{.Config.Image}}' "$C")
      pass "container up (image $img, built $(docker image inspect -f '{{.Created}}' "$img" | cut -c1-10))"
      libs='python3 -c "import rustypot, mediapipe" && test -d /opt/ros/jazzy/share/moveit_ros_move_group && command -v teensy_loader_cli'
      if docker exec "$C" sh -c "$libs" >/dev/null 2>&1; then pass "hand/game libraries, MoveIt, teensy loader present"
      else fail "libraries missing in the container (rustypot / mediapipe / MoveIt / teensy loader) — bash ~/Humanoi/scripts/rebuild_image.sh build"; fi
      if docker run --rm --entrypoint sh "$img" -c "$libs" >/dev/null 2>&1; then pass "the image has them too (a re-created container still works)"
      else note "the IMAGE lacks them (installed into this container by hand) — a re-created container loses them:"
           note "  bash ~/Humanoi/scripts/rebuild_image.sh build → switch (when nothing runs)"; fi
      missing=""
      for d in "$H"/ros2_ws/src/*/; do
        [ -f "$d/package.xml" ] && [ ! -e "$d/COLCON_IGNORE" ] || continue
        pkg=$(sed -n 's:.*<name>\(.*\)</name>.*:\1:p' "$d/package.xml" | head -1)
        [ -d "$H/ros2_ws/install/$pkg" ] || missing="$missing $pkg"
      done
      if [ -z "$missing" ]; then pass "workspace built (every package installed)"
      else fail "not built:$missing — docker exec $C /entrypoint.sh bash -c 'cd /humanoi_ws && colcon build --symlink-install'"; fi
      p=$(trim_pending) && fail "zero trim of arm $p changed but the board has the old one — arm off → arm zero <arm> → arm start"
    fi

    echo "USB devices (arm power on for the Teensys)"
    if [ -e "$MEGA" ]; then pass "Mega (wheels + RC switches)"; else fail "Mega not found — the RC switches and wheels need it"; fi
    if ls /dev/serial/by-id/*CP210* >/dev/null 2>&1; then pass "lidar"; else note "lidar not found — the guard blocks all wheel moves without it"; fi
    nt=$(lsusb 2>/dev/null | grep -ci "16c0:0483")
    if [ "$nt" -ge 1 ]; then pass "Teensy boards: $nt"; else fail "no Teensy board — arm power on? (plug USB only with arm power OFF)"; fi
    if [ $cont = 1 ] && [ "$nt" -ge 1 ]; then
      if is_running ros2_control_node || is_running ar_calibrate.py || is_running ar_ports.py; then echo "    (board names not read — the arm system / calibrate is using the boards)"
      else ros ros2 run ar_dual ar_ports.py --list 2>&1 | sed 's/^/    /'; fi
    fi
    if lsusb 2>/dev/null | grep -qi "2bc5:"; then pass "Astra camera"; else note "Astra camera not found (rps camera / tray need it)"; fi
    boards="$H/ros2_ws/src/humanoi_games/config/hand_boards.yaml"
    if [ -f "$boards" ]; then
      while read -r side serial; do
        if ls /dev/serial/by-id/*"$serial"* >/dev/null 2>&1; then pass "$side hand board ($serial)"
        else note "$side hand board ($serial) not plugged in"; fi
      done < <(sed -nE 's/^([a-z]+): *\{ *board: *([A-Za-z0-9]+).*/\1 \2/p' "$boards")
    fi
    if [ -e /dev/hailo0 ]; then :
    elif "$HOME/humanoi-yolo/bin/python" -c 'import ultralytics' 2>/dev/null; then pass "YOLO on this machine's GPU (arm yolo)"
    else note "no Hailo card / GPU YOLO — YOLO unavailable (arm/hand demos don't need it) · notebook: bash scripts/setup_gpu_yolo.sh"; fi

    echo "Robot data (poses, trims, calibration)"
    if [ -f "$H/.site_data_synced" ]; then
      changed=$(cd "$H" && md5sum -c --quiet .site_data_synced 2>/dev/null | sed 's/: .*//' | tr '\n' ' ')
      if [ -z "$changed" ]; then pass "same as the last sync from the PC"
      else note "changed on the Pi since the last sync (normal after teaching): $changed"
           note "  keep them in git: on the PC bash scripts/pull_site_data.sh → commit"; fi
    else note "no sync record yet — the next scripts/sync_to_pi.sh creates it"; fi
    last=$(ls -t "$H"/backups/site-*.tar.gz 2>/dev/null | head -1)
    if [ -n "$last" ]; then pass "last backup: $(basename "$last")"; else note "no backup yet — arm backup"; fi

    if [ $cont = 1 ]; then
      echo "Running now"
      n=0
      for x in "__node:=left_controller_manager|left arm" "__node:=right_controller_manager|right arm" \
               "lib/ar_program/arm_program|program player" "lib/humanoi_games/amazinghand_node|hand controller" \
               "lib/humanoi_games/rps_game|rps game" "lib/humanoi_base/rc_arm_trigger|RC switches (arm remote)" \
               "lib/humanoi_base/relay_bridge|base (Mega)" "ldlidar|lidar" "astra_camera|camera" "ar_calibrate.py|calibrate"; do
        is_running "${x%%|*}" && { echo "  • ${x#*|}"; n=$((n + 1)); }
      done
      [ $n = 0 ] && echo "  (nothing — e.g. arm calibrate left, then arm up demo left <programs...>)"
      if [ $# -gt 0 ]; then
        echo "Demo playlist"
        check_items "$@" || bad=1
      fi
    fi
    echo
    if [ $bad = 0 ]; then echo "✓ no blockers (lines with ! are worth a look)"; else echo "✗ fix the ✗ lines first"; fi
    exit $bad
    ;;

  backup)  # snapshot of the robot's taught / calibrated files -> ~/Humanoi/backups/site-<time>.tar.gz · arm backup list
    H=$HOME/Humanoi; mkdir -p "$H/backups"
    if [ "${1:-}" = list ]; then
      ls -lt "$H"/backups/site-*.tar.gz 2>/dev/null | head -20 || echo "No backups yet — arm backup"
      exit 0
    fi
    f="$H/backups/site-$(date +%Y%m%d-%H%M%S).tar.gz"
    files=()
    while read -r x; do [ -e "$H/$x" ] && files+=("$x"); done < <(site_files)
    [ -f "$H/DEPLOYED_VERSION" ] && files+=(DEPLOYED_VERSION)
    tar -C "$H" -czf "$f" "${files[@]}" || { echo "✗ backup failed"; exit 1; }
    echo "✓ ${#files[@]} files → $f ($(du -h "$f" | cut -f1))"
    echo "  Restore one file: tar -xzf $f -C ~/Humanoi <path>   (list: tar -tzf $f)"
    echo "  Copy to the PC:   scp $(whoami)@$(hostname).local:$f ."
    ;;

  report)  # bundle what's needed to debug a problem -> ~/Humanoi/reports/report-<time>.tar.gz · arm report "what happened"
    H=$HOME/Humanoi; stamp=$(date +%Y%m%d-%H%M%S); R="$H/reports/report-$stamp"
    mkdir -p "$R/tmux" "$R/arm_logs" "$R/ros_log"
    echo "${*:-(no note)}" > "$R/note.txt"
    echo "Collecting (about 20 s)..."
    NO_COLOR=1 bash "$0" check > "$R/check.txt" 2>&1
    NO_COLOR=1 bash "$0" status > "$R/status.txt" 2>&1
    { date; uptime; echo; df -h /; free -h; vcgencmd measure_temp; vcgencmd get_throttled; echo; lsusb; echo
      ls -l /dev/serial/by-id/ /dev/serial/by-path/; echo; ip -br addr; nmcli -t dev 2>/dev/null; echo
      docker ps -a; docker images; } > "$R/system.txt" 2>&1
    journalctl -k -n 300 --no-pager > "$R/kernel.txt" 2>&1
    if command -v tmux >/dev/null && tmux has-session -t humanoi 2>/dev/null; then
      for w in $(tmux list-windows -t humanoi -F '#W'); do
        tmux capture-pane -p -J -S -5000 -t "humanoi:$w" > "$R/tmux/$w.txt" 2>&1
      done
    fi
    find "$H/ros2_ws/arm_logs" -type f -mtime -3 -exec cp {} "$R/arm_logs/" \; 2>/dev/null
    docker exec "$C" sh -c 'cd /root/.ros/log 2>/dev/null && ls -t | head -30 | xargs -r tar -cf - 2>/dev/null' \
      | tar -C "$R/ros_log" -xf - 2>/dev/null
    files=()
    while read -r x; do [ -e "$H/$x" ] && files+=("$x"); done < <(site_files)
    tar -C "$H" -czf "$R/site_data.tar.gz" "${files[@]}" 2>/dev/null
    cp "$H/DEPLOYED_VERSION" "$R/" 2>/dev/null
    tar -C "$H/reports" -czf "$R.tar.gz" "report-$stamp" && rm -rf "$R"
    echo "✓ $R.tar.gz ($(du -h "$R.tar.gz" | cut -f1)) — check, status, system, kernel log, tmux windows, arm logs, ROS logs, robot data"
    echo "  Copy to the PC: scp $(whoami)@$(hostname).local:$R.tar.gz ."
    ;;

  help|-h|--help)
    show_help "${1:-}"
    ;;

  *)
    echo "✗ Unknown command 'arm $cmd'"
    if [[ "$cmd" =~ ^[a-z][a-z-]+$ ]]; then  # commands that start the same way
      hits=$(help_text | grep -E "^   arm ${cmd:0:3}" || true)
      [ -n "$hits" ] && { echo "Similar commands:"; echo "$hits"; }
    fi
    echo "All commands: arm help · one topic: arm help <topic> ($HELP_TOPICS)"
    exit 1
    ;;
esac
