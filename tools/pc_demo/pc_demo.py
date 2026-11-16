#!/usr/bin/env python3
"""Drive the robot straight from a Windows PC/notebook — no Pi, no ROS, no Ubuntu.

Arms (Teensy, AR4_ROS2_seq firmware) and wheels (base Mega, humanoi_base_mega firmware) over USB serial.
Needs Python 3 + pyserial + pyyaml, and the ar4 repo next to Humanoi (Desktop\\Humanoi + Desktop\\ar4).
Hands, lidar, camera and YOLO are not covered.

  python pc_demo.py ports                          which boards are plugged in (read only)
  python pc_demo.py wiggle <left|right> [deg]      J4, J5, J6 one at a time: there and back (default 15 deg)
                                                   relative to where the arm is now — no calibration needed
  python pc_demo.py poses                          list taught poses and programs (programs.yaml)
  python pc_demo.py pose <left|right> <pose>       go to a taught pose          } the arm must be calibrated
  python pc_demo.py program <name> [loops]         play a taught program        } since its power came on
  python pc_demo.py base <dir> [seconds]           drive the wheels: fwd back left right ccw cw (default 1 s, max 5)
  python pc_demo.py teach <left|right>             jog joint by joint from the keyboard and save poses   } calibrated
  python pc_demo.py newprog <name> <step> ...      save a program: steps <left pose>/<right pose> (- = still) or wait=<s>
                                                   e.g.  newprog wave2 move_readyP2/- wave_1/- wave_2/- wait=1 move_readyP2/-

Options: --speed <deg/s> for arm moves (default 10, max 20) · --yes skips the "type y" confirmation

Safety: every move asks first (type y). Ctrl+C stops: the arm holds where it is, the wheels stop.
  Calibrate first (pose / program): python ..\\..\\..\\ar4\\ar4_ws\\src\\ar_dual\\scripts\\ar_calibrate.py COMx
      --arm left --step 2 6 5 4 3 1
  Wheels: the RC remote must be on, SWA down, sticks centred (the Mega only takes PC commands then). The lidar guard
  is off, because this script never sends guard messages — lift the wheels or keep the area clear.
"""
import math
import re
import os
import sys
import threading
import time

import serial
import yaml
from serial.tools import list_ports

HERE = os.path.dirname(os.path.abspath(__file__))
AR4_SRC = os.path.normpath(os.environ.get("AR4_SRC", os.path.join(HERE, "..", "..", "..", "ar4", "ar4_ws", "src")))
AR_SCRIPTS = os.path.join(AR4_SRC, "ar_dual", "scripts")
PROGRAMS = os.path.join(AR4_SRC, "ar_program", "config", "programs.yaml")
if not os.path.isdir(AR_SCRIPTS):
    sys.exit(f"✗ ar4 repo not found at {AR4_SRC} — put it next to Humanoi as 'ar4' or set AR4_SRC")
sys.path.insert(0, AR_SCRIPTS)
from ar_ports import ask, probe, read_joints, teensy_ports  # noqa: E402
from ar_zero import set_speed  # noqa: E402
sys.path.insert(0, os.path.join(AR4_SRC, "ar_program"))
from ar_program import programs  # noqa: E402  same pose file format and checks as arm teach / arm program on the Pi

AXES = "ABCDEF"
# ROS angle (deg) = angle the board reports + this (joint_offsets_ in the vendor's ar_hardware_interface.cpp)
DRIVER_OFFSETS = [170.0, -42.0, -89.0, -165.0, -105.0, -155.0]
# Joint limits (deg) before the zero trim, from ar_dual/urdf/ar_arm.xacro — targets outside are refused
JOINT_LIMITS_DEG = [(-170, 170), (-42, 90), (-89, 52), (-165, 165), (-105, 105), (-155, 155)]
TRIMS = os.path.join(AR4_SRC, "ar_dual", "config", "zero_trims.yaml")
TICK = 0.05            # s between interpolated MT commands (20 Hz)
MAX_SPEED = 20.0       # deg/s — the board caps J1 at 11.25 deg/s anyway (joint_speed.yaml)
J1_CAP = 10.5          # deg/s — keep J1 under the board's ceiling so the commanded path stays in step
MEGA_VIDS = (0x2341, 0x2A03)  # genuine Arduino Mega — the arm Nanos are CH340 (0x1A86), never touched here
BASE_DIRS = {          # wheel directions FL FR RL RR, same mapping as relay_bridge (mecanum)
    "fwd": "FFFF", "back": "BBBB",
    "left": "BFFB", "right": "FBBF",
    "ccw": "BFBF", "cw": "FBFB",
}
BASE_MAX_S = 5.0
OPTS = {"yes": False, "speed": 10.0}


# ---------------------------------------------------------------- helpers
def confirm(what):
    print(what)
    if OPTS["yes"]:
        return
    if input("Type y to go, anything else cancels: ").strip().lower() != "y":
        sys.exit("cancelled — nothing moved")


def find_arm(name):
    ports = teensy_ports()
    for p in ports:
        info = probe(p)
        if info["name"] == name:
            return p
    found = ", ".join(f"{p}={probe(p)['name']}" for p in ports) or "no Teensy"
    sys.exit(f"✗ {name} arm not found ({found}) — arm power on? (plug USB only with arm power OFF)")


def arm_arg(s):
    s = (s or "").lower()
    a = {"l": "left", "left": "left", "1": "left", "r": "right", "right": "right", "2": "right"}.get(s)
    if not a:
        sys.exit("✗ arm must be left or right")
    return a


def mt(ser, pos):
    return ask(ser, "MT" + "".join(f"{a}{v:.4f}" for a, v in zip(AXES, pos)), "JP", wait=0.5)


def hold(ser):
    """Stop the arm where it is: the target becomes the current position"""
    now = read_joints(ser)
    if now:
        mt(ser, now)


class Arm:
    def __init__(self, name):
        self.name = name
        self.port = find_arm(name)
        self.ser = serial.Serial(self.port, 115200, timeout=0.3)
        time.sleep(0.2)
        if read_joints(self.ser) is None:
            sys.exit(f"✗ {name} arm ({self.port}) doesn't answer — calibrating, or another program has the port?")
        set_speed(self.ser, f" {name}")

    def now(self):
        p = read_joints(self.ser)
        if p is None:
            raise RuntimeError(f"{self.name} arm stopped answering")
        return p

    def close(self):
        try:
            hold(self.ser)
        finally:
            self.ser.close()


def plan(start, target, speed):
    """Ticks to go start -> target with every joint arriving together, J1 under its cap"""
    t = 0.0
    for i, (a, b) in enumerate(zip(start, target)):
        v = min(speed, J1_CAP) if i == 0 else speed
        t = max(t, abs(b - a) / v)
    return max(1, math.ceil(t / TICK))


def move_arms(moves, speed):
    """moves = {Arm: target board-deg list} — interpolated together, then wait until each arm is there"""
    starts = {arm: arm.now() for arm in moves}
    n = max(plan(starts[a], moves[a], speed) for a in moves)
    t0 = time.monotonic()
    for k in range(1, n + 1):
        f = k / n
        f = f * f * (3 - 2 * f)   # smoothstep: gentle start and stop
        for arm, target in moves.items():
            mt(arm.ser, [s + (e - s) * f for s, e in zip(starts[arm], target)])
        delay = t0 + k * TICK - time.monotonic()
        if delay > 0:
            time.sleep(delay)
    # Keep sending the final target (as ROS does): one MT leaves the reported angle 2.4% of the step past the target
    # (the firmware reports position x1.024 but drives the motor unscaled); repeating it lets the board settle on it
    end = time.monotonic() + 10
    while time.monotonic() < end:
        done = True
        for arm, target in moves.items():
            vals = mt(arm.ser, target)   # reply = position before this command
            now = [float(v) for v in re.findall(r"[A-F](-?[0-9.]+)", vals or "")]
            if len(now) != 6 or max(abs(x - y) for x, y in zip(now, target)) >= 0.5:
                done = False
        if done:
            return
        time.sleep(0.1)
    print("⚠ an arm didn't reach its target within 10 s (belt slip / blocked joint?) — check it before going on")


def pose_to_board(side, rad):
    with open(TRIMS, encoding="utf-8") as f:
        trim = [float(v) for v in (yaml.safe_load(f) or {}).get(side, [0] * 6)]
    for i, (v, (lo, hi), t) in enumerate(zip(rad, JOINT_LIMITS_DEG, trim)):
        d = math.degrees(v)
        if not lo + t - 0.1 <= d <= hi + t + 0.1:
            sys.exit(f"✗ {side} J{i + 1} {d:.1f}° is outside its limit {lo + t:g}..{hi + t:g}°")
    return [math.degrees(v) - off for v, off in zip(rad, DRIVER_OFFSETS)]


def load_programs():
    with open(PROGRAMS, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def calibrated_warning(arms):
    confirm(f"{' + '.join(arms)} arm must have been calibrated since its power came on — otherwise it moves to the\n"
            "wrong place and can hit the body. Hands mounted: check the path is clear.")


# ---------------------------------------------------------------- commands
def cmd_ports(_args):
    tp = teensy_ports()
    print("Teensy (arms):")
    for p in tp:
        i = probe(p)
        print(f"  {p}: " + (i["error"] or f"firmware {i['fw']} · name {i['name']} · reversed joints {i['dir']}"))
    if not tp:
        print("  none — arm power on?")
    megas = [p.device for p in list_ports.comports() if p.vid in MEGA_VIDS]
    print("Mega (wheels): " + (", ".join(megas) if megas else "not found"))


def cmd_wiggle(args):
    name = arm_arg(args[0] if args else "")
    deg = float(args[1]) if len(args) > 1 else 15.0
    if not 1 <= deg <= 30:
        sys.exit("✗ deg must be 1..30")
    confirm(f"{name} arm: J4, J5, J6 each turn {deg:g}° and back, one at a time, at {OPTS['speed']:g}°/s")
    arm = Arm(name)
    try:
        start = arm.now()
        for j in (3, 4, 5):
            out = list(start)
            # toward the middle of the range (ROS angle 0 = board angle - offset), never toward the end stop
            out[j] += -deg if start[j] + DRIVER_OFFSETS[j] > 0 else deg
            print(f"  J{j + 1}")
            move_arms({arm: out}, OPTS["speed"])
            move_arms({arm: start}, OPTS["speed"])
        print("done")
    finally:
        arm.close()


def cmd_poses(_args):
    data = load_programs()
    for side in ("left", "right"):
        print(f"{side} poses: " + ", ".join((data.get("poses") or {}).get(side, {}) or ["-"]))
    print("programs: " + ", ".join(data.get("programs") or {}))


def cmd_pose(args):
    if len(args) < 2:
        sys.exit("✗ usage: pose <left|right> <pose>")
    name, pose = arm_arg(args[0]), args[1]
    poses = (load_programs().get("poses") or {}).get(name, {})
    if pose not in poses:
        sys.exit(f"✗ no {name} pose '{pose}' — have: {', '.join(poses)}")
    target = pose_to_board(name, poses[pose])
    calibrated_warning([name])
    arm = Arm(name)
    try:
        move_arms({arm: target}, OPTS["speed"])
        print("done")
    finally:
        arm.close()


def cmd_program(args):
    if not args:
        sys.exit("✗ usage: program <name> [loops]")
    data = load_programs()
    prog = (data.get("programs") or {}).get(args[0])
    if not prog:
        sys.exit(f"✗ no program '{args[0]}' — have: {', '.join(data.get('programs') or {})}")
    loops = int(args[1]) if len(args) > 1 else 1
    poses = data.get("poses") or {}
    steps, used = [], set()
    for st in prog:
        if isinstance(st, str):
            st = {"left": st}
        if "wait" in st:
            steps.append(("wait", float(st["wait"])))
            continue
        move = {}
        for side in ("left", "right"):
            p = st.get(side)
            if p and p not in ("still", "-"):
                if p not in poses.get(side, {}):
                    sys.exit(f"✗ program uses {side} pose '{p}' that doesn't exist")
                move[side] = pose_to_board(side, poses[side][p])
                used.add(side)
        steps.append(("move", move))
    calibrated_warning(sorted(used))
    print("(hand gestures in the program are skipped — hands aren't driven from the PC)")
    arms = {side: Arm(side) for side in sorted(used)}
    try:
        for n in range(loops):
            for i, (kind, val) in enumerate(steps, 1):
                if kind == "wait":
                    time.sleep(val)
                    continue
                print(f"  loop {n + 1}/{loops} step {i}/{len(steps)}")
                move_arms({arms[s]: t for s, t in val.items()}, OPTS["speed"])
        print("done")
    finally:
        for a in arms.values():
            a.close()


def cmd_base(args):
    if not args or args[0] not in BASE_DIRS:
        sys.exit(f"✗ usage: base <{'|'.join(BASE_DIRS)}> [seconds]")
    secs = float(args[1]) if len(args) > 1 else 1.0
    if not 0 < secs <= BASE_MAX_S:
        sys.exit(f"✗ seconds must be 0..{BASE_MAX_S:g}")
    megas = [p.device for p in list_ports.comports() if p.vid in MEGA_VIDS]
    if len(megas) != 1:
        sys.exit(f"✗ expected one Mega, found {megas or 'none'}")
    confirm(f"wheels: {args[0]} for {secs:g} s (lidar guard OFF — clear the area or lift the wheels)\n"
            "RC remote on, SWA down, sticks centred")
    log, stop_reader = [], threading.Event()
    with serial.Serial(megas[0], 115200, timeout=0.1) as ser:
        def reader():
            while not stop_reader.is_set():
                line = ser.readline().decode(errors="replace").strip()
                if line.startswith(("MODE:", "WARN:", "READY", "GUARD:")):
                    log.append(line)
                    print(f"  mega: {line}")
        th = threading.Thread(target=reader, daemon=True)
        th.start()
        time.sleep(2.5)  # opening the port resets the Mega — wait for it to boot
        cmd = "W " + " ".join(BASE_DIRS[args[0]]) + "\n"
        try:
            end = time.monotonic() + secs
            while time.monotonic() < end:
                ser.write(cmd.encode())   # resend well inside the Mega's 500 ms timeout
                time.sleep(0.1)
        finally:
            for _ in range(3):
                ser.write(b"S\n")
                time.sleep(0.05)
            time.sleep(0.3)
            stop_reader.set()
            th.join(1)
    if not any(l.startswith("MODE:ROS") for l in log):
        print("! the Mega never reported MODE:ROS — wheels probably didn't move: RC remote on? SWA down? sticks centred?")
    print("stopped")


def load_pose_file():
    """programs.yaml through ar_program.programs, with this machine's zero trims (Windows has no ROS to find them)"""
    with open(TRIMS, encoding="utf-8") as f:
        trims = yaml.safe_load(f) or {}
    programs._TRIMS = {a: [float(v) for v in trims.get(a, [0] * 6)] for a in programs.ARMS}
    return programs.load(PROGRAMS)


TEACH_HELP = """keys:  1-6 pick joint · + / - move it one step · [ ] smaller / bigger step (1, 2, 5, 10, 20°)
       g go to a saved pose · s save the current pose · p print angles · h help · q quit (arm holds where it is)"""
STEPS = [1.0, 2.0, 5.0, 10.0, 20.0]


def read_key():
    """One key press (Windows: no Enter needed) — elsewhere a line of input, first character"""
    try:
        import msvcrt
    except ImportError:
        return (input("> ").strip() or " ")[0]
    k = msvcrt.getwch()
    if k in ("\x00", "\xe0"):   # arrow / function key prefix — ignore the second byte
        msvcrt.getwch()
        return ""
    return k


def cmd_teach(args):
    name = arm_arg(args[0] if args else "")
    calibrated_warning([name])
    data = load_pose_file()
    lim = programs.limits(name)
    arm = Arm(name)
    joint, step = 0, 5.0

    def ros_deg(board):
        return [b + o for b, o in zip(board, DRIVER_OFFSETS)]

    def show():
        now = ros_deg(arm.now())
        print("  " + "  ".join(("[" if i == joint else " ") + f"J{i + 1} {v:7.1f}°" + ("]" if i == joint else " ")
                               for i, v in enumerate(now)) + f"   step {step:g}°")

    print(TEACH_HELP)
    show()
    try:
        while True:
            k = read_key()
            if k in "123456" and k:
                joint = int(k) - 1
                show()
            elif k in ("+", "=", "-", "_") and k:
                board = arm.now()
                target = list(board)
                target[joint] += step if k in "+=" else -step
                lo, hi = (math.degrees(x) for x in lim[programs.JOINTS[joint]])
                if not lo <= target[joint] + DRIVER_OFFSETS[joint] <= hi:
                    print(f"  ✗ J{joint + 1} would pass its limit {lo:.1f}..{hi:.1f}° — not moved")
                    continue
                move_arms({arm: target}, OPTS["speed"])
                show()
            elif k == "[":
                step = STEPS[max(0, STEPS.index(step) - 1)]
                show()
            elif k == "]":
                step = STEPS[min(len(STEPS) - 1, STEPS.index(step) + 1)]
                show()
            elif k == "p":
                show()
            elif k == "h":
                print(TEACH_HELP)
            elif k == "g":
                pname = input(f"  go to which {name} pose ({', '.join(data['poses'][name])}): ").strip()
                if pname not in data["poses"][name]:
                    print("  ✗ no such pose")
                    continue
                target = pose_to_board(name, data["poses"][name][pname])
                if input(f"  move to {pname}? y/n: ").strip().lower() == "y":
                    move_arms({arm: target}, OPTS["speed"])
                show()
            elif k == "s":
                pname = input("  save as pose name (empty = cancel): ").strip()
                if not pname:
                    continue
                if not pname.replace("_", "").isalnum():
                    print("  ✗ letters, digits and _ only")
                    continue
                if pname in data["poses"][name] and \
                        input(f"  {name} pose '{pname}' exists — overwrite? y/n: ").strip().lower() != "y":
                    continue
                rad = [math.radians(v) for v in ros_deg(arm.now())]
                try:
                    rad = programs.check_pose(pname, rad, name)
                except programs.ProgramError as exc:
                    print(f"  ✗ {exc}")
                    continue
                data = load_pose_file()          # re-read: keep anything saved meanwhile
                data["poses"][name][pname] = rad
                programs.save(PROGRAMS, data)
                print(f"  ✓ saved {name} pose '{pname}' in programs.yaml")
            elif k == "q":
                break
    finally:
        arm.close()
    print("Taught poses are in ar4\\ar4_ws\\src\\ar_program\\config\\programs.yaml — copy/commit it back to the PC repo")


def cmd_newprog(args):
    if len(args) < 2:
        sys.exit("✗ usage: newprog <name> <left>/<right> ... wait=<s> ...   (- = arm stays still)")
    pname, tokens = args[0], args[1:]
    data = load_pose_file()
    steps = []
    try:
        for t in tokens:
            st = programs.parse_cli_step(t)
            for side in programs.ARMS:
                p = st.get(side)
                if p and p not in programs.STILL and p not in data["poses"][side]:
                    raise programs.ProgramError(f"'{t}' — no {side} pose '{p}'")
            steps.append(st)
    except programs.ProgramError as exc:
        sys.exit(f"✗ {exc}")
    if pname in data["programs"] and input(f"program '{pname}' exists — overwrite? y/n: ").strip().lower() != "y":
        sys.exit("cancelled")
    data["programs"][pname] = steps
    programs.save(PROGRAMS, data)
    print(f"✓ saved program '{pname}' ({len(steps)} steps) — play it: python pc_demo.py program {pname}")


COMMANDS = {"ports": cmd_ports, "wiggle": cmd_wiggle, "poses": cmd_poses, "pose": cmd_pose,
            "program": cmd_program, "base": cmd_base, "teach": cmd_teach, "newprog": cmd_newprog}


def main():
    argv = sys.argv[1:]
    if "--yes" in argv:
        argv.remove("--yes")
        OPTS["yes"] = True
    if "--speed" in argv:
        i = argv.index("--speed")
        OPTS["speed"] = float(argv[i + 1])
        del argv[i:i + 2]
        if not 1 <= OPTS["speed"] <= MAX_SPEED:
            sys.exit(f"✗ --speed must be 1..{MAX_SPEED:g} deg/s")
    if not argv or argv[0] not in COMMANDS:
        sys.exit(__doc__)
    try:
        COMMANDS[argv[0]](argv[1:])
    except KeyboardInterrupt:
        print("\nCtrl+C — stopped (arm holds where it is / wheels stopped)")
        sys.exit(130)


if __name__ == "__main__":
    main()
