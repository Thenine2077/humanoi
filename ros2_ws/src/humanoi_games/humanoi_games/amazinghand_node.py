#!/usr/bin/env python3
"""amazinghand_node — controls the AmazingHand (8× Feetech SCS0009 via a Waveshare Bus Servo Adapter) from ROS

This node alone owns the hand port (only one program at a time can open the port — close tools\\*.py / robot_hand.py first)

  ros2 run humanoi_games amazinghand_node                                  # left arm hand
  ros2 run humanoi_games amazinghand_node --ros-args -p arm:=right -r __node:=amazinghand_right   # right arm hand
  ros2 run humanoi_games amazinghand_node --ros-args -p dry_run:=true      # no hand connected, only logs which gesture it would make
  ros2 run humanoi_games amazinghand_node --arms left,right                 # both hands on ONE board (hand_boards.yaml: same board,
                                                                            # a different baud per arm) — one process owns the port
  ros2 topic pub --once /hand/gesture std_msgs/msg/String "{data: paper}"

Each arm's hand board is bound by board serial number in config/hand_boards.yaml (both hands use the same servo IDs 1-8
and the ttyACM order can swap) — no file = single hand as before (board found automatically, hand kit from arm hand-side)

Topics (left arm /hand/... · right arm /right_hand/...)
  /hand/gesture (sub, String)  gesture name in hand_poses (rock paper scissors like point victory nonono ...)
                               or a taught pose (arm hand-teach → programs.yaml hand_poses — same name as a built-in = replaces it)
                               or relax = torque off, fingers limp — a new command cuts off an animated gesture in progress at once
  /hand/status  (pub, String)  ready | gesture:<gesture> | relaxed | error:<reason>

baud found automatically (tries the configured baud first, then the others — this hand has been seen at both 1 Mbps and the shop's 250000)
Fully open / fully closed / tilt of each finger is read from the file hand_calibrate saves (arm hand-calibrate) — no file = demo values
Checked every time before enabling torque (like tools\\scan_servos.py): every servo ID present and power at 4.8-7.4 V
Fail = don't move, report an error and retry on the next command · node shutdown = torque off on every servo
"""
import json
import math
import os
import queue
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from humanoi_games import hand_poses

try:  # taught hand poses live in ar_program's programs.yaml — no ar_program = built-in gestures only
    from ar_program import programs
except ImportError:
    programs = None

ADAPTER_USB = (0x1A86, 0x55D3)  # Waveshare Bus Servo Adapter (A) = CH343 — the arm's Nano is a CH340 (55d3 ≠ 7523)
FACTORY_LIMIT = 144.0  # SCS0009 factory limit (raw 20-1003) — used only when it can't be read from the servo / the value is odd
LIMIT_MARGIN = 1.0     # allowance for rounding when converting units
SPEED = 7.0            # gesture speed (same as MaxSpeed in the demo) — hand_teach uses this on load so it looks the same as in real play
STUCK_DEG = 8.0        # stopped moving but further than this from the target = the finger can't go on (caught on another finger / mechanical end)
SETTLE_TIMEOUT = 3.0   # longest wait, in seconds, for the pose to settle
FINGERS_TH = ("index", "middle", "ring", "thumb")  # servo IDs in order (1 2) (3 4) (5 6) (7 8)


def config_dir():
    """Where the hand values are stored — in src (not install), like programs.yaml: a rebuild won't overwrite them

    Order: Pi (Docker, /humanoi_ws/src) > PC (WSL) > ~/.config
    """
    for src in ("/humanoi_ws/src", "/mnt/c/Users/User/Desktop/Humanoi/ros2_ws/src"):
        if os.path.isdir(os.path.join(src, "humanoi_games")):
            return os.path.join(src, "humanoi_games", "config")
    return os.path.expanduser("~/.config/humanoi_games")


def hand_side():
    """The hand kit currently fitted (right = the first, right hand kit, left = the left hand kit) — set with arm hand-side

    Both kits use the same servo IDs 1-8 and can't be told apart over the bus, so it must be stated · HAND_SIDE variable > file > right
    """
    side = os.environ.get("HAND_SIDE")
    if not side:
        try:
            with open(os.path.join(config_dir(), "hand_side"), encoding="utf-8") as fh:
                side = fh.read().strip()
        except FileNotFoundError:
            side = "right"
    if side not in ("left", "right"):
        raise ValueError(f"unknown hand kit '{side}' — set it again: arm hand-side left|right")
    return side


def calib_file(side="right"):
    """Calibration file of that hand kit (right hand kit = the original middle_pos.json) · the HAND_CALIB_FILE variable can override it"""
    env = os.environ.get("HAND_CALIB_FILE")
    if env:
        return env
    return os.path.join(config_dir(), "middle_pos.json" if side == "right" else f"middle_pos_{side}.json")


def load_calib(path):
    """Hand calibration {finger: {open, close, tilt}} from the file — None if there's no file yet (missing fingers = demo values)

    First-version files (middle_pos 8 values + close/open relative to the straight pose) are converted: bend0 = (a-b)/2, tilt = (a+b)/2
    """
    try:
        with open(path, encoding="utf-8") as fh:
            data = json.load(fh)
    except FileNotFoundError:
        return None
    calib = hand_poses.demo_calib()
    if "fingers" in data:
        for f, values in data["fingers"].items():
            if f in calib:
                calib[f] = {k: float(values[k]) for k in ("open", "close", "tilt")}
    else:  # first version
        mid = [float(v) for v in data["middle_pos"]]
        for i, f in enumerate(hand_poses.FINGERS):
            bend0, tilt0 = (mid[2 * i] - mid[2 * i + 1]) / 2, (mid[2 * i] + mid[2 * i + 1]) / 2
            calib[f] = {"open": bend0 + float((data.get("open") or {}).get(f, hand_poses.DEMO_OPEN)),
                        "close": bend0 + float((data.get("close") or {}).get(f, hand_poses.DEMO_CLOSE)),
                        "tilt": tilt0}
    for f, c in calib.items():
        if not c["close"] > c["open"]:
            raise ValueError(f"{path}: bad values for {f} {c} (fully closed must be more than fully open)")
    return calib


def describe(calib):
    """Calibration in readable form: finger open/closed/tilt"""
    th = {"index": "index", "middle": "middle", "ring": "ring", "thumb": "thumb"}
    return " · ".join(f"{th[f]} open {c['open']:+.0f} closed {c['close']:+.0f} tilt {c['tilt']:+.0f}"
                      for f, c in calib.items())


def hand_boards():
    """Hand board of each arm {arm: {board: board serial, kit: hand kit, baud: int|None}} from config/hand_boards.yaml — {} if no file

    Two hands = boards must be bound to arms by board serial (the ttyACM order can swap on every plug-in)
    Both hands on ONE board (same bus, both IDs 1-8): give each arm its own baud — the hands are told apart by baud
    """
    try:
        import yaml
        with open(os.path.join(config_dir(), "hand_boards.yaml"), encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
    except FileNotFoundError:
        return {}
    out = {}
    for arm, v in data.items():
        if arm not in ("left", "right") or not isinstance(v, dict) or v.get("kit") not in ("left", "right"):
            raise ValueError(f"hand_boards.yaml: '{arm}' must be left/right and have board + kit (left/right)")
        out[arm] = {"board": str(v["board"]), "kit": v["kit"], "baud": int(v["baud"]) if v.get("baud") else None}
    shared = {}
    for arm, v in out.items():
        shared.setdefault(v["board"], []).append(arm)
    for board, arms in shared.items():
        if len(arms) > 1:
            bauds = [out[a]["baud"] for a in arms]
            if None in bauds or len(set(bauds)) != len(bauds):
                raise ValueError(f"hand_boards.yaml: {' and '.join(arms)} share board {board} — each needs its own baud "
                                 "(e.g. left 250000, right 1000000), both hands use servo IDs 1-8")
    return out


def shared_board(arm):
    """True when this arm's hand shares its board with the other hand (then its baud is fixed, never searched)"""
    boards = hand_boards()
    return arm in boards and sum(v["board"] == boards[arm]["board"] for v in boards.values()) > 1


def arm_baud(arm):
    """Baud set for this arm's hand in hand_boards.yaml — None = not set (search)"""
    boards = hand_boards()
    return boards[arm]["baud"] if arm in boards else None


def arm_hand(arm):
    """(port, hand kit) of the hand on that arm, per hand_boards.yaml — RuntimeError if not set / board not plugged in"""
    from serial.tools import list_ports
    boards = hand_boards()
    if arm not in boards:
        raise RuntimeError(f"hand_boards.yaml has no hand for the {arm} arm")
    serial = boards[arm]["board"]
    for p in list_ports.comports():
        if (p.vid, p.pid) == ADAPTER_USB and p.serial_number == serial:
            return p.device, boards[arm]["kit"]
    raise RuntimeError(f"{'left' if arm == 'left' else 'right'} arm hand board not found ({serial}) — plug in that hand's USB · "
                       "list plugged-in boards: arm hand-scan")


def resolve_hand(arm="left", port="auto", side="auto"):
    """(port to pass to Hand, hand kit) of the hand on that arm

    hand_boards.yaml exists + port auto -> board by serial number (arm:<arm>) and hand kit per the file
    no file (single hand) -> as before: port as given / found automatically, hand kit from arm hand-side
    """
    boards = hand_boards()
    if boards:
        if arm not in boards:
            raise RuntimeError(f"hand_boards.yaml has no hand for the {arm} arm (has: {', '.join(boards)})")
        return (f"arm:{arm}" if port == "auto" else port), (boards[arm]["kit"] if side == "auto" else side)
    return port, (hand_side() if side == "auto" else side)


def topic_prefix(arm):
    """Topics of the hand on that arm: left arm /hand (original name) · right arm /right_hand"""
    return "/hand" if arm == "left" else f"/{arm}_hand"


def find_ports():
    """Every plugged-in hand board (CH343), sorted by port name"""
    from serial.tools import list_ports
    return sorted(p.device for p in list_ports.comports() if (p.vid, p.pid) == ADAPTER_USB)


def find_port():
    ports = find_ports()
    return ports[0] if ports else None


def scalar(value):
    return value[0] if isinstance(value, list) else value  # rustypot read_* returns a one-item list


class _Bus:
    """One opened serial port (rustypot controller) — shared by every hand on that board, one transaction at a time"""

    def __init__(self, port, baud):
        from rustypot import Scs0009PyController
        self.c = Scs0009PyController(serial_port=port, baudrate=baud, timeout=0.05)
        self.baud = baud
        self.lock = threading.RLock()
        self.users = 0


_BUSES = {}
_BUSES_LOCK = threading.Lock()


class BusView:
    """A hand's view of a shared bus: every call switches the port to this hand's baud first (both hands use IDs 1-8 and
    only answer at their own baud), under the bus lock so the two hands never talk over each other"""

    def __init__(self, port, baud):
        self.port, self.baud = port, baud
        with _BUSES_LOCK:
            if port not in _BUSES:
                _BUSES[port] = _Bus(port, baud)
            self.bus = _BUSES[port]
            self.bus.users += 1

    def set_baudrate(self, baud):
        self.baud = baud  # applied before this hand's next call

    def baudrates(self):
        return self.bus.c.baudrates()

    def release(self):
        with _BUSES_LOCK:
            self.bus.users -= 1
            if self.bus.users <= 0 and _BUSES.get(self.port) is self.bus:
                del _BUSES[self.port]

    def __getattr__(self, name):
        fn = getattr(self.bus.c, name)

        def call(*args, **kwargs):
            with self.bus.lock:
                if self.bus.baud != self.baud:
                    self.bus.c.set_baudrate(self.baud)
                    self.bus.baud = self.baud
                return fn(*args, **kwargs)
        return call


class Hand:
    """Wraps rustypot: open port → check power → hold the current pose → enable torque (fingers don't jerk)

    fixed_baud=True: only try the configured baud (a board shared by two hands — searching would find the other hand)"""

    def __init__(self, port, baud, ids, min_volts, max_volts, fixed_baud=False):
        self.port, self.baud, self.ids = port, baud, ids
        self.fixed_baud = fixed_baud
        self.min_volts, self.max_volts = min_volts, max_volts
        self.c = None
        self.found_baud = None
        self.port_used = None
        self.limits = {sid: (-FACTORY_LIMIT, FACTORY_LIMIT) for sid in ids}  # min/max degrees of each servo
        self.limit_warnings = []

    def connect(self):
        if self.c is None:
            # arm:<arm> = that arm's board per hand_boards.yaml (searched again every time — the port order can change)
            # auto: try every hand board, use the first one where servos answer (only works with a single hand)
            if self.port.startswith("arm:"):
                ports = [arm_hand(self.port[4:])[0]]
            else:
                ports = find_ports() if self.port == "auto" else [self.port]
            if not ports:
                raise RuntimeError("no hand board found (Waveshare CH343 1a86:55d3) — plug in the hand's USB")
            at = f"at {self.baud} baud" if self.fixed_baud else "at any baud"
            for port in ports:
                self.c = BusView(port, self.baud)
                found = self._find_baud()
                if found is not None:
                    self.port_used = port
                    break
                self.c.release()
                self.c = None  # close this port, try the next one
            if self.c is None:
                raise RuntimeError(f"no servo answers {at} ({', '.join(ports)}) — is the hand powered on? Jumper on B "
                                   "(USB), servo cable in the D V G pins · check: arm hand-scan")
        else:
            found = self._find_baud()
            if found is None:
                at = f"at {self.baud} baud" if self.fixed_baud else "at any baud"
                raise RuntimeError(f"no servo answers {at} ({self.port_used}) — is the hand powered on? · check: arm hand-scan")
        port = self.port_used
        self.found_baud = found
        bad = []
        for sid in self.ids:
            try:
                volts = scalar(self.c.read_present_voltage(sid)) / 10  # register unit 0.1 V
            except Exception:
                bad.append(f"ID {sid} not answering")
                continue
            if not self.min_volts <= volts <= self.max_volts:
                bad.append(f"ID {sid} power {volts:.1f} V")
        if bad:
            raise RuntimeError(f"torque not enabled ({port}): " + ", ".join(bad) +
                               f" — every servo must be present with power at {self.min_volts}-{self.max_volts} V (is the hand powered on?)")
        self._read_limits()
        for sid in self.ids:
            self.c.write_goal_position(sid, scalar(self.c.read_present_position(sid)))
            self.c.write_torque_enable(sid, 1)
        return port

    def _read_limits(self):
        """Min/max angle each servo allows — read from the servo's own EEPROM (read-only)

        Odd values (unreadable / min not negative / max not positive / beyond ±180°) = use the factory limit ±144° and warn
        """
        self.limit_warnings = []
        for sid in self.ids:
            try:
                lo = math.degrees(scalar(self.c.read_min_angle_limit(sid)))
                hi = math.degrees(scalar(self.c.read_max_angle_limit(sid)))
            except Exception as exc:
                lo = hi = None
                self.limit_warnings.append(f"ID {sid} can't read limits ({exc})")
            if lo is not None and not -180 < lo < 0 < hi < 180:
                self.limit_warnings.append(f"ID {sid} odd limits read ({lo:+.1f}..{hi:+.1f}°)")
                lo = hi = None
            self.limits[sid] = (lo, hi) if lo is not None else (-FACTORY_LIMIT, FACTORY_LIMIT)

    def limits_text(self):
        return ", ".join(f"ID{sid} {lo:+.0f}..{hi:+.0f}" for sid, (lo, hi) in self.limits.items())

    def within(self, sid, deg):
        lo, hi = self.limits.get(sid, (-FACTORY_LIMIT, FACTORY_LIMIT))
        return lo + LIMIT_MARGIN <= deg <= hi - LIMIT_MARGIN

    def _find_baud(self):
        """The baud the servos answer at — tries the configured value first, then the others (read-only, writes nothing to the servos)

        The shop set this hand to 250000; it was moved to 1 Mbps, but on 20 Oct it was found back at 250000 — searching avoids that problem
        """
        order = [self.baud] if self.fixed_baud else \
            [self.baud] + [b for b in sorted(self.c.baudrates(), reverse=True) if b != self.baud]
        for baud in order:
            self.c.set_baudrate(baud)
            for sid in self.ids:  # any servo answering will do — so a single dead first servo doesn't stop the baud being found
                try:
                    self.c.read_present_voltage(sid)
                    return baud
                except Exception:
                    continue
        return None

    def clamp(self, degrees):
        """Targets the servos can actually reach (beyond that servo's limit = the edge)"""
        return [max(self.limits[sid][0] + LIMIT_MARGIN, min(self.limits[sid][1] - LIMIT_MARGIN, d))
                for sid, d in zip(self.ids, degrees)]

    def move(self, degrees, speed, enable=()):
        """Command every servo — targets beyond a servo's limits are clamped to the edge; returns the clamped IDs (for warnings)

        enable = IDs to re-enable torque on after setting targets — a servo cuts its own torque when overloaded (unloading condition) and doesn't turn it back on
        """
        for sid in self.ids:
            self.c.write_goal_speed(sid, speed)
        clipped = [sid for sid, d in zip(self.ids, degrees) if not self.within(sid, d)]
        rads = [math.radians(d) for d in self.clamp(degrees)]
        try:
            self.c.sync_write_goal_position(self.ids, rads)
        except Exception:
            for sid, r in zip(self.ids, rads):
                self.c.write_goal_position(sid, r)
        for sid in enable:
            self.c.write_torque_enable(sid, 1)
        return clipped

    def unloaded(self):
        """IDs whose torque has dropped (servo cut it on overload / reset from a power dip)"""
        return [sid for sid in self.ids if not scalar(self._retry(self.c.read_torque_enable, sid))]

    def settle(self, ids=None, wait=None):
        """Wait until the servos stop moving (position changes less than 1° in 0.1 s) -> (last positions, stopped?)

        wait(0.1) can replace sleep — returning true = stop waiting at once (the node uses it to take new commands while waiting)
        """
        ids = ids or self.ids
        try:
            last = self.read_degrees(ids)
        except Exception:  # can't read = don't know if it got there (no check) — don't fail the gesture over this
            return [], False
        for _ in range(int(SETTLE_TIMEOUT / 0.1)):
            if wait is None:
                time.sleep(0.1)
            elif wait(0.1):
                return last, False
            try:
                now = self.read_degrees(ids)
            except Exception:
                return last, False
            if all(abs(a - b) < 1.0 for a, b in zip(now, last)):
                return now, True
            last = now
        return last, False

    def stuck(self, degrees, ids, present):
        """Servos that have stopped but are further than STUCK_DEG from the target -> {ID: position reached}"""
        goal = dict(zip(self.ids, self.clamp(degrees)))
        return {sid: p for sid, p in zip(ids, present) if abs(p - goal[sid]) > STUCK_DEG}

    def stuck_text(self, stuck, degrees):
        goal = dict(zip(self.ids, self.clamp(degrees)))
        return ", ".join(f"{FINGERS_TH[self.ids.index(sid) // 2]} ID{sid} stuck at {p:+.0f} (commanded {goal[sid]:+.0f})"
                         for sid, p in stuck.items())

    def torque(self, ids, on):
        """Torque on/off per servo — on = hold at the current position first (fingers don't jerk)"""
        for sid in ids:
            if on:
                self.c.write_goal_position(sid, scalar(self.c.read_present_position(sid)))
            self.c.write_torque_enable(sid, 1 if on else 0)

    def read_degrees(self, ids=None):
        """Actual servo positions (degrees) — retries failed reads (a servo just reset by a power dip doesn't answer for a moment)"""
        return [math.degrees(scalar(self._retry(self.c.read_present_position, sid))) for sid in (ids or self.ids)]

    def _retry(self, read, sid, tries=4):
        for n in range(tries):
            try:
                return read(sid)
            except Exception as exc:
                if n == tries - 1:
                    raise RuntimeError(f"servo ID {sid} didn't answer {tries} times in a row ({exc})") from exc
                time.sleep(0.05)

    def relax(self):
        if self.c is None:
            return
        for sid in self.ids:
            try:
                self.c.write_torque_enable(sid, 0)
            except Exception:
                pass


def node_name(arm):
    return "amazinghand" if arm == "left" else f"amazinghand_{arm}"


class AmazingHandNode(Node):
    def __init__(self, name="amazinghand", arm=None):
        super().__init__(name)
        self.declare_parameter("arm", "left")    # arm this hand is on — selects the board (hand_boards.yaml) and the topics
        self.declare_parameter("port", "auto")   # auto = this arm's board per hand_boards.yaml (no file = find it automatically)
        self.declare_parameter("baud", 1_000_000)  # hand_boards.yaml baud: (board shared by two hands) wins over this
        self.declare_parameter("ids", [1, 2, 3, 4, 5, 6, 7, 8])
        self.declare_parameter("side", "auto")  # hand kit right/left — auto = per hand_boards.yaml / arm hand-side
        self.arm = arm or self.get_parameter("arm").value
        port, self.side = resolve_hand(self.arm, self.get_parameter("port").value, self.get_parameter("side").value)
        # fully open / fully closed / tilt per finger from hand_calibrate (no file = same poses as Pollen's demo)
        self.declare_parameter("calib_file", calib_file(self.side))
        self.declare_parameter("programs_file", programs.DEFAULT_FILE if programs else "")  # taught hand poses
        self.declare_parameter("speed", SPEED)
        self.declare_parameter("min_volts", 4.8)
        self.declare_parameter("max_volts", 7.4)  # never power the servos above 7.4 V
        self.declare_parameter("dry_run", False)

        gp = self.get_parameter
        path = gp("calib_file").value
        self.calib = load_calib(path)
        if self.calib is None:
            self.calib = hand_poses.demo_calib()
            self.get_logger().warn(f"fingers not calibrated yet ({path} missing) — using demo values · calibrate: arm hand-calibrate")
        else:
            self.get_logger().info(f"hand calibration from {path}: {describe(self.calib)}")
        self.speed = float(gp("speed").value)
        self.dry_run = bool(gp("dry_run").value)
        cfg_baud = arm_baud(self.arm) if gp("port").value == "auto" else None
        self.hand = Hand(port, cfg_baud or int(gp("baud").value), list(gp("ids").value),
                         float(gp("min_volts").value), float(gp("max_volts").value),
                         fixed_baud=cfg_baud is not None and shared_board(self.arm))
        self.ready = False
        self.cmds = queue.Queue()
        prefix = topic_prefix(self.arm)
        self.status_pub = self.create_publisher(String, f"{prefix}/status", 10)
        self.create_subscription(String, f"{prefix}/gesture", self._on_gesture, 10)
        threading.Thread(target=self._worker, daemon=True).start()
        if self.dry_run:
            self.get_logger().warn("dry_run — no real hand, only logs the gestures received")
            self._status("ready")
        else:
            self._connect()

    def _status(self, text):
        self.status_pub.publish(String(data=text))

    def _connect(self):
        try:
            port = self.hand.connect()
        except Exception as exc:
            self.ready = False
            self.get_logger().error(f"hand not ready: {exc}")
            self._status(f"error:{exc}")
            return False
        self.ready = True
        if self.hand.found_baud != self.hand.baud:
            self.get_logger().warn(f"servos answer at {self.hand.found_baud} baud, not the configured {self.hand.baud} — using the one found")
        self.get_logger().info(f"{'left' if self.arm == 'left' else 'right'} arm hand ready ({port} @ {self.hand.found_baud}, "
                               f"ID {self.hand.ids}, {'left' if self.side == 'left' else 'right'} hand kit) · "
                               f"limits from servos: {self.hand.limits_text()}")
        for w in self.hand.limit_warnings:
            self.get_logger().warn(w + " — using the factory limit ±144°")
        self._status("ready")
        return True

    def _taught(self):
        """Taught hand poses {name: 8 degrees} — re-reads the file every time, so newly taught poses work without a restart"""
        path = self.get_parameter("programs_file").value
        if programs is None or not path:
            return {}
        try:
            return programs.load(path)[programs.HAND_POSE_KEYS[self.side]]
        except Exception as exc:
            self.get_logger().warn(f"can't read taught hand poses ({exc}) — using built-in gestures", throttle_duration_sec=30.0)
            return {}

    def _degrees(self, pose, taught):
        """Target degrees for a pose — taught poses first, otherwise computed from the calibration"""
        if pose in taught and len(taught[pose]) == len(self.hand.ids):
            return list(taught[pose])
        return hand_poses.servo_degrees(pose, self.calib, self.side)

    def _on_gesture(self, msg):
        name = msg.data.strip()
        known = set(hand_poses.names()) | set(self._taught())
        if name != "relax" and name not in known:
            self.get_logger().warn(f"unknown gesture '{name}' — available: relax, {', '.join(sorted(known))}")
            return
        self.cmds.put(name)

    def _worker(self):
        """Runs one command at a time — if a new command arrives during an animated gesture, drop the old one and do the new one"""
        name = None
        while rclpy.ok():
            if name is None:
                try:
                    name = self.cmds.get(timeout=0.5)
                except queue.Empty:
                    continue
            nxt = None
            try:
                nxt = self._run(name)
            except Exception as exc:  # cable loose/power lost midway — don't let the thread die
                self.ready = False
                self.get_logger().error(f"hand command failed ({name}): {exc}")
                self._status(f"error:{exc}")
            name = nxt

    def _run(self, name):
        """Make gesture `name` — returns a new command's name if one arrived in the middle of an animated gesture"""
        if name == "relax":
            if not self.dry_run:
                self.hand.relax()
            self.ready = False  # re-enable torque (with the power check) on the next gesture
            self._status("relaxed")
            return None
        if not self.dry_run and not self.ready and not self._connect():
            return None
        taught = self._taught()
        # a taught pose with the same name as an animated gesture (victory / nonono) = a static pose as taught
        steps = [(name, 0.0)] if name in taught else hand_poses.ANIMATIONS.get(name, [(name, 0.0)])
        self._status(f"gesture:{name}")
        if not self.dry_run:
            off = self.hand.unloaded()
            if off:
                self.get_logger().warn(f"servo ID {off} torque dropped (servo cut it after pushing too long — the previous pose went past "
                                       "where the finger could reach) — re-enabled")
        for pose, hold in steps:
            degrees = self._degrees(pose, taught)
            if self.dry_run:
                self.get_logger().info(f"[dry_run] pose {pose}: " + " ".join(f"{d:+.0f}" for d in degrees)
                                       + (" (taught pose)" if pose in taught else ""))
            else:
                clipped = self.hand.move(degrees, self.speed, enable=self.hand.ids)
                if clipped:
                    self.get_logger().warn(f"pose {pose}: servo ID {clipped} target beyond the servo's limits "
                                           f"({self.hand.limits_text()}) — clamped to the edge", throttle_duration_sec=10.0)
            end = time.monotonic() + hold
            while time.monotonic() < end:
                try:
                    return self.cmds.get(timeout=max(0.0, end - time.monotonic()))
                except queue.Empty:
                    pass
        return None if self.dry_run else self._check_reached(pose, degrees)

    def _check_reached(self, pose, degrees):
        """Wait for the pose to settle, then check the fingers got there — not there (caught on another finger / mechanical end) = hold where it got, so the
        servo doesn't keep pushing until it cuts its own torque (finger limp for every pose after that) · a new command while waiting = go do that command"""
        got = []

        def wait(t):
            try:
                got.append(self.cmds.get(timeout=t))
                return True
            except queue.Empty:
                return False

        present, still = self.hand.settle(wait=wait)
        if got:
            return got[0]
        off = self.hand.unloaded()
        if off:  # servo reset mid-pose (power dip with several fingers moving/pushing at once) — torque dropped, speed back to default
            self.hand.torque(off, True)
            self.get_logger().warn(f"pose {pose}: servo ID {off} torque dropped during the pose — the hand power probably dipped "
                                   "(supply not enough with fingers pushing at once) · re-enabled")
        stuck = self.hand.stuck(degrees, self.hand.ids, present) if still and not off else {}
        if stuck:
            self.hand.torque(list(stuck), True)  # target = actual position (stop pushing)
            self.get_logger().warn(f"pose {pose}: finger didn't reach the target {self.hand.stuck_text(stuck, degrees)} "
                                   "— holding where it got · re-teach this pose (arm hand-teach: load, then save)")
        return None

    def shutdown(self):
        if not self.dry_run:
            self.hand.relax()


def main():
    """--arms left,right = both hands in this one process (they share one board/port — only one program can open it)"""
    import sys
    from rclpy.executors import MultiThreadedExecutor
    rclpy.init()
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    arms = args[args.index("--arms") + 1].split(",") if "--arms" in args else []
    nodes = [AmazingHandNode(node_name(a), arm=a) for a in arms] if arms else [AmazingHandNode()]
    ex = MultiThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for n in nodes:
            n.shutdown()  # fingers go limp by themselves (this hand's rest pose is closed)
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
