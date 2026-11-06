"""base_motion — drive the mecanum base a set distance / turn a set angle, then stop + lidar guard (used by base_move and humanoi_mission)

The real base only controls direction (relays); speed is set with the HW-687 knob → send /cmd_vel in the wanted direction, then cut it with
stop_early left to go (allowing for coasting after the relays cut) · distance travelled comes from odometry: real base /wheel_odom (encoders), sim /odom
Guard: lidar points in the path being driven (the robot's footprint extended by stop_dist) = stop and wait until clear; longer than block_timeout = give up
lidar silent / odometry silent / RC remote takes over / stop requested (stop_event) = stop at once and raise MoveError
  (MoveError.done = how far it got — humanoi_mission show uses it to carry on with the rest)
approach(): docking — drive forward until the lidar sees the object ahead at the set gap from the robot's edge (table front); meanwhile it tells the
  Mega-layer guard (relay_bridge) to shrink the forward no-go distance temporarily via /base_guard/dock (stop sending = back to normal by itself within 1 s)
"""
import math
import threading
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener

from humanoi_base import lidar_mount

# direction -> (vx, vy, wz) units · turn = degrees, positive = turn left (counter-clockwise)
KINDS = {"forward": (1, 0, 0), "back": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0), "turn": (0, 0, 1)}
TH = {"forward": "forward", "back": "backward", "left": "strafe left", "right": "strafe right", "turn": "turn"}

DEFAULTS = {
    "odom_topic": "/wheel_odom",   # sim uses /odom
    "cmd_topic": "/cmd_vel",
    "scan_topic": "/scan",
    "base_frame": "base_footprint",
    "linear_speed": 0.2,           # m/s sent in /cmd_vel (the real base runs at the knob speed — only the direction is used)
    "angular_speed": 0.5,          # rad/s
    "expect_linear": 0.15,         # m/s approximate real speed — used to compute the time limit
    "expect_angular": 0.4,         # rad/s
    "stop_early": 0.03,            # m cut this much before the target (it coasts after the relays cut) — tune from the reported results
    "stop_early_deg": 3.0,
    "guard": True,                 # false = no lidar (testing only)
    "footprint": [0.265, 0.265, 0.2125, 0.2125],  # m from base centre to front, rear, left, right (total length 53, total width 42.5 cm)
    "stop_dist": 0.35,             # m obstacle in the path closer than this (from the robot's edge) = stop and wait
    "side_margin": 0.05,           # m the path box is this much wider than the robot on each side
    "rot_margin": 0.10,            # m when turning: obstacle closer than this to the robot's corner sweep circle = stop and wait
    "block_timeout": 15.0,         # s longest wait for the path to clear
    "clear_time": 1.0,             # s the path must stay clear this long before moving on
    "settle": 0.8,                 # s after stopping, wait for the wheels to settle before measuring
    "sensor_timeout": 0.6,         # s odometry / lidar silent longer than this = stop
    "dock_early": 0.03,            # m docking: cut this much before the docking gap (it coasts)
    "dock_max_travel": 0.6,        # m docking: drive forward no more than this (in case the lidar sees the wrong thing)
}
DOCK_GUARD_MARGIN = 0.03           # m while docking, the Mega guard blocks forward when closer than the docking gap minus this


class MoveError(Exception):
    """Stopped before the target — done/target/kind are set once it has started moving (same units as move's result: m or rad)"""
    done = None
    target = None
    kind = None


def declare(node, prefix="base."):
    """Declare the base parameters (prefix base.) and return a dict of the values"""
    out = {}
    for k, v in DEFAULTS.items():
        node.declare_parameter(prefix + k, v)
        out[k] = node.get_parameter(prefix + k).value
    return out


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def scan_to_points(msg, tx, ty, tyaw):
    """Points from a LaserScan -> [(x, y)] in the base frame (lidar at tx, ty, facing tyaw)"""
    c, s = math.cos(tyaw), math.sin(tyaw)
    pts = []
    a = msg.angle_min
    for rng in msg.ranges:
        if math.isfinite(rng) and msg.range_min <= rng <= msg.range_max:
            lx, ly = rng * math.cos(a), rng * math.sin(a)
            pts.append((tx + c * lx - s * ly, ty + s * lx + c * ly))
        a += msg.angle_increment
    return pts


def obstacle_gap(points, kind, footprint, side_margin, rot_margin):
    """Distance from the robot's edge to the nearest point in the path of a `kind` move (m) — no point in the path = None
    points = [(x, y)] in the base frame · points inside the robot's own footprint (posts, arms, cables) are ignored
    When turning: distance beyond the robot's corner sweep circle minus rot_margin (≤ 0 = will hit)"""
    f, b, l, r = footprint
    m = side_margin
    corner = math.hypot(max(f, b), max(l, r))
    best = None
    for x, y in points:
        if -b <= x <= f and -r <= y <= l:
            continue
        if kind == "turn":
            gap = math.hypot(x, y) - corner - rot_margin
        elif kind in ("forward", "back"):
            if not -r - m <= y <= l + m:
                continue
            gap = x - f if kind == "forward" else -b - x
        else:
            if not -b - m <= x <= f + m:
                continue
            gap = y - l if kind == "left" else -r - y
        if gap < -0.5:  # behind the direction of travel
            continue
        best = gap if best is None else min(best, gap)
    return best


class BaseMotion:
    def __init__(self, node, cfg):
        self.node = node
        self.cfg = dict(DEFAULTS, **(cfg or {}))
        self.lock = threading.Lock()
        self.odom = None        # (t, x, y, yaw)
        self.scan = None        # (t, msg)
        self.mode = None        # Mega MODE from /motor_state (None = no Mega, e.g. in sim)
        self.stop_event = threading.Event()
        self.pub = node.create_publisher(Twist, self.cfg["cmd_topic"], 10)
        self.dock_pub = node.create_publisher(Float32, "/base_guard/dock", 10)
        node.create_subscription(Odometry, self.cfg["odom_topic"], self._on_odom, 20)
        node.create_subscription(String, "/motor_state", self._on_state, 50)
        if self.cfg["guard"]:
            node.create_subscription(LaserScan, self.cfg["scan_topic"], self._on_scan, 5)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, node)
        self._tf_warned = False
        self.mount = lidar_mount.load()  # used when there is no lidar TF

    # ---------- incoming data ----------
    def _on_odom(self, msg):
        p = msg.pose.pose
        with self.lock:
            self.odom = (time.monotonic(), p.position.x, p.position.y, yaw_of(p.orientation))

    def _on_scan(self, msg):
        with self.lock:
            self.scan = (time.monotonic(), msg)

    def _on_state(self, msg):
        s = msg.data
        if s.startswith("MODE:"):
            self.mode = s[5:]
        elif s.startswith("RC CH1"):
            for key, mode in (("| ROS", "ROS"), ("| RC", "RC"), ("| NO SIGNAL", "NO_SIGNAL"),
                              ("| disarmed", "DISARMED"), ("| SWA up first", "DISARMED")):
                if key in s:
                    self.mode = mode
                    break

    # ---------- lidar ----------
    def scan_points(self, msg):
        """Points from a LaserScan in the base frame (uses TF; no TF = lidar position as set in lidar.launch.py)"""
        try:
            tf = self.tf.lookup_transform(self.cfg["base_frame"], msg.header.frame_id, Time())
            t, q = tf.transform.translation, tf.transform.rotation
            tx, ty, tyaw = t.x, t.y, yaw_of(q)
        except TransformException:
            if not self._tf_warned:
                self._tf_warned = True
                self.node.get_logger().warn(f"no TF {self.cfg['base_frame']} -> {msg.header.frame_id} "
                                            f"— using the position in lidar_mount.yaml ({self.mount['x']:.3f} m ahead of base centre, "
                                            f"turned {self.mount['yaw_deg']:+.1f}°)")
            tx, ty, tyaw = self.mount["x"], self.mount["y"], self.mount["yaw"]
        return scan_to_points(msg, tx, ty, tyaw)

    def gap(self, kind):
        """(gap to an obstacle in the path or None, is the lidar fresh)"""
        with self.lock:
            scan = self.scan
        if scan is None or time.monotonic() - scan[0] > self.cfg["sensor_timeout"]:
            return None, False
        g = obstacle_gap(self.scan_points(scan[1]), kind, self.cfg["footprint"],
                         self.cfg["side_margin"], self.cfg["rot_margin"])
        return g, True

    def blocked(self, gap, kind):
        if gap is None:
            return False
        return gap < (0.0 if kind == "turn" else self.cfg["stop_dist"])

    # ---------- commands ----------
    def send(self, vx=0.0, vy=0.0, wz=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        self.pub.publish(t)

    def halt(self, seconds=0.0):
        """Send stop repeatedly (relay_bridge stops by itself when silent, but stopping right away is better)"""
        t_end = time.monotonic() + seconds
        while True:
            self.send()
            if time.monotonic() >= t_end:
                return
            time.sleep(0.05)

    def pose(self):
        with self.lock:
            return self.odom

    def wait_ready(self, timeout=5.0):
        """Wait for odometry + lidar + lidar TF (nodes just started, the first message can take seconds)"""
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            o = self.pose()
            with self.lock:
                scan = self.scan
            scan_ok = not self.cfg["guard"] or (
                scan is not None and time.monotonic() - scan[0] <= self.cfg["sensor_timeout"]
                and (self.tf.can_transform(self.cfg["base_frame"], scan[1].header.frame_id, Time())
                     or time.monotonic() > t_end - 1.0))  # really no TF: carry on with the default values (warns)
            if o and time.monotonic() - o[0] <= self.cfg["sensor_timeout"] and scan_ok:
                return
            time.sleep(0.05)
        o = self.pose()
        if not o or time.monotonic() - o[0] > self.cfg["sensor_timeout"]:
            raise MoveError(f"no odometry on {self.cfg['odom_topic']} — is the base running (arm base) and are the encoders connected?")
        raise MoveError(f"no lidar on {self.cfg['scan_topic']} — start the lidar first (the base won't drive without the guard)")

    def move(self, kind, amount, log=print):
        """Drive/turn then stop — kind per KINDS, amount = m (turn = degrees, negative = turn right) · returns what was actually achieved"""
        if kind not in KINDS:
            raise MoveError(f"unknown '{kind}' — use {', '.join(KINDS)}")
        amount = float(amount)
        if kind != "turn" and amount < 0:
            kind, amount = {"forward": "back", "back": "forward", "left": "right", "right": "left"}[kind], -amount
        sign = 1.0 if amount >= 0 else -1.0
        target = math.radians(abs(amount)) if kind == "turn" else amount
        if target <= 0:
            return {"kind": kind, "target": 0.0, "done": 0.0}
        if self.mode in ("RC", "DISARMED", "NO_SIGNAL"):
            raise MoveError(f"Mega is in {self.mode} mode — ROS can't drive (needs: RC remote on, SWA down, sticks released)")
        self.stop_event.clear()
        self.wait_ready()
        dx, dy, dw = KINDS[kind]
        if kind == "turn":
            dw = sign
            twist = (0.0, 0.0, sign * self.cfg["angular_speed"])
            early = math.radians(self.cfg["stop_early_deg"])
            limit = target / self.cfg["expect_angular"] * 2.0 + 5.0
        else:
            twist = (dx * self.cfg["linear_speed"], dy * self.cfg["linear_speed"], 0.0)
            early = self.cfg["stop_early"]
            limit = target / self.cfg["expect_linear"] * 2.0 + 5.0
        _, x0, y0, yaw0 = self.pose()
        state = {"yaw": yaw0, "turned": 0.0}

        def progress():
            _, x, y, yaw = self.pose()
            state["turned"] += wrap(yaw - state["yaw"])
            state["yaw"] = yaw
            px, py = x - x0, y - y0
            fx = math.cos(yaw0) * px + math.sin(yaw0) * py     # in the start frame
            fy = -math.sin(yaw0) * px + math.cos(yaw0) * py
            if kind == "turn":
                return sign * state["turned"], math.hypot(fx, fy), state["turned"]
            return fx * dx + fy * dy, -fx * dy + fy * dx, state["turned"]

        moving_time, blocked_since, clear_since, last = 0.0, None, None, time.monotonic()
        err = None
        try:
            while True:
                time.sleep(0.05)
                now = time.monotonic()
                dt, last = now - last, now
                if self.stop_event.is_set():
                    raise MoveError("stopped (stop requested)")
                if self.mode in ("RC", "DISARMED", "NO_SIGNAL"):
                    raise MoveError(f"stopped — Mega switched to {self.mode} mode (RC remote took over / disarmed)")
                o = self.pose()
                if now - o[0] > self.cfg["sensor_timeout"]:
                    raise MoveError(f"odometry silent ({self.cfg['odom_topic']}) — stopping")
                done, side, turned = progress()
                if done >= target - early:
                    break
                if self.cfg["guard"]:
                    g, fresh = self.gap(kind)
                    if not fresh:
                        raise MoveError(f"lidar silent ({self.cfg['scan_topic']}) — stopping")
                    if self.blocked(g, kind):
                        clear_since = None
                        self.send()
                        if blocked_since is None:
                            blocked_since = now
                            log(f"  ! obstacle in the {TH[kind]} path {max(g, 0.0):.2f} m away — waiting")
                        if now - blocked_since > self.cfg["block_timeout"]:
                            raise MoveError(f"path blocked for more than {self.cfg['block_timeout']:.0f} s — giving up "
                                            f"(got {self._fmt(kind, done)} of {self._fmt(kind, target)})")
                        continue
                    if blocked_since is not None:
                        clear_since = clear_since or now
                        if now - clear_since < self.cfg["clear_time"]:
                            self.send()
                            continue
                        log("  path clear — continuing")
                        blocked_since = None
                moving_time += dt
                if moving_time > limit:
                    raise MoveError(f"unusually slow — {moving_time:.0f} s and only {self._fmt(kind, done)} "
                                    f"of {self._fmt(kind, target)} (are the wheels turning? / is Mega in ROS mode?)")
                self.send(*twist)
        except MoveError as exc:
            err = exc
        finally:
            self.halt(self.cfg["settle"])
        done, side, turned = progress()
        if err is not None:
            err.done, err.target, err.kind = done, target, kind
            raise err
        return {"kind": kind, "target": target, "done": done, "side": side, "turned": turned}

    def front_gap(self, seconds=1.0):
        """Gap to the object ahead (median over `seconds`) from the robot's front edge — None = nothing seen in the forward path"""
        vals, t_end = [], time.monotonic() + seconds
        while time.monotonic() < t_end:
            g, fresh = self.gap("forward")
            if not fresh:
                raise MoveError(f"no lidar on {self.cfg['scan_topic']}")
            vals.append(g)
            time.sleep(0.1)
        hits = sorted(v for v in vals if v is not None)
        return hits[len(hits) // 2] if len(hits) > len(vals) // 2 else None

    def approach(self, gap_target, max_travel=None, log=print):
        """Docking: drive forward (at knob speed) until the object ahead is gap_target m from the robot's edge, then stop
        nothing seen ahead within reach / past max_travel / object disappears from the front = MoveError (wrong spot, wrong heading)"""
        gap_target = float(gap_target)
        max_travel = float(self.cfg["dock_max_travel"] if max_travel is None else max_travel)
        if not self.cfg["guard"]:
            raise MoveError("docking needs the lidar (base.guard is off)")
        if self.mode in ("RC", "DISARMED", "NO_SIGNAL"):
            raise MoveError(f"Mega is in {self.mode} mode — ROS can't drive (needs: RC remote on, SWA down, sticks released)")
        self.stop_event.clear()
        self.wait_ready()
        g, _ = self.gap("forward")
        if g is None or g > gap_target + max_travel:
            seen = "nothing seen" if g is None else f"object seen {g:.2f} m away"
            raise MoveError(f"can't dock — ahead: {seen} (docking needs the table within {gap_target + max_travel:.2f} m) — "
                            "the base is in the wrong spot or facing the wrong way")
        early = float(self.cfg["dock_early"])
        if g <= gap_target + early:
            return {"kind": "dock", "target": gap_target, "done": g, "travel": 0.0}
        guard_dist = Float32(data=max(0.05, gap_target - DOCK_GUARD_MARGIN))
        _, x0, y0, yaw0 = self.pose()

        def travel():
            _, x, y, _ = self.pose()
            return math.cos(yaw0) * (x - x0) + math.sin(yaw0) * (y - y0)

        limit = max_travel / self.cfg["expect_linear"] * 2.0 + 5.0
        t0, err = time.monotonic(), None
        log(f"  docking: object ahead at {g:.2f} m → stopping at {gap_target:.2f} m")
        try:
            while True:
                time.sleep(0.05)
                self.dock_pub.publish(guard_dist)
                if self.stop_event.is_set():
                    raise MoveError("stopped (stop requested)")
                if self.mode in ("RC", "DISARMED", "NO_SIGNAL"):
                    raise MoveError(f"stopped — Mega switched to {self.mode} mode (RC remote took over / disarmed)")
                if time.monotonic() - self.pose()[0] > self.cfg["sensor_timeout"]:
                    raise MoveError(f"odometry silent ({self.cfg['odom_topic']}) — stopping")
                g, fresh = self.gap("forward")
                if not fresh:
                    raise MoveError(f"lidar silent ({self.cfg['scan_topic']}) — stopping")
                if g is None:
                    raise MoveError("object ahead disappeared while docking — stopping (table moved?)")
                if g <= gap_target + early:
                    break
                if travel() > max_travel:
                    raise MoveError(f"drove forward {travel():.2f} m and still not at the docking gap — stopping")
                if time.monotonic() - t0 > limit:
                    raise MoveError("docking unusually slow — are the wheels turning? / is Mega in ROS mode?")
                self.send(self.cfg["linear_speed"], 0.0, 0.0)
        except MoveError as exc:
            err = exc
        finally:
            self.halt(self.cfg["settle"])
        g, _ = self.gap("forward")
        if err is not None:
            err.kind, err.target = "dock", gap_target
            raise err
        return {"kind": "dock", "target": gap_target, "done": g, "travel": travel()}

    @staticmethod
    def _fmt(kind, v):
        return f"{math.degrees(v):.1f}°" if kind == "turn" else f"{v:.2f} m"

    def describe(self, res):
        k = res["kind"]
        if k == "dock":
            got = "?" if res["done"] is None else f"{res['done']:.3f} m"
            return f"docked at {got} (target {res['target']:.3f} m) · drove forward {res['travel']:.2f} m"
        if not res["target"]:
            return "no move needed"
        err = res["done"] - res["target"]
        if k == "turn":
            return (f"{TH[k]} {math.degrees(res['done']):.1f}° of {math.degrees(res['target']):.1f}° "
                    f"({'over' if err > 0 else 'short'} {abs(math.degrees(err)):.1f}°) · body shift {100 * res['side']:.1f} cm")
        return (f"{TH[k]} {res['done']:.3f} m of {res['target']:.3f} m ({'over' if err > 0 else 'short'} "
                f"{100 * abs(err):.1f} cm) · sideways drift {100 * res['side']:+.1f} cm · heading turned {math.degrees(res['turned']):+.1f}°")
