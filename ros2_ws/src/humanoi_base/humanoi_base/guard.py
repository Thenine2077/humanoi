"""Lidar guard in the Mega layer — works out which directions are blocked, then relay_bridge sends "G <bits>" to the Mega every cycle (20 Hz)

Mega (firmware/humanoi_base_mega/guard.h) won't drive in a blocked direction, whether the command comes from the RC remote or ROS — the last line of defence
base_motion (arm drive / mission) has its own guard at a longer distance (stops and waits / gives up by itself); this one is the hard limit

Bits: 1 forward · 2 back · 4 left · 8 right · 16 turn
Blocked: obstacle in the direction of travel closer than stop_dist to the robot's edge · turn: obstacle inside the robot's corner sweep circle + rot_margin
Released: farther than stop_dist + release_margin for clear_time in a row (stops the relays flickering when an obstacle sits right at the limit)
No lidar (/scan silent longer than scan_timeout, or never received) = all directions blocked
Docking at the table (base_motion.approach / arm show dock): sending /base_guard/dock (Float32 m) repeatedly = the forward no-go distance
  drops to that value temporarily (not below DOCK_MIN) — other directions unchanged · stop sending for longer than DOCK_HOLD = back to stop_dist by itself
"""
import time

from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener

from humanoi_base import lidar_mount
from humanoi_base.base_motion import obstacle_gap, scan_to_points, yaw_of

FWD, BACK, LEFT, RIGHT, TURN = 1, 2, 4, 8, 16
ALL = FWD | BACK | LEFT | RIGHT | TURN
BITS = (("forward", FWD), ("back", BACK), ("left", LEFT), ("right", RIGHT), ("turn", TURN))
DOCK_MIN = 0.05    # m lowest forward no-go distance allowed while docking
DOCK_HOLD = 1.0    # s one docking command lasts this long (must be re-sent)

DEFAULTS = {
    "enabled": True,                 # false = send "G OFF" (Mega doesn't guard) — arm base noguard
    "scan_topic": "/scan",
    "footprint": [0.265, 0.265, 0.2125, 0.2125],  # m from base centre to front, rear, left, right (same as base_motion)
    "stop_dist": 0.30,               # m blocked when an obstacle is closer than this (base_motion stops and waits at 0.35 before reaching here)
    "side_margin": 0.05,             # m the path is this much wider than the robot on each side
    "rot_margin": 0.05,              # m no turning when an obstacle is closer than this to the robot's corner sweep circle
    "release_margin": 0.05,          # m must be farther than stop_dist + this to release
    "clear_time": 0.5,               # s must stay clear this long to release
    "scan_timeout": 0.5,             # s /scan silent longer than this = all directions blocked
}


def mask_text(mask):
    """bits -> "F---T" (letter = blocked direction, same as the Mega reports)"""
    return "".join(c if mask & bit else "-" for c, (_, bit) in zip("FBLRT", BITS))


class GuardLogic:
    """Which directions are blocked, from the obstacle gap in each direction + anti-flicker (no ROS — can be tested directly)"""

    def __init__(self, cfg):
        self.cfg = dict(DEFAULTS, **(cfg or {}))
        self.mask = ALL          # no lidar seen yet = everything blocked
        self.clear_since = {}    # bit -> time it started being clear enough to release
        self.dock = (None, 0.0)  # (forward no-go distance while docking, valid until)

    def set_dock(self, dist, now, hold=DOCK_HOLD):
        """Docking: block forward when closer than dist instead of stop_dist for hold seconds (no more than stop_dist, no less than DOCK_MIN)"""
        self.dock = (max(DOCK_MIN, min(float(dist), self.cfg["stop_dist"])), now + hold)

    def docking(self, now):
        return self.dock[0] is not None and now < self.dock[1]

    def limit(self, kind, now):
        """This direction's no-go distance right now (turn = 0 because gap already subtracts rot_margin)"""
        if kind == "turn":
            return 0.0
        if kind == "forward" and self.docking(now):
            return self.dock[0]
        return self.cfg["stop_dist"]

    def gaps(self, points):
        """Obstacle gap in each direction {kind: m | None} from points in the base frame"""
        c = self.cfg
        return {kind: obstacle_gap(points, kind, c["footprint"], c["side_margin"], c["rot_margin"])
                for kind, _ in BITS}

    def update(self, gaps, now):
        """gaps: {kind: distance in m, or None = nothing in the path} -> new mask"""
        mask = 0
        for kind, bit in BITS:
            g = gaps.get(kind)
            limit = self.limit(kind, now)
            if g is not None and g < limit:
                self.clear_since.pop(bit, None)
                mask |= bit
            elif self.mask & bit:  # blocked — release once clear of the anti-flicker band long enough
                if g is not None and g < limit + self.cfg["release_margin"]:
                    self.clear_since.pop(bit, None)
                    mask |= bit
                elif now - self.clear_since.setdefault(bit, now) < self.cfg["clear_time"]:
                    mask |= bit
                else:
                    self.clear_since.pop(bit, None)
        self.mask = mask
        return mask

    def lost(self):
        """No lidar -> block all directions, and the clear time starts counting again from zero"""
        self.mask = ALL
        self.clear_since.clear()
        return ALL


class LidarGuard:
    """ROS side: listens to /scan + lidar TF -> GuardLogic"""

    def __init__(self, node, base_frame, cfg):
        self.node = node
        self.base_frame = base_frame
        self.logic = GuardLogic(cfg)
        self.cfg = self.logic.cfg
        self.last_scan = None
        self.mount = lidar_mount.load()  # used when there is no lidar TF
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, node)
        self._tf_warned = False
        node.create_subscription(LaserScan, self.cfg["scan_topic"], self.on_scan, 5)
        node.create_subscription(Float32, "/base_guard/dock", self.on_dock, 10)

    def on_dock(self, msg):
        was = self.logic.docking(time.monotonic())
        self.logic.set_dock(msg.data, time.monotonic())
        if not was:
            self.node.get_logger().info(f"guard: docking — forward blocked when closer than {self.logic.dock[0]:.2f} m "
                                        f"(normally {self.cfg['stop_dist']:.2f} m) until docking commands stop")

    def lidar_pose(self, frame):
        try:
            tf = self.tf.lookup_transform(self.base_frame, frame, Time())
            t = tf.transform.translation
            return t.x, t.y, yaw_of(tf.transform.rotation)
        except TransformException:
            if not self._tf_warned:
                self._tf_warned = True
                self.node.get_logger().warn(f"guard: no TF {self.base_frame} -> {frame} — using the position in "
                                            f"lidar_mount.yaml ({self.mount['x']:.3f} m ahead of base centre, "
                                            f"turned {self.mount['yaw_deg']:+.1f}°)")
            return self.mount["x"], self.mount["y"], self.mount["yaw"]

    def on_scan(self, msg):
        pts = scan_to_points(msg, *self.lidar_pose(msg.header.frame_id))
        now = time.monotonic()
        self.logic.update(self.logic.gaps(pts), now)
        self.last_scan = now

    def mask(self, now):
        """(blocked bits, is the lidar fresh)"""
        if self.last_scan is None or now - self.last_scan > self.cfg["scan_timeout"]:
            return self.logic.lost(), False
        return self.logic.mask, True
