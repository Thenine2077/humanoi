#!/usr/bin/env python3
"""lidar_check — is the lidar facing straight ahead of the base + are left/right the right way round -> saves the yaw offset to config/lidar_mount.yaml

  arm lidar-check      (run arm lidar in another terminal window)

1) Stand a narrow upright object (bottle, can, chair leg, 3-10 cm wide) in front of the robot on the centre line, about 1 m away, with 40 cm clear around it
   on the centre line = same distance from the base plate's front-left and front-right corners to the object
   -> the lidar should see it at 0° · the angle it sees it at = how far the lidar is turned (1° off = 1.7 cm sideways at 1 m)
2) Move the object to the robot's left side (left arm side) -> the lidar should see it appear on the left (positive angle)
   If it appears on the right = lidar data is mirrored — the guard would block the wrong side; fix laser_scan_dir in lidar.launch.py
Uses /scan in the lidar's own frame directly (no TF) — after saving, restart arm lidar
"""
import math
import statistics
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from humanoi_base import lidar_mount

FRONT_DEG = 25.0      # look for the object in the front cone, ± this much
RANGE = (0.3, 2.5)    # m
CLUSTER_GAP = 0.05    # m points no farther than this beyond the nearest point (and adjacent) = the same object
MAX_WIDTH = 0.25      # m object wider than this = not a narrow object (wall/big box)
MAX_SPREAD = 1.0      # degrees angle wobbling more than this between scans = object moved/something else mixed in
OK_DEG = 0.5          # offset no more than this = already straight
MOVED = 0.15          # m range at the same angle got closer by more than this = the object just placed there


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rays(msg):
    """[(angle rad -pi..pi, range m)] only points with a valid reading"""
    out = []
    for i, r in enumerate(msg.ranges):
        if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
            out.append((wrap(msg.angle_min + i * msg.angle_increment), r))
    return out


def front_target(msg):
    """Nearest object in the front cone -> (centre angle rad, nearest range m, width m) | None"""
    pts = sorted((a, r) for a, r in rays(msg)
                 if abs(a) <= math.radians(FRONT_DEG) and RANGE[0] <= r <= RANGE[1])
    if not pts:
        return None
    k = min(range(len(pts)), key=lambda i: pts[i][1])
    r0 = pts[k][1]
    step = 2.5 * abs(msg.angle_increment)  # adjacent points (allow 1 missing point)
    lo = hi = k
    while lo > 0 and pts[lo][0] - pts[lo - 1][0] <= step and pts[lo - 1][1] <= r0 + CLUSTER_GAP:
        lo -= 1
    while hi < len(pts) - 1 and pts[hi + 1][0] - pts[hi][0] <= step and pts[hi + 1][1] <= r0 + CLUSTER_GAP:
        hi += 1
    angles = [a for a, _ in pts[lo:hi + 1]]
    width = r0 * (angles[-1] - angles[0] + abs(msg.angle_increment))
    return sum(angles) / len(angles), r0, width


def binned(msg, deg=1.0):
    """{angle bin: nearest range}, bins of deg degrees"""
    out = {}
    for a, r in rays(msg):
        b = round(math.degrees(a) / deg)
        out[b] = min(r, out.get(b, r))
    return out


def appeared(before, after, deg=1.0):
    """Angles (degrees) where a new object appeared closer, comparing scans before/after moving the object (ignores the front cone the object just left)"""
    b0 = [binned(m, deg) for m in before]
    b1 = [binned(m, deg) for m in after]
    out = []
    for b in set().union(*b1):
        if abs(b * deg) <= FRONT_DEG + 5:
            continue
        now = statistics.median([x[b] for x in b1 if b in x]) if any(b in x for x in b1) else None
        if now is None or now > 1.5:
            continue
        was = [x[b] for x in b0 if b in x]
        if not was or statistics.median(was) - now > MOVED:
            out.append(b * deg)
    return out


def yaw_from_angle(angle, rng, mount_y):
    """Object is on the base centre line but the lidar sees it at angle -> the lidar's yaw offset (rad, counter-clockwise = positive)"""
    return math.atan2(-mount_y, rng) - angle


class Checker(Node):
    def __init__(self):
        super().__init__("lidar_check")
        self.lock = threading.Lock()
        self.scans = []
        self.create_subscription(LaserScan, "scan", self.on_scan, 10)

    def on_scan(self, msg):
        with self.lock:
            self.scans.append(msg)
            del self.scans[:-200]

    def collect(self, seconds):
        with self.lock:
            self.scans.clear()
        time.sleep(seconds)
        with self.lock:
            return list(self.scans)


def ask(text):
    try:
        return input(text).strip()
    except EOFError:  # nobody to answer — don't guess
        sys.exit("\n✗ no answer — stopping")


def countdown(seconds):
    """Give the person who pressed Enter time to walk away from the robot before measuring (legs would count as objects)"""
    for s in range(seconds, 0, -1):
        print(f"\r   step back more than 1.5 m from the robot — measuring in {s} s ", end="", flush=True)
        time.sleep(1.0)
    print("\r   measuring...                                                  ")


def run(node):
    mount = lidar_mount.load()
    print(f"Currently in {lidar_mount.path()}: {mount['x']:.3f} m ahead of base centre · yaw offset {mount['yaw_deg']:+.1f}°\n")
    ask("1) Stand a narrow upright object (bottle/can/chair leg) in front of the robot on the centre line, about 1 m away\n"
        "   on the centre line = same distance from the base plate's front-left and front-right corners to the object · 40 cm clear around it\n"
        "   Press Enter, then step back ")
    countdown(5)
    front = node.collect(3.0)
    if len(front) < 10:
        sys.exit(f"✗ only {len(front)} scans in 3 s — is arm lidar running?")
    found = [t for t in (front_target(m) for m in front) if t]
    if len(found) < len(front) // 2:
        sys.exit(f"✗ no object found in the front cone ±{FRONT_DEG:.0f}° at {RANGE[0]}-{RANGE[1]} m")
    angle = statistics.median(t[0] for t in found)
    rng = statistics.median(t[1] for t in found)
    width = statistics.median(t[2] for t in found)
    spread = math.degrees(statistics.pstdev(t[0] for t in found))
    print(f"   object seen {rng:.3f} m away at {math.degrees(angle):+.2f}° · width {width * 100:.0f} cm · "
          f"wobble ±{spread:.2f}° ({len(found)} scans)")
    if width > MAX_WIDTH:
        sys.exit(f"✗ object is {width * 100:.0f} cm wide — probably a wall/big object; use a narrow object and try again")
    if spread > MAX_SPREAD:
        sys.exit("✗ the angle wobbles a lot — the object moved or something else is nearby; clear around it and try again")

    tape = ask("   distance from the lidar head centre to the object's front surface (cm) [Enter = skip]: ")
    if tape:
        try:
            diff = rng * 100 - float(tape)
            print(f"   lidar {rng * 100:.1f} cm · tape measure {float(tape):.1f} cm · diff {diff:+.1f} cm"
                  + ("" if abs(diff) <= 3 else "  ! big difference — right object? / measured to the right spot?"))
        except ValueError:
            print("   (can't read the number — skipping)")

    yaw = math.degrees(yaw_from_angle(angle, rng, mount["y"]))
    side = "left (counter-clockwise)" if yaw > 0 else "right (clockwise)"
    print(f"   -> lidar is turned to the {side} by {abs(yaw):.1f}°" if abs(yaw) > OK_DEG
          else f"   -> lidar is straight (offset {yaw:+.1f}°, within {OK_DEG}°)")

    ask("\n2) Move the object to the robot's left side (left arm side), 30-50 cm from the side of the base, press Enter, then step back ")
    countdown(5)
    after = node.collect(2.0)
    hits = appeared(front, after)
    mirrored = None
    if not hits:
        print("   ! no new object seen (closer than 1.5 m) — skipping this step, you can try again")
    else:
        side_deg = statistics.median(hits)
        mirrored = side_deg < 0
        print(f"   object appeared at {side_deg:+.0f}° (robot's {'right' if mirrored else 'left'})")
        if mirrored:
            print("   ✗ lidar data is mirrored (left is right) — the guard would block the wrong side, the map would be mirrored\n"
                  "     fix: laser_scan_dir in humanoi_description/launch/lidar.launch.py (True <-> False) "
                  "then run arm lidar-check again · angle not saved this time")
            return
        print("   ✓ left/right the right way round")

    if abs(yaw - mount["yaw_deg"]) < 0.1:
        print(f"\n✓ the file value ({mount['yaw_deg']:+.1f}°) already matches the measurement, nothing to save")
        return
    a = ask(f"\nSave yaw offset {yaw:+.1f}° (was {mount['yaw_deg']:+.1f}°) to lidar_mount.yaml? [Y/n] ").lower()
    if a in ("", "y", "yes", "ใช่", "ช"):
        lidar_mount.save_yaw(round(yaw, 1))
        print("Saved — restart arm lidar (the guard/map use the new angle)")


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Checker()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        run(node)
    except KeyboardInterrupt:
        print()
    finally:
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
