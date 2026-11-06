#!/usr/bin/env python3
"""scan_mask — removes lidar points that land on the robot itself (posts, things on the base plate) from the scan

  /scan_raw (lidar driver) -> scan_mask -> /scan (rf2o, slam_toolbox, the base's guard)

Why: the posts are ~10-18 cm behind the lidar in the same plane — those points don't move when the robot drives
rf2o (estimates motion from scans) would think the robot is standing still, and the map would get smears along the path driven
points inside the robot's box (footprint + margin) are set to inf = "nothing seen"

Parameters: footprint [front rear left right] m from base centre (same values as base_motion), margin,
  lidar_x / lidar_y / lidar_yaw = lidar position from base centre (same as the static TF in lidar.launch.py)
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from humanoi_base import lidar_mount
from humanoi_base.base_motion import DEFAULTS


class ScanMask(Node):
    def __init__(self):
        super().__init__("scan_mask")
        self.declare_parameter("footprint", DEFAULTS["footprint"])
        self.declare_parameter("margin", 0.03)
        mount = lidar_mount.load()
        self.declare_parameter("lidar_x", mount["x"])
        self.declare_parameter("lidar_y", mount["y"])
        self.declare_parameter("lidar_yaw", mount["yaw"])
        self.f, self.b, self.l, self.r = [float(v) for v in self.get_parameter("footprint").value]
        self.m = float(self.get_parameter("margin").value)
        self.lx = float(self.get_parameter("lidar_x").value)
        self.ly = float(self.get_parameter("lidar_y").value)
        self.yaw = float(self.get_parameter("lidar_yaw").value)
        self.table = None   # (angle_min, increment, n) -> per angle, the max range still inside the robot's box
        self.pub = self.create_publisher(LaserScan, "scan", 10)
        self.create_subscription(LaserScan, "scan_raw", self.on_scan, qos_profile_sensor_data)
        self.reported = False

    def inside_until(self, angle):
        """Range from the lidar along this angle up to which a point is still inside the robot's box (walks out from the lidar until it leaves the box)"""
        a = angle + self.yaw
        c, s = math.cos(a), math.sin(a)
        d, last = 0.0, 0.0
        while d < 1.0:
            x, y = self.lx + d * c, self.ly + d * s
            if -self.b - self.m <= x <= self.f + self.m and -self.r - self.m <= y <= self.l + self.m:
                last = d
            d += 0.005
        return last

    def on_scan(self, msg):
        key = (msg.angle_min, msg.angle_increment, len(msg.ranges))
        if self.table is None or self.table[0] != key:
            self.table = (key, [self.inside_until(msg.angle_min + i * msg.angle_increment)
                                for i in range(len(msg.ranges))])
        limit = self.table[1]
        ranges = list(msg.ranges)
        cut = 0
        for i, rng in enumerate(ranges):
            if math.isfinite(rng) and rng <= limit[i]:
                ranges[i] = float("inf")
                cut += 1
        if not self.reported:
            self.reported = True
            self.get_logger().info(f"scan_mask ready — first scan: cut {cut} points on the robot out of {len(ranges)} "
                                   f"(box front {self.f} rear {self.b} left {self.l} right {self.r} m + {self.m})")
        msg.ranges = ranges
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanMask()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
