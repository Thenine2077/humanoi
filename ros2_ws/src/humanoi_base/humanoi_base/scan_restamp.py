#!/usr/bin/env python3
"""Re-stamp LaserScan from the real lidar with "sim time", then forward it

Used when feeding the real hardware lidar to Nav2 running with the robot in Gazebo:

  /scan_real (real lidar driver, stamped with the machine clock ~1.79e9 s)
      -> scan_restamp (use_sim_time: true)
  /scan      (stamped with the sim clock, which starts from 0 when Gazebo opens)

Why it's needed: both Nav2 and the sim robot's TF use use_sim_time. If scans stamped with
the real clock are fed in directly, the costmap can't find TF at that time (off by billions of seconds) and silently
drops every scan — the costmap stays empty even though /scan has data flowing at 10 Hz

Stamp = sim time on receipt "minus" stamp_offset (default 0.1 s), for 2 reasons:
  1) Using "now" directly, the scan is always ahead of the robot's TF — TF odom->base_footprint
     comes from gz through the bridge about 20-50 ms behind /clock (the lower the RTF, the later). Every receiver
     (costmap, RViz) hits "Lookup would require extrapolation into the future" and scans
     sit in the queue waiting for TF until it fills -> "discarding message because the queue is full"
  2) One scan takes 100 ms to rotate and arrives even later than when it was measured (usbip + processing)
     so stepping back 0.1 s is closer to the real measurement time than the receive time is

  ros2 run humanoi_base scan_restamp --ros-args -p use_sim_time:=true
"""
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan


class ScanRestamp(Node):
    def __init__(self):
        super().__init__("scan_restamp")
        self.declare_parameter("in_topic", "/scan_real")
        self.declare_parameter("out_topic", "/scan")
        # empty = keep the driver's original frame_id
        self.declare_parameter("frame_id", "")
        # how many seconds to step back from "receive time" (see the docstring above)
        self.declare_parameter("stamp_offset", 0.1)

        in_topic = str(self.get_parameter("in_topic").value)
        out_topic = str(self.get_parameter("out_topic").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.offset = Duration(seconds=float(self.get_parameter("stamp_offset").value))

        # subscribe best-effort: compatible with every publisher (reliable and best-effort)
        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        # publish reliable: compatible with every subscriber — Nav2's costmap subscribes
        # best-effort, while RViz's LaserScan display in some versions subscribes reliable;
        # if we published best-effort, RViz would show no scan at all, with no error
        self.pub = self.create_publisher(LaserScan, out_topic, 10)
        self.create_subscription(LaserScan, in_topic, self._on_scan, sub_qos)

        self.count = 0
        self.get_logger().info(
            f"scan_restamp: {in_topic} -> {out_topic} "
            f"(use_sim_time={self.get_parameter('use_sim_time').value}, "
            f"stamp_offset={self.offset.nanoseconds * 1e-9:.3f}s)"
        )

    def _on_scan(self, msg: LaserScan):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            # no /clock from Gazebo yet — publishing now would give stamp = 0, which the costmap drops anyway
            self.get_logger().warn(
                "no /clock from Gazebo yet — waiting for the sim to start", throttle_duration_sec=3.0
            )
            return

        # must check "before" subtracting: rclpy.Time can't hold negative values and throws ValueError right
        # at the subtraction (e.g. sim time 0.02 s - 0.1 s) — this used to kill the node the moment the sim started
        if now.nanoseconds <= self.offset.nanoseconds:
            return  # first 0.1 s of the sim, can't step back yet — drop it
        msg.header.stamp = (now - self.offset).to_msg()
        if self.frame_id:
            msg.header.frame_id = self.frame_id
        self.pub.publish(msg)

        self.count += 1
        if self.count == 1:
            self.get_logger().info(
                f"first scan sent frame={msg.header.frame_id} "
                f"points={len(msg.ranges)} sim time={now.nanoseconds * 1e-9:.2f}s"
            )


def main():
    rclpy.init()
    node = ScanRestamp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
