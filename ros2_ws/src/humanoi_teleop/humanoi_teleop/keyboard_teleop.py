#!/usr/bin/env python3
"""Keyboard teleop for the mecanum base -> publishes geometry_msgs/Twist on /cmd_vel

Keys
  w / s   forward / backward          (linear.x)
  a / d   strafe left / strafe right  (linear.y)
  q / e   turn left / turn right      (angular.z)
  space   stop now
  z / c   lower / raise speed scale (10%)
  Ctrl-C  quit

Behaviour
  - hold a key = keep moving (relies on the terminal's key auto-repeat)
  - key released for more than key_hold_timeout seconds = stops by itself (mimics the RC remote failsafe)
  - re-sends at publish_rate Hz as a heartbeat in case the lower side has a watchdog

ROS parameters
  linear_speed      (m/s)   linear speed at full scale        default 0.5
  angular_speed     (rad/s) turn speed at full scale          default 1.2
  publish_rate      (Hz)    re-send rate                      default 20.0
  key_hold_timeout  (s)     key released longer = stop        default 0.5
  stamped           (bool)  send TwistStamped instead of Twist  default false
"""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node

# key -> direction (fx = forward+, fy = left+, fz = counter-clockwise+)
KEY_DIR = {
    "w": (1.0, 0.0, 0.0),
    "s": (-1.0, 0.0, 0.0),
    "a": (0.0, 1.0, 0.0),
    "d": (0.0, -1.0, 0.0),
    "q": (0.0, 0.0, 1.0),
    "e": (0.0, 0.0, -1.0),
}


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("keyboard_teleop")
        self.declare_parameter("linear_speed", 0.5)
        self.declare_parameter("angular_speed", 1.2)
        self.declare_parameter("publish_rate", 20.0)
        self.declare_parameter("key_hold_timeout", 0.5)
        self.declare_parameter("stamped", False)

        self.v_lin = float(self.get_parameter("linear_speed").value)
        self.v_ang = float(self.get_parameter("angular_speed").value)
        rate = float(self.get_parameter("publish_rate").value)
        self.timeout = float(self.get_parameter("key_hold_timeout").value)
        self.stamped = bool(self.get_parameter("stamped").value)

        msg_type = TwistStamped if self.stamped else Twist
        self.pub = self.create_publisher(msg_type, "cmd_vel", 10)

        self.scale = 1.0
        self.dir = (0.0, 0.0, 0.0)
        self.last_key_time = 0.0

        # read keys non-blocking
        self._fd = sys.stdin.fileno()
        self._old_term = termios.tcgetattr(self._fd)
        tty.setcbreak(self._fd)

        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info("keyboard_teleop ready — focus this terminal window and press keys (keys listed in --help)")
        print(__doc__)

    # -- read every byte waiting in the buffer, return the last character --
    def _drain_stdin(self):
        last = None
        while True:
            r, _, _ = select.select([sys.stdin], [], [], 0.0)
            if not r:
                break
            ch = sys.stdin.read(1)
            if ch:
                last = ch
        return last

    def tick(self):
        key = self._drain_stdin()
        now = time.monotonic()

        if key is not None:
            if key == "\x03":  # Ctrl-C
                raise KeyboardInterrupt
            elif key in KEY_DIR:
                self.dir = KEY_DIR[key]
                self.last_key_time = now
            elif key == " ":
                self.dir = (0.0, 0.0, 0.0)
                self.last_key_time = now
            elif key == "z":
                self.scale = max(0.1, round(self.scale - 0.1, 2))
                self.get_logger().info(f"scale = {self.scale:.1f}")
            elif key == "c":
                self.scale = min(1.0, round(self.scale + 0.1, 2))
                self.get_logger().info(f"scale = {self.scale:.1f}")

        # key released for too long -> stop
        if now - self.last_key_time > self.timeout:
            self.dir = (0.0, 0.0, 0.0)

        fx, fy, fz = self.dir
        tw = Twist()
        tw.linear.x = fx * self.v_lin * self.scale
        tw.linear.y = fy * self.v_lin * self.scale
        tw.angular.z = fz * self.v_ang * self.scale

        if self.stamped:
            out = TwistStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            # the base link was renamed from base_link -> chassis_link (to avoid clashing with the AR4 arm's
            # root link, which the vendor hard-coded as base_link); use base_footprint, the body frame projected
            # onto the floor — the same one Nav2/SLAM already use as robot_base_frame
            out.header.frame_id = "base_footprint"
            out.twist = tw
            self.pub.publish(out)
        else:
            self.pub.publish(tw)

    def send_stop(self):
        if self.stamped:
            out = TwistStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(out)
        else:
            self.pub.publish(Twist())

    def restore_terminal(self):
        termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_term)


def main():
    rclpy.init()
    node = KeyboardTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.restore_terminal()
        for _ in range(5):  # repeat stop several times in case one is lost
            node.send_stop()
            time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
