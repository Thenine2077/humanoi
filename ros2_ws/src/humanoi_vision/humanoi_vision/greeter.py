#!/usr/bin/env python3
"""greeter — someone looking at the robot from up close -> the arm plays a greeting program (random from a list)

  ros2 run humanoi_vision greeter --ros-args -p programs:="hello_pose wave2"
  (arm greet hello_pose wave2 · arm up greet left hello_pose wave2 — with the RC show modes)

How: frontal-face detector (OpenCV Haar cascade, CPU — it only finds faces turned toward the camera) on the Astra
colour image + distance of each face from the depth image (depth_registration on, so pixels line up). Facing faces
within [min_dist, max_dist] in most frames for `hold` s -> /arm/run <program>; again only `cooldown` s after it ends.
YOLO isn't needed for this (it finds people, not whether they face the robot) and runs on the Pi's Hailo card only.

Only greets in mode "greet" (/show/mode from rc_arm_trigger swb_action:=rps_session; no remote node = greet),
never while the rock-paper-scissors game is busy or waiting for a player (/rps/state).

Topics
  image_topic   (sub, Image)  default /camera/color/image_raw
  depth_topic   (sub, Image)  default /camera/depth/image_raw (16UC1 mm)
  /show/mode    (sub, String) greet | rps | stopped
  /rps/state    (sub, String) anything but idle = game active -> no greeting
  /arm/done     (sub, String) "<program>:ok|..." from the program player -> cooldown starts
  /arm/run      (pub, String) program to play (ar_program arm_program)
  /greeter/state (pub, String) idle | watching:<faces in range> | greeting:<program> | off:<why>

Needs: python3-opencv + opencv-data (Haar cascades, docker/Dockerfile) · the program player running (arm player)
"""
import os
import threading
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from humanoi_vision.greet_logic import FaceGate, pick_program
from humanoi_vision.yolo_node import depth_in_box, to_depth_mm, to_rgb

CASCADES = ("/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml",
            "/usr/share/opencv/haarcascades/haarcascade_frontalface_default.xml")


class Greeter(Node):
    def __init__(self):
        super().__init__("greeter")
        self.declare_parameter("programs", "hello_pose")    # space separated
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("min_dist", 0.4)             # m
        self.declare_parameter("max_dist", 2.0)             # m — farther faces are passers-by
        self.declare_parameter("hold", 1.0)                 # s of facing before greeting
        self.declare_parameter("cooldown", 20.0)            # s after a greeting ends
        self.declare_parameter("min_face_px", 40)           # smallest face width in the colour image (px)
        self.declare_parameter("rate", 6.0)                 # frames per second processed
        self.declare_parameter("cascade", "")               # "" = the opencv-data file
        g = lambda n: self.get_parameter(n).value
        self.items = str(g("programs")).replace(",", " ").split()
        if not self.items:
            raise SystemExit("greeter: programs is empty")
        self.gate = FaceGate(float(g("min_dist")), float(g("max_dist")), float(g("hold")), float(g("cooldown")))
        path = g("cascade") or next((p for p in CASCADES if os.path.exists(p)), "")
        self.cascade = cv2.CascadeClassifier(path) if path else None
        if self.cascade is None or self.cascade.empty():
            raise SystemExit(f"greeter: no face cascade ({path or 'opencv-data not installed'}) — "
                             "apt-get install opencv-data (in docker/Dockerfile)")
        self.min_px = int(g("min_face_px"))
        self.period = 1.0 / max(0.5, float(g("rate")))

        self.lock = threading.Lock()
        self.color = self.depth = None
        self.mode = "greet"         # no remote node -> greet
        self.rps_state = "idle"
        self.playing = None         # program we started, until /arm/done
        self.last = None
        self.state = ""

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Image, g("image_topic"), self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, g("depth_topic"), self._on_depth, qos_profile_sensor_data)
        self.create_subscription(String, "/show/mode", self._on_mode, latched)
        self.create_subscription(String, "/rps/state", lambda m: setattr(self, "rps_state", m.data), 10)
        self.create_subscription(String, "/arm/done", self._on_done, 10)
        self.run_pub = self.create_publisher(String, "/arm/run", 10)
        self.state_pub = self.create_publisher(String, "/greeter/state", 10)
        self.create_timer(self.period, self._tick)
        self.get_logger().info(
            f"greeter ready — programs: {' '.join(self.items)} · faces {g('min_dist')}–{g('max_dist')} m for "
            f"{g('hold')} s · cooldown {g('cooldown')} s · cascade {path}")

    # ---------- callbacks ----------
    def _on_color(self, msg):
        with self.lock:
            self.color = msg

    def _on_depth(self, msg):
        with self.lock:
            self.depth = msg

    def _on_mode(self, msg):
        if msg.data != self.mode:
            self.get_logger().info(f"show mode: {msg.data}")
        self.mode = msg.data

    def _on_done(self, msg):
        if self.playing and msg.data.startswith(f"{self.playing}:"):
            self.get_logger().info(f"greeting '{self.playing}' finished ({msg.data.split(':', 1)[1]}) — "
                                   f"next greeting after {self.gate.cooldown:.0f} s")
            self.playing = None
            self.gate.finished(time.monotonic())

    # ---------- main loop ----------
    def _set_state(self, s):
        if s != self.state:
            self.state = s
        self.state_pub.publish(String(data=s))

    def _faces(self, color_msg, depth_msg):
        """[distance m or None] of every frontal face in the colour image"""
        rgb = to_rgb(color_msg)
        gray = cv2.equalizeHist(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
        found = self.cascade.detectMultiScale(gray, scaleFactor=1.1, minNeighbors=6,
                                              minSize=(self.min_px, self.min_px))
        if len(found) == 0:
            return []
        depth = to_depth_mm(depth_msg) if depth_msg is not None else None
        out = []
        for (x, y, w, h) in found:
            d = None
            if depth is not None:
                sx, sy = depth.shape[1] / rgb.shape[1], depth.shape[0] / rgb.shape[0]  # colour/depth size may differ
                mm = depth_in_box(depth, (x * sx, y * sy, (x + w) * sx, (y + h) * sy))
                d = mm / 1000.0 if mm else None
            out.append(d)
        return out

    def _tick(self):
        now = time.monotonic()
        if self.playing and now > self.gate.quiet_until:  # player never reported — don't stay stuck
            self.get_logger().warn(f"no /arm/done for '{self.playing}' — greeting again allowed")
            self.playing = None
        if self.mode != "greet":
            return self._set_state(f"off:mode {self.mode}")
        if self.rps_state not in ("", "idle"):
            return self._set_state("off:game active")
        if self.playing:
            return self._set_state(f"greeting:{self.playing}")
        with self.lock:
            color, depth = self.color, self.depth
            self.color = None
        if color is None:
            return self._set_state("off:no camera image")
        try:
            faces = self._faces(color, depth)
        except ValueError as exc:
            return self._set_state(f"off:{exc}")
        fire = self.gate.update(now, faces)
        near = sum(1 for d in faces if self.gate.facing([d]))
        self._set_state(f"watching:{near}")
        if not fire:
            return
        if self.run_pub.get_subscription_count() == 0:
            self.get_logger().error("someone is facing the robot but the program player isn't running (arm player)")
            self.gate.finished(now)
            return
        prog = pick_program(self.items, self.last)
        self.last = self.playing = prog
        self.gate.busy(now)
        dist = min(d for d in faces if self.gate.facing([d]))
        self.get_logger().info(f"face at {dist:.1f} m looking at the robot -> play '{prog}'")
        self.run_pub.publish(String(data=prog))
        self._set_state(f"greeting:{prog}")


def main():
    rclpy.init()
    node = Greeter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
