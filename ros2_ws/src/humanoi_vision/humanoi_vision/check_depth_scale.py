#!/usr/bin/env python3
"""Check distance with a tape measure — which one is off, depth or the color camera lens values

  bash ~/Humanoi/scripts/check_depth_scale.sh      # on the Pi outside the container (image window + starts the camera itself if not running)

Use when calibrate_color gives lens values whose distance disagrees with depth: the two can't tell which is wrong, a real reference must decide
Stand the checkerboard (on a rigid sheet, upright, facing the camera) at 2 distances, measure camera front to board with a tape measure and type it in
then compare "how far it moved" from 3 sources (uses the difference, so the depth of the camera zero point behind its front doesn't matter):
  tape measure = truth · depth -> is the depth scale right · color image PnP (depends on fx x square size) -> what the correct fx should be
Measures the perpendicular distance from the camera to the board plane, so camera pitch doesn't matter, as long as the board slides straight back without rotating
"""
import os
import re
import signal
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from humanoi_vision.calibrate_color import DEFAULT_FX, depth_at_corners

CONFIG = "/humanoi_ws/src/humanoi_description/config"
K_DEFAULT = np.array([[DEFAULT_FX, 0, 319.5], [0, DEFAULT_FX, 239.5], [0, 0, 1]])
FRAMES = 30                                  # images per distance (board held still, uses the median)
SCALES = np.arange(0.80, 1.2001, 0.0025)     # try scaling fx fy over this range, find the value whose moved distance matches the tape
POSITIONS = (("near, ~60 cm", "NEAR ~60cm"),
             ("far, ~100 cm (slide it straight back, don't rotate it)", "FAR ~100cm"))


def to_bgr(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    img = img.reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img.copy()


def load_calib(path):
    with open(path) as f:
        c = yaml.safe_load(f)
    K = np.array(c["camera_matrix"]["data"], float).reshape(3, 3)
    return K, np.array(c["distortion_coefficients"]["data"], float)


def scaled(K, k):
    K = K.copy()
    K[0, 0] *= k
    K[1, 1] *= k
    return K


def plane_distance(objp, corners, K, D):
    """Perpendicular distance from the camera to the board plane (m) from PnP + the board normal (camera frame)"""
    _, rvec, tvec = cv2.solvePnP(objp, corners, K, D)
    n = cv2.Rodrigues(rvec)[0][:, 2]
    return abs(float(n @ tvec.ravel())), n


def depth_plane_distance(corners, zs, n, K, D):
    """Perpendicular distance to the board plane (m) from depth at the board corners (board in mid-image -> barely depends on fx)"""
    xy = cv2.undistortPoints(corners, K, D).reshape(-1, 2)
    pts = np.column_stack([xy * zs[:, None], zs])
    return float(np.nanmedian(np.abs(pts @ n)))


def ask_cm(prompt):
    while True:
        m = re.search(r"\d+(?:\.\d+)?", input(prompt))
        if m and 20 <= float(m.group()) <= 400:
            return float(m.group()) / 100.0
        print("  Type it in centimeters, e.g. 60.5")


class DepthScaleCheck(Node):
    def __init__(self):
        super().__init__("check_depth_scale")
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")   # needs depth_registration (the default)
        self.declare_parameter("cols", 8)          # inner corners
        self.declare_parameter("rows", 5)
        self.declare_parameter("square", 0.0282)   # meters — size measured on the paper
        self.declare_parameter("calib", "")        # lens file to check ("" = astra_color.yaml or .rejected)
        self.declare_parameter("show", False)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.image_topic = str(p("image_topic"))
        self.cols, self.rows, self.show = int(p("cols")), int(p("rows")), bool(p("show"))
        self.objp = np.zeros((self.rows * self.cols, 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2) * float(p("square"))
        calib = str(p("calib")) or next((f for f in (f"{CONFIG}/astra_color.yaml", f"{CONFIG}/astra_color.yaml.rejected")
                                         if os.path.exists(f)), "")
        if not calib:
            raise SystemExit(f"No lens file in {CONFIG} — give one: -p calib:=<file>")
        self.calib = calib
        self.K, self.D = load_calib(calib)

        self._lock = threading.Lock()
        self._color = self._depth = None
        self.status = "waiting for camera"
        self.create_subscription(Image, self.image_topic, self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, str(p("depth_topic")), self._on_depth, qos_profile_sensor_data)

    def _on_color(self, msg):
        with self._lock:
            self._color = msg

    def _on_depth(self, msg):
        with self._lock:
            self._depth = msg

    def latest(self):
        with self._lock:
            return self._color, self._depth

    def find_board(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray, (self.cols, self.rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
        if not found:
            return None
        return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))

    def grab(self, n, timeout):
        """Collect n images with the board found + depth at the corners -> [(corners, z at each corner)]"""
        out, last = [], None
        t_end = time.monotonic() + timeout
        while len(out) < n and time.monotonic() < t_end:
            color, depth = self.latest()
            if color is None or color is last:
                time.sleep(0.01)
                continue
            last = color
            corners = self.find_board(to_bgr(color))
            zs = None if corners is None else depth_at_corners(depth, color, corners)
            if zs is not None:
                out.append((corners, zs))
        return out

    def camera_running(self):
        return (None not in self.latest() or self.count_publishers(self.image_topic) > 0
                or ("camera", "/camera") in self.get_node_names_and_namespaces())

    def ensure_camera(self):
        """Nobody has the camera running -> start it (returns the process to stop at the end)
        Can't start a second one over a running one (they fight for the device), so wait long enough for discovery before deciding there is none"""
        t_end = time.monotonic() + 6
        while time.monotonic() < t_end:
            if self.camera_running():
                return None
            time.sleep(0.2)
        print("No camera yet — starting it (log: /tmp/check_depth_camera.log) ...")
        cam = subprocess.Popen(
            ["ros2", "launch", "humanoi_description", "camera.launch.py",
             "foxglove:=false", "enable_ir:=false", "enable_point_cloud:=false"],
            stdout=open("/tmp/check_depth_camera.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
        t_end = time.monotonic() + 30
        while None in self.latest() and time.monotonic() < t_end:
            time.sleep(0.2)
        if None in self.latest():
            stop_camera(cam)
            raise SystemExit("Camera failed to start — see /tmp/check_depth_camera.log")
        return cam

    def display_loop(self, running):
        """Live image window: shows the board + rough depth distance (all window calls stay on this thread — Qt)"""
        last = None
        while running.is_set():
            color, depth = self.latest()
            if color is None or color is last:
                time.sleep(0.01)
                continue
            last = color
            bgr = to_bgr(color)
            corners = self.find_board(bgr)
            text, ok = "NO BOARD - put it in the middle", False
            if corners is not None:
                cv2.drawChessboardCorners(bgr, (self.cols, self.rows), corners, True)
                zs = depth_at_corners(depth, color, corners)
                text, ok = ("BOARD OK (no depth - too close?)", False) if zs is None else \
                    (f"BOARD OK  depth {100 * np.nanmedian(zs):.1f} cm", True)
            cv2.rectangle(bgr, (0, 0), (640, 64), (0, 0, 0), -1)
            cv2.putText(bgr, self.status, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.putText(bgr, text, (8, 54), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0) if ok else (0, 0, 255), 2)
            cv2.imshow("check_depth_scale", cv2.resize(bgr, (960, 720)))
            cv2.waitKey(1)
        cv2.destroyAllWindows()

    def measure(self, samples, K, D):
        """(PnP distance, depth distance) median over all images"""
        d_pnp, d_depth = [], []
        for corners, zs in samples:
            d, n = plane_distance(self.objp, corners, K, D)
            d_pnp.append(d)
            d_depth.append(depth_plane_distance(corners, zs, n, K, D))
        return float(np.median(d_pnp)), float(np.median(d_depth))

    def report(self, tapes, grabs):
        (t1, t2), (s1, s2) = tapes, grabs
        dt = t2 - t1
        # fx that makes the color image moved distance match the tape (scale fx fy in small steps) — no depth used at all
        errs = [abs(np.median([plane_distance(self.objp, c, scaled(self.K, k), self.D)[0] for c, _ in s2])
                    - np.median([plane_distance(self.objp, c, scaled(self.K, k), self.D)[0] for c, _ in s1]) - dt)
                for k in SCALES]
        k = float(SCALES[int(np.argmin(errs))])
        p1, _ = self.measure(s1, self.K, self.D)
        p2, _ = self.measure(s2, self.K, self.D)
        q1, _ = self.measure(s1, K_DEFAULT, np.zeros(5))
        q2, _ = self.measure(s2, K_DEFAULT, np.zeros(5))
        # depth -> perpendicular distance needs pixels converted to sideways positions; use the correct fx (from the tape) so fx error doesn't mix in
        _, z1 = self.measure(s1, scaled(self.K, k), self.D)
        _, z2 = self.measure(s2, scaled(self.K, k), self.D)
        pct = lambda d: f"{100 * (d / dt - 1):+.1f}%"  # noqa: E731
        fx = self.K[0, 0]

        print("\n================ Result ================")
        print(f"Lens file: {self.calib} (fx {fx:.1f})")
        print("Perp. distance to board (cm)           tape        depth  color(file)   color(570)")
        for i, (t, z, p, q) in enumerate(((t1, z1, p1, q1), (t2, z2, p2, q2)), 1):
            print(f"  Distance {i}                         {100 * t:6.1f}       {100 * z:6.1f}       {100 * p:6.1f}       {100 * q:6.1f}")
        print(f"  Moved                              {100 * dt:6.1f}       {100 * (z2 - z1):6.1f}       {100 * (p2 - p1):6.1f}       "
              f"{100 * (q2 - q1):6.1f}")
        print(f"  Error vs tape                                   {pct(z2 - z1):>6}       {pct(p2 - p1):>6}       {pct(q2 - q1):>6}")
        print(f"  (depth - tape = {100 * (z1 - t1):+.1f} / {100 * (z2 - t2):+.1f} cm — if depth is accurate these two are equal "
              "= distance from the camera front to the depth zero point)")

        depth_err = (z2 - z1) / dt - 1
        print("\nSummary:")
        # no tape at all: do the color image and depth see the board move the same amount (zero point offset cancels out)
        _, zf1 = self.measure(s1, self.K, self.D)
        _, zf2 = self.measure(s2, self.K, self.D)
        print(f"- color (file) vs depth, without the tape: moved {100 * (p2 - p1):.1f} vs {100 * (zf2 - zf1):.1f} cm "
              f"({100 * ((p2 - p1) / (zf2 - zf1) - 1):+.1f}%) · color-depth offset "
              f"{100 * (p1 - zf1):+.1f} / {100 * (p2 - zf2):+.1f} cm")
        if abs(depth_err) <= 0.02:
            print(f"- depth is accurate (error {100 * depth_err:+.1f}%) -> depth can be used to judge the lens values")
        else:
            print(f"- depth reads {'long' if depth_err > 0 else 'short'} by {100 * abs(depth_err):.1f}% "
                  f"-> the depth scale needs fixing (multiply by {1 / (1 + depth_err):.3f})")
        if k in (SCALES[0], SCALES[-1]):
            print("- no fx within ±20% matches the tape — check the square size (square) and the numbers you typed")
        else:
            print(f"- correct fx ≈ {fx * k:.0f} (this file {fx:.0f}, off by {100 * (1 / k - 1):+.1f}% · "
                  f"generic 570 off by {100 * (DEFAULT_FX / (fx * k) - 1):+.1f}%)")
        if dt < 0.3:
            print("- (moved less than 30 cm, so the result is rough — move the two distances farther apart for better accuracy)")


def stop_camera(cam):
    if cam is None or cam.poll() is not None:
        return
    os.killpg(cam.pid, signal.SIGINT)
    try:
        cam.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(cam.pid, signal.SIGKILL)


def main():
    rclpy.init()
    node = DepthScaleCheck()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    running = threading.Event()
    running.set()
    cam, display = None, None
    try:
        cam = node.ensure_camera()
        if node.show:
            display = threading.Thread(target=node.display_loop, args=(running,), daemon=True)
            display.start()
        print(f"Lens file being checked: {node.calib}")
        print("Stand the board (on a rigid sheet) upright, facing the camera, in the middle of the image, then measure with a tape measure "
              "from the camera front to the board surface, perpendicular to the board")
        tapes, grabs = [], []
        for i, (hint, label) in enumerate(POSITIONS, 1):
            while True:
                node.status = f"{i}/2: {label} - type distance in terminal"
                tape = ask_cm(f"\n[{i}/2] Put the board {hint}. Type the measured distance (cm) and press Enter: ")
                node.status = f"{i}/2: measuring - don't move"
                samples = node.grab(FRAMES, timeout=20)
                if len(samples) < 5:
                    print(f"  Only {len(samples)} images — board corners not all found, or depth can't measure (closer than ~60 cm?) "
                          "reposition it and measure again")
                    continue
                # guard against typing before the board is placed / measuring the wrong spot: depth and tape can differ by only a few cm (zero point offset)
                seen = node.measure(samples, node.K, node.D)[1]
                if abs(seen - tape) <= 0.10 or input(
                        f"  Camera sees the board ~{100 * seen:.0f} cm away but you typed {100 * tape:.1f} cm — more than 10 cm apart "
                        "(was the board in place before Enter?) Type y = use this value, Enter = measure again: ").strip().lower() == "y":
                    break
            print(f"  Captured {len(samples)} images")
            tapes.append(tape)
            grabs.append(samples)
        node.status = "done - see terminal"
        node.report(tapes, grabs)
    except KeyboardInterrupt:
        pass
    finally:
        running.clear()
        if display is not None:
            display.join(timeout=2)
        stop_camera(cam)
        executor.shutdown()
        spin.join(timeout=5)  # the ROS thread must finish before shutdown, or C++ aborts on exit
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
