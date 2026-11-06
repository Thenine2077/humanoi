#!/usr/bin/env python3
"""Calibrate the Astra Pro color camera lens (fx fy cx cy + distortion) with a checkerboard — captures images automatically

  ros2 launch humanoi_vision calibrate_color.launch.py     # camera + this node + Foxglove (in the container)
  View in Foxglove: Image panel on /calibration/image/compressed (shows detected corners + coverage bars)

Why: this camera has no factory lens values (/camera/get_camera_params gives NaN), so the driver uses a generic
fx=fy=570.34 — yolo_node X/Y positions are off in proportion to the fx error

Board: docs/calibration/checkerboard_9x6_25mm.pdf (9x6 inner corners, 25 mm squares) stuck on a flat rigid sheet
How to hold it: ~0.4-1.2 m from the camera, slowly move it over the whole image (left/right/top/bottom/corners), near and far, and tilt the board
in several directions (down/up/turn left-right ~30°), holding still a moment in each pose — captures when: all corners visible + still + pose different enough

Solves once it has enough (30-40 images), then checks against reality: the board distance from the new lens values must match the depth reading
(more than 4% off = result not used, written as .rejected instead). If it passes, writes a camera_info_manager file to out
(default = humanoi_description/config/astra_color.yaml)
camera.launch.py loads this file into the driver itself (after one colcon build humanoi_description, as the log says)
Square size doesn't affect the lens values (fx fy cx cy don't depend on board size) but the depth check depends on it directly — square must be
the size measured on the paper (printers often shrink: 30 mm squares come out 28.2 mm) and the board must be flat
Still disagrees with depth -> check with a tape measure which one is off: ros2 run humanoi_vision check_depth_scale
"""
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

DEFAULT_FX = 570.3422047415297   # driver's generic value — to compare how far off it was
# Range we want covered on each axis (as in ROS camera_calibration): x, y = board center position (0-1),
# size = board size in the image, skew = tilt (0-1)
COVER_SPAN = {"x": 0.6, "y": 0.6, "size": 0.25, "skew": 0.5}
MAX_SAMPLES = 40   # solve at this many even if some axes aren't full yet (ROS uses 40 too)
SAMPLES_FILE = "/tmp/calibrate_color_samples.npz"   # board corners + depth of every image used in the last solve
HINTS = {  # what to do when that axis has the least coverage (full text for the log, short text for the image)
    "x": ("move the board all the way to the left/right of the image", "move LEFT / RIGHT"),
    "y": ("move the board up/down to the image edges", "move UP / DOWN"),
    "size": ("hold it closer to the camera, then move far back", "move CLOSER / FARTHER"),
    "skew": ("tilt the board down/up/turn left-right ~30°", "TILT the board"),
}


def board_features(corners, cols, rows, w, h):
    """Board pose features: center (x, y), size and tilt — to decide whether a new pose is different enough"""
    pts = corners.reshape(-1, 2)
    quad = np.array([pts[0], pts[cols - 1], pts[-1], pts[-cols]], np.float32)  # 4 outer corners
    cx, cy = pts.mean(axis=0)
    area = cv2.contourArea(quad)
    # tilt = how far the board's top-left corner angle is from 90°, times 2 (ROS formula) — board facing the camera = 0
    # (tilting the board 30° changes the image angle only ~5°, so scale it up or this bar barely moves)
    a, b = quad[1] - quad[0], quad[3] - quad[0]
    angle = np.arccos(np.clip(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-9), -1, 1))
    return {"x": cx / w, "y": cy / h, "size": float(np.sqrt(area / (w * h))),
            "skew": min(1.0, 2.0 * abs(np.pi / 2 - angle))}


def depth_at_corners(depth_msg, color_msg, corners):
    """Depth distance (m) at each board corner — None if depth isn't aligned to the color image or more than half can't be measured"""
    if (depth_msg is None or depth_msg.header.frame_id != color_msg.header.frame_id
            or (depth_msg.width, depth_msg.height) != (color_msg.width, color_msg.height)
            or depth_msg.encoding not in ("16UC1", "mono16")):
        return None
    depth = np.frombuffer(depth_msg.data, np.uint16).reshape(depth_msg.height, depth_msg.step // 2)
    zs = []
    for u, v in corners.reshape(-1, 2):
        patch = depth[max(int(v) - 2, 0):int(v) + 3, max(int(u) - 2, 0):int(u) + 3]
        valid = patch[patch > 0]
        zs.append(np.median(valid) / 1000.0 if valid.size >= 5 else np.nan)
    zs = np.array(zs)
    return zs if np.isnan(zs).mean() < 0.5 else None


class CalibrateColor(Node):
    def __init__(self):
        super().__init__("calibrate_color")
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        # depth aligned to the color image (depth_registration) — used to check the result against real distance; if missing, the check is skipped
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("cols", 9)          # inner corners (not number of squares)
        self.declare_parameter("rows", 6)
        self.declare_parameter("square", 0.025)    # meters
        self.declare_parameter("samples", 30)      # minimum before solving (if coverage is full) — otherwise solves at 40
        self.declare_parameter("out", "/humanoi_ws/src/humanoi_description/config/astra_color.yaml")
        # true = also open an image window on the Pi screen (needs DISPLAY + XAUTHORITY — use scripts/calibrate_camera.sh)
        self.declare_parameter("show", False)

        self.cols = int(self._param("cols"))
        self.show = bool(self._param("show"))
        self.rms = None
        self.rows = int(self._param("rows"))
        self.square = float(self._param("square"))
        self.min_samples = int(self._param("samples"))
        self.out = str(self._param("out"))
        self.objp = np.zeros((self.rows * self.cols, 3), np.float32)
        self.objp[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2) * self.square

        self.samples = []        # [(corners, features, depth at each corner (m) or None)]
        self.size = None         # (w, h)
        self.done = False
        self.img_pub = self.create_publisher(CompressedImage, "/calibration/image/compressed", 2)
        self._lock = threading.Lock()
        self._latest = None
        self._depth = None
        self._new = threading.Event()
        self._running = True
        self.create_subscription(Image, str(self._param("image_topic")), self._on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, str(self._param("depth_topic")), self._on_depth,
                                 qos_profile_sensor_data)
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()
        self.get_logger().info(
            f"Waiting for images — hold the {self.cols}x{self.rows}-corner checkerboard ({self.square * 1000:.0f} mm squares) in front of the camera "
            f"~0.4-1.2 m away, then slowly move/tilt it over the whole image · view in Foxglove: /calibration/image/compressed")

    def _param(self, name):
        return self.get_parameter(name).value

    def _on_image(self, msg):
        with self._lock:
            self._latest = msg
        self._new.set()

    def _on_depth(self, msg):
        with self._lock:
            self._depth = msg

    def coverage(self):
        """How much of the wanted range each axis has covered so far (0-1)"""
        if not self.samples:
            return {k: 0.0 for k in COVER_SPAN}
        out = {}
        for k, span in COVER_SPAN.items():
            vals = [s[1][k] for s in self.samples]
            lo = 0.0 if k == "skew" else min(vals)   # skew counts from 0 (board facing the camera)
            out[k] = min(1.0, (max(vals) - lo) / span)
        return out

    def _is_new_pose(self, feat):
        # summed distance over the 4 axes from every captured image must exceed 0.2 (same as ROS camera_calibration)
        return all(sum(abs(feat[k] - s[1][k]) for k in feat) > 0.2 for s in self.samples)

    def _loop(self):
        prev = None
        still_frames = 0
        criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
        while self._running:
            if not self._new.wait(timeout=1.0):
                continue
            with self._lock:
                msg, self._latest = self._latest, None
                depth_msg = self._depth
                self._new.clear()
            if msg is None or msg.encoding not in ("rgb8", "bgr8"):
                continue
            rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            rgb = rgb.reshape(msg.height, msg.width, 3)
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else rgb.copy()
            if self.done:  # already solved — just show the live image with the result until Ctrl+C
                self._output(bgr, False, None, "REJECTED - redo (see terminal)" if np.isnan(self.rms)
                             else f"DONE rms {self.rms:.2f}px - Ctrl+C")
                continue
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            h, w = gray.shape
            self.size = (w, h)

            found, corners = cv2.findChessboardCorners(gray, (self.cols, self.rows), flags)
            status = "NO BOARD"
            if found:
                corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), criteria)
                # board must be still: corners move less than 0.7 px on average from the previous image, 3 images in a row
                # (a slight hand movement blurs/skews it from rolling shutter -> high rms, wrong fx)
                moving = prev is None or float(np.abs(corners - prev).mean()) >= 0.7
                still_frames = 0 if moving else still_frames + 1
                feat = board_features(corners, self.cols, self.rows, w, h)
                if still_frames < 3:
                    status = "HOLD STILL"
                elif self._is_new_pose(feat):
                    self.samples.append((corners.copy(), feat, depth_at_corners(depth_msg, msg, corners)))
                    status = "CAPTURED"
                    still_frames = 0
                    self._log_progress()
                else:
                    status = "SAME POSE - move"
                prev = corners
            else:
                prev = None

            self._output(bgr, found, corners if found else None, status)

            cov = self.coverage()
            enough = len(self.samples) >= self.min_samples and min(cov.values()) >= 0.7
            if enough or len(self.samples) >= MAX_SAMPLES:
                self._calibrate()
        if self.show:
            cv2.destroyAllWindows()  # all window calls must be on the same thread (Qt)

    def _output(self, bgr, found, corners, status):
        """Send the annotated image to Foxglove (if anyone is watching) and to the window on the Pi screen (if show:=true)"""
        try:
            to_foxglove = self.img_pub.get_subscription_count() > 0
        except Exception:  # Ctrl+C closed the context before this thread stopped
            if self._running:
                raise
            return
        if not (to_foxglove or self.show):
            return
        img = self._annotate(bgr, found, corners, status)
        if to_foxglove:
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                self.img_pub.publish(CompressedImage(format="jpeg", data=jpg.tobytes()))
        if self.show:
            if not getattr(self, "_window", False):
                cv2.namedWindow("calibrate_color", cv2.WINDOW_NORMAL)
                cv2.resizeWindow("calibrate_color", 960, 720)  # bigger, so it's readable from where you hold the board
                self._window = True
            cv2.imshow("calibrate_color", img)
            cv2.waitKey(1)

    def _log_progress(self):
        cov = self.coverage()
        weakest = min(cov, key=cov.get)
        bars = " ".join(f"{k}:{int(100 * v):3d}%" for k, v in cov.items())
        self.get_logger().info(
            f"Captured {len(self.samples)}/{self.min_samples} · {bars} · next: {HINTS[weakest][0]}")

    def _annotate(self, bgr, found, corners, status):
        img = bgr.copy()
        if found:
            cv2.drawChessboardCorners(img, (self.cols, self.rows), corners, True)
        cov = self.coverage()
        weakest = min(cov, key=cov.get)
        lines = [f"{status}   samples {len(self.samples)}/{self.min_samples}",
                 *(f"{k:<5}{'#' * int(20 * v):<20} {int(100 * v):3d}%" for k, v in cov.items()),
                 f"next: {HINTS[weakest][1]}"]
        cv2.rectangle(img, (0, 0), (330, 14 + 22 * len(lines)), (0, 0, 0), -1)
        color = {"CAPTURED": (0, 255, 0), "NO BOARD": (0, 0, 255)}.get(
            status, (0, 255, 0) if status.startswith("DONE")
            else (0, 0, 255) if status.startswith("REJECTED") else (0, 220, 255))
        for i, text in enumerate(lines):
            cv2.putText(img, text, (8, 24 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        color if i == 0 else (255, 255, 255), 1, cv2.LINE_AA)
        return img

    def _calibrate(self):
        self.done = True
        w, h = self.size
        samples = list(self.samples)
        # Don't solve tangential distortion (p1 p2) or k3: webcam lenses have almost none, but if left free they shift the image center
        # (cx) to compensate, giving wrong values that "look like a good fit" — the first run on 15 Oct gave fx 647 cx 373, 12.5% off from depth
        flags = cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3

        def run(subset):
            return cv2.calibrateCamera([self.objp] * len(subset), [s[0] for s in subset], (w, h),
                                       None, None, flags=flags)

        self.get_logger().info(f"Solving from {len(samples)} images ...")
        try:  # save the images used, so they can be rechecked later without holding the board again
            np.savez(SAMPLES_FILE, size=np.array([w, h]), objp=self.objp,
                     corners=np.array([s[0] for s in samples]),
                     depths=np.array([s[2] if s[2] is not None else np.full(len(self.objp), np.nan) for s in samples]))
        except OSError as e:
            self.get_logger().warning(f"Could not save {SAMPLES_FILE}: {e}")
        rms, K, D, rvecs, tvecs = run(samples)
        # drop images with unusually large error (e.g. when the board bent) and solve once more
        errs = [cv2.norm(s[0], cv2.projectPoints(self.objp, r, t, K, D)[0], cv2.NORM_L2) / np.sqrt(len(s[0]))
                for s, r, t in zip(samples, rvecs, tvecs)]
        keep = [s for s, e in zip(samples, errs) if e <= max(3 * np.median(errs), 0.3)]
        if len(keep) < len(samples) and len(keep) >= 10:
            self.get_logger().info(f"Dropped {len(samples) - len(keep)} outlier images, solving again")
            samples = keep
            rms, K, D, rvecs, tvecs = run(samples)

        self.rms = rms
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        d = D.ravel()[:5]
        quality = "very good" if rms < 0.3 else "good" if rms < 0.6 else "fair" if rms < 1.0 else "poor — redo it"
        self.get_logger().info(
            f"Result: rms {rms:.3f} px ({quality}) · fx {fx:.1f} fy {fy:.1f} cx {cx:.1f} cy {cy:.1f} · "
            f"dist {np.round(d, 4).tolist()} · fx differs from the generic value by {100 * (fx / DEFAULT_FX - 1):+.1f}%")

        # Check against reality: board distance from the new lens values (square size known) vs. the depth sensor reading
        # wrong lens values -> distance off in proportion to fx — low rms alone proves nothing (first run had good rms but fx 13% off)
        # Look at the "slope" across several distances, not the plain ratio: the depth zero point is not at the color lens center (Astra Pro
        # offset ~3 cm), so the ratio shows ~5% error even when fx is right (checked with check_depth_scale 15 Oct)
        pairs = []  # (depth, distance from lens values) median per image, at the same corners
        for s, r, t in zip(samples, rvecs, tvecs):
            if s[2] is not None:
                z_lens = (self.objp @ cv2.Rodrigues(r)[0].T + t.reshape(1, 3))[:, 2]
                ok = ~np.isnan(s[2])
                pairs.append((float(np.median(s[2][ok])), float(np.median(z_lens[ok]))))
        odd = abs(fx / fy - 1) > 0.03 or abs(cx / w - 0.5) > 0.1 or abs(cy / h - 0.5) > 0.1
        zd, zl = np.array(pairs).T if pairs else (np.zeros(0), np.zeros(0))
        if len(pairs) >= 8 and np.ptp(zd) >= 0.2:
            slope, offset = np.polyfit(zd, zl, 1)
            fit = np.abs(zl - (slope * zd + offset)) <= max(3 * np.median(np.abs(zl - (slope * zd + offset))), 0.005)
            slope, offset = np.polyfit(zd[fit], zl[fit], 1)  # drop images where depth misread, then refit
            diff = 100 * (slope - 1)
            self.get_logger().info(
                f"Depth check ({fit.sum()} images, {zd.min():.2f}-{zd.max():.2f} m): scale differs from depth by {diff:+.1f}% "
                f"· color lens distance exceeds depth by {100 * (offset + (slope - 1) * zd.mean()):+.1f} cm (zero point offset)")
            bad = abs(diff) > 4.0
            note = f"rms {rms:.3f} px · scale differs from depth by {diff:+.1f}% ({fit.sum()} images {zd.min():.2f}-{zd.max():.2f} m)"
        elif pairs:
            # distance range too narrow to separate scale from offset — use the ratio (can overstate by ~5% due to the offset)
            diff = 100 * (float(np.median(zl / zd)) - 1)
            self.get_logger().warning(
                f"Distance range too narrow ({zd.min():.2f}-{zd.max():.2f} m) to check scale — using the ratio instead: {diff:+.1f}% "
                "· next time hold it both near ~0.5 m and far ~1.1 m")
            bad = abs(diff) > 8.0
            note = f"rms {rms:.3f} px · distance differs from depth by {diff:+.1f}% ({len(pairs)} images, narrow range)"
        else:
            self.get_logger().warning("No depth data to check against (depth_registration off?) — skipping the check")
            bad = odd
            note = f"rms {rms:.3f} px · not checked against depth"
        if bad:
            self._write_yaml(w, h, K, d, self.out + ".rejected", note)
            self.get_logger().error(
                f"Result NOT used — values don't match reality (kept for review in {self.out}.rejected) · redo: hold the board "
                "over all 9 areas of the image (especially the corners), near/far, and tilted in several directions")
            self.rms = float("nan")
            return
        if odd:
            self.get_logger().warning("fx/fy or the image center is slightly unusual, but distance matches depth, so it is still usable")
        self._write_yaml(w, h, K, d, self.out, note)
        self.get_logger().info(
            f"Saved: {self.out} · to use it: colcon build --symlink-install --packages-select "
            "humanoi_description, then restart the camera (camera.launch.py loads this file itself) · press Ctrl+C to exit")

    def _write_yaml(self, w, h, K, d, path, note):
        def row(vals):
            return "[" + ", ".join(f"{v:.6f}" for v in vals) + "]"
        P = [K[0, 0], 0.0, K[0, 2], 0.0, 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 0.0, 1.0, 0.0]
        text = (
            f"# Astra Pro color camera lens values — made by humanoi_vision calibrate_color "
            f"{time.strftime('%Y-%m-%d %H:%M %Z')} from {len(self.samples)} images\n"
            f"# {note}\n"
            f"image_width: {w}\nimage_height: {h}\ncamera_name: rgb_camera\n"
            f"camera_matrix:\n  rows: 3\n  cols: 3\n  data: {row(K.ravel())}\n"
            f"distortion_model: plumb_bob\n"
            f"distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: {row(d)}\n"
            f"rectification_matrix:\n  rows: 3\n  cols: 3\n  data: {row(np.eye(3).ravel())}\n"
            f"projection_matrix:\n  rows: 3\n  cols: 4\n  data: {row(P)}\n")
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)

    def stop(self):
        self._running = False
        self._new.set()
        self._worker.join(timeout=5.0)


def main():
    rclpy.init()
    node = CalibrateColor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
