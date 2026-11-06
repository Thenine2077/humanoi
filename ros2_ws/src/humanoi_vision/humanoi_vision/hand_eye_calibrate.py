#!/usr/bin/env python3
"""hand-eye calibration: find where the Astra Pro camera (fixed on a pole) is relative to the arm base (eye-to-hand)

  bash ~/Humanoi/scripts/hand_eye_calibrate.sh     # on the Pi outside the container — start arm start + arm moveit first

Stick an ArUco marker (4x4_50 id 0, 40 mm, with a white border) on the gripper, then move the arm to ~15 poses across the workspace with MoveIt
Hold each pose ~2 s; the program captures by itself when: arm still + marker visible + pose different enough
Each pose gives a pair (marker in the camera frame, link_6 pose in the arm base frame from TF)
Marker position (measure): "pnp" (default) = from the marker size in the image, works at any distance — the left arm reaches only ~52 cm from the camera
which is closer than the depth minimum range (~55-60 cm) · "depth" = ray through the marker center hits the depth plane (like yolo_node)
-> solves the camera position/angle plus the marker position on the hand (no need to know where it was stuck) -> writes a yaml that yolo.launch.py
publishes as the TF base_link -> camera_link, so /yolo/detections_3d can be converted to arm positions
The result is valid as long as the camera and arm base don't move relative to each other — if the camera gets bumped, redo it
"""
import collections
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import Buffer, TransformException, TransformListener

from humanoi_vision import hand_eye

MIN_ANGLE_DEG = 30.0   # wrist must rotate at least this much between poses, or the marker position on the hand can't be solved
MAX_RMS_MM = 10.0      # mean error above this = result not used


def tf_to_mat(tf):
    q, p = tf.transform.rotation, tf.transform.translation
    return hand_eye.quat_to_mat(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])


def fit_plane(X, tol=0.004, iters=80, rng=np.random.default_rng(0)):
    """Outlier-robust plane from 3D points -> (n, d) with n·X = d, or None"""
    best = None
    for _ in range(iters):
        a, b, c = X[rng.choice(len(X), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((X - a) @ n) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < max(30, 0.5 * len(X)):
        return None
    c = X[best].mean(0)
    n = np.linalg.svd(X[best] - c)[2][2]
    return n, float(n @ c)


class HandEyeCalibrate(Node):
    def __init__(self):
        super().__init__("hand_eye_calibrate")
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("base_frame", "left_base_link")  # left arm base in the ar_dual two-arm model (old single arm = base_link)
        self.declare_parameter("tool_frame", "left_link_6")     # last arm joint; the marker is on the hand attached to it
        self.declare_parameter("mount_frame", "camera_link")    # root of the camera driver's TF -> attached to the arm base
        self.declare_parameter("marker_id", 0)                  # -1 = any id
        self.declare_parameter("marker_size", 0.040)            # meters, side of the black square
        self.declare_parameter("depth_offset", 0.03)            # must equal yolo_node's (see yolo.launch.py)
        self.declare_parameter("measure", "pnp")                # pnp | depth (see file header)
        self.declare_parameter("samples", 15)
        self.declare_parameter("out", "/humanoi_ws/src/humanoi_description/config/camera_to_left_arm.yaml")
        self.declare_parameter("show", False)
        self.declare_parameter("rate", 5.0)                     # images processed per second (camera sends 30)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        self.rate = float(p("rate"))
        self.base, self.tool, self.mount = str(p("base_frame")), str(p("tool_frame")), str(p("mount_frame"))
        self.marker_id, self.size = int(p("marker_id")), float(p("marker_size"))
        self.depth_offset, self.target = float(p("depth_offset")), int(p("samples"))
        self.out, self.show = str(p("out")), bool(p("show"))
        self.mode = str(p("measure"))
        if self.mode not in ("pnp", "depth"):
            raise ValueError(f"measure must be pnp or depth (got {self.mode})")

        if hasattr(cv2.aruco, "ArucoDetector"):  # OpenCV >= 4.7
            self._detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
            self._detect = lambda g: self._detector.detectMarkers(g)
        else:                                    # OpenCV 4.6 in the container
            dic = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            prm = cv2.aruco.DetectorParameters_create()
            prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self._detect = lambda g: cv2.aruco.detectMarkers(g, dic, parameters=prm)
        s = self.size / 2  # corner order required by SOLVEPNP_IPPE_SQUARE (same as ArUco corner order)
        self._objp = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._lock = threading.Lock()
        self._color = self._depth = None
        self._K = self._D = None
        self._joints = collections.deque(maxlen=400)   # (time, joint names, angles)
        self._new = threading.Event()
        self._running = True
        self.samples = []      # dict: p (marker in camera frame), R t (link_6 in base frame), joints, pnp
        self.result = None     # on-screen text after solving
        self.create_subscription(Image, str(p("image_topic")), self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, str(p("depth_topic")), self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, str(p("camera_info_topic")), self._on_info, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 50)
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()
        self.get_logger().info(
            f"Stick ArUco marker id {self.marker_id} ({self.size * 1000:.0f} mm) on the hand, then move the arm to {self.target} poses "
            f"across the workspace (rotate the wrist to several angles), hold each pose ~2 s · marker measured by {self.mode}"
            + (" (marker must be 0.6-1.0 m from the camera)" if self.mode == "depth" else ""))

    # ---------- inputs ----------
    def _on_color(self, msg):
        with self._lock:
            self._color = msg
        self._new.set()

    def _on_depth(self, msg):
        with self._lock:
            self._depth = msg

    def _on_info(self, msg):
        self._K = np.array(msg.k, np.float64).reshape(3, 3)
        self._D = np.array(msg.d, np.float64)

    def _on_joints(self, msg):
        with self._lock:
            self._joints.append((time.monotonic(), list(msg.name), np.array(msg.position, float)))

    def arm_still(self, window=1.0, tol=0.002):
        """Arm has been still for at least window s (every joint moved less than tol rad) -> (joint names, angles) or None"""
        with self._lock:
            js = list(self._joints)
        now = time.monotonic()
        recent = [j for j in js if now - j[0] <= window]
        if not recent or now - js[-1][0] > 0.5 or js[0][0] > now - window or len(recent) < 3:
            return None
        pos = np.array([j[2] for j in recent if len(j[2]) == len(recent[-1][2])])
        if np.ptp(pos, axis=0).max() > tol:
            return None
        return recent[-1][1], recent[-1][2]

    # ---------- marker measurement ----------
    def measure(self, corners, color_msg, depth_msg):
        """Marker in the camera frame: ray through the marker center hits the plane depth measures on the marker sheet (depth can't see the black part)
        -> (p_depth or None, p_pnp, reason text if it can't be measured)"""
        c = corners.reshape(4, 2).astype(np.float64)
        # marker center = diagonal intersection (more correct than the corner mean when the marker is tilted)
        d1, d2 = c[2] - c[0], c[3] - c[1]
        s = np.linalg.solve(np.column_stack([d1, -d2]), c[1] - c[0])[0]
        center = c[0] + s * d1
        _, rvec, tvec = cv2.solvePnP(self._objp, c.astype(np.float32), self._K, self._D,
                                     flags=cv2.SOLVEPNP_IPPE_SQUARE)
        p_pnp = tvec.ravel()
        if (depth_msg is None or depth_msg.header.frame_id != color_msg.header.frame_id
                or (depth_msg.width, depth_msg.height) != (color_msg.width, color_msg.height)):
            return None, p_pnp, "depth not registered"
        depth = np.frombuffer(depth_msg.data, np.uint16).reshape(depth_msg.height, depth_msg.step // 2)
        mask = np.zeros(depth.shape, np.uint8)  # marker + white border around it (scaled 1.1x from the center, so it stays on the marker sheet)
        cv2.fillConvexPoly(mask, np.round(center + 1.1 * (c - center)).astype(np.int32), 1)
        vs, us = np.nonzero((mask > 0) & (depth[:, :depth_msg.width] > 0))
        if len(us) < 40:
            return None, p_pnp, "no depth (too close < 0.6 m?)"
        xy = cv2.undistortPoints(np.column_stack([us, vs]).astype(np.float64).reshape(-1, 1, 2),
                                 self._K, self._D).reshape(-1, 2)
        z = depth[vs, us] / 1000.0 + self.depth_offset
        plane = fit_plane(np.column_stack([xy * z[:, None], z]))
        if plane is None:
            return None, p_pnp, "depth not flat"
        n, dist = plane
        ray = np.append(cv2.undistortPoints(center.reshape(1, 1, 2), self._K, self._D).ravel(), 1.0)
        return ray * (dist / (n @ ray)), p_pnp, ""

    def _is_new_pose(self, R, t):
        for s in self.samples:
            ang = np.degrees(np.arccos(np.clip((np.trace(s["R"].T @ R) - 1) / 2, -1, 1)))
            if np.linalg.norm(s["t"] - t) < 0.03 and ang < 15:
                return False
        return True

    # ---------- main loop ----------
    def _loop(self):
        prev = None
        last_status, last_log = None, 0.0
        period, last_proc = 1.0 / max(0.5, self.rate), 0.0
        while self._running:
            if not self._new.wait(timeout=1.0):
                continue
            # not every frame (camera is 30 fps) — the arm must be still anyway, so only rate times/s, far less CPU
            time.sleep(max(0.0, period - (time.monotonic() - last_proc)))
            last_proc = time.monotonic()
            with self._lock:
                msg, depth_msg = self._color, self._depth
                self._new.clear()
            if msg is None or self._K is None:
                continue
            img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            img = img.reshape(msg.height, msg.width, 3)
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else img.copy()
            corners, ids, _ = self._detect(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
            found = None
            if ids is not None:
                for cr, i in zip(corners, ids.ravel()):
                    if self.marker_id < 0 or i == self.marker_id:
                        found = cr
            status, color, info = "NO MARKER", (0, 0, 255), ""
            if self.result is not None:
                status, color = self.result
            elif found is not None:
                cv2.polylines(bgr, [np.round(found).astype(np.int32)], True, (0, 255, 0), 2)
                p_depth, p_pnp, why = self.measure(found, msg, depth_msg)
                p = p_pnp if self.mode == "pnp" else p_depth
                info = f"dist {np.linalg.norm(p_pnp):.2f} m"
                moving = prev is None or np.abs(found - prev).mean() > 0.5
                still = self.arm_still()
                if p is None:
                    status = why.upper()
                elif still is None or moving:
                    status, color = "ARM MOVING - hold still", (0, 200, 255)
                else:
                    try:
                        R, t = tf_to_mat(self.tf_buffer.lookup_transform(self.base, self.tool, Time()))
                    except TransformException as e:
                        status = "NO ARM TF (arm start?)"
                        self.get_logger().warning(f"No TF {self.base} -> {self.tool}: {e}",
                                                  throttle_duration_sec=5.0)
                    else:
                        if not self._is_new_pose(R, t):
                            status, color = "SAME POSE - move the arm", (0, 200, 255)
                        else:
                            self.samples.append({"p": p, "p_pnp": p_pnp, "p_depth": p_depth, "R": R, "t": t,
                                                 "names": still[0], "joints": still[1]})
                            status, color = "CAPTURED", (0, 255, 0)
                            cmp = ("no depth (too close)" if p_depth is None else
                                   f"depth differs from PnP by {1000 * np.linalg.norm(p_depth - p_pnp):.0f} mm")
                            self.get_logger().info(
                                f"Captured pose {len(self.samples)}/{self.target}: marker {np.linalg.norm(p):.3f} m away "
                                f"({cmp}) · link_6 ({t[0]:+.3f}, {t[1]:+.3f}, {t[2]:+.3f}) m")
                            if len(self.samples) >= self.target:
                                self._calibrate()
                prev = found
            else:
                prev = None
            # also print the status in the terminal when it changes (at most every 2 s) — visible even without a window
            if status != last_status and time.monotonic() - last_log > 2.0 and status != "CAPTURED":
                self.get_logger().info(f"Status: {status} {info}")
                last_status, last_log = status, time.monotonic()
            if self.show:
                self._draw(bgr, status, color, info)
        if self.show:
            cv2.destroyAllWindows()

    def _draw(self, bgr, status, color, info):
        lines = [f"{status}   {len(self.samples)}/{self.target}  {info}"]
        if self.samples and self.result is None:
            sp, ang = hand_eye.spread([s["R"] for s in self.samples], [s["t"] for s in self.samples])
            lines.append(f"spread {100 * sp:.0f} cm (want >15)  wrist {ang:.0f} deg (want >{MIN_ANGLE_DEG:.0f})")
        w = max(cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)[0][0] for t in lines) + 12
        cv2.rectangle(bgr, (0, 0), (w, 24 * len(lines) + 8), (0, 0, 0), -1)
        for i, t in enumerate(lines):
            cv2.putText(bgr, t, (6, 22 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        color if i == 0 else (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow("Hand-eye calibration (Ctrl+C in terminal to quit)", bgr)  # actual size (scaling up costs CPU)
        cv2.waitKey(1)

    # ---------- solve + save ----------
    def _calibrate(self):
        P = np.array([s["p"] for s in self.samples])
        Rs = np.array([s["R"] for s in self.samples])
        ts = np.array([s["t"] for s in self.samples])
        R, t, m, res = hand_eye.solve(P, Rs, ts)
        keep = res <= max(3 * np.median(res), 0.01)   # drop outlier poses (e.g. depth misread) and solve again
        if not keep.all() and keep.sum() >= 8:
            self.get_logger().info(f"Dropped {int((~keep).sum())} outlier poses, solving again")
            R, t, m, res = hand_eye.solve(P[keep], Rs[keep], ts[keep])
            self.samples = [s for s, k in zip(self.samples, keep) if k]
        rms = 1000 * float(np.sqrt(np.mean(res ** 2)))
        sp, ang = hand_eye.spread(Rs, ts)
        diffs = [np.linalg.norm(s["p_depth"] - s["p_pnp"]) for s in self.samples if s["p_depth"] is not None]
        pnp_mm = 1000 * float(np.median(diffs)) if diffs else float("nan")
        self.get_logger().info(
            f"Result: mean error {rms:.1f} mm (max {1000 * res.max():.1f}) from {len(self.samples)} poses · "
            f"marker {100 * np.linalg.norm(m):.1f} cm from link_6 · pose spread {100 * sp:.0f} cm, wrist rotation {ang:.0f}° · "
            f"depth vs PnP median difference {pnp_mm:.0f} mm ({len(diffs)} poses with depth)")
        try:  # the camera driver publishes camera_link -> camera_color_optical_frame itself -> find the camera_link pose in the arm base
            R_lo, t_lo = tf_to_mat(self.tf_buffer.lookup_transform(self.mount, self._optical_frame(), Time()))
        except TransformException as e:
            self.get_logger().error(f"No TF {self.mount} -> optical frame ({e}) — can't save")
            self.result = ("NO CAMERA TF - see terminal", (0, 0, 255))
            return
        R_bl = R @ R_lo.T
        t_bl = t - R_bl @ t_lo
        bad = []
        if rms > MAX_RMS_MM:
            bad.append(f"mean error {rms:.1f} mm over {MAX_RMS_MM:.0f}")
        if ang < MIN_ANGLE_DEG:
            bad.append(f"wrist rotation varies only {ang:.0f}° (needs > {MIN_ANGLE_DEG:.0f}°)")
        if np.linalg.norm(m) > 0.3:
            bad.append(f"marker is {100 * np.linalg.norm(m):.0f} cm from link_6 — abnormal")
        path = self.out + (".rejected" if bad else "")
        self._write_yaml(path, R_bl, t_bl, m, rms)
        # raw data for later analysis (so a failed result can be diagnosed, not guessed) + the worst poses
        np.savez(path + ".samples.npz", P=np.array([s["p"] for s in self.samples]),
                 Rs=np.array([s["R"] for s in self.samples]), ts=np.array([s["t"] for s in self.samples]),
                 joints=np.array([s["joints"] for s in self.samples]), names=np.array(self.samples[0]["names"]),
                 res=res, size=self.size)
        worst = np.argsort(res)[::-1][:5]
        self.get_logger().info("Worst poses: " + ", ".join(f"#{i + 1} {1000 * res[i]:.0f} mm" for i in worst)
                               + f" · raw data {path}.samples.npz")
        if bad:
            self.get_logger().error(f"Result NOT used ({' · '.join(bad)}) — kept for review in {path} · redo: spread the poses "
                                    "left/right/near/far/high/low, and rotate the wrist to several angles")
            self.result = ("REJECTED - see terminal", (0, 0, 255))
        else:
            self.get_logger().info(f"Saved: {path} · to use it: colcon build --symlink-install --packages-select "
                                   "humanoi_description, then restart yolo.launch.py · press Ctrl+C to exit")
            self.result = (f"DONE rms {rms:.1f} mm - Ctrl+C", (0, 255, 0))

    def _optical_frame(self):
        with self._lock:
            return self._color.header.frame_id

    def _write_yaml(self, path, R, t, m, rms):
        q = hand_eye.mat_to_quat(R)
        names = self.samples[0]["names"]
        poses = "\n".join("  - [" + ", ".join(f"{v:.5f}" for v in s["joints"]) + "]" for s in self.samples)
        text = (
            f"# Astra Pro camera position relative to the left arm base — humanoi_vision hand_eye_calibrate "
            f"{time.strftime('%Y-%m-%d %H:%M %Z')} from {len(self.samples)} poses\n"
            f"# mean error {rms:.1f} mm · ArUco marker {self.size * 1000:.0f} mm · marker measured by {self.mode}"
            f" · depth_offset {self.depth_offset:.3f} m\n"
            f"# yolo.launch.py publishes this as the TF {self.base} -> {self.mount} (the camera driver continues from {self.mount} itself)\n"
            f"parent_frame: {self.base}\nchild_frame: {self.mount}\n"
            f"x: {t[0]:.5f}\ny: {t[1]:.5f}\nz: {t[2]:.5f}\n"
            f"qx: {q[0]:.6f}\nqy: {q[1]:.6f}\nqz: {q[2]:.6f}\nqw: {q[3]:.6f}\n"
            f"rms_mm: {rms:.2f}\n"
            f"marker_in_{self.tool}: [{m[0]:.4f}, {m[1]:.4f}, {m[2]:.4f}]\n"
            f"# poses used (joint angles rad) — so the arm can replay them itself when recalibrating\n"
            f"joint_names: [{', '.join(names)}]\nposes:\n{poses}\n")
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)

    def stop(self):
        self._running = False
        self._new.set()
        try:
            self._worker.join(timeout=5.0)
        except KeyboardInterrupt:  # second Ctrl+C while shutting down — no need to show a traceback
            pass


def main():
    rclpy.init()
    node = HandEyeCalibrate()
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
