#!/usr/bin/env python3
"""YOLO on the Hailo-10H card: detects objects in the Astra Pro colour image + finds their 3D position from depth (runs in the container)

  # the inference server on the Hailo card starts on boot (systemd: scripts/hailo-yolo-server.service) — in the container
  # just run the camera + this node + Foxglove
  ros2 launch humanoi_vision yolo.launch.py
  ros2 launch humanoi_vision yolo.launch.py classes:=bottle,cup     # only some classes

In:   /camera/color/image_raw    (sensor_msgs/Image rgb8 from the astra_camera driver)
      /camera/depth/image_raw    (16UC1 in mm — depth_registration must be on so it matches the colour image pixel for pixel)
      /camera/color/camera_info  (colour camera lens values fx fy cx cy)
Out:  /yolo/detections           (vision_msgs/Detection2DArray) boxes in camera image pixels + class name + confidence
      /yolo/detections_3d        (vision_msgs/Detection3DArray) object centre in metres, in camera_color_optical_frame
      /yolo/markers              (visualization_msgs/MarkerArray) ball + name, for the Foxglove 3D panel
      /yolo/image/compressed     (sensor_msgs/CompressedImage JPEG) image with boxes + distance drawn, for Foxglove

3D positions are in the camera (optical) frame: X = right, Y = down, Z = out of the lens — independent of how the robot is mounted
To command an arm, transform with TF (camera_color_optical_frame -> the arm's base_link), which comes from calibrating
the camera to the arm later. The point is "the object surface the camera sees", not the object's centre

Objects closer than the depth minimum range (~55-60 cm = the arm's reach) can't be measured by depth -> use the table
surface instead (table_mode=auto): find the table surface from the farther depth, then compute the position of objects
standing on the table from the YOLO box (see table.py)
Points found this way are "the object's centre at half height" and are tagged [table] in the on-screen list

The Hailo card works with the HailoRT installed on Raspberry Pi OS — the (Ubuntu) container can't use it directly, so this
node sends images to scripts/hailo_yolo_server.py over TCP 127.0.0.1:5555 (the container uses host networking); see that
file for the protocol

Always takes "the latest image"; images arriving during inference are dropped, so the published boxes don't lag behind
reality even when inference can't keep up with 30 fps
"""
import json
import socket
import threading
import time
import traceback
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import ColorRGBA
from vision_msgs.msg import (Detection2D, Detection2DArray, Detection3D, Detection3DArray,
                             ObjectHypothesisWithPose)
from visualization_msgs.msg import Marker, MarkerArray

from humanoi_vision import table
from humanoi_vision.coco import COCO_CLASSES


@dataclass
class Det:
    name: str
    score: float
    box: Tuple[float, float, float, float]          # (x1, y1, x2, y2) pixels in the colour image
    xyz: Optional[Tuple[float, float, float]] = None  # metres, camera frame — None = distance not measured
    source: str = ""                                  # "depth" = surface the camera sees, "table" = centre from the table surface
    size: Optional[Tuple[float, float]] = None        # (width, height) metres — table mode only


def to_rgb(msg):
    """sensor_msgs/Image -> numpy RGB (no cv_bridge — converting here is shorter)"""
    if msg.encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"Unsupported encoding {msg.encoding} (only rgb8 / bgr8)")
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB) if msg.encoding == "bgr8" else img


def to_depth_mm(msg):
    """sensor_msgs/Image 16UC1 -> numpy uint16 in mm (0 = not measured)"""
    if msg.encoding not in ("16UC1", "mono16"):
        raise ValueError(f"depth encoding {msg.encoding} not supported (only 16UC1 in mm)")
    rows = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)
    return rows[:, :msg.width]


def depth_in_box(depth, box, core=0.4):
    """Distance (mm) of the object in the box = median of the valid pixels in the box core — None if not measurable

    Uses only the central 40%: box edges often catch the farther background/table, and the median tolerates depth dropouts
    """
    x1, y1, x2, y2 = box
    mx, my = (x2 - x1) * (1 - core) / 2, (y2 - y1) * (1 - core) / 2
    patch = depth[int(y1 + my):int(np.ceil(y2 - my)), int(x1 + mx):int(np.ceil(x2 - mx))]
    valid = patch[patch > 0]
    return float(np.median(valid)) if valid.size >= 10 else None


class Letterbox:
    """Scale the image to fit the model input keeping the aspect ratio, pad with grey (as YOLO was trained) + map coordinates back"""

    def __init__(self, src_w, src_h, dst_w, dst_h):
        self.scale = min(dst_w / src_w, dst_h / src_h)
        self.new_w, self.new_h = round(src_w * self.scale), round(src_h * self.scale)
        self.pad_x, self.pad_y = (dst_w - self.new_w) // 2, (dst_h - self.new_h) // 2
        self.dst_w, self.dst_h = dst_w, dst_h
        self.src_w, self.src_h = src_w, src_h
        self.canvas = np.full((dst_h, dst_w, 3), 114, np.uint8)

    def apply(self, img):
        if (self.new_w, self.new_h) == (img.shape[1], img.shape[0]):
            resized = img
        else:
            resized = cv2.resize(img, (self.new_w, self.new_h), interpolation=cv2.INTER_LINEAR)
        self.canvas[self.pad_y:self.pad_y + self.new_h, self.pad_x:self.pad_x + self.new_w] = resized
        return self.canvas

    def to_pixels(self, ymin, xmin, ymax, xmax):
        """0-1 coordinates on the model image -> (x1, y1, x2, y2) pixels on the camera image"""
        x1 = (xmin * self.dst_w - self.pad_x) / self.scale
        x2 = (xmax * self.dst_w - self.pad_x) / self.scale
        y1 = (ymin * self.dst_h - self.pad_y) / self.scale
        y2 = (ymax * self.dst_h - self.pad_y) / self.scale
        return (min(max(x1, 0.0), self.src_w), min(max(y1, 0.0), self.src_h),
                min(max(x2, 0.0), self.src_w), min(max(y2, 0.0), self.src_h))


class HailoClient:
    """Connects to scripts/hailo_yolo_server.py — sends letterboxed images, gets a list of boxes back"""

    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port), timeout=5.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.reader = self.sock.makefile("rb")
        # the server opens the card + loads the model before replying (a few seconds) — wait longer than a normal cycle
        self.sock.settimeout(20.0)
        line = self.reader.readline()
        self.sock.settimeout(5.0)
        if not line:
            self.close()
            raise ConnectionError("server closed the connection before replying")
        hello = json.loads(line)
        if "error" in hello:  # e.g. another Hailo program holds the card
            self.close()
            raise ConnectionError(hello["error"])
        self.h, self.w, _ = hello["input"]
        self.n_classes = hello["classes"]
        self.hef = hello["hef"]

    def infer(self, rgb):
        self.sock.sendall(memoryview(np.ascontiguousarray(rgb)).cast("B"))
        line = self.reader.readline()
        if not line:
            raise ConnectionError("hailo_yolo_server closed the connection")
        return json.loads(line)

    def close(self):
        try:
            self.reader.close()
            self.sock.close()
        except OSError:
            pass


class YoloNode(Node):
    def __init__(self):
        super().__init__("yolo_node")
        self.declare_parameter("server_host", "127.0.0.1")
        self.declare_parameter("server_port", 5555)
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("conf", 0.4)
        # comma-separated, e.g. "bottle,cup" — empty = all classes
        self.declare_parameter("classes", "")
        self.declare_parameter("jpeg_quality", 80)
        # true = open an image window + detection list on the Pi screen (needs DISPLAY + XAUTHORITY — use scripts/yolo_view.sh)
        self.declare_parameter("show", False)
        # metres added to the depth distance: the Astra Pro reads a constant ~3 cm short of the distance from the colour lens centre
        # (measured 15 Oct: checkerboard PnP vs depth differ by 3.1-4.2 cm; tape measure to a bottle at 3 spots agrees within 1 cm with +3.2 cm)
        self.declare_parameter("depth_offset", 0.0)
        # objects depth can't measure (too close) are computed from the table surface: auto = only when depth fails,
        # always = every object (to compare with depth), off = not used · table surface re-found every table_update s
        # (the robot may move to another table)
        self.declare_parameter("table_mode", "auto")
        self.declare_parameter("table_update", 2.0)

        self.host = str(self._param("server_host"))
        self.port = int(self._param("server_port"))
        self.conf = float(self._param("conf"))
        self.jpeg_quality = int(self._param("jpeg_quality"))
        self.show = bool(self._param("show"))
        self.depth_offset = float(self._param("depth_offset"))
        self.table_mode = str(self._param("table_mode"))
        if self.table_mode not in ("auto", "always", "off"):
            raise ValueError(f"table_mode must be auto / always / off (got {self.table_mode})")
        self.table_update = float(self._param("table_update"))
        self._table = None       # (n, d, fraction) table surface in the camera frame: n·X = d
        self._table_t = 0.0
        self._grid = None        # (u, v, rays) of the pixels sampled to find the table — computed once per image size
        self.class_ids = self._class_ids(str(self._param("classes")))
        image_topic = str(self._param("image_topic"))

        self.det_pub = self.create_publisher(Detection2DArray, "/yolo/detections", 10)
        self.det3d_pub = self.create_publisher(Detection3DArray, "/yolo/detections_3d", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/yolo/markers", 2)
        self.img_pub = self.create_publisher(CompressedImage, "/yolo/image/compressed", 2)

        self._lock = threading.Lock()
        self._latest = None
        self._depth = None       # latest depth image (sensor_msgs/Image)
        self._K = None           # (fx, fy, cx, cy) from camera_info
        self._Kmat = None        # 3x3 matrix + lens distortion (None = none), to undistort before computing X/Y
        self._D = None
        self._warned = set()     # warn about the same thing only once
        self._new = threading.Event()
        self._running = True
        self.create_subscription(Image, image_topic, self._on_image, qos_profile_sensor_data)
        self.create_subscription(Image, str(self._param("depth_topic")), self._on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, str(self._param("camera_info_topic")), self._on_info, 10)
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()
        self.get_logger().info(
            f"Waiting for images on {image_topic} · Hailo at {self.host}:{self.port} · conf={self.conf} "
            f"depth_offset={100 * self.depth_offset:+.1f} cm "
            f"classes={self._param('classes') or 'all'}")

    def _param(self, name):
        return self.get_parameter(name).value

    def _warn_once(self, key, text):
        if key not in self._warned:
            self._warned.add(key)
            self.get_logger().warning(text)

    def _class_ids(self, classes):
        wanted = [c.strip() for c in classes.split(",") if c.strip()]
        if not wanted:
            return None
        unknown = [c for c in wanted if c not in COCO_CLASSES]
        if unknown:
            raise ValueError(f"Unknown class {unknown} — available: {', '.join(COCO_CLASSES)}")
        return {COCO_CLASSES.index(c) for c in wanted}

    def _on_image(self, msg):
        with self._lock:
            self._latest = msg
        self._new.set()

    def _on_depth(self, msg):
        with self._lock:
            self._depth = msg

    def _on_info(self, msg):
        fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if not all(np.isfinite([fx, fy, cx, cy])) or fx <= 0 or fy <= 0:
            self._warn_once("bad_info", f"camera_info unusable (fx={fx}) — no 3D positions yet")
            return
        dist = np.array(msg.d, np.float64)
        if self._K is None:
            self.get_logger().info(
                f"Colour camera lens fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f} "
                f"distortion={'yes' if dist.size and np.any(dist) else 'no'}"
                + (" (driver default — not calibrated yet)" if abs(fx - 570.3422) < 0.01 else ""))
        self._K = (fx, fy, cx, cy)
        self._Kmat = np.array(msg.k, np.float64).reshape(3, 3)
        self._D = dist if dist.size and np.any(dist) else None

    def _connect(self):
        """Connect to the server until it works (or the node is shut down) — warn when the reason changes, not on every retry

        The retry interval grows 2 -> 10 s, so a Hailo program holding the card for a long time isn't pestered too often
        """
        last_reason, delay = None, 2.0
        while self._running:
            try:
                client = HailoClient(self.host, self.port)
                self.get_logger().info(f"Connected to Hailo: {client.hef} (input {client.w}x{client.h})")
                return client
            except (OSError, ValueError) as e:
                if str(e) != last_reason:
                    self.get_logger().warning(
                        f"Can't use Hailo: {e} — check on the Pi (outside the container): systemctl status hailo-yolo-server "
                        "· will keep retrying")
                    last_reason = str(e)
                time.sleep(delay)
                delay = min(delay * 2, 10.0)
        return None

    def _loop(self):
        client, box = None, None
        n, hailo_ms, t0 = 0, 0.0, time.monotonic()
        fps, t_prev = 0.0, time.monotonic()
        while self._running:
            if client is None:
                client = self._connect()
                box = None
                if client is None:
                    break
            if not self._new.wait(timeout=1.0):
                continue
            with self._lock:
                msg, self._latest = self._latest, None
                depth_msg = self._depth
                self._new.clear()
            if msg is None:
                continue
            try:
                rgb = to_rgb(msg)
            except ValueError as e:
                self.get_logger().error(str(e), throttle_duration_sec=5.0)
                continue
            if box is None or (box.src_w, box.src_h) != (rgb.shape[1], rgb.shape[0]):
                box = Letterbox(rgb.shape[1], rgb.shape[0], client.w, client.h)

            try:
                reply = client.infer(box.apply(rgb))
            except (OSError, ConnectionError, ValueError) as e:
                self.get_logger().warning(f"Hailo disconnected ({e}) — reconnecting")
                client.close()
                client = None
                continue

            try:
                dets = self._detections(reply["dets"], box)
                self._add_3d(dets, msg, depth_msg)
            except Exception as e:  # one bad frame must not kill this thread (19 Nov: the loop died, node stayed up publishing nothing)
                self.get_logger().error(f"frame skipped — {type(e).__name__}: {e}\n{traceback.format_exc()}",
                                        throttle_duration_sec=5.0)
                continue
            now = time.monotonic()
            fps, t_prev = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3), now
            hailo_ms += reply["ms"]
            n += 1
            try:
                self.det_pub.publish(self._to_msg(dets, msg.header))
                self.det3d_pub.publish(self._to_msg_3d(dets, msg.header))
                if self.marker_pub.get_subscription_count() > 0:
                    self.marker_pub.publish(self._markers(dets, msg.header))
                publish_img = self.img_pub.get_subscription_count() > 0
                if publish_img or self.show:
                    img = self._draw(rgb, dets, fps)
                    if publish_img:
                        ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                        if ok:
                            self.img_pub.publish(CompressedImage(header=msg.header, format="jpeg", data=jpg.tobytes()))
                    if self.show:  # all window calls stay in this thread (Qt)
                        cv2.imshow("YOLO (Ctrl+C in terminal to quit)", cv2.resize(img, (960, 720)))
                        cv2.waitKey(1)
            except Exception as e:  # Ctrl+C closes the context before stop() is called — publishing in between raises
                if not self._running or not rclpy.ok():
                    break
                self.get_logger().error(f"frame not published — {type(e).__name__}: {e}\n{traceback.format_exc()}",
                                        throttle_duration_sec=5.0)
                continue

            now = time.monotonic()
            if now - t0 >= 5.0:
                found = ", ".join(self._describe(d) for d in dets) or "-"
                self.get_logger().info(
                    f"YOLO {n / (now - t0):.1f} fps (Hailo {hailo_ms / n:.0f} ms/image) found: {found}")
                n, hailo_ms, t0 = 0, 0.0, now
        if client is not None:
            client.close()
        if self.show:
            cv2.destroyAllWindows()

    def _detections(self, raw, box):
        """[[class_id, score, ymin, xmin, ymax, xmax], ...] -> [Det] sorted by confidence, highest first"""
        out = []
        for cls, score, ymin, xmin, ymax, xmax in raw:
            if score < self.conf or (self.class_ids is not None and cls not in self.class_ids):
                continue
            name = COCO_CLASSES[cls] if cls < len(COCO_CLASSES) else f"class_{cls}"
            out.append(Det(name, score, box.to_pixels(ymin, xmin, ymax, xmax)))
        out.sort(key=lambda d: -d.score)
        return out

    def _add_3d(self, dets, color_msg, depth_msg):
        """Fill Det.xyz from the depth registered to the colour image: X = (u-cx)Z/fx, Y = (v-cy)Z/fy, Z = distance"""
        if not dets or self._K is None or depth_msg is None:
            return
        # depth must be in the same frame as the colour image (depth_registration), otherwise YOLO's (u,v) pixel points at the wrong spot
        if (depth_msg.header.frame_id != color_msg.header.frame_id
                or (depth_msg.width, depth_msg.height) != (color_msg.width, color_msg.height)):
            self._warn_once(
                "not_registered",
                f"depth ({depth_msg.header.frame_id} {depth_msg.width}x{depth_msg.height}) doesn't match the colour image "
                f"({color_msg.header.frame_id} {color_msg.width}x{color_msg.height}) — start the camera with "
                "depth_registration:=true (camera.launch.py default) · no 3D positions published for now")
            return
        try:
            depth = to_depth_mm(depth_msg)
        except ValueError as e:
            self._warn_once("depth_encoding", str(e))
            return
        fx, fy, cx, cy = self._K
        if self.table_mode != "off" and time.monotonic() - self._table_t >= self.table_update:
            self._update_table(depth, dets)
        for d in dets:
            mm = depth_in_box(depth, d.box)
            if self._table is not None and (self.table_mode == "always" or (self.table_mode == "auto" and mm is None)):
                res = table.object_on_table(d.box, self._Kmat, self._dist(), self._table,
                                            depth.shape[1], depth.shape[0])
                if res is not None:
                    d.xyz, d.source, d.size = tuple(float(v) for v in res[0]), "table", (res[1], res[2])
                    continue
            if mm is None:
                continue
            d.source = "depth"
            z = mm / 1000.0 + self.depth_offset
            u, v = (d.box[0] + d.box[2]) / 2, (d.box[1] + d.box[3]) / 2
            if self._D is not None:
                # depth is read at the original pixel (registered to the still-distorted colour image), but the ray direction must come from the undistorted point
                u, v = cv2.undistortPoints(np.array([[[u, v]]], np.float64), self._Kmat, self._D,
                                           P=self._Kmat)[0, 0]
            d.xyz = ((u - cx) * z / fx, (v - cy) * z / fy, z)

    def _dist(self):
        return self._D if self._D is not None else np.zeros(5)

    def _update_table(self, depth, dets, step=8):
        """Find the table surface from depth (pixels inside detected boxes excluded) — logged when first found or when it changes by over 1 cm"""
        self._table_t = time.monotonic()
        h, w = depth.shape
        if self._grid is None or self._grid[0] != (w, h):
            vv, uu = np.mgrid[step // 2:h:step, step // 2:w:step]
            uv = np.column_stack([uu.ravel(), vv.ravel()])
            self._grid = ((w, h), uv, table.rays(uv, self._Kmat, self._dist()))
        _, uv, r = self._grid
        z = depth[uv[:, 1], uv[:, 0]].astype(np.float64) / 1000.0
        ok = z > 0
        for d in dets:
            x1, y1, x2, y2 = d.box
            ok &= ~((uv[:, 0] >= x1) & (uv[:, 0] <= x2) & (uv[:, 1] >= y1) & (uv[:, 1] <= y2))
        plane = table.fit_table(r[ok] * (z[ok] + self.depth_offset)[:, None])
        if plane is None:
            if self._table is None:
                self._warn_once("no_table", "Table surface not found yet (the camera must see table area beyond ~60 cm) — "
                                "closer objects won't have 3D positions yet")
            return
        if self._table is None or abs(plane[1] - self._table[1]) > 0.01:
            self.get_logger().info(
                f"Table surface: camera {100 * -plane[1]:.1f} cm above the table, tilted down {np.degrees(np.arcsin(abs(plane[0][2]))):.0f}° "
                f"({100 * plane[2]:.0f}% of points on the table)")
        self._table = plane

    @staticmethod
    def _describe(d):
        if d.xyz is None:
            return f"{d.name} {d.score:.2f}"
        x, y, z = d.xyz
        return f"{d.name} {d.score:.2f} @ ({x:+.3f}, {y:+.3f}, {z:.3f}) m" + (" [table]" if d.source == "table" else "")

    def _to_msg(self, dets, header):
        out = Detection2DArray(header=header)
        for d in dets:
            x1, y1, x2, y2 = d.box
            det = Detection2D(header=header)
            det.bbox.center.position.x = (x1 + x2) / 2
            det.bbox.center.position.y = (y1 + y2) / 2
            det.bbox.size_x = x2 - x1
            det.bbox.size_y = y2 - y1
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = d.name
            hyp.hypothesis.score = float(d.score)
            det.results.append(hyp)
            out.detections.append(det)
        return out

    def _to_msg_3d(self, dets, header):
        out = Detection3DArray(header=header)
        if self._K is None:
            return out
        fx, fy = self._K[0], self._K[1]
        for d in dets:
            if d.xyz is None:
                continue
            x1, y1, x2, y2 = d.box
            det = Detection3D(header=header)
            det.bbox.center.position.x, det.bbox.center.position.y, det.bbox.center.position.z = d.xyz
            det.bbox.center.orientation.w = 1.0
            if d.size is not None:  # table mode: width (diameter) x height of the fitted cylinder
                det.bbox.size.x = det.bbox.size.z = d.size[0]
                det.bbox.size.y = d.size[1]
            else:  # approximate width/height from the image box at that distance — the camera can't see the object's depth, so 0
                det.bbox.size.x = (x2 - x1) * d.xyz[2] / fx
                det.bbox.size.y = (y2 - y1) * d.xyz[2] / fy
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = d.name
            hyp.hypothesis.score = float(d.score)
            hyp.pose.pose = det.bbox.center
            det.results.append(hyp)
            out.detections.append(det)
        return out

    def _markers(self, dets, header):
        out = MarkerArray(markers=[Marker(header=header, action=Marker.DELETEALL)])
        for i, d in enumerate(d for d in dets if d.xyz is not None):
            x, y, z = d.xyz
            ball = Marker(header=header, ns="yolo", id=2 * i, type=Marker.SPHERE, action=Marker.ADD)
            ball.pose.position.x, ball.pose.position.y, ball.pose.position.z = x, y, z
            ball.pose.orientation.w = 1.0
            ball.scale.x = ball.scale.y = ball.scale.z = 0.04
            ball.color = ColorRGBA(r=0.0, g=0.85, b=0.0, a=1.0)
            label = Marker(header=header, ns="yolo", id=2 * i + 1, type=Marker.TEXT_VIEW_FACING,
                           action=Marker.ADD)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y - 0.06, z  # -Y = up
            label.pose.orientation.w = 1.0
            label.scale.z = 0.05
            label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            label.text = f"{d.name} {z:.2f} m"
            out.markers += [ball, label]
        return out

    def _draw(self, rgb, dets, fps):
        """Image with boxes + detection list (top left) — used for both /yolo/image/compressed and the on-screen window"""
        img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for d in dets:
            x1, y1, x2, y2 = d.box
            p1, p2 = (int(x1), int(y1)), (int(x2), int(y2))
            cv2.rectangle(img, p1, p2, (0, 220, 0), 2)
            # straight-line distance from the camera (directly comparable with a tape measure) — Z is the distance along the camera axis, shorter when the object is off-centre
            label = f"{d.name} {d.score:.2f}" + (f" {np.linalg.norm(d.xyz):.2f}m" if d.xyz else "")
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            ty = max(p1[1], th + 6)
            cv2.rectangle(img, (p1[0], ty - th - 6), (p1[0] + tw + 4, ty), (0, 220, 0), -1)
            cv2.putText(img, label, (p1[0] + 2, ty - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 0, 0), 1, cv2.LINE_AA)
        # list: name, confidence and position in the camera frame (X right, Y down, Z forward) — solid background for readability (OpenCV 5)
        lines = [f"{len(dets)} found  {fps:.0f} fps  conf>={self.conf:.2f}"]
        for d in dets[:8]:
            lines.append(f"{d.name} {d.score:.2f}" + (
                "  X{:+.2f} Y{:+.2f} Z{:.2f}  dist {:.2f} m".format(*d.xyz, np.linalg.norm(d.xyz))
                + ("  [table]" if d.source == "table" else "") if d.xyz else "  (no depth)"))
        w = max(cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)[0][0] for t in lines) + 10
        cv2.rectangle(img, (0, 0), (w, 18 * len(lines) + 6), (0, 0, 0), -1)
        for i, t in enumerate(lines):
            cv2.putText(img, t, (5, 17 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (0, 255, 255) if i == 0 else (255, 255, 255), 1, cv2.LINE_AA)
        return img

    def stop(self):
        self._running = False
        self._new.set()
        self._worker.join(timeout=5.0)


def main():
    rclpy.init()
    try:
        node = YoloNode()
    except ValueError as e:  # wrong class name
        rclpy.logging.get_logger("yolo_node").fatal(str(e))
        rclpy.shutdown()
        raise SystemExit(1)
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
