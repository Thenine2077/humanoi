#!/usr/bin/env python3
"""rps_vision — ดูมือผู้เล่นจากกล้องแล้วบอกว่าออก ค้อน/กระดาษ/กรรไกร (MediaPipe HandLandmarker บน CPU)

  ros2 run humanoi_games rps_vision                 # ภาพจาก /camera/color/image_raw (กล้อง Astra บนเสา)
  ros2 topic echo /rps/player_gesture

หัวข้อ
  image_topic                (sub, Image)            ค่าเริ่ม /camera/color/image_raw (rgb8 หรือ bgr8)
  /rps/player_gesture        (pub, String)           ทุกเฟรมที่ประมวลผล: rock | paper | scissors | point | none
  depth_topic                (sub, Image)            ค่าเริ่ม /camera/depth/image_raw (16UC1 mm, registered to the colour image pixel for pixel)
  /rps/hand_count            (pub, Int32)            hands in play = the player + other hands about as close as the player (within rival_gap)
                                                     — more than 1 = rps_hud shows the warning bar (bystanders farther back don't count)
  /rps/hands                 (pub, String)           "<hands seen>:<gesture>@<distance m>,..." player first · ~ = distance guessed from palm size
  /rps/vision/image/compressed (pub, CompressedImage) ภาพพร้อมจุดมือและท่าที่อ่านได้ (เฉพาะตอนมีคนดู เช่น Foxglove)
Several hands: player = the hand NEAREST the camera (players reach their hand out towards the robot)
  distance = depth camera at the wrist + knuckles · depth reads 0 closer than ~55-60 cm (and outside its view) → guessed from palm size
  instead (fx × 8.5 cm ÷ wrist-knuckle length in pixels) · overlay: player yellow, hands as close as the player red, hands farther back grey
  rival_gap (m, 0.25)   another hand within this of the player's distance = can't tell who plays → counts in /rps/hand_count
  max_distance (m, 1.5) ignore hands farther than this altogether — people walking past behind the player (seen at the event 18 Nov:
                        a passer-by's hand 2.0 m away read as the player) · 0 = off · use_depth false = palm size only

ต้องมี mediapipe (ติดตั้งแบบไม่ลาก numpy 2 มาทับของ ROS — มีใน docker/Dockerfile แล้ว):
  apt-get install python3-matplotlib
  pip3 install --break-system-packages --no-deps mediapipe==1.1.1 "absl-py~=2.3" "flatbuffers~=25.9" certifi
แยกท่าแบบเดียวกับ Fun thing\\robot_hand.py: นับนิ้วที่เหยียด (ระยะข้อมือ→ปลายนิ้ว เทียบข้อมือ→ข้อกลางนิ้ว)
ไม่ดูนิ้วโป้ง — กำ = ค้อน, 4 นิ้วเหยียด = กระดาษ, ชี้+กลางเหยียด นาง+ก้อยพับ = กรรไกร,
ชี้อย่างเดียว = point (ชูนิ้วชี้ = เล่นใหม่), อย่างอื่น = none
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Int32, String

# จุด landmark ของ MediaPipe: (ข้อกลางนิ้ว PIP, ปลายนิ้ว)
FINGERS = {"index": (6, 8), "middle": (10, 12), "ring": (14, 16), "pinky": (18, 20)}
BONES = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12),
         (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]
LABEL = {"rock": "ROCK", "paper": "PAPER", "scissors": "SCISSORS", "point": "ONE (play again)", "none": "-"}


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def extended(pts):
    """นิ้วไหนเหยียด — เทียบระยะจากข้อมือ จึงใช้ได้แม้มือเอียงหรือหันข้าง (pts = 21 จุด (x, y) พิกเซล)"""
    wrist = pts[0]
    return {f: _dist(wrist, pts[tip]) > _dist(wrist, pts[pip]) * 1.1 for f, (pip, tip) in FINGERS.items()}


def classify(pts):
    up = extended(pts)
    fingers = [up["index"], up["middle"], up["ring"], up["pinky"]]
    if not any(fingers):
        return "rock"
    if all(fingers):
        return "paper"
    if fingers == [True, True, False, False]:
        return "scissors"
    if fingers == [True, False, False, False]:
        return "point"  # ชูนิ้วชี้ 1 นิ้ว = เล่นใหม่ (หลังจบเกม)
    return "none"


def hand_area(pts):
    """bounding-box area of a hand (pixels²) — the biggest hand in the picture is the one closest to the camera"""
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return (max(xs) - min(xs)) * (max(ys) - min(ys))


PALM = (0, 5, 9, 13, 17)  # wrist + knuckles: on the hand whatever the fingers do (fist or open)
PALM_M = 0.085            # adult wrist → knuckle length (m) for the size guess — a child's hand reads ~20% farther
DEFAULT_FX = 630.0        # Astra Pro colour 640×480 focal length (px) until camera_info arrives
DEPTH_MM = (200, 4000)    # depth readings used (0 = none: closer than ~55 cm, IR shadow, outside depth's view)
DEPTH_MIN_SHARE = 0.4     # at least this share of the palm samples must have a reading — a hand too close reads 0 except
                          # for background seen past its edges, which must not count as the hand's distance
DEPTH_VS_SIZE = 1.6       # depth more than this × the palm-size guess (+10 cm) = depth caught the background → use the size guess


def depth_image(msg):
    """sensor_msgs/Image 16UC1 (mm) -> uint16 array H×W (no copy)"""
    if msg.encoding not in ("16UC1", "mono16"):
        raise ValueError(f"depth encoding {msg.encoding} — need 16UC1 (mm)")
    return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]


def depth_distance(depth, pts, win=3):
    """Distance (m) to a hand from the depth image registered to the colour image — None if depth can't see it
    Small windows around the wrist, knuckles and palm centre · 30th percentile = the hand wins over background past its edges"""
    h, w = depth.shape
    spots = [pts[i] for i in PALM]
    spots.append((sum(p[0] for p in spots) / len(spots), sum(p[1] for p in spots) / len(spots)))
    patches = []
    for x, y in spots:
        u, v = int(round(x)), int(round(y))
        if 0 <= u < w and 0 <= v < h:
            patches.append(depth[max(0, v - win):v + win + 1, max(0, u - win):u + win + 1].ravel())
    if not patches:
        return None
    vals = np.concatenate(patches)
    good = vals[(vals >= DEPTH_MM[0]) & (vals <= DEPTH_MM[1])]
    if good.size < DEPTH_MIN_SHARE * vals.size:
        return None
    return float(np.percentile(good, 30)) / 1000.0


def size_distance(pts, fx=DEFAULT_FX):
    """Distance (m) guessed from how big the palm looks: fx × real palm length ÷ longest wrist → knuckle length in pixels"""
    px = max(_dist(pts[0], pts[i]) for i in (5, 9, 17))
    return fx * PALM_M / px if px > 1.0 else None


def hand_distance(pts, depth=None, fx=DEFAULT_FX):
    """(distance m, measured by depth?) — depth when it sees the hand, otherwise the palm-size guess"""
    guess = size_distance(pts, fx)
    if depth is not None:
        d = depth_distance(depth, pts)
        if d is not None and (guess is None or d <= DEPTH_VS_SIZE * guess + 0.1):
            return d, True
    return guess, False


def pick_player(hands, dists=None):
    """index of the player's hand among several = the nearest one (dists in m) · no distances = the biggest one · None if no hand"""
    if not hands:
        return None
    if dists and any(d is not None for d in dists):
        return min(range(len(hands)), key=lambda i: float("inf") if dists[i] is None else dists[i])
    return max(range(len(hands)), key=lambda i: hand_area(hands[i]))


def rivals(dists, player, gap):
    """indices of the other hands about as close as the player (within gap m) — can't tell which one is playing"""
    if player is None or dists[player] is None:
        return [i for i in range(len(dists)) if i != player]
    return [i for i, d in enumerate(dists) if i != player and (d is None or d <= dists[player] + gap)]


def dist_text(dist):
    """(m, measured by depth?) -> "0.62" or "~0.45" (guessed from palm size) or "?" """
    d, measured = dist
    return "?" if d is None else f"{'' if measured else '~'}{d:.2f}"


def default_model():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory("humanoi_games"), "models", "hand_landmarker.task")


class RpsVision(Node):
    def __init__(self):
        super().__init__("rps_vision")
        self.declare_parameter("image_topic", "/camera/color/image_raw")
        self.declare_parameter("model_path", "")
        self.declare_parameter("max_fps", 15.0)  # Pi 5 CPU ได้ราว 15-25 fps ที่ 640×480
        self.declare_parameter("min_confidence", 0.5)
        self.declare_parameter("max_hands", 4)  # look for this many hands — the nearest is the player
        self.declare_parameter("use_depth", True)
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("rival_gap", 0.25)
        self.declare_parameter("max_distance", 1.5)
        try:
            import mediapipe as mp
            from mediapipe.tasks import python as mp_python
            from mediapipe.tasks.python import vision
        except ImportError as exc:
            raise SystemExit(f'โหลด mediapipe ไม่ได้ ({exc}) — ติดตั้ง: pip3 install --break-system-packages '
                             '--no-deps mediapipe==1.1.1 "absl-py~=2.3" "flatbuffers~=25.9" certifi (+ apt python3-matplotlib) — ดู docs/RPS_GAME.md')
        self.mp = mp
        model = self.get_parameter("model_path").value or default_model()
        conf = float(self.get_parameter("min_confidence").value)
        self.landmarker = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=model),
            running_mode=vision.RunningMode.VIDEO, num_hands=max(1, int(self.get_parameter("max_hands").value)),
            min_hand_detection_confidence=conf, min_hand_presence_confidence=conf, min_tracking_confidence=conf))
        self.period = 1.0 / float(self.get_parameter("max_fps").value)
        self.latest = None
        self.cv = threading.Condition()
        self.pub = self.create_publisher(String, "/rps/player_gesture", 10)
        self.count_pub = self.create_publisher(Int32, "/rps/hand_count", 10)
        self.hands_pub = self.create_publisher(String, "/rps/hands", 10)
        self.img_pub = self.create_publisher(CompressedImage, "/rps/vision/image/compressed", 2)
        topic = self.get_parameter("image_topic").value
        self.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)
        self.rival_gap = float(self.get_parameter("rival_gap").value)
        self.max_distance = float(self.get_parameter("max_distance").value)
        self.fx = DEFAULT_FX
        self.depth = None  # latest depth image (sensor_msgs/Image)
        self.depth_bad = ""  # why depth isn't used (warned once)
        self.create_subscription(CameraInfo, topic.rsplit("/", 1)[0] + "/camera_info", self._on_info, 2)
        if self.get_parameter("use_depth").value:
            self.create_subscription(Image, self.get_parameter("depth_topic").value, self._on_depth, qos_profile_sensor_data)
        self.running = True
        self.thread = threading.Thread(target=self._worker, daemon=True)
        self.thread.start()
        self.get_logger().info(f"rps_vision พร้อม — ภาพจาก {topic}, model {model}")

    def _on_image(self, msg):
        with self.cv:  # เก็บแค่ภาพล่าสุด ประมวลผลไม่ทันก็ข้ามเฟรมเก่า
            self.latest = msg
            self.cv.notify()

    def _on_depth(self, msg):
        self.depth = msg

    def _on_info(self, msg):
        if msg.k[0] > 0:
            self.fx = float(msg.k[0])

    def _depth_for(self, color):
        """depth image matching this colour frame (registered, same size, taken within 0.3 s) — None = use the palm-size guess"""
        msg = self.depth
        if msg is None:
            return None
        why = ""
        if (msg.width, msg.height) != (color.width, color.height) or msg.header.frame_id != color.header.frame_id:
            why = (f"depth {msg.header.frame_id} {msg.width}x{msg.height} doesn't match the colour image "
                   f"{color.header.frame_id} {color.width}x{color.height} — camera needs depth_registration:=true")
        else:
            dt = abs((msg.header.stamp.sec - color.header.stamp.sec) + 1e-9 * (msg.header.stamp.nanosec - color.header.stamp.nanosec))
            if dt > 0.3:
                return None  # depth stalled for a moment — skip it this frame
        try:
            img = None if why else depth_image(msg)
        except ValueError as exc:
            why = str(exc)
        if why and why != self.depth_bad:
            self.depth_bad = why
            self.get_logger().warn(f"{why} — picking the player by palm size only")
        return img

    def _worker(self):
        t0, last = time.monotonic(), 0.0
        while self.running and rclpy.ok():
            with self.cv:
                self.cv.wait_for(lambda: self.latest is not None, timeout=0.5)
                msg, self.latest = self.latest, None
            if msg is None:
                continue
            wait = self.period - (time.monotonic() - last)
            if wait > 0:
                time.sleep(wait)
            last = time.monotonic()
            try:
                self._process(msg, int((last - t0) * 1000))
            except Exception as exc:
                self.get_logger().error(f"ประมวลผลภาพไม่ได้: {exc}", throttle_duration_sec=5.0)

    def _process(self, msg, ts_ms):
        if msg.encoding not in ("rgb8", "bgr8"):
            raise ValueError(f"encoding {msg.encoding} — ต้องเป็น rgb8/bgr8")
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        rgb = np.ascontiguousarray(img if msg.encoding == "rgb8" else img[:, :, ::-1])
        res = self.landmarker.detect_for_video(self.mp.Image(image_format=self.mp.ImageFormat.SRGB, data=rgb), ts_ms)
        hands = [[(lm.x * msg.width, lm.y * msg.height) for lm in h] for h in (res.hand_landmarks or [])]
        depth = self._depth_for(msg) if hands else None
        dists = [hand_distance(p, depth, self.fx) for p in hands]  # [(m, measured by depth?)]
        if self.max_distance > 0:  # hands farther back than this aren't anyone playing
            keep = [i for i, (d, _) in enumerate(dists) if d is None or d <= self.max_distance]
            hands, dists = [hands[i] for i in keep], [dists[i] for i in keep]
        player = pick_player(hands, [d for d, _ in dists])
        if player is not None:  # the player's hand first, then the others
            order = [player] + [i for i in range(len(hands)) if i != player]
            hands, dists = [hands[i] for i in order], [dists[i] for i in order]
        close = rivals([d for d, _ in dists], 0 if hands else None, self.rival_gap)  # other hands as close as the player
        gestures = [classify(p) for p in hands]
        gesture = gestures[0] if gestures else "none"
        self.pub.publish(String(data=gesture))
        self.count_pub.publish(Int32(data=(1 + len(close)) if hands else 0))
        self.hands_pub.publish(String(data=f"{len(hands)}:" + ",".join(
            f"{g}@{dist_text(d)}" for g, d in zip(gestures, dists))))
        if self.img_pub.get_subscription_count():
            self._publish_image(rgb, hands, gestures, dists, close, msg.header)

    def close(self):
        """หยุด thread แล้วปิด MediaPipe เอง — ถ้าปล่อยให้ปิดตอน Python กำลังออก จะ TypeError ใน ctypes"""
        self.running = False
        self.thread.join(timeout=2.0)
        try:
            self.landmarker.close()
        except Exception:
            pass

    def _publish_image(self, rgb, hands, gestures, dists, close, header):
        import cv2
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for n, pts in enumerate(hands):  # player (first) yellow · as close as the player red · farther back grey
            p = [(int(x), int(y)) for x, y in pts]
            col = (0, 220, 255) if n == 0 else (60, 60, 255) if n in close else (150, 150, 150)
            for a, b in BONES:
                cv2.line(bgr, p[a], p[b], col, 2)
            for q in p:
                cv2.circle(bgr, q, 3, (255, 255, 255), -1)
            tag = "PLAYER" if n == 0 else f"HAND {n + 1}"
            text = f"{tag}: {LABEL[gestures[n]]} {dist_text(dists[n])}m"
            (tw, _), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
            x0 = max(0, min(min(q[0] for q in p), bgr.shape[1] - tw - 4))  # keep the label inside the picture
            y0 = min(q[1] for q in p)
            cv2.putText(bgr, text, (x0, max(20, y0 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
        gesture = gestures[0] if gestures else "none"
        cv2.putText(bgr, LABEL[gesture], (12, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
        if close:
            h, w = bgr.shape[:2]
            cv2.rectangle(bgr, (0, h - 46), (w, h), (40, 40, 200), -1)
            cv2.putText(bgr, f"{len(close) + 1} HANDS AS CLOSE - ONE PLAYER ONLY", (12, h - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            self.img_pub.publish(CompressedImage(header=header, format="jpeg", data=jpg.tobytes()))


def main():
    rclpy.init()
    node = RpsVision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
