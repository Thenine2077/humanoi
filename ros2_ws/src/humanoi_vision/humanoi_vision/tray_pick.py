#!/usr/bin/env python3
"""tray_pick — picks up the tray where the camera sees it, using the taught grasp poses (tray_teach shortcut -> config/tray_grasp_<arm>.yaml)

  arm start left · arm player (hand control) · arm tray (camera + tray detection) · arm tray-pick

Pick: fingers tray_grip0 -> wrist waits `approach` above the grasp point (joint move from the current pose — the arm must be
      higher than the tray) -> straight line down, normal to the tray floor -> fingers tray_grip -> straight line up `lift`, then hold
Place back (r): straight line down to the same spot -> fingers tray_grip0 -> up to the wait point
Grasp point = taught grasp pose (the one whose tray was placed nearest) shifted with the tray (tray.delta_grasp) · IK from our own
arm model (no MoveIt needed)
Tray further than max_shift_m from the taught pose or rotated more than max_turn_deg (in the grasp file) = no pick

Commands: Enter = show the plan (no motion yet), then ask to confirm · r = place back · h <cm> = raise/lower the grasp point
          (saved to file) · q = quit · while the arm moves, Ctrl+C = stop at once (cancels the command at the arm controller)
"""
import math
import os
import re
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

from humanoi_vision import arm_chain, hand_eye, tray

CONFIG = "/humanoi_ws/src/humanoi_description/config"
BOX_WINDOW = 1.0   # s — marker positions over this window must be steady (spread within BOX_STILL_MM)
BOX_STILL_MM = 3.0
LINE_STEP = 0.005   # m between IK points along a straight line
MIN_CLEAR = 0.04    # m the wait/lift point must be at least this high above the grasp point


class PickError(Exception):
    pass


def pose_mat(p):
    return tray.mat(hand_eye.quat_to_mat(*p["quat"]), p["xyz"])


def msg_mat(msg):
    q, p = msg.pose.orientation, msg.pose.position
    return tray.mat(hand_eye.quat_to_mat(q.x, q.y, q.z, q.w), [p.x, p.y, p.z])


def _duration(secs):
    return Duration(sec=int(secs), nanosec=int((secs - int(secs)) * 1e9))


class TrayPick(Node):
    def __init__(self, name="tray_pick", **kwargs):
        """kwargs are passed on to Node (e.g. parameter_overrides) — humanoi_mission creates this inside its own process"""
        super().__init__(name, **kwargs)
        self.declare_parameter("arm", "left")
        self.declare_parameter("grasp_file", "")
        self.declare_parameter("approach", 0.08)      # m above the grasp point (normal to the tray floor) before going down
        self.declare_parameter("lift", 0.10)          # m lift after grasping
        self.declare_parameter("speed", 0.15)         # rad/s joint move to the wait point
        self.declare_parameter("line_speed", 0.06)    # rad/s straight-line down/up (slow)
        self.declare_parameter("accel", 0.08)         # rad/s^2 (the J1 belt once slipped under hard acceleration with the arm stretched out)
        self.declare_parameter("hand_open", "tray_grip0")
        self.declare_parameter("hand_close", "tray_grip")
        self.declare_parameter("hand_wait", 1.5)      # s wait for the fingers to reach the pose after the hand accepts the command
        self.declare_parameter("hand_topic", "/hand/gesture")
        self.p = {n: self.get_parameter(n).value for n in
                  ("arm", "grasp_file", "approach", "lift", "speed", "line_speed", "accel", "hand_open", "hand_close",
                   "hand_wait", "hand_topic")}
        arm = self.p["arm"]
        self.base, self.tool = f"{arm}_base_link", f"{arm}_link_6"
        self.grasp_file = self.p["grasp_file"] or os.path.join(CONFIG, f"tray_grasp_{arm}.yaml")
        self.lock = threading.Lock()
        self.box, self.status, self.joints, self.urdf = [], "-", None, None
        self.hand_status, self.arm_state = [], "idle"
        self.chain, self.holding = None, None
        self.stop_event = threading.Event()  # set = cancel the move in progress (humanoi_mission: RC remote SWD)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PoseStamped, "/tray/pose", self._on_box, 10)
        self.create_subscription(String, "/tray/status", lambda m: setattr(self, "status", m.data), 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 50)
        self.create_subscription(String, "/robot_description", lambda m: setattr(self, "urdf", m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # status of the hand controller on the same side as the command topic: /hand/gesture -> /hand/status, /right_hand/gesture -> /right_hand/status
        self.create_subscription(String, self.p["hand_topic"].rsplit("/", 1)[0] + "/status", self._on_hand, 10)
        self.create_subscription(String, "/arm/state", lambda m: setattr(self, "arm_state", m.data), 10)
        self.hand_pub = self.create_publisher(String, self.p["hand_topic"], 10)
        self.action = ActionClient(self, FollowJointTrajectory, f"/{arm}_arm_controller/follow_joint_trajectory")
        self.goal = None

    def _on_box(self, msg):
        with self.lock:
            now = time.monotonic()
            self.box = [b for b in self.box if now - b[0] <= BOX_WINDOW] + [(now, msg)]

    def _on_js(self, msg):
        with self.lock:
            self.joints = dict(zip(msg.name, msg.position))

    def _on_hand(self, msg):
        with self.lock:
            self.hand_status.append((time.monotonic(), msg.data))

    # ---------- data ----------
    def load_grasps(self):
        if not os.path.exists(self.grasp_file):
            raise PickError(f"No {self.grasp_file} — teach a grasp pose first: arm tray-teach (g, then w)")
        with open(self.grasp_file, encoding="utf-8") as f:
            g = yaml.safe_load(f)
        if g.get("method") != "delta" or not g.get("grasps"):
            raise PickError(f"{self.grasp_file} is not a shortcut grasp file (method: delta) — teach again with arm tray-teach")
        return g

    def current_q(self):
        with self.lock:
            js = dict(self.joints or {})
        if not self.chain or any(j not in js for j in self.chain.joints):
            raise PickError("No /joint_states for this arm — run arm start first")
        return np.array([js[j] for j in self.chain.joints])

    def ensure_chain(self, wait=5.0):
        """Arm model from /robot_description + check that FK matches the TF the arm system publishes"""
        if self.chain is None:
            t_end = time.monotonic() + wait
            while self.urdf is None and time.monotonic() < t_end:
                time.sleep(0.1)
            if self.urdf is None:
                raise PickError("No /robot_description received — run arm start first")
            self.chain = arm_chain.Chain(self.urdf, self.base, self.tool)
        q = self.current_q()
        try:
            tf = self.tf_buffer.lookup_transform(self.base, self.tool, Time())
        except TransformException as exc:
            raise PickError(f"No TF {self.base} -> {self.tool} ({exc})")
        r, t = tf.transform.rotation, tf.transform.translation
        T = tray.mat(hand_eye.quat_to_mat(r.x, r.y, r.z, r.w), [t.x, t.y, t.z])
        pos, rot = self.chain.pose_error(self.chain.fk(q), T)
        if pos > 0.003 or rot > math.radians(1):
            raise PickError(f"Arm model doesn't match TF ({1000 * pos:.1f} mm) — the arm is moving, or arm start was restarted")

    def box_pose(self, frame):
        t_end = time.monotonic() + BOX_WINDOW + 0.5
        while True:
            with self.lock:
                msgs = [m for t, m in self.box if time.monotonic() - t <= BOX_WINDOW]
            if self.status == "ok" and len(msgs) >= 3:
                break
            if time.monotonic() > t_end:
                raise PickError(f"No steady tray seen (status {self.status}) — is arm tray running? Can the camera see the whole marker?")
            time.sleep(0.1)
        if msgs[-1].header.frame_id != frame:
            raise PickError(f"Marker comes in frame {msgs[-1].header.frame_id} but the grasp poses were taught in frame {frame}")
        Cs = [msg_mat(m) for m in msgs]
        spread = 1000 * max(np.linalg.norm(C[:3, 3] - Cs[-1][:3, 3]) for C in Cs)
        if spread > BOX_STILL_MM:
            raise PickError(f"Tray not steady yet (marker spread {spread:.1f} mm) — wait until it settles, then try again")
        return Cs[-1]

    # ---------- planning ----------
    def plan(self):
        g = self.load_grasps()
        self.ensure_chain()
        C = self.box_pose(g["camera_frame"])
        R = hand_eye.quat_to_mat(*g["camera_rotation"])
        Cg = [pose_mat(x["marker_in_camera"]) for x in g["grasps"]]
        Ag = [pose_mat(x["wrist_in_arm"]) for x in g["grasps"]]
        names = g["joint_names"]
        seeds = [np.array([x["joints"][names.index(j)] for j in self.chain.joints]) for x in g["grasps"]]
        A, k = tray.nearest_grasp(Cg, Ag, C)
        T, shift, turn = tray.delta_grasp(R, A, Cg[k], C)
        info = f"Tray is {1000 * shift:.0f} mm from taught grasp {k + 1}, rotated {turn:+.1f}°"
        if shift > float(g["max_shift_m"]):
            raise PickError(f"{info} — over {1000 * float(g['max_shift_m']):.0f} mm. Place the tray nearer the taught spot "
                            "or teach another grasp pose at this position (arm tray-teach g)")
        if abs(turn) > float(g["max_turn_deg"]):
            raise PickError(f"{info} — rotated more than {float(g['max_turn_deg']):.0f}° (this method can't compensate rotation). Place the tray straight")
        up = R @ C[:3, 2]
        up /= np.linalg.norm(up)
        off = float(g.get("grasp_offset_up", 0.0))  # grasp height adjustment from the taught pose (h <cm>)
        if off:
            T[:3, 3] += off * up
            info += f" · grasp point raised {100 * off:+.1f} cm"
        q_T, pos, rot = self.chain.ik(T, seeds[k])
        if pos > 1e-3 or rot > math.radians(0.5):
            raise PickError(f"{info} — the arm can't reach the grasp point (off by {1000 * pos:.0f} mm)")
        # straight line up from the grasp point — used as the way down (reversed) and as the lift · with the wrist
        # orientation kept, the higher it goes the more joint 5 folds, up to its limit (switch) -> lift/wait only as far
        # as the line reaches, not less than MIN_CLEAR
        H = max(float(self.p["approach"]), float(self.p["lift"]))
        n = max(1, int(round(H / LINE_STEP)))
        top = T.copy()
        top[:3, 3] += H * up
        path = self.chain.line(q_T, T, top, step_m=H / n, partial=True)
        reach = H * len(path) / n
        if reach < MIN_CLEAR:
            raise PickError(f"{info} — can lift straight up from the grasp point only {100 * reach:.0f} cm ({self.chain.line_stop}) "
                            "· the taught grasp pose has the wrist almost fully folded — place the tray nearer the taught spot or teach a new grasp pose")
        i_h = max(1, int(round(min(float(self.p["approach"]), reach) / H * n)))
        i_l = max(1, int(round(min(float(self.p["lift"]), reach) / H * n)))
        q_hover = path[i_h - 1]
        hover, lift = T.copy(), T.copy()
        hover[:3, 3] += H * i_h / n * up
        lift[:3, 3] += H * i_l / n * up
        down = path[:i_h - 1][::-1] + [q_T]
        up_path = path[:i_l]
        short = ("" if H * i_l / n >= float(self.p["lift"]) - 1e-6
                 else f" (set to {100 * float(self.p['lift']):.0f} cm but can't go higher: {self.chain.line_stop})")
        q_now = self.current_q()
        T_now = self.chain.fk(q_now)
        height = float((T_now[:3, 3] - T[:3, 3]) @ up)
        if height < 0.5 * H * i_h / n:
            raise PickError(f"The wrist is only {100 * height:.0f} cm above the grasp point — raise the arm above the tray first "
                            "(the move to the wait point is a joint move from the current pose and could sweep into the tray)")
        return {"info": info, "T": T, "hover": hover, "lift": lift, "q_now": q_now, "q_hover": q_hover,
                "down": down, "up": up_path, "height": height, "h_hover": H * i_h / n, "h_lift": H * i_l / n,
                "short": short}

    def set_offset(self, cm):
        """Raise the grasp point by cm (negative = lower), normal to the tray floor, from the taught pose — saved in the grasp file (grasp_offset_up)"""
        if abs(cm) > 3.0:
            raise PickError("Adjustable by ±3 cm at most — for more, teach a new grasp pose (arm tray-teach)")
        self.load_grasps()
        with open(self.grasp_file, encoding="utf-8") as f:
            text = f.read()
        line = f"grasp_offset_up: {cm / 100:.4f}   # m grasp point raised from the taught pose, normal to the tray floor (arm tray-pick: h <cm>)"
        if re.search(r"^grasp_offset_up:.*$", text, flags=re.M):
            text = re.sub(r"^grasp_offset_up:.*$", lambda _: line, text, flags=re.M)
        else:
            text = text.replace("\ngrasps:\n", f"\n{line}\ngrasps:\n", 1)
        tmp = self.grasp_file + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp, self.grasp_file)

    def describe(self, pl):
        go = arm_chain.timed_path([pl["q_now"], pl["q_hover"]], float(self.p["speed"]), float(self.p["accel"]))
        dn = arm_chain.timed_path([pl["q_hover"]] + pl["down"], float(self.p["line_speed"]), float(self.p["accel"]))
        lf = arm_chain.timed_path([pl["down"][-1]] + pl["up"], float(self.p["line_speed"]), float(self.p["accel"]))
        move = np.degrees(np.abs(pl["q_hover"] - pl["q_now"]))
        return (f"  {pl['info']}\n"
                f"  1. Fingers {self.p['hand_open']}\n"
                f"  2. Wait {100 * pl['h_hover']:.1f} cm above the grasp point: largest joint move {move.max():.0f}° "
                f"(joint {int(np.argmax(move)) + 1}) {go[-1][0]:.1f} s — wrist is now {100 * pl['height']:.0f} cm above the grasp point\n"
                f"  3. Straight line down {dn[-1][0]:.1f} s\n"
                f"  4. Fingers {self.p['hand_close']}\n"
                f"  5. Straight line up {100 * pl['h_lift']:.1f} cm {lf[-1][0]:.1f} s, then hold{pl['short']}")

    # ---------- motion ----------
    def check_ready(self):
        if self.arm_state.startswith("running"):
            raise PickError(f"The program player is running ({self.arm_state}) — wait for it to finish, or arm stop")
        if self.count_subscribers(self.p["hand_topic"]) == 0:
            raise PickError(f"No hand controller listening on {self.p['hand_topic']} — run arm player first")
        if not self.action.wait_for_server(timeout_sec=2.0):
            raise PickError(f"Arm controller /{self.p['arm']}_arm_controller not found — run arm start first")

    def hand(self, name):
        with self.lock:
            self.hand_status.clear()
        self.hand_pub.publish(String(data=name))
        t_end = time.monotonic() + 3.0
        while time.monotonic() < t_end:
            with self.lock:
                got = [s for _, s in self.hand_status]
            if any(s.startswith("error") for s in got):
                raise PickError(f"Hand: {[s for s in got if s.startswith('error')][-1]}")
            if f"gesture:{name}" in got:
                time.sleep(float(self.p["hand_wait"]))
                return
            time.sleep(0.05)
        raise PickError(f"Hand didn't acknowledge pose {name} within 3 s — is the hand controller (arm player) still running?")

    def move(self, waypoints, speed, label):
        """waypoints[0] = current pose — send the timed trajectory to the arm controller, then wait until it arrives (Ctrl+C = cancel)"""
        q_now = self.current_q()
        if np.max(np.abs(q_now - waypoints[0])) > math.radians(1.0):
            raise PickError(f"{label}: the arm isn't at the plan's start point (off by "
                            f"{math.degrees(np.max(np.abs(q_now - waypoints[0]))):.1f}°) — did something else command the arm?")
        pts = arm_chain.timed_path([q_now] + list(waypoints[1:]), speed, float(self.p["accel"]))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.chain.joints)
        for t, pos, vel in pts:
            goal.trajectory.points.append(JointTrajectoryPoint(positions=pos, velocities=vel,
                                                               time_from_start=_duration(t)))
        print(f"  → {label} ({pts[-1][0]:.1f} s)", flush=True)
        fut = self.action.send_goal_async(goal)
        if not _wait(fut, 5.0) or not fut.result().accepted:
            raise PickError(f"{label}: the arm controller rejected the command")
        self.goal = fut.result()
        try:
            res = self.goal.get_result_async()
            if not _wait(res, pts[-1][0] + 15.0, self.stop_event):
                self.goal.cancel_goal_async()
                if self.stop_event.is_set():
                    raise PickError(f"{label}: stopped (stop command) — the arm holds where it is")
                raise PickError(f"{label}: the arm didn't arrive in time — cancelled")
            code = res.result().result.error_code
            if code != FollowJointTrajectory.Result.SUCCESSFUL:
                raise PickError(f"{label}: the arm controller reported error {code} {res.result().result.error_string}")
        except KeyboardInterrupt:
            stopped = _wait(self.goal.cancel_goal_async(), 2.0)
            raise PickError(f"{label}: stopped (Ctrl+C) — the arm holds where it is" if stopped else
                            f"{label}: the stop command didn't get through in time — cut arm power / arm off if the arm is still moving")
        finally:
            self.goal = None

    def pick(self, pl):
        self.check_ready()
        self.hand(self.p["hand_open"])
        self.move([pl["q_now"], pl["q_hover"]], float(self.p["speed"]), "Go above the grasp point")
        self.move([pl["q_hover"]] + pl["down"], float(self.p["line_speed"]), "Down to the grasp point")
        self.hand(self.p["hand_close"])
        self.holding = pl
        self.move([pl["down"][-1]] + pl["up"], float(self.p["line_speed"]), "Lift")

    def place_back(self):
        pl = self.holding
        self.check_ready()
        self.ensure_chain()
        q = self.current_q()
        try:
            down = self.chain.line(q, self.chain.fk(q), pl["T"])
            up = self.chain.line(down[-1], pl["T"], pl["hover"])
        except ValueError as exc:
            raise PickError(f"Can't place back — {exc}")
        self.move([q] + down, float(self.p["line_speed"]), "Down to the original spot")
        self.hand(self.p["hand_open"])
        self.holding = None
        self.move([down[-1]] + up, float(self.p["line_speed"]), "Up to the wait point")


def _wait(fut, timeout, stop=None):
    t_end = time.monotonic() + timeout
    while not fut.done():
        if time.monotonic() > t_end or (stop is not None and stop.is_set()):
            return False
        time.sleep(0.02)
    return True


def main():
    # Ctrl+C must be a plain KeyboardInterrupt — rclpy's handler shuts ROS down at once and the arm stop command can't be sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = TrayPick()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    print(f"Camera-guided tray pick, {node.p['arm']} arm — grasp poses from {node.grasp_file}\n"
          "Enter = show the plan (no motion yet), then confirm · r = place back · h <cm> = raise grasp point · q = quit · "
          "Ctrl+C while moving = stop")
    try:
        while True:
            cmd = input("[holding tray] > " if node.holding else "> ").strip().lower()
            if cmd == "q":
                break
            try:
                if cmd == "":
                    if node.holding:
                        print("  Holding the tray — place it back first (r)")
                        continue
                    pl = node.plan()
                    print(node.describe(pl))
                    if input("  Pick now? Type y and press Enter (anything else = cancel) ").strip().lower() == "y":
                        node.pick(pl)
                        print("✓ Picked — holding · r = place back")
                elif cmd == "h" or cmd.startswith("h "):
                    if cmd == "h":
                        off = float(node.load_grasps().get("grasp_offset_up", 0.0))
                        print(f"  Grasp point raised {100 * off:+.1f} cm from the taught pose · to change: h <cm>, e.g. h 0.5 (negative = lower)")
                        continue
                    try:
                        cm = float(cmd[2:])
                    except ValueError:
                        print("  h followed by a number in cm, e.g. h 0.5")
                        continue
                    node.set_offset(cm)
                    print(f"✓ Grasp point raised {cm:+.1f} cm from the taught pose (saved to the grasp file — applies from the next pick)")
                elif cmd == "r":
                    if not node.holding:
                        print("  Not holding the tray")
                        continue
                    if input("  Place back at the same spot? y + Enter ").strip().lower() == "y":
                        node.place_back()
                        print("✓ Placed back")
                else:
                    print("  Enter = show the plan, then pick · r = place back · h <cm> = raise grasp point (h = show value) · q = quit")
            except PickError as exc:
                print(f"✗ {exc}")
    except (KeyboardInterrupt, EOFError):
        print()
        if node.goal is not None:
            node.goal.cancel_goal_async()
    finally:
        ex.shutdown(timeout_sec=2.0)
        spin.join(timeout=2.0)
        ex.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
