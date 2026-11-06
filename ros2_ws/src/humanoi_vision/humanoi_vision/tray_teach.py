#!/usr/bin/env python3
"""tray_teach — teach tray picking, shortcut method: teach real grasp poses + compensate for how far the tray moved since
teaching (no marker on the hand needed)

  arm start left · arm moveit (jog) · arm tray (camera + tray detection) · arm tray-teach

Step 1, camera orientation (4-6 times): jog so that "the same point on a finger" touches "the same point on the tray"
  -> arm still -> Enter
  Same wrist orientation every time (in RViz drag only the move arrows, not the rotation rings) · move the tray, don't rotate it
  Between touches move the tray ~3-7 cm in at least 2 directions (left/right + forward/back)
  Touch poses with the wrist or tray rotated away from the group (over 3°) are left out automatically — no need to delete them
Step 2, real grasp poses (1 or more): place the tray at its usual position, set the fingers to tray_grip on the tray handle -> g
  Teaching more with the tray elsewhere = wider coverage (picking uses the pose whose tray is nearest) + measures the
  shortcut's real accuracy
Calculation (tray.delta_rotation): wrist shift = R · marker shift -> camera orientation vs the arm R (no need to know the
camera position / touch point on the finger)
When picking (tray.delta_grasp): wrist = taught grasp pose + R · (marker now − marker when taught), wrist keeps its orientation
  Works when the tray is within ~8 cm of where it was taught and rotated no more than ~4° (rotation is not compensated)

Commands: Enter = save touch pose · u = delete last touch pose · d <n> = delete touch pose n · g = save real grasp pose
          gu = delete last grasp pose · l = list saved · w = write result · q = quit
Every save/delete writes the raw data to config/tray_teach_<arm>.captures.npz (survives closing the program — reloaded on start)
Result (w): humanoi_description/config/tray_grasp_<arm>.yaml (camera orientation + grasp poses: marker in camera, wrist in arm
base, joint angles)
  Does not change camera_to_<arm>_arm.yaml — translation-only data gives just the camera orientation, not its position
"""
import collections
import os
import shutil
import sys
import threading
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from humanoi_vision import hand_eye, tray

CONFIG = "/humanoi_ws/src/humanoi_description/config"
MIN_TOUCHES = 4     # camera orientation = 3 values · 2 move directions + spare for cross-checking
SAME_DEG = 3.0      # wrist/tray rotated from the group by more than this = that touch pose is not used
GOOD_MM = 15.0      # error per touch above this = suspicious (touched a different point / joint 1 slipped) — ~1 cm is normal by eye
SAME_MM = 2.0       # wrist moved less than this since the last touch = Enter probably pressed again without moving the arm
MAX_SHIFT = 0.08    # m — tray further than this from the taught grasp = tray_pick won't pick (written to the result file)
MAX_TURN = 4.0      # degrees — rotation is not compensated: tray handle ~13 cm from the marker -> 4° = ~9 mm error


def tf_mat(tf):
    q, p = tf.transform.rotation, tf.transform.translation
    return tray.mat(hand_eye.quat_to_mat(q.x, q.y, q.z, q.w), [p.x, p.y, p.z])


def pose_mat(msg):
    q, p = msg.pose.orientation, msg.pose.position
    return tray.mat(hand_eye.quat_to_mat(q.x, q.y, q.z, q.w), [p.x, p.y, p.z])


def yaml_pose(T, indent="  "):
    q = hand_eye.mat_to_quat(T[:3, :3])
    return (f"{indent}xyz: [{T[0, 3]:.5f}, {T[1, 3]:.5f}, {T[2, 3]:.5f}]\n"
            f"{indent}quat: [{q[0]:.6f}, {q[1]:.6f}, {q[2]:.6f}, {q[3]:.6f}]   # x y z w\n")


def vec(v, fmt=".6f"):
    return "[" + ", ".join(f"{x:{fmt}}" for x in v) + "]"


class TrayTeach(Node):
    def __init__(self):
        super().__init__("tray_teach")
        self.declare_parameter("arm", "left")
        self.arm = str(self.get_parameter("arm").value)
        self.base, self.tool = f"{self.arm}_base_link", f"{self.arm}_link_6"
        self.save_path = os.path.join(CONFIG, f"tray_teach_{self.arm}.captures.npz")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lock = threading.Lock()
        self.tray_msg, self.tray_t, self.status = None, 0.0, "-"
        self.joints = collections.deque(maxlen=300)  # (time, names, angles)
        self.create_subscription(PoseStamped, "/tray/pose", self._on_tray, 10)
        self.create_subscription(String, "/tray/status", lambda m: setattr(self, "status", m.data), 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 50)
        self.caps = []    # touch poses (for the camera orientation) dict: A, C, names, joints, frame
        self.grasps = []  # real grasp poses, same dict

    def _on_tray(self, msg):
        with self.lock:
            self.tray_msg, self.tray_t = msg, time.monotonic()

    def _on_js(self, msg):
        with self.lock:
            self.joints.append((time.monotonic(), list(msg.name), np.array(msg.position, float)))

    # ---------- save / load raw data ----------
    def autosave(self):
        if not self.caps and not self.grasps:
            if os.path.exists(self.save_path):
                os.remove(self.save_path)
            return
        first = (self.caps or self.grasps)[0]
        nj = len(first["joints"])

        def arr(lst, key, shape):
            return np.array([c[key] for c in lst]) if lst else np.zeros(shape)

        np.savez(self.save_path, A=arr(self.caps, "A", (0, 4, 4)), C=arr(self.caps, "C", (0, 4, 4)),
                 joints=arr(self.caps, "joints", (0, nj)), GA=arr(self.grasps, "A", (0, 4, 4)),
                 GC=arr(self.grasps, "C", (0, 4, 4)), Gjoints=arr(self.grasps, "joints", (0, nj)),
                 names=np.array(first["names"]), frame=np.array(first["frame"]))

    def load_saved(self):
        if not os.path.exists(self.save_path):
            return 0
        d = np.load(self.save_path)
        names, frame = [str(n) for n in d["names"]], str(d["frame"])
        self.caps = [{"A": A, "C": C, "names": names, "joints": j, "frame": frame}
                     for A, C, j in zip(d["A"], d["C"], d["joints"])]
        if "GA" in d:
            self.grasps = [{"A": A, "C": C, "names": names, "joints": j, "frame": frame}
                           for A, C, j in zip(d["GA"], d["GC"], d["Gjoints"])]
        return len(self.caps) + len(self.grasps)

    # ---------- new capture ----------
    def arm_still(self, window=0.8, tol=0.002):
        with self.lock:
            now = time.monotonic()
            js = [j for j in self.joints if now - j[0] <= window]
        if len(js) < 3 or js[0][0] > now - window + 0.2:
            return None
        names = js[-1][1]
        pos = np.array([j[2] for j in js if j[1] == names])
        return (names, pos[-1]) if np.ptp(pos, axis=0).max() <= tol else None

    def snapshot(self):
        """Now: dict (A wrist in arm base, C marker in camera, joint angles), or a message saying why it can't be captured yet"""
        with self.lock:
            msg, age = self.tray_msg, time.monotonic() - self.tray_t
        if msg is None or age > 1.0 or self.status != "ok":
            return f"✗ No steady tray seen yet (status {self.status}) — run arm tray and check the camera sees the whole marker"
        still = self.arm_still()
        if still is None:
            return "✗ The arm is still moving (or no /joint_states) — wait until it stops, then try again"
        try:
            A = tf_mat(self.tf_buffer.lookup_transform(self.base, self.tool, Time()))
        except TransformException as exc:
            return f"✗ No TF {self.base} -> {self.tool} ({exc}) — run arm start first"
        return {"A": A, "C": pose_mat(msg), "names": still[0], "joints": still[1], "frame": msg.header.frame_id}

    def capture(self):
        """Capture a touch pose (for the camera orientation) -> result message"""
        snap = self.snapshot()
        if isinstance(snap, str):
            return snap
        A, C = snap["A"], snap["C"]
        warn = ""
        if self.caps:
            dA = np.linalg.norm(A[:3, 3] - self.caps[-1]["A"][:3, 3]) * 1000
            dC = np.linalg.norm(C[:3, 3] - self.caps[-1]["C"][:3, 3]) * 1000
            if dA < SAME_MM and dC > 5:
                warn = (f"\n  ⚠ The wrist barely moved ({dA:.1f} mm) but the tray moved {dC:.0f} mm — is the finger really on the point? "
                        "If not, press u to delete")
            elif dA < SAME_MM and dC < 2:
                warn = "\n  ⚠ Same as the previous touch (tray and arm didn't move) — press u to delete"
        self.caps.append(snap)
        self.autosave()
        _, skipped = tray.same_wrist_touches([c["A"] for c in self.caps], [c["C"] for c in self.caps], SAME_DEG)
        if len(self.caps) - 1 in skipped:
            w, t = skipped[len(self.caps) - 1]
            warn += (f"\n  ⚠ Wrist rotated {w:.1f}° · tray rotated {t:+.1f}° vs the other touches — this one won't be used "
                     "(same wrist orientation: drag only the move arrows · only move the tray) press u to delete and touch again")
        return (f"✓ Touch {len(self.caps)}: marker {np.linalg.norm(C[:3, 3]):.3f} m from the camera · "
                f"wrist ({A[0, 3]:+.3f}, {A[1, 3]:+.3f}, {A[2, 3]:+.3f}) m" + warn)

    def grasp(self):
        """Capture a real grasp pose -> result message"""
        snap = self.snapshot()
        if isinstance(snap, str):
            return snap
        self.grasps.append(snap)
        self.autosave()
        s = self.solve()
        check = "" if isinstance(s, str) or len(self.grasps) < 2 else "\n" + self.grasp_checks(s["R"])[-1]
        return (f"✓ Grasp {len(self.grasps)}: marker {np.linalg.norm(snap['C'][:3, 3]):.3f} m from the camera" + check
                + ("\n  Save with w" if not isinstance(s, str) else f"\n  Can't save yet: {s}"))

    # ---------- calculation ----------
    def solve(self):
        """Camera orientation from the touch poses -> dict, or a message saying what is still missing"""
        n = len(self.caps)
        if n < MIN_TOUCHES:
            return f"{n} touch poses — need at least {MIN_TOUCHES} (same wrist orientation, tray moved in 2 directions)"
        As, Cs = [c["A"] for c in self.caps], [c["C"] for c in self.caps]
        used, skipped = tray.same_wrist_touches(As, Cs, SAME_DEG)
        if len(used) < MIN_TOUCHES:
            return (f"Only {len(used)} touch poses share the same wrist orientation — need at least {MIN_TOUCHES} "
                    "(drag only the move arrows, don't rotate the wrist)")
        R, err, spread, wobble = tray.delta_rotation([As[i] for i in used], [Cs[i] for i in used])
        if spread < 0.3:
            return f"Tray moved in one direction only (spread {spread:.2f}) — move it another way (forward-back or left-right) and touch again"
        return {"R": R, "used": used, "skipped": skipped, "err": err, "spread": spread, "wobble": wobble}

    def grasp_checks(self, R):
        """Grasp poses 2, 3, ... predicted from grasp 1 by the shortcut vs the actually taught ones = the shortcut's real accuracy"""
        if len(self.grasps) < 2:
            return []
        g0, lines = self.grasps[0], []
        for k, g in enumerate(self.grasps[1:], 2):
            T, shift, turn = tray.delta_grasp(R, g0["A"], g0["C"], g["C"])
            miss = 1000 * np.linalg.norm(T[:3, 3] - g["A"][:3, 3])
            wrist = tray.rot_deg(g0["A"][:3, :3], g["A"][:3, :3])
            lines.append(f"    Grasp {k} predicted from grasp 1 (tray moved {1000 * shift:.0f} mm, rotated {turn:+.1f}°): "
                         f"off by {miss:.0f} mm" + (f" · wrist taught at a different orientation ({wrist:.1f}°)" if wrist > SAME_DEG else ""))
        return lines

    def report(self):
        s = self.solve()
        if isinstance(s, str):
            lines = ["  " + s]
        else:
            lines = [f"  Camera orientation from {len(s['used'])} touch poses: spread {s['spread']:.2f} · wobble ±{s['wobble']:.1f}° "
                     f"-> tray moved 5 cm = ~{50 * np.radians(s['wobble']):.0f} mm more hand error"]
            rows = {i: f"    #{i + 1}: {1000 * e:.1f} mm" + ("  ← outlier (touched a different point? d <n> to delete, then touch again)"
                                                          if 1000 * e > GOOD_MM else "")
                    for i, e in zip(s["used"], s["err"])}
            rows.update({j: f"    #{j + 1}: not used (wrist rotated {w:.1f}° · tray rotated {t:+.1f}°)"
                         for j, (w, t) in s["skipped"].items()})
            lines += [rows[i] for i in sorted(rows)]
        lines.append(f"  Real grasp poses: {len(self.grasps)}" + ("" if self.grasps else
                     " — place the tray at its usual position, set the fingers to tray_grip on the tray handle, then press g"))
        if not isinstance(s, str):
            lines += self.grasp_checks(s["R"])
        return "\n".join(lines)

    def write(self):
        s = self.solve()
        if isinstance(s, str):
            return "✗ " + s
        if not self.grasps:
            return "✗ No real grasp pose yet — place the tray at its usual position, set the fingers to tray_grip on the tray handle, then press g first"
        R, rms = s["R"], 1000 * float(np.sqrt(np.mean(s["err"] ** 2)))
        stamp = time.strftime("%Y-%m-%d %H:%M %Z")
        path = os.path.join(CONFIG, f"tray_grasp_{self.arm}.yaml")
        offset = 0.0  # grasp raise set in arm tray-pick (h <cm>) — kept, not reset when saving again
        if os.path.exists(path):
            shutil.copy2(path, path + time.strftime(".bak-%Y%m%d-%H%M%S"))
            with open(path, encoding="utf-8") as f:
                offset = float((yaml.safe_load(f) or {}).get("grasp_offset_up", 0.0))
        up = R @ self.grasps[0]["C"][:3, 2]  # marker z axis (tray floor normal, pointing up) in the arm base
        grasps = "".join(f"  - marker_in_camera:\n{yaml_pose(g['C'], '      ')}"
                         f"    wrist_in_arm:\n{yaml_pose(g['A'], '      ')}"
                         f"    joints: {vec(g['joints'], '.5f')}\n"
                         for g in self.grasps)
        with open(path, "w", encoding="utf-8") as f:
            f.write(
                f"# Tray handle grasp poses for the {self.arm} arm — tray_teach {stamp}, shortcut method ({len(self.grasps)} grasp poses · "
                f"camera orientation from {len(s['used'])} touch poses, RMS error {rms:.1f} mm, wobble ±{s['wobble']:.1f}°)\n"
                "# When picking (tray.delta_grasp): take the pose whose marker_in_camera is nearest the seen marker, then\n"
                "#   wrist = wrist_in_arm shifted by camera_rotation · (seen marker − marker_in_camera), wrist keeps its orientation\n"
                "# Camera position unknown -> tray rotation not compensated: further than max_shift_m or rotated over max_turn_deg = no pick\n"
                "method: delta\n"
                f"arm_frame: {self.base}\ntool_frame: {self.tool}\ncamera_frame: {self.grasps[0]['frame']}\n"
                f"camera_rotation: {vec(hand_eye.mat_to_quat(R))}   # x y z w — camera orientation (camera_frame) in the arm base\n"
                f"table_up: {vec(up, '.5f')}   # tray floor normal, pointing up, in the arm base — direction to move the hand onto/off the handle\n"
                f"max_shift_m: {MAX_SHIFT}\nmax_turn_deg: {MAX_TURN}\n"
                f"touch_rms_mm: {rms:.2f}\nrotation_wobble_deg: {s['wobble']:.2f}\n"
                f"grasp_offset_up: {offset:.4f}   # m grasp point raised from the taught pose, normal to the tray floor (arm tray-pick: h <cm>)\n"
                f"joint_names: [{', '.join(self.grasps[0]['names'])}]\ngrasps:\n{grasps}")
        return (f"✓ Saved ({len(self.grasps)} grasp poses · camera orientation from {len(s['used'])} touch poses)\n  {path}\n"
                f"  Works when the tray is within {100 * MAX_SHIFT:.0f} cm of a taught grasp and rotated no more than {MAX_TURN:.0f}°"
                + (f"\n  Grasp point still raised {100 * offset:+.1f} cm as set before (if the new grasp height is right: arm tray-pick, then h 0)"
                   if offset else ""))


def main():
    rclpy.init()
    node = TrayTeach()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    print(f"Tray pick teaching (shortcut), {node.arm} arm\n"
          f"Step 1 ({MIN_TOUCHES}-6 times): jog so the same finger point touches the same tray point -> arm still -> Enter\n"
          "  Same wrist orientation every time (drag only the move arrows) · between touches move the tray 3-7 cm in 2 directions, don't rotate it\n"
          "Step 2 (1 or more): tray at its usual position, fingers in tray_grip gripping the tray handle -> g\n"
          "Commands: Enter touch · u / d <n> delete touch · g grasp · gu delete last grasp · l list · w save · q quit")
    k = node.load_saved()
    if k:
        print(f"  Loaded from last time: {len(node.caps)} touch poses · {len(node.grasps)} grasp poses ({node.save_path})")
        print(node.report())
    try:
        while True:
            cmd = input(f"[touch {len(node.caps)} · grasp {len(node.grasps)}] > ").strip().lower()
            if cmd == "q":
                break
            if cmd == "":
                print(node.capture())
                if len(node.caps) >= MIN_TOUCHES:
                    print(node.report())
            elif cmd == "u" or cmd.startswith("d "):
                k = len(node.caps) if cmd == "u" else int(cmd[2:]) if cmd[2:].strip().isdigit() else -1
                if 1 <= k <= len(node.caps):
                    node.caps.pop(k - 1)
                    node.autosave()
                    print(f"  Deleted touch {k}, {len(node.caps)} left")
                    if len(node.caps) >= MIN_TOUCHES:
                        print(node.report())
                else:
                    print("  No such touch (d followed by the touch number, e.g. d 2)")
            elif cmd == "g":
                print(node.grasp())
            elif cmd == "gu":
                if node.grasps:
                    node.grasps.pop()
                    node.autosave()
                    print(f"  Deleted the last grasp pose, {len(node.grasps)} left")
                else:
                    print("  No grasp poses yet")
            elif cmd == "l":
                print(node.report())
            elif cmd == "w":
                print(node.write())
            else:
                print("  Enter touch · u / d <n> delete touch · g grasp · gu delete last grasp · l list · w save · q quit")
    except (KeyboardInterrupt, EOFError):
        print()
    finally:  # stop the receiver (other thread) before destroying the node — otherwise you get "exception was never retrieved"
        ex.shutdown(timeout_sec=2.0)
        spin.join(timeout=2.0)
        ex.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
