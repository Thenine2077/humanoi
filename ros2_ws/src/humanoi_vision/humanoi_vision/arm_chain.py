"""Arm joint chain from the URDF (robot_description) — FK / IK / motion timing in pure numpy (testable on a PC)

Uses the same model as the arm system (including the zero offsets link_N_raw -> link_N and the limits shifted to match the board)
so MoveIt is not needed when picking
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

from humanoi_vision import tray

ANGLE_WEIGHT = 0.1  # m per rad — 1 rad of angle error counts as 10 cm of position error (wrist to fingertip distance)


def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


class Chain:
    """Joints from base to tip per the URDF — q = revolute joint angles ordered from base to tip (rad)"""

    def __init__(self, urdf_xml, base, tip):
        root = ET.fromstring(urdf_xml)
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        segs, link = [], tip
        while link != base:
            j = by_child.get(link)
            if j is None:
                raise ValueError(f"URDF has no joint chain {base} -> {tip} (broken at {link})")
            o = j.find("origin")
            xyz = [float(v) for v in ((o.get("xyz") if o is not None else None) or "0 0 0").split()]
            rpy = [float(v) for v in ((o.get("rpy") if o is not None else None) or "0 0 0").split()]
            axis = None
            if j.get("type") in ("revolute", "continuous"):
                axis = np.array([float(v) for v in j.find("axis").get("xyz").split()])
                lim = j.find("limit")
                lo, hi = ((float(lim.get("lower")), float(lim.get("upper"))) if lim is not None
                          else (-math.pi, math.pi))
            elif j.get("type") != "fixed":
                raise ValueError(f"Joint {j.get('name')} has type {j.get('type')} — only revolute/fixed are supported")
            segs.append((j.get("name"), tray.mat(rpy_mat(*rpy), xyz), axis, (lo, hi) if axis is not None else None))
            link = j.find("parent").get("link")
        self.segs = segs[::-1]
        self.joints = [s[0] for s in self.segs if s[2] is not None]
        self.lower = np.array([s[3][0] for s in self.segs if s[2] is not None])
        self.upper = np.array([s[3][1] for s in self.segs if s[2] is not None])

    def fk(self, q):
        T, k = np.eye(4), 0
        for _, origin, axis, _ in self.segs:
            T = T @ origin
            if axis is not None:
                T = T @ tray.mat(tray.exp_so3(axis * q[k]), [0, 0, 0])
                k += 1
        return T

    def pose_error(self, T, target):
        """(position error m, angle error rad) — for checking IK results"""
        return (float(np.linalg.norm(target[:3, 3] - T[:3, 3])),
                float(np.linalg.norm(tray.log_so3(target[:3, :3] @ T[:3, :3].T))))

    def ik(self, target, seed, iters=300, tol_pos=2e-4, tol_rot=2e-3):
        """Joint pose that brings the chain tip to target (4x4 in the base frame), searching from seed — damped least squares within limits
        -> (q, position error m, angle error rad) · the result stays near seed (no jump to a flipped pose) because it searches from seed in small steps"""
        q = np.clip(np.array(seed, float), self.lower, self.upper)

        def err(q):
            T = self.fk(q)
            return np.concatenate([target[:3, 3] - T[:3, 3],
                                   ANGLE_WEIGHT * tray.log_so3(target[:3, :3] @ T[:3, :3].T)])

        lam = 0.01
        e = err(q)
        for _ in range(iters):
            if np.linalg.norm(e[:3]) < tol_pos and np.linalg.norm(e[3:]) / ANGLE_WEIGHT < tol_rot:
                break
            J = np.zeros((6, len(q)))
            for k in range(len(q)):
                d = np.zeros(len(q))
                d[k] = 1e-6
                J[:, k] = (e - err(q + d)) / 1e-6  # e shrinks as we approach the target -> J = -de/dq
            step = J.T @ np.linalg.solve(J @ J.T + lam * lam * np.eye(6), e)
            step = np.clip(step, -0.2, 0.2)  # at most ~11° per step, so it can't jump to another pose
            qn = np.clip(q + step, self.lower, self.upper)
            en = err(qn)
            if en @ en < e @ e:
                q, e, lam = qn, en, max(lam * 0.5, 1e-4)
            else:
                lam *= 4
                if lam > 10:
                    break
        pos, rot = self.pose_error(self.fk(q), target)
        return q, pos, rot

    def line(self, start_q, T_from, T_to, step_m=0.005, partial=False):
        """Chain tip moves in a straight line from T_from to T_to (same orientation all the way) — IK every ~step_m from the previous point
        Splits into n = round(distance / step_m) equal segments -> [q at every point] (n points, start point not included)
        Can't get there (out of reach / joint limit / joint jump): raise ValueError, or with partial=True return as far as it got"""
        n = max(1, int(round(np.linalg.norm(T_to[:3, 3] - T_from[:3, 3]) / step_m)))
        qs, q = [], np.array(start_q, float)
        for k in range(1, n + 1):
            T = T_from.copy()
            T[:3, 3] = T_from[:3, 3] + (T_to[:3, 3] - T_from[:3, 3]) * k / n
            qn, pos, rot = self.ik(T, q)
            why = None
            if pos > 1e-3 or rot > math.radians(0.5):
                at = [f"J{i + 1}" for i in range(len(qn))
                      if qn[i] <= self.lower[i] + 1e-4 or qn[i] >= self.upper[i] - 1e-4]
                why = (f"Arm can't reach point {k}/{n} of the straight line (off by {1000 * pos:.1f} mm {math.degrees(rot):.1f}°) — "
                       + (f"{', '.join(at)} at limit" if at else "out of arm reach"))
            elif np.max(np.abs(qn - q)) > math.radians(8):
                why = (f"Joint jump of {math.degrees(np.max(np.abs(qn - q))):.0f}° mid-line (point {k}/{n}) — "
                       "arm configuration flips, stopping")
            if why:
                if partial:
                    self.line_stop = why
                    return qs
                raise ValueError(why)
            qs.append(qn)
            q = qn
        self.line_stop = None
        return qs


def timed_path(waypoints, speed, accel, dt=0.1):
    """Timing through every joint waypoint in order: accelerate -> constant speed -> brake (the joint that moves most stays within speed rad/s)
    Like ar_program.programs.trapezoid but through many points (e.g. a straight line solved with IK) — first point = current pose
    -> [(t, positions, velocities)] start point not included · last point has velocity 0"""
    P = np.array(waypoints, float)
    seg = np.max(np.abs(np.diff(P, axis=0)), axis=1) if len(P) > 1 else np.zeros(0)
    s_at = np.concatenate([[0.0], np.cumsum(seg)])
    dist = float(s_at[-1])
    if dist < 1e-9:
        return [(dt, list(P[-1]), [0.0] * P.shape[1])]
    v, a = speed, accel
    if dist >= v * v / a:
        t_acc = v / a
        total = 2 * t_acc + (dist - v * v / a) / v
    else:
        t_acc = math.sqrt(dist / a)
        v = a * t_acc
        total = 2 * t_acc

    def s_of(t):
        if t < t_acc:
            return 0.5 * a * t * t
        if t < total - t_acc:
            return 0.5 * a * t_acc * t_acc + v * (t - t_acc)
        r = total - t
        return dist - 0.5 * a * r * r

    def q_of(s):
        k = int(np.clip(np.searchsorted(s_at, s, side="right") - 1, 0, len(seg) - 1))
        f = 0.0 if seg[k] < 1e-12 else (s - s_at[k]) / seg[k]
        return P[k] + (P[k + 1] - P[k]) * min(max(f, 0.0), 1.0)

    out, prev_q, prev_t = [], P[0], 0.0
    for i in range(1, int(math.ceil(total / dt)) + 1):
        t = min(i * dt, total)
        q = q_of(min(s_of(t), dist))
        out.append((t, q, (q - prev_q) / max(t - prev_t, 1e-9)))
        prev_q, prev_t = q, t
    out[-1] = (out[-1][0], P[-1], np.zeros(P.shape[1]))
    return [(t, [float(x) for x in q], [float(x) for x in vel]) for t, q, vel in out]
