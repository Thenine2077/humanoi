"""Tray position from an ArUco marker stuck in the middle of the tray floor — pure math, no ROS (testable on a PC)

Marker frame (as in SOLVEPNP_IPPE_SQUARE / ArUco): origin at the marker centre, x = marker's right, y = marker's top
(top edge of the paper), z = normal to the tray floor, pointing up towards the camera · units: metres
"""
import cv2
import numpy as np

from humanoi_vision.hand_eye import mat_to_quat, quat_to_mat


def object_points(size):
    """The 4 marker corners in the marker frame, in the order ArUco returns them (top-left, top-right, bottom-right, bottom-left)"""
    s = size / 2
    return np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)


def marker_pose(corners, K, D, size):
    """Marker corners in the image (4x2 px) -> (R, t, reprojection error px) of the marker in the camera (optical) frame"""
    c = np.asarray(corners, np.float64).reshape(4, 2)
    obj = object_points(size)
    ok, rvec, tvec = cv2.solvePnP(obj, c, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    err = float(np.linalg.norm(proj.reshape(4, 2) - c, axis=1).mean())
    return cv2.Rodrigues(rvec)[0], tvec.ravel(), err


def facing_camera(R, t, max_tilt_deg=70.0):
    """The marker faces the camera enough (viewed too obliquely = the PnP orientation is inaccurate)"""
    n = R[:, 2]
    view = -np.asarray(t, float) / np.linalg.norm(t)
    return float(n @ view) >= np.cos(np.radians(max_tilt_deg))


def average_pose(Rs, ts, reject_mm=10.0):
    """Average several frames, dropping frames whose position is more than reject_mm from the median

    -> (R, t, position spread mm (max distance from the mean), number of frames used) or None if no frames
    """
    if not len(ts):
        return None
    ts = np.asarray(ts, float)
    med = np.median(ts, axis=0)
    keep = np.linalg.norm(ts - med, axis=1) * 1000 <= reject_mm
    if not keep.any():
        return None
    t = ts[keep].mean(0)
    qs = np.array([mat_to_quat(R) for R, k in zip(Rs, keep) if k])
    qs *= np.sign(qs @ qs[0])[:, None]  # q and -q are the same rotation — put them on the same side before averaging
    q = qs.mean(0)
    q /= np.linalg.norm(q)
    spread = float(np.linalg.norm(ts[keep] - t, axis=1).max() * 1000)
    return quat_to_mat(*q), t, spread, int(keep.sum())


def mat(R, t):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    return mat(R.T, -R.T @ t)


def log_so3(R):
    """Rotation matrix -> rotation vector (axis × angle rad)"""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    th = np.arccos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-9:
        return w / 2
    if np.pi - th < 1e-6:  # near 180°: take the axis from the largest column of (R + I) / 2
        B = (R + np.eye(3)) / 2
        a = B[:, np.argmax(np.diag(B))]
        return th * a / np.linalg.norm(a)
    return th * w / (2 * np.sin(th))


def exp_so3(w):
    th = np.linalg.norm(w)
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if th < 1e-12:
        return np.eye(3) + K
    K /= th
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


ANGLE_WEIGHT = 0.10  # m per rad — 1 rad of angle error counts as 10 cm of position error (about finger-to-wrist distance)


def _apply(T, x):
    """Nudge T by a small x (rotvec 3 + translation 3)"""
    return mat(exp_so3(x[:3]) @ T[:3, :3], T[:3, 3] + x[3:])


def grasp_residuals(X, Y, As, Cs):
    """Predicted grasp pose X·C·Y vs the actually taught A -> (position error m, angle error rad) per sample"""
    pos, ang = [], []
    for A, C in zip(As, Cs):
        P = X @ C @ Y
        pos.append(np.linalg.norm(P[:3, 3] - A[:3, 3]))
        ang.append(np.linalg.norm(log_so3(A[:3, :3].T @ P[:3, :3])))
    return np.array(pos), np.array(ang)


def solve_grasp_camera(As, Cs, iters=60):
    """Tray grasps taught at several positions -> camera vs arm X (arm base <- camera) and grasp vs marker Y (marker <- wrist)

    As = wrist pose (link_6) in the arm base frame while grasping the tray handle (4x4) · Cs = marker in the camera frame then (4x4)
    Relation A = X · C · Y (solvable when the tray is moved in 2 directions and/or rotated enough)
    Starts from position matching (Kabsch marker -> wrist), then Gauss-Newton on all 12 values
    -> (X, Y, position error per sample m, angle error per sample rad, data sufficiency score (0..1))
    """
    As, Cs = [np.asarray(a, float) for a in As], [np.asarray(c, float) for c in Cs]
    P = np.array([C[:3, 3] for C in Cs])
    Q = np.array([A[:3, 3] for A in As])
    # enough data? the marker must move in more than one direction (2nd singular value vs the 1st)
    sv = np.linalg.svd(P - P.mean(0), compute_uv=False)
    spread_ok = float(sv[1] / sv[0]) if sv[0] > 1e-9 else 0.0
    R0 = _kabsch(P, Q)
    X = mat(R0, Q.mean(0) - R0 @ P.mean(0))
    Ys = [inv(C) @ inv(X) @ A for A, C in zip(As, Cs)]
    qs = np.array([mat_to_quat(Y[:3, :3]) for Y in Ys])
    qs *= np.sign(qs @ qs[0])[:, None]
    q = qs.mean(0)
    Y = mat(quat_to_mat(*(q / np.linalg.norm(q))), np.mean([Y[:3, 3] for Y in Ys], axis=0))

    def res(X, Y):
        out = []
        for A, C in zip(As, Cs):
            Pr = X @ C @ Y
            out += list(Pr[:3, 3] - A[:3, 3])
            out += list(ANGLE_WEIGHT * log_so3(A[:3, :3].T @ Pr[:3, :3]))
        return np.array(out)

    lam = 1e-3
    r = res(X, Y)
    for _ in range(iters):
        J = np.zeros((len(r), 12))
        for k in range(12):
            d = np.zeros(12)
            d[k] = 1e-6
            J[:, k] = (res(_apply(X, d[:6]), _apply(Y, d[6:])) - r) / 1e-6
        step = -np.linalg.solve(J.T @ J + lam * np.eye(12), J.T @ r)
        Xn, Yn = _apply(X, step[:6]), _apply(Y, step[6:])
        rn = res(Xn, Yn)
        if rn @ rn < r @ r:
            X, Y, r, lam = Xn, Yn, rn, lam * 0.3
            if np.linalg.norm(step) < 1e-9:
                break
        else:
            lam *= 10
    pos, ang = grasp_residuals(X, Y, As, Cs)
    return X, Y, pos, ang, spread_ok


def solve_contact_point(As, Cs, iters=80, p_prior=None, prior_sigma=0.05):
    """Tray grasps taught several times; the wrist tilt may differ — only "a point on the finger" must touch
    "the same point on the tray handle" every time

    Finger point p (wrist frame link_6) = handle point q (marker frame) every time:  A·p = X·C·q
    Unknowns X (arm base <- camera, 6 values), p (3), q (3) = 12 values · each sample gives 3 equations -> needs >= 5
    Different wrist tilts = p is solvable, different tray rotations = q is solvable (no rotation: q and the camera
    position can't be separated — no effect if the tray is placed straight as when taught)
    p_prior = approximate touch point on the finger (real hand size), added as a soft constraint ±prior_sigma — data
    with little rotation then can't push p metres away (with enough rotation the data outweighs it)
    -> (X, p, q, error per sample m, spread 0..1)
    """
    As, Cs = [np.asarray(a, float) for a in As], [np.asarray(c, float) for c in Cs]
    P = np.array([C[:3, 3] for C in Cs])
    Q = np.array([A[:3, 3] for A in As])
    sv = np.linalg.svd(P - P.mean(0), compute_uv=False)
    spread_ok = float(sv[1] / sv[0]) if sv[0] > 1e-9 else 0.0
    R = _kabsch(P, Q)
    p0 = np.zeros(3) if p_prior is None else np.asarray(p_prior, float)
    x = np.concatenate([np.zeros(3), Q.mean(0) - R @ P.mean(0), p0, np.zeros(3)])  # rotvec correction of R, t, p, q
    R0 = R
    w_prior = 0.0 if p_prior is None else 0.003 / prior_sigma  # off from p_prior by sigma = 3 mm of error

    def res(x):
        Rx = exp_so3(x[:3]) @ R0
        t, p, q = x[3:6], x[6:9], x[9:12]
        return np.concatenate([Rx @ (C[:3, :3] @ q + C[:3, 3]) + t - (A[:3, :3] @ p + A[:3, 3])
                               for A, C in zip(As, Cs)] + [w_prior * (p - p0)])

    lam, r = 1e-3, res(x)
    for _ in range(iters):
        J = np.zeros((len(r), 12))
        for k in range(12):
            d = np.zeros(12)
            d[k] = 1e-6
            J[:, k] = (res(x + d) - r) / 1e-6
        step = -np.linalg.solve(J.T @ J + lam * np.eye(12), J.T @ r)
        rn = res(x + step)
        if rn @ rn < r @ r:
            x, r, lam = x + step, rn, lam * 0.3
            if np.linalg.norm(step) < 1e-10:
                break
        else:
            lam *= 10
    X = mat(exp_so3(x[:3]) @ R0, x[3:6])
    err = np.linalg.norm(r[:3 * len(As)].reshape(-1, 3), axis=1)
    return X, x[6:9], x[9:12], err, spread_ok


def rot_deg(R_a, R_b):
    """Rotation difference between two poses in degrees (all axes combined)"""
    return float(np.degrees(np.linalg.norm(log_so3(np.asarray(R_a).T @ np.asarray(R_b)))))


def same_wrist_touches(As, Cs, tol_deg=3.0):
    """Touch poses usable by the shortcut: same wrist orientation and tray not rotated (moved only) — picks the largest group

    -> (indices used, {unused index: (wrist rotation deg, tray rotation deg) relative to the group})
    """
    As, Cs = [np.asarray(a, float) for a in As], [np.asarray(c, float) for c in Cs]

    def diff(i, j):
        return rot_deg(As[i][:3, :3], As[j][:3, :3]), turn_deg(Cs[i][:3, :3], Cs[j][:3, :3])

    def ok(i, j):
        w, t = diff(i, j)
        return w <= tol_deg and abs(t) <= tol_deg

    n = len(As)
    ref = max(range(n), key=lambda i: (sum(ok(i, j) for j in range(n)), -i))
    used = [j for j in range(n) if ok(ref, j)]
    return used, {j: diff(ref, j) for j in range(n) if j not in used}


def _kabsch(P, Q):
    """Rotation R such that Q - mean ≈ R · (P - mean)"""
    U, _, Vt = np.linalg.svd((P - P.mean(0)).T @ (Q - Q.mean(0)))
    return Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T


def delta_rotation(As, Cs):
    """Shortcut: touch poses with the same wrist orientation every time (tray moved only) -> camera orientation
    vs the arm R (arm base <- camera)

    Same wrist orientation + same touch point: wrist shift = R · marker shift (no need to know the camera position
    or the touch point on the finger)
    -> (R, error per sample m, spread 0..1, how many degrees R wobbles leaving out one sample at a time
    (nan if fewer than 4 samples))
    """
    P = np.array([np.asarray(C, float)[:3, 3] for C in Cs])
    Q = np.array([np.asarray(A, float)[:3, 3] for A in As])
    sv = np.linalg.svd(P - P.mean(0), compute_uv=False)
    spread_ok = float(sv[1] / sv[0]) if sv[0] > 1e-9 else 0.0
    R = _kabsch(P, Q)
    err = np.linalg.norm((Q - Q.mean(0)) - (P - P.mean(0)) @ R.T, axis=1)
    keep = [np.arange(len(P)) != i for i in range(len(P))]
    wobble = max(rot_deg(R, _kabsch(P[k], Q[k])) for k in keep) if len(P) >= 4 else float("nan")
    return R, err, spread_ok, wobble


def delta_grasp(R, A_grasp, C_grasp, C_new):
    """Shortcut: shift the taught grasp pose (wrist A when the marker was at C) by the marker's shift — wrist keeps
    its orientation. Tray rotation θ is not compensated: the tray handle (~13 cm from the marker) is off by ~θ·13 cm
    -> (target wrist 4x4, tray shift m, tray rotation deg)"""
    d = R @ (np.asarray(C_new, float)[:3, 3] - np.asarray(C_grasp, float)[:3, 3])
    T = np.array(A_grasp, float)
    T[:3, 3] += d
    return T, float(np.linalg.norm(d)), turn_deg(np.asarray(C_grasp)[:3, :3], np.asarray(C_new)[:3, :3])


def nearest_grasp(Cs, Gs, C_new):
    """The taught grasp pose whose tray was placed nearest the new position (Gs = wrist pose vs marker per sample)
    -> wrist = X·C_new·G"""
    d = [np.linalg.norm(C[:3, 3] - C_new[:3, 3]) + 0.1 * np.linalg.norm(log_so3(C[:3, :3].T @ C_new[:3, :3]))
         for C in Cs]
    return Gs[int(np.argmin(d))], int(np.argmin(d))


def turn_deg(R_a, R_b):
    """Tray rotation difference in degrees about the tray floor normal (marker z) — how skewed it is vs when taught"""
    x_b = R_a.T @ R_b[:, 0]  # x axis of b in marker frame a
    return float(np.degrees(np.arctan2(x_b[1], x_b[0])))
