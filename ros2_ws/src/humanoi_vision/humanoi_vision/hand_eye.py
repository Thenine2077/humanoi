"""Math for hand-eye calibration with a fixed camera (eye-to-hand) from 3D points — no ROS needed (testable on a PC)

The marker is attached to the hand; marker position in the arm base frame = R_i m + t_i
  (R_i, t_i = pose of the arm tip link from TF · m = where the marker sits on the hand, in the arm tip frame — not needed in advance)
The camera measures the marker position p_i (camera frame) -> find R, t (camera frame -> arm base) and m that make
  R p_i + t as close as possible to R_i m + t_i (least squares)
"""
import numpy as np


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def exp_so3(w):
    """Rotation vector -> rotation matrix (Rodrigues)"""
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3) + skew(w)
    k = skew(w / th)
    return np.eye(3) + np.sin(th) * k + (1 - np.cos(th)) * k @ k


def kabsch(P, Q):
    """R, t that make R P + t as close as possible to Q (P, Q: Nx3)"""
    cp, cq = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((P - cp).T @ (Q - cq))
    R = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    return R, cq - R @ cp


def marker_in_base(Rs, ts, m):
    return np.einsum("nij,j->ni", Rs, m) + ts


def _linear_guess(P, Rs, ts):
    """Linear initial guess: treat R as a free 9-value matrix + t + m (15 unknowns), then force R to be a true rotation"""
    n = len(P)
    A = np.zeros((3 * n, 15))
    for i in range(n):
        for r in range(3):
            A[3 * i + r, 3 * r:3 * r + 3] = P[i]
            A[3 * i + r, 9 + r] = 1.0
            A[3 * i + r, 12:15] = -Rs[i][r]
    x = np.linalg.lstsq(A, ts.reshape(-1), rcond=None)[0]
    U, _, Vt = np.linalg.svd(x[:9].reshape(3, 3))
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    return R, x[12:15]


def _refine(R, m, P, Rs, ts, iters=100):
    """Gauss-Newton over (rotation 3, translation 3, marker position 3)"""
    R, t = kabsch(P, marker_in_base(Rs, ts, m))
    n = len(P)
    for _ in range(iters):
        RP = P @ R.T
        r = (RP + t - marker_in_base(Rs, ts, m)).reshape(-1)
        J = np.zeros((3 * n, 9))
        for i in range(n):
            J[3 * i:3 * i + 3, 0:3] = -skew(RP[i])    # R <- exp(d) R  =>  d(R p) = -[R p]x d
            J[3 * i:3 * i + 3, 3:6] = np.eye(3)
            J[3 * i:3 * i + 3, 6:9] = -Rs[i]
        d = np.linalg.lstsq(J, -r, rcond=None)[0]
        R, t, m = exp_so3(d[:3]) @ R, t + d[3:6], m + d[6:9]
        if np.linalg.norm(d) < 1e-10:
            break
    res = np.linalg.norm(P @ R.T + t - marker_in_base(Rs, ts, m), axis=1)
    return R, t, m, res


def solve(P, Rs, ts):
    """P: marker in the camera frame (Nx3) · Rs, ts: arm tip poses in the base frame (Nx3x3, Nx3)
    Returns R, t (camera -> base: X_base = R X_camera + t), m (marker in the arm tip frame), error of each pose (m)"""
    P, Rs, ts = np.asarray(P, float), np.asarray(Rs, float), np.asarray(ts, float)
    best = None
    # Two starts (linear / assume the marker is exactly at the arm tip), keep the one with less error — avoids local minima
    for R0, m0 in (_linear_guess(P, Rs, ts), (None, np.zeros(3))):
        if R0 is None:
            R0, _ = kabsch(P, ts)
        out = _refine(R0, m0, P, Rs, ts)
        if best is None or np.sqrt(np.mean(out[3] ** 2)) < np.sqrt(np.mean(best[3] ** 2)):
            best = out
    return best


def spread(Rs, ts):
    """Pose variety: (narrowest position spread along the principal axes m, largest wrist angle difference deg)
    Positions all on a line -> camera rotation can't be solved · wrist barely rotates -> marker position on the hand can't be found"""
    ts = np.asarray(ts, float)
    ev = np.linalg.eigvalsh(np.cov(ts.T)) if len(ts) > 2 else np.zeros(3)
    ang = max((np.degrees(np.arccos(np.clip((np.trace(a.T @ b) - 1) / 2, -1, 1)))
               for i, a in enumerate(Rs) for b in Rs[i + 1:]), default=0.0)
    return float(2 * np.sqrt(max(ev[1], 0))), float(ang)


def mat_to_quat(R):
    """Rotation matrix -> (x, y, z, w)"""
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    x = np.copysign(x, R[2, 1] - R[1, 2])
    y = np.copysign(y, R[0, 2] - R[2, 0])
    z = np.copysign(z, R[1, 0] - R[0, 1])
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def quat_to_mat(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
