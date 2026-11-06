"""Table surface from depth + position of objects on the table without needing depth on the object itself — no ROS needed (testable on a PC)

For objects closer than the depth minimum range (~55-60 cm), which is the area the arm can reach:
- table surface = the flat plane most depth points lie on that "faces up" toward the camera (not a wall) — the table is flat all over,
  so measuring the far part with depth also gives the near part that depth can't measure
- object on the table: the ray from the camera through the bottom-center of the YOLO box (front bottom of the object) hits the table = start point, then model the object as
  an upright cylinder on the table and find the base position, radius and height whose image projection matches the YOLO box
Everything is in the camera optical frame (X right, Y down, Z forward), in meters
"""
import cv2
import numpy as np


def rays(uv, K, D):
    """Pixels (Nx2) -> ray directions from the camera (Nx3, z = 1) after lens undistortion"""
    xy = cv2.undistortPoints(np.asarray(uv, np.float64).reshape(-1, 1, 2), K, D).reshape(-1, 2)
    return np.column_stack([xy, np.ones(len(xy))])


def fit_table(points, tol=0.008, iters=200, min_up=0.3, rng=None):
    """3D points (Nx3) -> (n, d, fraction of points on the table) with n·X = d and n pointing up from the table toward the camera — or None

    Only counts planes that face up (n_y < -min_up — the optical frame Y axis points down), so walls or object sides are never chosen"""
    if len(points) < 200:
        return None
    rng = rng if rng is not None else np.random.default_rng()
    best, best_n = None, 0
    for a, b, c in points[rng.integers(0, len(points), (iters, 3))]:
        n = np.cross(b - a, c - a)
        nn = np.linalg.norm(n)
        if nn < 1e-9:
            continue
        n /= nn
        if n @ a > 0:          # make it point toward the camera (camera is at the origin)
            n = -n
        if n[1] > -min_up:     # not facing up = wall / object side
            continue
        cnt = np.count_nonzero(np.abs((points - a) @ n) < tol)
        if cnt > best_n:
            best, best_n = (n, a), cnt
    if best is None or best_n < max(200, 0.2 * len(points)):
        return None
    n, a = best
    inl = points[np.abs((points - a) @ n) < tol]
    c = inl.mean(0)
    n = np.linalg.svd(inl - c)[2][2]
    if n @ c > 0:
        n = -n
    return n, float(n @ c), len(inl) / len(points)


def hit(ray, plane):
    """Point where the ray hits the plane, or None (parallel / behind the camera)"""
    n, d = plane[0], plane[1]
    den = n @ ray
    if abs(den) < 1e-6 or d / den <= 0:
        return None
    return ray * (d / den)


def _cylinder_box(B, r, h, n, e1, e2, K, D):
    """Image box (x1, y1, x2, y2) of an upright cylinder on the table: base center at B, radius r, height h"""
    th = np.linspace(0, 2 * np.pi, 36, endpoint=False)
    ring = np.outer(np.cos(th), e1) + np.outer(np.sin(th), e2)
    pts = np.vstack([B + r * ring, B + r * ring + h * n])
    uv = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)
    return np.array([uv[:, 0].min(), uv[:, 1].min(), uv[:, 0].max(), uv[:, 1].max()])


def object_on_table(box, K, D, plane, img_w, img_h, margin=2):
    """Object standing on the table -> (object center at half height, width, height) or None

    Models the object as an upright cylinder on the table, then finds base position (2) + radius + height whose image projection best matches
    the YOLO box (4 box sides = 4 equations) — a simple fit straight from the box corners, can be off by 1-4 cm because the top of an object
    closer to the camera looks wider and leans sideways with perspective
    None when the object bottom is past the bottom image edge (its contact point on the table is not visible) or the ray misses the table"""
    x1, y1, x2, y2 = box
    if y2 >= img_h - margin:
        return None
    n = plane[0]
    front = hit(rays([((x1 + x2) / 2, y2)], K, D)[0], plane)
    if front is None:
        return None
    e1 = front - (front @ n) * n               # direction away from the camera along the table
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    use = np.array([x1 > margin, y1 > margin, x2 < img_w - margin, True])  # sides touching the image edge can't be used
    obs = np.array(box, float)
    r0 = float(np.clip((x2 - x1) / K[0, 0] * front[2] / 2 * 0.8, 0.01, 0.10))
    x = np.array([r0, 0.0, r0, 0.1])           # base offset from the front edge (back, sideways), radius, height

    def residual(v):
        return (_cylinder_box(front + v[0] * e1 + v[1] * e2, v[2], v[3], n, e1, e2, K, D) - obs)[use]

    lam = 1e-3
    f = residual(x)
    for _ in range(40):
        J = np.column_stack([(residual(x + dx) - f) / 1e-4 for dx in np.eye(4) * 1e-4])
        A = J.T @ J
        step = np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-9), -J.T @ f)
        x_new = x + step
        x_new[2] = np.clip(x_new[2], 0.005, 0.15)
        x_new[3] = np.clip(x_new[3], 0.01, 0.6)
        f_new = residual(x_new)
        if f_new @ f_new < f @ f:
            x, f, lam = x_new, f_new, lam * 0.3
            if np.linalg.norm(step) < 1e-6:
                break
        else:
            lam *= 10
    base = front + x[0] * e1 + x[1] * e2
    return base + n * x[3] / 2, 2 * float(x[2]), float(x[3])
