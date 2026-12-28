"""Look through walls, roof and ducts: near plane of the viewport camera while the car stands in a building. Pure functions.

Only the viewport camera's own near plane changes. No object is hidden, so RTX sensors, recordings and physics are not affected."""
from __future__ import annotations

import math
from typing import Sequence, Tuple

DEFAULT_NEAR_M = 0.01
CAR_CENTRE_Z_M, CAR_RADIUS_M = 1.06, 3.2                  # ball around the whole car (half diagonal 3.0 m), its middle above base_link
Box = Tuple[Sequence[float], Sequence[float]]                # (min, max)


def inside(p, box: Box) -> bool:
    return all(box[0][k] <= p[k] <= box[1][k] for k in range(3))


def overlay_projection(p: Sequence[float], near: float = DEFAULT_NEAR_M) -> list:
    """The same projection (16 numbers, row vectors) with the normal near plane, for markers and lines drawn over the picture: position on the screen unchanged,
    only the depth differs. Otherwise the near cut also removes the markers nearest to the camera. An orthographic projection is returned unchanged."""
    q = list(p)
    if abs(q[11] + 1.0) < 1e-6:                             # perspective: depth = (q10 * z + q14) / -z
        q[10], q[14] = -1.0, -2.0 * near
    return q


def near_plane(eye, forward, car_centre, car_radius: float, boxes: Sequence[Box]) -> float:
    """Everything nearer than the car is cut away if the car is in a building (box), from outside and from inside. Otherwise the normal near plane."""
    if not any(inside(car_centre, b) for b in boxes):
        return DEFAULT_NEAR_M
    n = math.sqrt(sum(v * v for v in forward)) or 1.0
    depth = sum((c - e) * f / n for c, e, f in zip(car_centre, eye, forward))
    return max(DEFAULT_NEAR_M, depth - car_radius)



# Q2 (owner 2026-12-26): omni.ui.scene does not cut a line at the camera's near plane, so guide points behind the camera
# were drawn mirrored (LMS5xx, MLXS) or the whole line was dropped (microScan3, XT32). ui/view_controls.GuideClip cuts.
CUT_MU = 1e-3                     # the cut: just in front of the overlay's near plane (depth -0.999 on the screen)
Plane = Tuple[float, float, float, float]


def cut_plane(view: Sequence[float], proj: Sequence[float], mu: float = CUT_MU):
    """(ax, ay, az, b): a world point is in front where ax*x + ay*y + az*z + b >= 0, i.e. clip z + (1 - mu) * clip w
    >= 0, clip = [x y z 1] . view . proj (the camera model's 16 numbers, row vectors). None: camera not known, or
    orthographic (nothing mirrored there: drawn as before)."""
    if len(view) != 16 or len(proj) != 16 or (proj[3] == proj[7] == proj[11] == 0.0):
        return None
    col = lambda j: [sum(view[4 * i + k] * proj[4 * k + j] for k in range(4)) for i in range(4)]   # noqa: E731
    z, w = col(2), col(3)
    a = [z[i] + (1.0 - mu) * w[i] for i in range(4)]
    return None if not any(a) else (a[0], a[1], a[2], a[3])


def side(p, plane: Plane) -> float:
    return plane[0] * p[0] + plane[1] * p[1] + plane[2] * p[2] + plane[3]


def _cut(p, q, gp: float, gq: float) -> list:
    t = gp / (gp - gq)
    return [p[k] + t * (q[k] - p[k]) for k in range(3)]


def cut_segment(a, b, plane: Plane):
    """The part of a-b in front of the cut, or None: a point in front as given, one behind moved to the cut."""
    ga, gb = side(a, plane), side(b, plane)
    if ga < 0 and gb < 0:
        return None
    return (list(a) if ga >= 0 else _cut(a, b, ga, gb)), (list(b) if gb >= 0 else _cut(a, b, ga, gb))


def cut_polyline(points, closed: bool, plane: Plane) -> list:
    """The parts of a line in front of the cut: the points in front as given, a cut point where it crosses the cut.
    Nothing behind: one part, the points as given (closed: the first again at the end, as drawn before)."""
    pts = [list(p) for p in points]
    if closed and pts:
        pts.append(pts[0])
    g = [side(p, plane) for p in pts]
    parts, cur = [], []
    for i, p in enumerate(pts):
        if g[i] >= 0:
            if not cur and i > 0:
                cur.append(_cut(pts[i - 1], p, g[i - 1], g[i]))
            cur.append(p)
        elif cur:
            cur.append(_cut(pts[i - 1], p, g[i - 1], g[i]))
            parts.append(cur)
            cur = []
    if cur:
        parts.append(cur)
    if closed and len(parts) > 1 and g[0] >= 0 and g[-1] >= 0:
        parts[0] = parts.pop() + parts[0][1:]               # a closed line's last part goes on into its first
    return [q for q in parts if len(q) >= 2]


def cut_polygon(points, plane: Plane) -> list:
    """A convex face cut by the plane (it stays convex); [] when less than a face is left."""
    g = [side(p, plane) for p in points]
    out, n = [], len(points)
    for i in range(n):
        j = (i + 1) % n
        if g[i] >= 0:
            out.append(list(points[i]))
        if (g[i] >= 0) != (g[j] >= 0):
            out.append(_cut(points[i], points[j], g[i], g[j]))
    return out if len(out) >= 3 else []
