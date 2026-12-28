"""The 3D view of the redesigned Studio (docs/ui/UI_REDESIGN_PROTOTYPE.md section 3.5): Front / Side / Top / 3D camera
poses, the framing of a selected mount, the top view's distance grid in metres, the lidar distance ramp and its scale
bar, and the shift that puts the framed point in the middle of the free 3D view (between the overlay panels).
Pure: no omni import, unit-tested offline (tests/unit/test_ui_view3d.py).

The views use the **perspective** viewport camera placed on an axis of the car (written through
``scene_setup.frame_camera``, session layer). Kit's orthographic cameras (``/OmniverseKit_Top`` ...) are not used:
their orientation on the Studio's Z-up stage is UNKNOWN until a Kit run, and switching ``camera_path`` has an UNKNOWN
effect on the viewport's render target (design doc section 11). The top view looks down at 88°, not 90°:
``frame_camera`` builds the camera with world Z as "up", which is undefined when looking straight down.
"""
from __future__ import annotations

import math
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

from . import fov as F
from . import view_clip as VC

Vec = Tuple[float, float, float]
VIEWS = ("front", "side", "top", "3d")
VIEW_TEXT = {"front": "Front", "side": "Side (right)", "top": "Top (grid in m)", "3d": "3D"}
VIEW_ICON = {"front": "view_front", "side": "view_side", "top": "view_top", "3d": "view_3d"}
TOP_PITCH_DEG = 88.0
MARGIN = 1.15                                           # free space around the car in Front / Side / Top
# The 3D view: the Studio's start framing (S/extension.py _frame_view, unchanged): right-rear of the car.
EYE_3D, TARGET_3D, EYE_3D_HALL = (-3.4, -2.6, 3.7), (2.6, 0.2, 0.5), (-5.5, -4.5, 4.2)
# Framing a selected mount in the 3D view: from outside the car, along the line car centre -> mount.
MOUNT_DIST_M, MOUNT_RISE_M = 2.8, 1.4
# Fix round 2026-12-19: when that eye lies inside the selected sensor's own filled zone (e.g. an RTX Acoustic head,
# 170 x 90 deg span), the camera is raised (same distance from the mount, steeper look-down) until it is outside: elevations in degrees above the
# horizontal, the first is the base pose atan(1.4 / 2.8) = 26.57 deg. Above the last one, the last one is used.
MOUNT_ELEVATIONS_DEG = (math.degrees(math.atan2(MOUNT_RISE_M, MOUNT_DIST_M)), 35.0, 45.0, 55.0, 65.0, 75.0)
GRID_EXTENT_M, GRID_MINOR_M, GRID_MAJOR_M = 30, 1, 5


# ------------------------------------------------------------------------------------------------ vector helpers
def _add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def _sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def _mul(a, k):
    return tuple(a[i] * k for i in range(3))


def _norm(a):
    n = math.sqrt(sum(x * x for x in a))
    return tuple(x / n for x in a) if n > 1e-12 else (0.0, 0.0, 0.0)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


# ------------------------------------------------------------------------------------------------ views
def car_box(geometry: dict) -> Tuple[Vec, Vec]:
    """(lo, hi) of the car in the vehicle frame: the vehicle's ``geometry.json`` ``source_mesh_bounds_m`` (through
    ``mybots_runtime.coverage.footprint`` for x / y, so the same box as the coverage map)."""
    from mybots_runtime.coverage import footprint
    x0, x1, y0, y1 = footprint(geometry or {})
    b = (geometry or {}).get("source_mesh_bounds_m")
    z0, z1 = float(b[0][2]), float(b[1][2])                # footprint() above refuses a geometry without the bounds
    return (x0, y0, z0), (x1, y1, z1)


def vfov_deg(hfov: float, aspect: float) -> float:
    """Vertical FOV of a horizontally fitted camera (aspect = width / height). How Kit fits the aperture to the
    viewport is NOT CONFIRMED until a Kit run."""
    return math.degrees(2 * math.atan(math.tan(math.radians(hfov) / 2) / max(1e-6, aspect)))


def narrowed_hfov(hfov: float, free_w: float, full_w: float) -> float:
    """The horizontal FOV that the free middle (`free_w` of the viewport's `full_w` px, centred) covers."""
    return math.degrees(2 * math.atan(math.tan(math.radians(hfov) / 2) * free_w / max(1e-6, full_w)))


def _fit_dist(half_w: float, half_h: float, hfov: float, aspect: float) -> float:
    th = math.tan(math.radians(hfov) / 2)
    tv = math.tan(math.radians(vfov_deg(hfov, aspect)) / 2)
    return max(half_w / th, half_h / tv)


# Q3 (owner 2026-12-26: "Yes. The whole car and the sensor guides must stay visible as today"): with the car in the
# garage or the hall (every car place) the see-through cut (core/view_clip.near_plane) removes everything nearer than
# the car's centre depth less 3.2 m, the floor too, so a level Front / Side camera showed a black strip and then sky
# below the floor's cut edge (the edge is a level line across the picture). The eye is raised round the car (the car's
# box kept in the picture with MARGIN) just enough that the edge lies below the free middle. shift_to_free_middle
# turns such a camera (TurnEye) for the bottom panel instead of lowering it, so this holds for any bottom panel size.
CUT_EDGE_MARGIN = 0.03                  # the edge at least 3 % of the free middle's half height below its lower edge
LIFT_STEP_DEG, LIFT_MAX_DEG = 0.25, 30.0


class TurnEye(tuple):
    """The eye of view_pose's Front / Side pose: shift_to_free_middle turns this camera about its eye for the bottom
    panel instead of moving it down, so the eye keeps the height that hides the floor's cut edge (Q3). Every other eye
    (a mount framing, Top) moves, as before; the shifted eye is a plain tuple. Bug 90 (review F1; owner Q3: "as
    today"): `level` is the level eye of 97d3092's view_pose, `floor_z` and `centre` the floor's height and the point
    the see-through cut measures from (world): where 97d3092's move of the level pose already left the floor's cut edge
    below the free middle, shift_to_free_middle gives that camera, exactly as at 97d3092."""

    def __new__(cls, eye, level=None, floor_z: float = 0.0, centre: Vec = (0.0, 0.0, VC.CAR_CENTRE_Z_M)):
        out = super().__new__(cls, eye)
        out.level, out.floor_z, out.centre = level, floor_z, centre
        return out


def floor_edge_margin(eye: Vec, target: Vec, floor_z: float, tv: float,
                      car_centre: Vec = (0.0, 0.0, VC.CAR_CENTRE_Z_M)) -> float:
    """How far below the picture's lower edge (tan `tv` below the forward direction eye -> target) the floor's edge at
    the see-through cut lies, in tan of the angle from the forward direction: >= 0, no edge in the picture; math.inf,
    no floor cut. `car_centre`: the point view_clip.near_plane measures from (in the frame of `eye`)."""
    f = _norm(_sub(target, eye))
    u = _cross(_norm(_cross(f, (0.0, 0.0, 1.0))), f)
    near = _dot(_sub(car_centre, eye), f) - VC.CAR_RADIUS_M
    fh = _norm((f[0], f[1], 0.0))
    x = (near - (floor_z - eye[2]) * f[2]) / max(1e-9, _dot(fh, f))    # the floor straight ahead at depth `near`
    if near <= VC.DEFAULT_NEAR_M or x <= 0:
        return math.inf
    v = (x * fh[0], x * fh[1], floor_z - eye[2])
    return -_dot(v, u) / _dot(v, f) - tv


def fit_box_dist(box: Tuple[Vec, Vec], target: Vec, back: Vec, th: float, tv: float) -> float:
    """The distance from `target` along the unit vector `back` (target -> eye) at which every corner of `box` is in the
    picture with MARGIN (|x| <= th * depth / MARGIN, |y| <= tv * depth / MARGIN). For a level Front / Side view it is
    the distance view_pose gives (_fit_dist from the near face)."""
    f = _mul(back, -1.0)
    r = _norm(_cross(f, (0.0, 0.0, 1.0)))
    u = _cross(r, f)
    out = 0.0
    for q in (_sub((x, y, z), target) for x in (box[0][0], box[1][0]) for y in (box[0][1], box[1][1])
              for z in (box[0][2], box[1][2])):
        out = max(out, MARGIN * abs(_dot(q, r)) / th - _dot(q, f), MARGIN * abs(_dot(q, u)) / tv - _dot(q, f))
    return out


def lift_eye(eye: Vec, target: Vec, box: Tuple[Vec, Vec], th: float, tv: float) -> Vec:
    """The eye raised round `target` by the least angle, in LIFT_STEP_DEG steps, that leaves the floor's edge at the
    see-through cut below the free middle (floor_edge_margin at least CUT_EDGE_MARGIN * tv), at the distance that keeps
    the whole car in the picture with MARGIN (fit_box_dist); as given when it already is."""
    back = _sub(eye, target)
    bh = _norm((back[0], back[1], 0.0))
    el0 = math.asin(max(-1.0, min(1.0, back[2] / math.sqrt(_dot(back, back)))))
    p, a = tuple(eye), 0.0
    while a < LIFT_MAX_DEG and floor_edge_margin(p, target, box[0][2], tv) < CUT_EDGE_MARGIN * tv:
        a += LIFT_STEP_DEG
        el = el0 + math.radians(a)
        b = (math.cos(el) * bh[0], math.cos(el) * bh[1], math.sin(el))
        p = _add(target, _mul(b, fit_box_dist(box, target, b, th, tv)))
    return p


def view_pose(view: str, box: Tuple[Vec, Vec], veh_xyz, veh_yaw: float, hfov: float = 60.0, aspect: float = 16 / 9,
              hall: bool = False) -> Tuple[Vec, Vec]:
    """(eye, target) in the world for a view of the car. `hfov` / `aspect`: the viewport camera's (the free middle's
    aspect when panels cover the picture)."""
    if view not in VIEWS:
        raise KeyError(view)
    (x0, y0, z0), (x1, y1, z1) = box
    c = ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)
    L, W, H = (x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2
    w = lambda p: F.vehicle_to_world(p, veh_xyz, veh_yaw)                # noqa: E731
    if view == "3d":
        return w(EYE_3D_HALL if hall else EYE_3D), w(TARGET_3D)
    th = math.tan(math.radians(hfov) / 2)
    tv = math.tan(math.radians(vfov_deg(hfov, aspect)) / 2)
    turn = lambda p: TurnEye(w(lift_eye(p, c, box, th, tv)), w(p), w((0.0, 0.0, z0))[2],   # noqa: E731
                             w((0.0, 0.0, VC.CAR_CENTRE_Z_M)))
    if view == "front":                                                 # in front of the car, looking back at it
        d = L + _fit_dist(W * MARGIN, H * MARGIN, hfov, aspect)
        return turn((c[0] + d, c[1], c[2])), w(c)
    if view == "side":                                                  # the right side (-Y), looking at +Y
        d = W + _fit_dist(L * MARGIN, H * MARGIN, hfov, aspect)
        return turn((c[0], c[1] - d, c[2])), w(c)
    # top: above the car, the front of the car up on the screen
    t = (c[0], c[1], z0)
    d = (z1 - z0) + _fit_dist(W * MARGIN, L * MARGIN, hfov, aspect)
    p = math.radians(TOP_PITCH_DEG)
    return w((t[0] - d * math.cos(p), t[1], t[2] + d * math.sin(p))), w(t)


def mount_pose(view: str, mount_world: Vec, car_center_world: Vec, eye: Vec, target: Vec,
               blocked: Optional[Callable[[Vec], bool]] = None) -> Tuple[Vec, Vec]:
    """(eye, target) that frame a mount. 3D view: from outside the car, along car centre -> mount, a little above;
    `blocked(eye)` True (the eye is inside the selected sensor's own filled zone, ``core/zones.zone_contains``) raises
    the eye through ``MOUNT_ELEVATIONS_DEG`` at the same distance until it is not. Front / Side / Top: the same
    direction and distance as now, moved so the mount is the target (a pan)."""
    if view != "3d":
        return _add(mount_world, _sub(eye, target)), tuple(mount_world)
    out = _sub(mount_world, car_center_world)
    out = (out[0], out[1], 0.0)
    if math.hypot(out[0], out[1]) < 0.2:                               # on the roof centre: keep the user's side
        back = _sub(eye, target)
        out = (back[0], back[1], 0.0)
    o = _norm(out)
    if o == (0.0, 0.0, 0.0):
        o = (-1.0, 0.0, 0.0)
    e = _add(_add(mount_world, _mul(o, MOUNT_DIST_M)), (0.0, 0.0, MOUNT_RISE_M))
    if blocked is None or not blocked(e):
        return e, tuple(mount_world)
    dist = math.hypot(MOUNT_DIST_M, MOUNT_RISE_M)
    for el in MOUNT_ELEVATIONS_DEG[1:]:
        a = math.radians(el)
        e = _add(_add(mount_world, _mul(o, dist * math.cos(a))), (0.0, 0.0, dist * math.sin(a)))
        if not blocked(e):
            break
    return e, tuple(mount_world)


def fit_top_pose(mount_world: Vec, eye: Vec, target: Vec, points: Sequence[Vec], hfov: float, aspect: float,
                 margin: float = MARGIN) -> Tuple[Vec, Vec]:
    """(eye, target) of the Top view framing a mount so that every point of `points` (the drawn guide and the car,
    world) is in the picture with `margin` (user 2026-12-23, shot 14: "zoom out so the whole 8 m lidar disc and its
    edge are visible"). The mount stays the target; the look direction (pitch, the car's front up) is the current
    one (`eye` -> `target`); only the distance changes. `hfov` / `aspect`: the free middle's."""
    back = _sub(eye, target)
    up_screen = _norm((-back[0], -back[1], 0.0))
    if up_screen == (0.0, 0.0, 0.0):
        up_screen = (1.0, 0.0, 0.0)
    right = _cross(up_screen, (0.0, 0.0, 1.0))
    rel = [_sub(p, mount_world) for p in points] or [(0.0, 0.0, 0.0)]
    half_w = max(abs(_dot(v, right)) for v in rel)
    half_h = max(abs(_dot(v, up_screen)) for v in rel)
    d = _fit_dist(half_w * margin, half_h * margin, hfov, aspect)
    n = math.sqrt(_dot(back, back))
    pitch = math.asin(max(-1.0, min(1.0, back[2] / n))) if n > 1e-9 else math.radians(TOP_PITCH_DEG)
    e = _add(mount_world, _add(_mul(up_screen, -d * math.cos(pitch)), (0.0, 0.0, d * math.sin(pitch))))
    return e, tuple(mount_world)


def free_middle_offset(vw: float, vh: float, left: float, right: float, bottom: float, top: float = 0.0) -> Tuple[float, float]:
    """Pixels from the centre of the viewport to the centre of the free 3D view (x right, y down)."""
    cx = left + (vw - left - right) / 2.0
    cy = top + (vh - top - bottom) / 2.0
    return cx - vw / 2.0, cy - vh / 2.0


def shift_to_free_middle(eye: Vec, target: Vec, dx_px: float, dy_px: float, vw: float, vh: float,
                         hfov: float) -> Tuple[Vec, Vec]:
    """Move the camera so that `target` is drawn `dx_px`, `dy_px` from the viewport centre: the framed point lands in
    the middle of the free 3D view, not under a panel. Sideways: eye and target move (same direction and distance).
    Up / down: a Front / Side pose from view_pose (TurnEye) turns about its eye (same distance), so the eye keeps its
    height over the see-through cut (Q3); every other camera moves, as before. Bug 90: a Front / Side pose whose level
    pose, moved as at 97d3092, leaves the floor's cut edge below the free middle (the picture above the bottom panel,
    `dy_px` = minus half its height) gets that camera."""
    if vw <= 0 or vh <= 0:
        return tuple(eye), tuple(target)
    if isinstance(eye, TurnEye) and eye.level is not None:
        old = shift_to_free_middle(tuple(eye.level), target, dx_px, dy_px, vw, vh, hfov)
        tv = math.tan(math.radians(hfov) / 2) * vh / vw
        if floor_edge_margin(old[0], old[1], eye.floor_z, tv * (1.0 + 4.0 * dy_px / vh), eye.centre) > 0:
            return old
    fwd = _norm(_sub(target, eye))
    right = _norm(_cross(fwd, (0.0, 0.0, 1.0)))
    if right == (0.0, 0.0, 0.0):
        return tuple(eye), tuple(target)
    up = _cross(right, fwd)
    D = math.sqrt(sum(x * x for x in _sub(target, eye)))
    th = math.tan(math.radians(hfov) / 2)
    tv = th * vh / vw
    b = D * tv * 2.0 * dy_px / vh                                       # along up
    if not isinstance(eye, TurnEye):
        s = _add(_mul(right, -D * th * 2.0 * dx_px / vw), _mul(up, b))
        return _add(eye, s), _add(target, s)
    t = math.atan2(b, D)                                                # the turn about `right` (down for b < 0)
    e = _add(eye, _mul(right, -D * math.cos(t) * th * 2.0 * dx_px / vw))
    return e, _add(e, _mul(_add(_mul(fwd, math.cos(t)), _mul(up, math.sin(t))), D))


def project_ndc(p: Vec, eye: Vec, target: Vec, hfov: float, aspect: float) -> Tuple[float, float]:
    """NDC (x right, y up) of a world point for a perspective camera at eye looking at target (Z up). For tests."""
    fwd = _norm(_sub(target, eye))
    right = _norm(_cross(fwd, (0.0, 0.0, 1.0)))
    up = _cross(right, fwd)
    v = _sub(p, eye)
    z = _dot(v, fwd)
    th = math.tan(math.radians(hfov) / 2)
    return _dot(v, right) / (z * th), _dot(v, up) / (z * th / aspect)


# ------------------------------------------------------------------------------------------------ top-view grid
def grid(veh_xyz, veh_yaw: float, extent: int = GRID_EXTENT_M, minor: int = GRID_MINOR_M, major: int = GRID_MAJOR_M):
    """The distance grid on the ground around base_link: ([(p0, p1, is_major)], [(position, "5 m")]). Lines every
    `minor` m, stronger every `major` m; labels at the major lines on the car's axes (distance from base_link)."""
    w = lambda x, y: F.vehicle_to_world((x, y, 0.0), veh_xyz, veh_yaw)    # noqa: E731
    lines = []
    for k in range(-extent, extent + 1, minor):
        is_major = k % major == 0
        lines.append((w(k, -extent), w(k, extent), is_major))
        lines.append((w(-extent, k), w(extent, k), is_major))
    labels = []
    for k in range(major, extent + 1, major):
        for x, y in ((k, 0.0), (-k, 0.0), (0.0, k), (0.0, -k)):
            labels.append((w(x, y), f"{k} m"))
    return lines, labels


# ------------------------------------------------------------------------------------------------ lidar distance ramp
def distance_u(dist_m: Sequence[float], range_m: Optional[float]):
    """0..1 along the ramp (0 = at the sensor, 1 = the profile range_m), or None when range_m is UNKNOWN."""
    if range_m is None or not (float(range_m) > 0):
        return None
    return np.clip(np.asarray(dist_m, dtype=float) / float(range_m), 0.0, 1.0)


def lut_index(u, n: int):
    """The look-up table step (0 .. n-1) of each 0..1 value: the ONE mapping from a distance to a colour step, used by
    the 3D points (lut_colors) and the top-down picture (rtx_output.topdown_image)."""
    return np.minimum(n - 1, np.floor(np.asarray(u, dtype=float) * (n - 1) + 0.5).astype(int))


def lut_colors(u, lut: Sequence[int]) -> List[int]:
    """Per-point packed colours from a look-up table (theme.distance_lut)."""
    return np.asarray(lut, dtype=np.int64)[lut_index(u, len(lut))].tolist()


def _fmt_m(v: float) -> str:
    return f"{v:.0f} m" if abs(v - round(v)) < 1e-9 else f"{v:.1f} m"


def scale_ticks(range_m: float) -> List[Tuple[float, str]]:
    """Ticks of the scale bar: 0, 25, 50, 75 and 100 % of the profile range_m, labelled in m."""
    r = float(range_m)
    return [(f, _fmt_m(r * f)) for f in (0.0, 0.25, 0.5, 0.75, 1.0)]


def scan_range_m(dist_m) -> Optional[float]:
    """The top of the distance colour scale for one scan (user 2026-12-23, A7: "fit the scale to the current scan
    instead of 0-170 m"): the farthest point of the scan, rounded up to a 1 / 2 / 5 x 10^k step of a tenth of it, so
    the scale ends at a readable number at or just past the farthest point. None for an empty scan."""
    d = np.asarray(dist_m if dist_m is not None else [], dtype=float)
    d = d[np.isfinite(d)]
    if not len(d) or float(d.max()) <= 0:
        return None
    return round_up_readable(float(d.max()))


def round_up_readable(top: float) -> float:
    """`top` rounded up to a 1 / 2 / 5 x 10^k step of a tenth of it (38.2 -> 40, 127.4 -> 140, 3.3 -> 3.5)."""
    k = 10 ** math.floor(math.log10(top / 10.0))
    step = next(m * k for m in (1, 2, 5, 10) if top / (m * k) <= 10)
    return float(math.ceil(top / step - 1e-9) * step)


SCALE_PERCENTILE = 98.0


def scan_scale_m(dist_m, pct: float = SCALE_PERCENTILE) -> Optional[float]:
    """The top of the distance colour scale for one scan (user 2026-12-24, picture 58: the scale ran to the farthest
    point, 160 m, while almost all points were within about 12 m): the scan's `pct` percentile distance (98 % of the
    points are at or nearer), rounded up to a readable number (round_up_readable). Points farther than the top keep
    the last colour; none is removed. Computed once per scan on ALL its points and given to the 3D view, the top-down
    picture and the legend. None for an empty scan."""
    d = np.asarray(dist_m if dist_m is not None else [], dtype=float)
    d = d[np.isfinite(d) & (d > 0)]
    if not len(d):
        return None
    return round_up_readable(float(np.percentile(d, pct)))


def scale_ticks_fitted(top_m: float) -> List[Tuple[float, str]]:
    """The scale bar's ticks for the percentile-fitted scale: 0, the middle, and "<top> m or more" at the end (the
    last colour also means every farther point)."""
    r = float(top_m)
    return [(0.0, "0 m"), (0.5, _fmt_m(r * 0.5)), (1.0, f"{_fmt_m(r)} or more")]


def scan_ticks(range_m: float) -> List[Tuple[float, str]]:
    """The scale bar's ticks for a scan-fitted range: 0, the middle and the top (three labels never touch in the
    220 px bar; five did: "127.5 m170 m", shot 57)."""
    r = float(range_m)
    return [(f, _fmt_m(r * f)) for f in (0.0, 0.5, 1.0)]


def ramp_image(width: int, height: int, rgb: Callable[[float], Tuple[int, int, int]]) -> np.ndarray:
    """A horizontal ramp (H, W, 4) uint8, near on the left (theme.distance_rgb)."""
    cols = np.array([rgb(i / max(1, width - 1)) for i in range(width)], dtype=np.uint8)
    img = np.empty((height, width, 4), dtype=np.uint8)
    img[..., :3] = cols[None, :, :]
    img[..., 3] = 255
    return img
