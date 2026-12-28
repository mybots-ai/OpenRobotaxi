"""Filled coverage zones of the 3D view (docs/ui/UI_REDESIGN_PROTOTYPE.md sections 3.5 and 8, decision D1). Pure: no
omni import, unit-tested offline (tests/unit/test_ui_zones.py).

Every number a zone is drawn from is a configured value the Studio already reads, and each zone carries its sources:

- camera: the profile's ``hfov_deg`` in ``data/sensor_profiles/isaac-<v>.json`` (generated from NVIDIA's profile USDs;
  cited as file:line through ``core/sensor_panel.profile_source``) and the vertical FOV the runtime renders at the
  rig resolution (square pixels, ``core/fov.rendered_pinhole``; not the table's ``vfov_deg``; user 2026-12-17: "fix
  the Studio cone on the UI branch to draw what the camera actually renders"), or the lens outline of the profile
  (``mybots_runtime.sensors.lens.display_model``). The MyBots-defined generic camera is removed from the Studio (D4,
  core/removed_sensors): no zone. Drawn to the camera display length (``AppState.fov_range``, user-editable, not a
  range).
- lidar: the profile's ``hfov_deg`` (the width of the arc that holds every beam) about the centre the runtime gives
  for the profile row (``mybots_runtime.sensors.lidar_azimuth.drawn_center_deg``; lidar horizontal coverage fix, user
  2026-12-22, as the classic cone ``core/fov.fov_geometry``), ``elevation_min_deg`` / ``elevation_max_deg`` (or
  ``vfov_deg``) and ``range_m``; drawn to the lidar display length (at most ``range_m``), plus a line at ``range_m``
  for the top view: a full ring only for an all-round lidar, else the arc of its sector. Selected in
  the Top view it is an outline with range rings, not a fill (user 2026-12-19; ``RING_FRACTIONS``, ``zone_plan``).
No zone for any other sensor type (v0.2.0, user decision 2026-12-22: cameras and the roof lidar only; "no coverage
zones for radar or ultrasonic"). A rig with such a sensor does not load; if one reached this module it gets a
``Missing`` with the reason, never a drawing.

No numeric fallback: when a value is missing, the zone is not drawn and a ``Missing`` with the reason is returned
instead (the 90° / 360° / 16:9 defaults of ``core/fov.fov_angles`` are never reached from here).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, List, Optional, Sequence, Tuple

from mybots_runtime.sensors import lidar_azimuth

from . import fov as F
from . import sensor_panel as P
from . import view3d as V

Vec = Tuple[float, float, float]
SPAN_N = 24                                                         # boundary samples per edge
# Range rings of a selected lidar in the Top view (user 2026-12-19, verbatim: "in the top view with the lidar selected,
# draw the 360° zone as an outline with range rings, not a full purple fill"). The steps are the tick fractions of the
# lidar distance scale bar (view3d.scale_ticks: 25, 50, 75, 100 %; its 0 % tick is the sensor itself), applied to the
# length the zone is DRAWN to (min(profile range_m, lidar display length)): no ring is farther from the sensor than
# that length, and the last one is at it. In the Top view the last ring is NOT the outline's edge: the rings lie at
# elevation 0 of the mount (lidar_rings), the two outline loops at elevation_max_deg / elevation_min_deg, so the
# loops are seen at about L cos(elevation) and the last ring (L at elevation 0) is drawn outside them (review
# 2026-12-21). Each ring is labelled with the distance from the sensor it is drawn at, in m, through
# sensor_panel.value_text (never rounded to one decimal: at a display length of 8.3 m the first ring is at 2.075 m,
# not "2.1 m"). The user named only the 360° zone; rings on every selected lidar, sector lidars included, is recorded
# as a user decision (design doc section 14, "Fourth round"). Display aids, not sensor values.
RING_FRACTIONS = tuple(f for f, _text in V.scale_ticks(1.0) if f > 0)
RING_N = 96                                                         # segments of a full ring (as the range_m ring)


@dataclass
class Zone:
    """One sensor's coverage zone in world coordinates (omni.ui.scene; never USD)."""
    mount: str
    sensor_id: str
    color_key: str                                  # the sensor type (theme.SENSOR_COLOR key)
    filled: bool                                    # False: a zone with no fill of its own (none in v0.2.0)
    positions: List[Vec]
    tris: List[Tuple[int, int, int]]                # indices into positions
    loops: List[List[Vec]]                          # closed outlines
    spokes: List[Tuple[Vec, Vec]]
    anchor: Vec                                     # where the labels are drawn
    labels: Tuple[str, ...] = ()                    # honesty / value labels drawn in the 3D view
    sources: Tuple[str, ...] = ()                   # where each value comes from (file:line)
    values: dict = field(default_factory=dict)      # the numbers used (deg, m)
    range_ring: Optional[List[Vec]] = None          # lidar: horizontal line at the profile range_m (top view): a
    range_ring_closed: bool = True                  # full circle for an all-round lidar, else the arc of its sector
    range_rings: List["Ring"] = field(default_factory=list)   # lidar: rings inside the drawn length (lidar_rings)
    flat: Optional["Flat"] = None                   # the field-of-view guide at mount height (flat_guide)


@dataclass(frozen=True)
class Ring:
    """One range ring of a lidar zone: the points at `radius_m` from the sensor over the zone's azimuth span, at the
    mount's own elevation 0 (or the nearest elevation of the band). `closed`: a full circle (rotary lidar)."""
    radius_m: float
    label: str                                      # "2 m", "2.075 m": value_text(radius_m), never rounded
    points: Tuple[Vec, ...]
    closed: bool


@dataclass(frozen=True)
class Flat:
    """The field-of-view guide of a zone as one flat, filled area at the mount's height with ONE edge (user
    2026-12-23, items A1-A3: shot 15's style, "a light filled area with a clear edge"): a fan of `hfov` about the
    sensor's forward direction, drawn to the display length. Each ray starts where it leaves the car's footprint, so
    the fill never lies over the car (A3); a sector narrower than 360 degrees leaves its gap open (A2). `outline` is
    the one edge (closed for an all-round lidar). World coordinates (omni.ui.scene; never USD)."""
    positions: List[Vec]
    tris: List[Tuple[int, int, int]]
    outline: List[Vec]
    closed: bool


@dataclass(frozen=True)
class Missing:
    mount: str
    sensor_id: str
    reason: str


def _num(x) -> Optional[float]:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def _fan_and_cap(apex: Vec, loop: List[Vec], cap_center: Optional[Vec]) -> Tuple[List[Vec], List[Tuple[int, int, int]]]:
    """positions = [apex] + loop (+ cap centre); triangles apex -> boundary (the sides) and centre -> boundary (the
    far cap)."""
    m = len(loop)
    pos = [tuple(apex)] + [tuple(p) for p in loop]
    tris = [(0, 1 + i, 1 + (i + 1) % m) for i in range(m)]
    if cap_center is not None:
        pos.append(tuple(cap_center))
        c = len(pos) - 1
        tris += [(c, 1 + (i + 1) % m, 1 + i) for i in range(m)]
    return pos, tris


def _mount_ray(mount, veh_xyz, veh_yaw) -> Callable[[float, float, float], Vec]:
    """(az, el, length) -> world point on the ray from the mount (mount frame: +X boresight, +Y left, +Z up)."""
    q = F.fr.normalize(mount.quaternion_wxyz)
    t = tuple(mount.translation_m)

    def ray(az_deg, el_deg, length):
        az, el = math.radians(az_deg), math.radians(el_deg)
        d = F.fr.rotate(q, (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)))
        return F.vehicle_to_world(tuple(t[k] + length * d[k] for k in range(3)), veh_xyz, veh_yaw)
    return ray


def _span_loop(ray, az_span: float, el_min: float, el_max: float, length: float, n: int = SPAN_N,
               az_center: float = 0.0) -> List[Vec]:
    """The closed boundary of a sector `az_span` wide about `az_center` (mount frame, degrees, positive left; 0 =
    straight ahead: then the angles are as before, bit for bit - core/fov.fov_geometry does the same)."""
    h = az_span / 2.0
    c = float(az_center)
    left = (lambda az: az + c) if c else (lambda az: az)
    top = [ray(left(-h + 2 * h * i / n), el_max, length) for i in range(n + 1)]
    bot = [ray(left(h - 2 * h * i / n), el_min, length) for i in range(n + 1)]
    return top + bot


# ------------------------------------------------------------------------------------------------ the flat guide
FLAT_N = 96                                                         # rays of a full turn (fewer for a narrower fan)


def _exit_t(o, d, rect) -> float:
    """Distance along the horizontal ray o + t d (vehicle frame, x / y) at which it leaves the rectangle `rect`
    (xmin, xmax, ymin, ymax); 0 when it starts outside."""
    x0, x1, y0, y1 = rect
    if not (x0 <= o[0] <= x1 and y0 <= o[1] <= y1):
        return 0.0
    t = math.inf
    for p, v, a, b in ((o[0], d[0], x0, x1), (o[1], d[1], y0, y1)):
        if v > 1e-12:
            t = min(t, (b - p) / v)
        elif v < -1e-12:
            t = min(t, (a - p) / v)
    return 0.0 if t is math.inf else t


def flat_guide(mount, veh_xyz, veh_yaw, hfov: float, length: float, footprint=None, az_center: float = 0.0) -> Flat:
    """The flat guide of a sensor on `mount` (see Flat): `hfov` degrees about the mount's forward direction turned by
    `az_center` (positive left), projected to the horizontal plane at the mount's height, out to `length` m from the
    sensor; rays start where they leave `footprint` (vehicle frame xmin, xmax, ymin, ymax; None: at the sensor)."""
    q = F.fr.normalize(mount.quaternion_wxyz)
    t = tuple(mount.translation_m)
    fwd = F.fr.rotate(q, (1.0, 0.0, 0.0))
    yaw0 = math.atan2(fwd[1], fwd[0]) + math.radians(float(az_center))
    full = hfov >= lidar_azimuth.ALL_ROUND_DEG
    n = FLAT_N if full else max(8, int(math.ceil(FLAT_N * hfov / 360.0)))
    span = 2 * math.pi if full else math.radians(hfov)
    angles = [yaw0 - span / 2 + span * i / n for i in range(n if full else n + 1)]
    inner, outer = [], []
    for a in angles:
        d = (math.cos(a), math.sin(a))
        t0 = min(_exit_t(t, d, footprint), float(length)) if footprint is not None else 0.0
        inner.append(F.vehicle_to_world((t[0] + t0 * d[0], t[1] + t0 * d[1], t[2]), veh_xyz, veh_yaw))
        outer.append(F.vehicle_to_world((t[0] + length * d[0], t[1] + length * d[1], t[2]), veh_xyz, veh_yaw))
    m = len(angles)
    pos = inner + outer
    tris = []
    for i in range(m if full else m - 1):
        j = (i + 1) % m
        tris += [(i, j, m + j), (i, m + j, m + i)]
    if full:
        return Flat(pos, tris, outer, True)
    return Flat(pos, tris, [inner[0]] + outer + [inner[-1]], False)


# ------------------------------------------------------------------------------------------------ camera
RENDERED_VFOV_RULE = ("square pixels at the rendered resolution, as the runtime authors its pinhole camera "
                      "(packages/mybots_runtime/mybots_runtime/sensors/models.py:35-43 pinhole_camera; "
                      "sensors/lens.py:51-61 camera_intrinsics_choice; sim/camera_build.py:85-86, :138-142); Omniverse "
                      "renders square pixels only (NVIDIA /opt/IsaacSim/exts/isaacsim.core.experimental.objects/isaacsim/"
                      "core/experimental/objects/impl/camera.py:896-945 enforce_square_pixels)")


LENS_FOV_RULE = ("the lens model the runtime renders (packages/mybots_runtime/mybots_runtime/sensors/lens.py display_model), "
                 "left + right and top + bottom edge angles through the optical centre, the lens curve's first branch "
                 "(core/fov.centre_edges), the same numbers as the specs line (lens.camera_as_simulated)")


def _renders_lens(state, s) -> bool:
    """True if the runtime renders this camera with its profile's lens model (lens.display_model is not None): the
    zone is then the lens outline (camera_zone's lens_model), not the pinhole frustum."""
    from mybots_runtime.sensors.lens import display_model
    try:
        return display_model(s, state.profiles.isaac_version) is not None
    except (AttributeError, KeyError, TypeError):           # a stub sensor without type / profile source: pinhole
        return False


def camera_values(state, s) -> Tuple[Optional[dict], str]:
    """({hfov, vfov, sources}, "") from configured values only, or (None, reason).

    Pinhole path (every NVIDIA camera the runtime does not render with its lens model): hfov = the profile's hfov_deg
    (cited), vfov = what the runtime renders at the rig's resolution, else the profile's default resolution
    (fov.rendered_pinhole: 2 atan(tan(hfov / 2) * height / width), square pixels). NOT the profile table's vfov_deg:
    that is the NVIDIA USD verticalAperture (tools/build_profile_table.py:109), which Omniverse does not render when its
    aspect differs from the image (rsd455: 64.87 deg in the table, 59.17 deg rendered at 16:9). A rig hfov_deg on an
    NVIDIA profile is not used by the runtime (lens.py:56-58; rig/validate.py:98-101 refuses it as
    param_not_overridable), so it is not drawn either (noted in the sources). Lens path: what the lens renders through
    the optical centre (core/fov.centre_edges; was the profile table's hfov_deg / vfov_deg until the Part 2 view check
    2026-12-25), with its four edge angles ('edges') for the dials."""
    p = state.profile_of(s)
    if p is None:
        return None, f"profile {s.profile.get('name', '?')} is not in the profile table"
    from .removed_sensors import REASON, is_removed
    if is_removed(p.source):                                # D4: removed, not labelled (a rig with it is not opened)
        return None, f"{p.source}/{p.name}: {REASON}"
    params = s.params or {}
    v = state.profiles.isaac_version
    hf = _num(p.hfov_deg)
    if _renders_lens(state, s):                             # lens outline drawn; label: what the lens renders
        vf = _num(p.vfov_deg)
        if hf is None:
            return None, f"profile {p.name}: hfov_deg missing in the profile table"
        if vf is None:
            return None, f"profile {p.name}: vfov_deg missing in the profile table"
        # Part 2 view check 2026-12-25: the label, the details card and the dials show what the lens renders through
        # the optical centre (core/fov.centre_edges; the numbers of the specs line, lens.camera_as_simulated), not
        # the profile table's pinhole values from the USD apertures (owl: 202.54 x 137.65 deg, not 129.29 x 105.67)
        from mybots_runtime.sensors.lens import display_model
        lm = display_model(s, v)
        e = F.centre_edges(lm)
        w, h = (int(x) for x in lm["render_wh"])
        hr, vr = e["left"] + e["right"], e["top"] + e["bottom"]
        srcs = (f"horizontal FOV {hr:.2f} deg through the optical centre as rendered at {w}x{h}: {LENS_FOV_RULE}; "
                f"profile table hfov_deg {P.value_text(hf)} ({P.profile_source(v, p.type, p.name, 'hfov_deg')})",
                f"vertical FOV {vr:.2f} deg through the optical centre as rendered at {w}x{h}: {LENS_FOV_RULE}; "
                f"profile table vfov_deg {P.value_text(vf)} ({P.profile_source(v, p.type, p.name, 'vfov_deg')})")
        return dict(hfov=hr, vfov=vr, sources=srcs, nvidia=True, rendered_by="lens", resolution=(w, h), edges=e), ""
    res = params.get("resolution") or ((getattr(p, "overridable", None) or {}).get("resolution") or {}).get("default")
    if not res or len(res) != 2 or not res[0] or not res[1]:
        return None, "no resolution to derive the rendered vertical FOV from (rig params or the profile's default)"
    if hf is None:
        return None, f"profile {p.name}: hfov_deg missing in the profile table"
    r = F.rendered_pinhole(p, dict(params, resolution=[int(res[0]), int(res[1])]))
    srcs = [P.profile_source(v, p.type, p.name, "hfov_deg"),
            f"vertical FOV {r['vfov']:.2f} deg rendered at {r['width']}x{r['height']}: {RENDERED_VFOV_RULE}; not the "
            f"profile table's vfov_deg {P.value_text(_num(p.vfov_deg)) if _num(p.vfov_deg) is not None else 'UNKNOWN'} "
            "(the NVIDIA USD verticalAperture, tools/build_profile_table.py:109)"]
    if params.get("hfov_deg") is not None:
        srcs.append(f"rig params hfov_deg {params.get('hfov_deg')} not used: the runtime renders the profile's "
                    "hfov_deg (sensors/lens.py:56-58; rig/validate.py:98-101 param_not_overridable)")
    return dict(hfov=r["hfov"], vfov=r["vfov"], sources=tuple(srcs), nvidia=True, rendered_by="pinhole",
                resolution=(r["width"], r["height"])), ""


def camera_zone(state, s, mount, veh_xyz, veh_yaw, length: float, lens_model: Optional[dict] = None, footprint=None):
    vals, why = camera_values(state, s)
    if vals is None:
        return Missing(s.mount, s.id, why)
    p = state.profile_of(s)
    g = F.fov_geometry("camera", p, s.params or {}, mount, veh_xyz, veh_yaw, lengths={"camera": length},
                       lens_model=lens_model)
    loop = [tuple(x) for x in g["loop"]]
    ray = _mount_ray(mount, veh_xyz, veh_yaw)
    pos, tris = _fan_and_cap(g["apex"], loop, ray(0.0, 0.0, length))
    from .sensor_words import developer, lens_words         # S37 (decision 12): the model in plain words
    lens = f", lens outline {lens_words(lens_model['model'], developer(state))}" if lens_model else ""
    label = (f"camera {P.value_text(round(vals['hfov'], 2))}° x {P.value_text(round(vals['vfov'], 2))}°{lens}, drawn to "
             f"{length:g} m (display length)")
    labels = (label,)
    return Zone(s.mount, s.id, "camera", True, pos, tris, [loop], [(tuple(g["apex"]), tuple(x)) for x in g["spokes"]],
                ray(0.0, 0.0, length), labels, vals["sources"],
                dict(hfov=vals["hfov"], vfov=vals["vfov"], length=length),
                flat=camera_flat_guide(mount, veh_xyz, veh_yaw, p, s.params or {}, length, lens_model, footprint))


GUIDE_BORDER_N = 64                                                 # border rays per image edge for the Top view guide


def camera_flat_guide(mount, veh_xyz, veh_yaw, profile, params, length: float, lens_model: Optional[dict] = None,
                      footprint=None) -> Flat:
    """The Top view guide of a camera: the headings its picture covers SEEN FROM ABOVE, from the rays through the
    image border (core/fov.camera_border_dirs, the rays the 3D outline is drawn from, here GUIDE_BORDER_N per edge;
    core/fov.heading_span), not the horizontal FOV about the forward direction. A tilted camera covers more headings
    than its HFOV (a 10 deg down rsd455: +-48.71 deg, not +-45.26 deg; Roof camera 3, 19 deg up: +-53.00 deg), and a
    lens camera covers what its lens renders (Part 2 view check 2026-12-25). A view that holds straight up or down
    covers every heading. Drawn as before: flat at the mount's height, its lines `length` m long from the camera (the
    same display length as the 3D outline, measured along each drawn line), starting where they leave the car (A3)."""
    fwd = F.fr.rotate(F.fr.normalize(mount.quaternion_wxyz), (1.0, 0.0, 0.0))
    dirs, _rays = F.camera_border_dirs(profile, params, mount, lens_model, GUIDE_BORDER_N)
    span = F.heading_span(dirs, fwd)
    if span is None:
        return flat_guide(mount, veh_xyz, veh_yaw, 360.0, length, footprint)
    return flat_guide(mount, veh_xyz, veh_yaw, span[0], length, footprint, az_center=span[1])


# ------------------------------------------------------------------------------------------------ lidar
def lidar_values(state, s) -> Tuple[Optional[dict], str]:
    p = state.profile_of(s)
    if p is None:
        return None, f"profile {s.profile.get('name', '?')} is not in the profile table"
    v = state.profiles.isaac_version
    src = lambda f: P.profile_source(v, p.type, p.name, f)     # noqa: E731
    hf, rng = _num(p.hfov_deg), _num(p.range_m)
    lo, hi = _num((p.raw or {}).get("elevation_min_deg")), _num((p.raw or {}).get("elevation_max_deg"))
    srcs = [src("hfov_deg"), src("range_m")]
    if lo is None or hi is None:
        vf = _num(p.vfov_deg)
        if vf is None:
            return None, f"profile {p.name}: no elevation_min_deg / elevation_max_deg and no vfov_deg"
        lo, hi = -vf / 2.0, vf / 2.0
        srcs.append(src("vfov_deg") + " (elevation band centred on the boresight)")
    else:
        srcs += [src("elevation_min_deg"), src("elevation_max_deg")]
    if hf is None:
        return None, f"profile {p.name}: hfov_deg missing in the profile table"
    if rng is None:
        return None, f"profile {p.name}: range_m missing in the profile table"
    # width and centre of the horizontal sector (lidar horizontal coverage fix, user 2026-12-22): hfov_deg is the arc
    # that holds every beam, the centre the direction it faces; both from the profile table, the centre through the
    # runtime's own rule (lidar_azimuth.drawn_center_deg), exactly as the classic cone (core/fov.fov_angles)
    return dict(hfov=hf, el_min=lo, el_max=hi, range_m=rng, az_center=lidar_azimuth.drawn_center_deg(p.raw or {}),
                all_round=hf >= lidar_azimuth.ALL_ROUND_DEG, sources=tuple(srcs)), ""


def lidar_rings(ray, hfov: float, el_min: float, el_max: float, length: float, az_center: float = 0.0) -> List[Ring]:
    """The range rings of a lidar zone drawn to `length` m: one per ``RING_FRACTIONS`` step of that length. The label
    is the radius the ring is drawn at (``Ring.radius_m``, the distance from the sensor along the ray) written with
    ``sensor_panel.value_text``, not the scale bar's one-decimal text (``view3d._fmt_m``), so a ring never carries a
    distance it is not drawn at. An all-round lidar (hfov >= ``lidar_azimuth.ALL_ROUND_DEG``, as ``lidar_zone`` and
    the classic cone) gets full circles, any other lidar arcs `hfov` wide about `az_center` (a 190 degree fan gets
    190 degree arcs, never a full ring). The rings lie at elevation 0 of the mount, or at the edge of the elevation
    band nearest to it."""
    el = min(max(0.0, el_min), el_max)
    rotary = hfov >= lidar_azimuth.ALL_ROUND_DEG
    c = float(az_center)
    out = []
    for f in RING_FRACTIONS:
        r = length * f
        if rotary:
            pts = [ray(-180 + 360 * i / RING_N, el, r) for i in range(RING_N)]
        else:
            n = max(2, int(math.ceil(RING_N * hfov / 360.0)))
            pts = [ray(c - hfov / 2.0 + hfov * i / n, el, r) for i in range(n + 1)]
        out.append(Ring(r, f"{P.value_text(r)} m", tuple(pts), rotary))
    return out


def lidar_zone(state, s, mount, veh_xyz, veh_yaw, length: float, footprint=None):
    vals, why = lidar_values(state, s)
    if vals is None:
        return Missing(s.mount, s.id, why)
    L = min(vals["range_m"], float(length))
    ray = _mount_ray(mount, veh_xyz, veh_yaw)
    apex = F.vehicle_to_world(tuple(mount.translation_m), veh_xyz, veh_yaw)
    centre = vals["az_center"]
    if vals["all_round"]:                                      # all-round: the elevation band all around, and its cones
        n = 2 * SPAN_N
        top = [ray(-180 + 360 * i / n, vals["el_max"], L) for i in range(n)]
        bot = [ray(-180 + 360 * i / n, vals["el_min"], L) for i in range(n)]
        pos = [tuple(apex)] + top + bot
        tris = []
        for i in range(n):
            j = (i + 1) % n
            a, b, c, d = 1 + i, 1 + j, 1 + n + j, 1 + n + i
            tris += [(a, b, c), (a, c, d)]                    # the band at the display length
            tris += [(0, a, b), (0, d, c)]                     # the upper and lower cones
        loops = [top, bot]
        spokes = [(tuple(apex), top[i]) for i in range(0, n, n // 4)] + [(tuple(apex), bot[i]) for i in range(0, n, n // 4)]
    else:
        loop = _span_loop(ray, vals["hfov"], vals["el_min"], vals["el_max"], L, az_center=centre)
        pos, tris = _fan_and_cap(apex, loop, ray(centre, (vals["el_min"] + vals["el_max"]) / 2, L))
        loops = [loop]
        k = len(loop) // 2
        spokes = [(tuple(apex), loop[i]) for i in (0, k - 1, k, len(loop) - 1)]
    ring = range_ring_points(mount, veh_xyz, veh_yaw, vals["range_m"], vals["hfov"], centre)
    labels = (f"lidar {P.value_text(vals['hfov'])}°, elevation {P.value_text(vals['el_min'])}° .. "
              f"{P.value_text(vals['el_max'])}°, range {P.value_text(vals['range_m'])} m (drawn to {L:g} m, display length)",)
    return Zone(s.mount, s.id, "lidar", True, pos, tris, loops, spokes, ray(centre, vals["el_max"], L), labels,
                vals["sources"], dict(hfov=vals["hfov"], el_min=vals["el_min"], el_max=vals["el_max"],
                                      range_m=vals["range_m"], length=L, az_center=centre), range_ring=ring,
                range_ring_closed=vals["all_round"],
                range_rings=lidar_rings(ray, vals["hfov"], vals["el_min"], vals["el_max"], L, centre),
                flat=flat_guide(mount, veh_xyz, veh_yaw, vals["hfov"], L, footprint, centre))


def range_ring_points(mount, veh_xyz, veh_yaw, range_m: float, hfov: float, az_center: float = 0.0) -> List[Vec]:
    """The line at the profile range_m around the mount, horizontal in the vehicle frame at the mount's height (top
    view). An all-round lidar: the full circle, 96 points, as before. Any other lidar: only the arc of its sector,
    `hfov` wide about `az_center` from the mount's forward direction (lidar horizontal coverage fix, user 2026-12-22:
    a 190 degree fan has no beam behind it, so it gets no ring there; the classic cone, core/fov.fov_geometry, spans
    the same width and centre)."""
    t = mount.translation_m
    if hfov >= lidar_azimuth.ALL_ROUND_DEG:
        angles = [2 * math.pi * i / RING_N for i in range(RING_N)]
    else:
        fwd = F.fr.rotate(F.fr.normalize(mount.quaternion_wxyz), (1.0, 0.0, 0.0))
        yaw = math.degrees(math.atan2(fwd[1], fwd[0]))
        n = 2 * int(math.ceil(RING_N * hfov / 720.0)) + 1                # odd: the dashed line starts and ends with a dash
        angles = [math.radians(yaw + float(az_center) - hfov / 2.0 + hfov * i / n) for i in range(n + 1)]
    return [F.vehicle_to_world((t[0] + range_m * math.cos(a), t[1] + range_m * math.sin(a), t[2]), veh_xyz, veh_yaw)
            for a in angles]


def lidar_range(state, s) -> dict:
    """The scale of the distance colours of a lidar's RTX points: the profile range_m with its source, or range_m None
    with the reason (then the points are drawn in one colour; no scale is invented)."""
    p = state.profile_of(s) if s is not None else None
    if p is None:
        return dict(range_m=None, source="", profile="", reason="profile not in the profile table")
    rng = _num(p.range_m)
    if rng is None or rng <= 0:
        return dict(range_m=None, source="", profile=p.name, reason=f"profile {p.name}: no range_m in the profile table")
    from .catalogue import sensor_label                  # the family with a bare "Profile..." name (2026-12-24)
    return dict(range_m=rng, source=P.profile_source(state.profiles.isaac_version, p.type, p.name, "range_m"),
                profile=sensor_label(p), reason="")


# ------------------------------------------------------------------------------------------------ drawing and framing aids
def polygon_mesh_args(z: Zone, color: int):
    """(positions, colors, vertex_counts, vertex_indices) for ``omni.ui.scene.PolygonMesh`` of a filled zone, with
    ONE COLOUR PER FACE VERTEX (len(colors) == len(vertex_indices) == 3 * triangles), not one per position.

    Fix round 2026-12-19 (defect 5, and the black triangle of defect 1): the zones were drawn with one colour per
    position (``[fill] * len(positions)``). omni.ui.scene reads the colours per face vertex, so for a zone with more
    indices than positions the remaining faces were drawn with colours read past the list: opaque, saturated spikes in
    random colours (out_2026-12-17/extra_after/17_ultrasonic_mount_selected_top_view.png: about the first 97 / 3
    triangles of the rotary lidar's 192 were the lidar's translucent fill, the rest cyan / black / white / blue).
    NVIDIA's own fan meshes pass ``[color] * 3 * len(faces)`` for ``tesselation + 1`` positions
    (/opt/IsaacSim/extscache/omni.usdphysics.ui-110.3.2+110.3.0.lx64.r.cp312.u7f4/omni/usdphysicsui/scripts/
    physicsViewportOverlayShared.py:494-508; omni.physx.ui-110.3.2 .../physicsViewportMassEdit.py:1077-1078
    ``[color] * 3 * translate_arrow_face_count``)."""
    idx = [int(i) for tri in z.tris for i in tri]
    return [list(p) for p in z.positions], [color] * len(idx), [3] * len(z.tris), idx


def _convex(pts) -> bool:
    """True when the 2D polygon (x, y of `pts`, in order) turns one way only (collinear steps allowed)."""
    n, sign = len(pts), 0
    for k in range(n):
        a, b, c = pts[k], pts[(k + 1) % n], pts[(k + 2) % n]
        cr = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
        if abs(cr) <= 1e-9:
            continue
        s = 1 if cr > 0 else -1
        if sign and s != sign:
            return False
        sign = s
    return True


def _face(f: "Flat", m: int, a: int, b: int) -> List[int]:
    """Indices of the strip piece between rays a .. b (inner forward, outer back), consecutive repeats dropped."""
    ring = [k % m for k in range(a, b + 1)]
    out = []
    for k in ring + [m + k for k in reversed(ring)]:
        if out and f.positions[k] == f.positions[out[-1]]:
            continue
        out.append(k)
    while len(out) > 1 and f.positions[out[0]] == f.positions[out[-1]]:
        out.pop()
    return out


def flat_mesh_args(f: "Flat", color: int):
    """(positions, colors, vertex_counts, vertex_indices) for ``omni.ui.scene.PolygonMesh`` of a flat guide with as FEW
    faces as possible (user 2026-12-23, shot 15: "remove the seam lines inside the camera fill"; the seams were the
    anti-aliased edges of the fan's triangles over each other). The strip between the inner and the outer points is
    cut into the longest CONVEX pieces, each ONE face of N vertices: a camera fan that starts at the sensor (<= 180
    degrees) is one face, no seam. A disc round the car keeps a few cuts (at the footprint's corners), as a face with
    a hole cannot be one convex face. One colour per face vertex (as ``polygon_mesh_args``).

    One face of N vertices: ``vertex_counts`` "Provides the number of vertices in each face of the mesh"
    (/opt/IsaacSim/extscache/omni.ui.scene-2.0.4+00c488ae.lx64.r.cp312/omni/ui_scene/_scene.pyi:2263-2264); its
    docs draw a 36-vertex face ``sc.PolygonMesh(points, colors, [point_count], vertex_indices)`` (docs/Shapes.md:
    171-215); NVIDIA's selection manipulator fills its selection shape as one face, ``vertex_counts = [npoints]``
    (omni.kit.manipulator.selection-110.0.0+00c488ae/omni/kit/manipulator/selection/manipulator.py:257, 363-367).
    Convex pieces: the library links ImGui's ``ImDrawList::AddConvexPolyFilled`` (strings of
    omni.ui.scene-2.0.4.../bin/libomni.ui.scene.so); that it fills each face with it is NOT CONFIRMED, so no face is
    given a shape that a convex fill would get wrong."""
    m = len(f.positions) // 2
    quads = m if f.closed else m - 1
    faces, a = [], 0
    while a < quads:
        b = a + 1
        while b < quads and _convex([f.positions[k] for k in _face(f, m, a, b + 1)]):
            b += 1
        face = _face(f, m, a, b)
        if len(face) >= 3:
            faces.append(face)
        a = b
    idx = [k for face in faces for k in face]
    return [list(p) for p in f.positions], [color] * len(idx), [len(face) for face in faces], idx


def _to_mount_frame(mount, veh_xyz, veh_yaw, p: Vec) -> Tuple[float, float, float]:
    """A world point in the mount frame (+X boresight, +Y left, +Z up), relative to the mount."""
    apex = F.vehicle_to_world(tuple(mount.translation_m), veh_xyz, veh_yaw)
    d = [p[k] - apex[k] for k in range(3)]
    c, s = math.cos(math.radians(veh_yaw)), math.sin(math.radians(veh_yaw))
    v = (c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2])                 # world -> vehicle (yaw only)
    return F.fr.rotate(F.fr.conjugate(F.fr.normalize(mount.quaternion_wxyz)), v)


def zone_contains(z: Zone, mount, veh_xyz, veh_yaw, p: Vec) -> bool:
    """True if the world point `p` lies inside the FILLED volume drawn for zone `z` (its angular span from the mount,
    up to its drawn length). A zone without a fill of its own: False. Used to keep the viewport camera
    out of the selected sensor's own zone when a mount is framed (fix round 2026-12-19): from inside its own fill
    (alpha 0.28) the whole picture is tinted by the zone being inspected. Not the cause of the 2026-12-17 white / cyan
    shots (those were inside the roof lidar's band with garbage colours, ``polygon_mesh_args``); a guard against it."""
    if not z.filled:
        return False
    x, y, h = _to_mount_frame(mount, veh_xyz, veh_yaw, p)
    r = math.sqrt(x * x + y * y + h * h)
    v = z.values or {}
    az = math.degrees(math.atan2(y, x))
    el = math.degrees(math.atan2(h, math.hypot(x, y)))
    if z.color_key == "camera":
        return r <= v["length"] and abs(az) <= v["hfov"] / 2.0 and abs(el) <= v["vfov"] / 2.0
    if z.color_key == "lidar":
        in_az = bool(lidar_azimuth.in_sector(az, v["hfov"], v.get("az_center", 0.0)))
        return r <= v["length"] and in_az and v["el_min"] <= el <= v["el_max"]
    return False


FILL, FAINT, OUTLINE, RINGS = "fill", "faint", "outline", "rings"        # RINGS: no longer planned (2026-12-23)


def zone_plan(zones: Sequence[Zone], selected: Optional[str], step: str, view: str = "3d") -> List[Tuple[Zone, str]]:
    """Which zones the 3D view draws, and how.

    With a mount selected on the Sensors screen ONLY the selected sensor's zone(s) are drawn (user approval
    2026-12-19, item 1: the fills stacked over the car); otherwise (nothing selected, or the Coverage screen) every
    zone in scope.

    Since 2026-12-23 (user, items A1-A4; this replaces the decisions of 2026-12-19 on fills and lidar rings):
    - ``view`` "top": every zone is its flat guide (``Zone.flat``: a light fill with ONE edge, never over the car);
      the selected zone FILL (the normal fill), every other zone FAINT (a much fainter fill and edge). A lidar is a
      filled disc (or its sector, the gap left open), no spokes and no range rings.
    - every other view ("3d", "front", "side"): no fill (NOT built: a fill there would be drawn over the car, see
      ui/view_controls.py; user 2026-12-23 "STOP before building the 3D fill"), one OUTLINE per zone: a camera's
      frustum edges, a lidar's disc edge at mount height (no spokes, no elevation loops).
    The framing eye is kept outside every zone this plan FILLS (``filled_zones``; extension.frame_selected)."""
    def how(z):
        if view != "top" or z.flat is None:
            return OUTLINE
        return FILL if (selected is not None and z.mount == selected) else FAINT
    if step == "Sensors" and selected is not None:
        return [(z, how(z)) for z in zones if z.mount == selected]
    return [(z, how(z)) for z in zones]


def filled_zones(zones: Sequence[Zone], selected: Optional[str], step: str, view: str = "3d") -> List[Zone]:
    """The zones the plan draws with a fill (the only ones that tint the picture from inside): only in the top view."""
    return [z for z, how in zone_plan(zones, selected, step, view) if how == FILL]


# ------------------------------------------------------------------------------------------------ all sensors
def zones_for(state, veh_xyz, veh_yaw, sensors: Optional[Sequence] = None,
              lens_model: Optional[Callable] = None) -> Tuple[List[Zone], List[Missing]]:
    """The zones of `sensors` (default: the rig's), and the sensors that get none, with the reason. `lens_model(s)` ->
    the lens display model or None (Kit passes ``mybots_runtime.sensors.lens.display_model``)."""
    zones, missing = [], []
    fp = vehicle_footprint(state)
    for s in (state.rig.sensors if sensors is None else sensors):
        mount = state.vehicle.selectable.get(s.mount)
        if mount is None:
            missing.append(Missing(s.mount, s.id, f"mount {s.mount} is not on this vehicle"))
            continue
        if s.type == "camera":
            z = camera_zone(state, s, mount, veh_xyz, veh_yaw, float(state.fov_range["camera"]),
                            lens_model(s) if lens_model else None, fp)
        elif s.type == "lidar":
            z = lidar_zone(state, s, mount, veh_xyz, veh_yaw, float(state.fov_range["lidar"]), fp)
        else:                                                   # cameras and lidars only (user decision 2026-12-22)
            z = Missing(s.mount, s.id, f"no zone for sensor type {s.type} (cameras and lidars only in this version)")
        (missing if isinstance(z, Missing) else zones).append(z)
    return zones, missing


def vehicle_footprint(state):
    """The car's footprint in the vehicle frame (xmin, xmax, ymin, ymax): the mesh bounds of the vehicle release
    (mybots_runtime.coverage.footprint, the same rectangle the coverage numbers leave out). None without geometry."""
    geo = getattr(getattr(state, "vehicle", None), "geometry", None)
    if not geo:
        return None
    from mybots_runtime import coverage as cov
    return cov.footprint(geo)


def guide_text(zones: Sequence[Zone]) -> str:
    """The always-readable label of the drawn guides (user 2026-12-23, A5): "Field of view guide, not sensor data.
    Drawn to X m." and, for a lidar, its real range from the profile. One line for all drawn zones."""
    if not zones:
        return ""
    cam = sorted({z.values["length"] for z in zones if z.color_key == "camera"})
    lid = [z for z in zones if z.color_key == "lidar"]
    parts = []
    if cam and not lid:
        parts.append("Drawn to " + " / ".join(f"{P.value_text(v)} m" for v in cam) + ".")
    else:
        if cam:
            parts.append("Cameras drawn to " + " / ".join(f"{P.value_text(v)} m" for v in cam) + ".")
        lens = sorted({z.values["length"] for z in lid})
        rngs = sorted({z.values["range_m"] for z in lid})
        parts.append(("Lidar drawn to " if cam else "Drawn to ") + " / ".join(f"{P.value_text(v)} m" for v in lens) + "; lidar range "
                     + " / ".join(f"{P.value_text(v)} m" for v in rngs) + " (profile).")
    return "Field of view guide, not sensor data. " + " ".join(parts)
