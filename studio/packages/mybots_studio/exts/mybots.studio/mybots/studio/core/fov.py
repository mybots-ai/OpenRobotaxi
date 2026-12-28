"""Field-of-view geometry for the 3D viewport (pure; frames from mybots_runtime.frames).

Mount frame: +X boresight, +Y left, +Z up (vehicle release FRAME_CONVENTIONS); the rig's roll/pitch/yaw is applied on
top (frames.sensor_orientation), exactly as the runtime places the sensor. The vehicle stands at a world pose
(translation, yaw). Output: world-space points for the overlay (omni.ui.scene), never USD geometry.
"""
from __future__ import annotations

import functools
import math

import numpy as np
from typing import Dict, List, Optional, Sequence, Tuple

from mybots_runtime import frames as fr
from mybots_runtime.sensors import lidar_azimuth

Vec = Tuple[float, float, float]
CAMERA_DRAW_M, LIDAR_DRAW_M = 4.0, 8.0                    # display lengths (garage scale); labelled in the UI


def vehicle_to_world(p: Sequence[float], veh_xyz: Sequence[float], veh_yaw_deg: float) -> Vec:
    c, s = math.cos(math.radians(veh_yaw_deg)), math.sin(math.radians(veh_yaw_deg))
    return (veh_xyz[0] + c * p[0] - s * p[1], veh_xyz[1] + s * p[0] + c * p[1], veh_xyz[2] + p[2])


def mount_world(mount, veh_xyz, veh_yaw_deg) -> Vec:
    return vehicle_to_world(mount.translation_m, veh_xyz, veh_yaw_deg)


def rendered_pinhole(profile, params: dict) -> Dict[str, float]:
    """What the runtime's PINHOLE path renders for a camera: {hfov, vfov, width, height} (deg, px).

    The runtime takes (width, height, hfov) from sensors/lens.py:51-61 camera_intrinsics_choice (NVIDIA profiles: the
    profile's horizontal FOV at the rig's resolution, else the profile's default; the rig's hfov_deg is not used for
    them, rig/validate.py:98-101 refuses it as param_not_overridable) and authors models.pinhole_camera
    (sensors/models.py:38-43; sim/camera_build.py:85-86, :138-142): horizontal aperture H_APERTURE_M (:35), focal length
    from the horizontal FOV, vertical aperture = H_APERTURE_M * height / width (square pixels). The vertical FOV it
    renders is therefore 2 * atan(v_ap / (2 f)) = 2 * atan(tan(hfov / 2) * height / width), NOT the profile table's
    vfov_deg: that one is the NVIDIA USD's own verticalAperture (tools/build_profile_table.py:109), whose aspect does not
    match the profile's render product for several profiles (rsd455: 64.87 deg vs 59.17 deg rendered at 16:9).
    Omniverse renders square pixels only and keeps the horizontal aperture (NVIDIA:
    /opt/IsaacSim/exts/isaacsim.core.experimental.objects/isaacsim/core/experimental/objects/impl/camera.py:896-945
    enforce_square_pixels "horizontal": vertical_aperture = horizontal_aperture / aspect;
    isaacsim.sensors.experimental.rtx/.../impl/camera_sensor.py:120-123 calls it with modes="horizontal")."""
    from types import SimpleNamespace
    from mybots_runtime.sensors.lens import camera_intrinsics_choice
    from mybots_runtime.sensors.models import pinhole_camera
    sensor = SimpleNamespace(params=dict(params or {}), profile=dict(source=getattr(profile, "source", "")))
    w, h, hf = camera_intrinsics_choice(sensor, profile)
    cam = pinhole_camera(hf, w, h)
    vf = math.degrees(2 * math.atan(cam["vertical_aperture_m"] / (2 * cam["focal_length_m"])))
    return dict(hfov=float(hf), vfov=vf, width=int(w), height=int(h))


def pinhole_model(profile, params: dict) -> dict:
    """The camera the runtime's PINHOLE path renders (rendered_pinhole) as a projection model of
    mybots_runtime.sensors.projection ('pinhole'): square pixels (fx = fy), the optical centre in the middle of the
    image, as sim/camera_build.py authors it (focal length from the horizontal FOV, no aperture offsets). A picture
    is a flat rectangle: its border rays are (x, y, 1) with x in +-tan(hfov / 2), y in +-tan(vfov / 2), so a corner
    lies at elevation atan(tan(vfov / 2) cos(hfov / 2)), not at vfov / 2 (Part 2 view check 2026-12-25)."""
    r = rendered_pinhole(profile, params)
    w, h = int(r["width"]), int(r["height"])
    f = (w / 2.0) / math.tan(math.radians(r["hfov"]) / 2.0)
    return dict(model="pinhole", fx=f, fy=f, cx=w / 2.0, cy=h / 2.0, render_wh=[w, h])


def image_border_rays(model: dict, n_per_side: int = 12) -> np.ndarray:
    """Unit rays (optical frame: x right, y down, z forward) through the border of the rendered image, clockwise from
    the top-left corner, `n_per_side` per edge (the pixels of mybots_runtime.sensors.projection.border_rays). A pinhole
    is inverted exactly. A lens is inverted on its FIRST branch (lens_border_optical): the runtime's unproject bisects
    over the whole angle range, which on a lens curve that turns back (Visionary-T Mini, safeVisionary2: the image
    radius peaks at 47.86 deg off-axis) gives a ray past the turn (60.9 deg at the corners instead of 44.7 deg); the
    marker pictures show that the renderer keeps the first branch (out_2026-12-25_viewcheck/vc_markers: diagonal markers
    at 40 deg visible, 45 to 60 deg not). The runtime's unproject is not changed (it also serves the ROS 2 adapter and
    the calibration estimator)."""
    from mybots_runtime.sensors.projection import border_rays
    if model["model"] == "pinhole":
        return border_rays(model, n_per_side)
    return lens_border_optical(_model_key(model), int(n_per_side)).copy()


def _model_key(model: dict) -> str:
    import json
    return json.dumps(model, sort_keys=True, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))


LENS_STEP_DEG = 0.25                                       # first scan step along each ray; then refined to ~1e-6 deg


# Isaac Sim 6.1 renders a camera authored with NVIDIA's OmniLensDistortionOpenCvFisheyeAPI (model "opencvFisheye")
# only inside a disc of radius imageSize.width / 2 about the principal point; outside it the picture is one flat colour
# (NVIDIA isaac-sim/IsaacSim issue 838, open; read 2026-12-25). Measured here: SG8S-AR0820C-5300-G2A-H120YA at 1920x1080
# (imageSize 3840x2160): flat from 960.6 to 961.2 px out along all four diagonals about the principal point (959.55,
# 543.86), 5.6 % of the pixels (out_2026-12-25_viewcheck/vc_markers). User decision 2026-12-25: keep the camera, draw
# and count only the part inside the disc. The edges through the optical centre lie on the disc (the right one 0.45 px
# outside it, 0.03 deg), so the HFOV / VFOV the app shows stay the lens model's (centre_edges).
DISC_MODELS = ("opencvFisheye",)


def picture_disc(model: dict) -> Optional[Tuple[float, float, float]]:
    """(cu, cv, radius) in rendered pixels of the disc a camera's picture is limited to (DISC_MODELS), or None."""
    if model.get("model") not in DISC_MODELS:
        return None
    from mybots_runtime.sensors.projection import nominal_to_render
    cu, cv = nominal_to_render(np.array([model["cx"]]), np.array([model["cy"]]), model["nominal_wh"], model["render_wh"])
    # imageSize.width / 2 nominal pixels = half the rendered width (one scale for both axes: projection.render_to_nominal)
    return float(cu[0]), float(cv[0]), 0.5 * float(model["render_wh"][0])


def clamp_to_disc(model: dict, uv) -> np.ndarray:
    """Rendered pixels moved, along the line from the disc's centre, onto the picture's disc where they lie outside it
    (picture_disc); unchanged for every other camera."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    d = picture_disc(model)
    if d is None:
        return uv
    c = np.array(d[:2])
    v = uv - c
    rr = np.hypot(v[:, 0], v[:, 1])
    f = np.where(rr > d[2], d[2] / np.maximum(rr, 1e-12), 1.0)
    return c + v * f[:, None]


@functools.lru_cache(maxsize=64)
def lens_border_optical(model_key: str, n_per_side: int) -> np.ndarray:
    """The border rays of a lens camera (see image_border_rays), on the lens curve's first branch (_first_branch);
    for a picture cut to a disc (picture_disc), the border of the part that has a picture. Cached per model."""
    import json
    model = json.loads(model_key)
    w, h = model["render_wh"]
    t = np.linspace(0, 1, n_per_side, endpoint=False)
    uv = np.concatenate([np.stack([t * w, 0 * t], 1), np.stack([w + 0 * t, t * h], 1),
                         np.stack([w - t * w, h + 0 * t], 1), np.stack([0 * t, h - t * h], 1)])
    return _first_branch(model, clamp_to_disc(model, uv))     # a picture cut to a disc: its border runs on the disc


def _first_branch(model: dict, uv) -> np.ndarray:
    """Rendered pixels (N, 2) -> unit rays (optical frame) on the lens curve's first branch: for each pixel, along its
    azimuth about the optical centre (as the runtime's unproject), the smallest angle at which the image radius
    reaches the pixel's radius; where the curve turns back before reaching it (the pixel lies beyond the lens'
    largest radius), the angle of the turn: the picture ends there in that direction."""
    from mybots_runtime.sensors import projection as PR
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    un, vn = PR.render_to_nominal(uv[:, 0], uv[:, 1], model["nominal_wh"], model["render_wh"])
    dx, dy = un - model["cx"], vn - model["cy"]
    R, phi = np.hypot(dx, dy), np.arctan2(dy, dx)
    # the same angle range as the runtime's unproject (projection.py: opencvFisheye has no FOV limit attribute)
    th_max = math.radians(min(model.get("max_fov_deg", 359.0 if model["model"] == "opencvFisheye" else 178.0), 359.0) / 2.0)
    if model["model"] in ("opencvPinhole", "fisheyeOrthographic"):
        th_max = min(th_max, math.radians(89.0))
    fn = PR._FN[model["model"]]
    free = dict(model, max_fov_deg=360.0)

    def radius(th, ph):
        th, ph = np.broadcast_arrays(np.asarray(th, dtype=np.float64), np.asarray(ph, dtype=np.float64))
        P = np.stack([np.sin(th) * np.cos(ph), np.sin(th) * np.sin(ph), np.cos(th)], -1).reshape(-1, 3)
        u, v = fn(free, P)
        r = np.hypot(u - model["cx"], v - model["cy"]).reshape(th.shape)
        return np.where(np.isfinite(r), r, -np.inf)

    ths = np.arange(0.0, th_max + 1e-12, math.radians(LENS_STEP_DEG))
    if ths[-1] < th_max:
        ths = np.append(ths, th_max)
    rr = radius(ths[None, :], phi[:, None])                # (pixels, angles)
    reach = rr >= R[:, None]
    turn = np.zeros_like(reach)
    turn[:, 1:] = rr[:, 1:] < rr[:, :-1]                   # the curve turns back (or becomes undefined)
    ev = reach | turn
    idx = np.arange(len(R))
    has = ev.any(axis=1)
    j = np.where(has, ev.argmax(axis=1), len(ths) - 1)
    is_reach = has & reach[idx, j] & ~turn[idx, j]         # reached on the rising part: bisect [ths[j-1], ths[j]]
    lo, hi = ths[np.maximum(j - 1, 0)], ths[j]
    for _ in range(40):
        mid = (lo + hi) / 2
        up = radius(mid, phi) >= R
        lo, hi = np.where(up, lo, mid), np.where(up, mid, hi)
    th_reach = (lo + hi) / 2
    lo, hi = ths[np.maximum(j - 2, 0)], ths[j]             # turned back first: the largest radius lies in [j-2, j]
    for _ in range(60):                                    # ternary search for the peak of the radius
        a, b = lo + (hi - lo) / 3, hi - (hi - lo) / 3
        go = radius(a, phi) < radius(b, phi)
        lo, hi = np.where(go, a, lo), np.where(go, hi, b)
    th_turn = (lo + hi) / 2
    out = np.where(is_reach, th_reach, np.where(has, th_turn, th_max))   # never reached: the range's end (as unproject)
    return np.stack([np.sin(out) * np.cos(phi), np.sin(out) * np.sin(phi), np.cos(out)], 1)


def camera_model(profile, params: dict, lens_model: dict = None) -> dict:
    """The projection model of what is rendered: the profile's lens (lens.display_model) or the pinhole camera."""
    return lens_model if lens_model is not None else pinhole_model(profile, params)


def camera_border_dirs(profile, params: dict, mount, lens_model: dict = None, n_per_side: int = 12):
    """(directions, rays): unit directions in the vehicle frame (base_link) through the rendered image border,
    clockwise from the top-left corner (`n_per_side` per edge), and the same rays in the optical frame. The mount's
    design pose turns them, exactly as the runtime places the camera."""
    q = fr.normalize(mount.quaternion_wxyz)
    rays = image_border_rays(camera_model(profile, params, lens_model), n_per_side)
    # optical (x right, y down, z fwd) -> sensor body (x fwd, y left, z up) -> vehicle
    dirs = [tuple(float(x) for x in fr.rotate(q, (float(d[2]), float(-d[0]), float(-d[1])))) for d in rays]
    return dirs, rays


_AS_SIMULATED: Dict[tuple, dict] = {}


def as_simulated(sensor, profile, isaac_version: str) -> dict:
    """lens.camera_as_simulated, remembered per camera (fix round 2026-12-25). Its lens path takes about 160 ms for the
    Hawk and the Owl (the border rays through their fisheye lens, measured on this machine), and the sensor picker
    (every camera row, on each build) and the size estimates (every camera of the rig, on each build of the Drive and
    Calibration setup) ask for it. The key holds everything the runtime's answer depends on (lens.display_model and
    lens.camera_intrinsics_choice): the camera's profile (source, name; the table's hfov_deg and default resolution),
    the rig's resolution and hfov_deg and the Isaac version. Returns a copy."""
    from mybots_runtime.sensors import lens
    res = sensor.params.get("resolution")
    dflt = (profile.overridable.get("resolution") or {}).get("default") if profile is not None else None
    key = (sensor.type, sensor.profile.get("source", ""), sensor.profile.get("name", ""),
           tuple(res) if res else None, sensor.params.get("hfov_deg"),
           None if profile is None else (profile.hfov_deg, tuple(dflt) if dflt else None),
           isaac_version)
    if key not in _AS_SIMULATED:
        _AS_SIMULATED[key] = lens.camera_as_simulated(sensor, profile, isaac_version)
    return dict(_AS_SIMULATED[key])


@functools.lru_cache(maxsize=64)
def _centre_edges_cached(model_key: str) -> Tuple[float, float, float, float]:
    import json
    from mybots_runtime.sensors.projection import nominal_to_render
    model = json.loads(model_key)
    w, h = model["render_wh"]
    cu, cv = nominal_to_render(np.array([model["cx"]]), np.array([model["cy"]]), model["nominal_wh"], model["render_wh"])
    cu, cv = float(cu[0]), float(cv[0])
    rays = _first_branch(model, np.array([[0.0, cv], [float(w), cv], [cu, 0.0], [cu, float(h)]]))
    th = np.degrees(np.arccos(np.clip(rays[:, 2], -1, 1)))
    return tuple(float(x) for x in th)


def centre_edges(model: dict) -> Dict[str, float]:
    """Off-axis angles (deg) of the rendered picture's left, right, top and bottom edges through the optical centre
    (the row and the column of the principal point), the angles lens.camera_as_simulated adds up for the HFOV / VFOV
    it reports (a lens on its first branch, image_border_rays). Their sums are the camera's HFOV and VFOV as
    rendered: owl 202.54 x 137.65 deg, where the profile table says 129.29 x 105.67 deg."""
    if model["model"] == "pinhole":
        w, h = model["render_wh"]
        th = [math.degrees(math.atan(model["cx"] / model["fx"])), math.degrees(math.atan((w - model["cx"]) / model["fx"])),
              math.degrees(math.atan(model["cy"] / model["fy"])), math.degrees(math.atan((h - model["cy"]) / model["fy"]))]
    else:
        th = _centre_edges_cached(_model_key(model))
    return dict(left=th[0], right=th[1], top=th[2], bottom=th[3])


def vehicle_to_optical(mount, dirs_v) -> np.ndarray:
    """Directions in the vehicle frame (N, 3) -> the camera's optical frame (x right, y down, z forward) on `mount`."""
    R = np.array(fr.matrix(fr.normalize(mount.quaternion_wxyz)), dtype=np.float64)   # columns: sensor axes in base_link
    b = np.asarray(dirs_v, dtype=np.float64).reshape(-1, 3) @ R                       # sensor body: x fwd, y left, z up
    return np.stack([-b[:, 1], -b[:, 2], b[:, 0]], 1)


BORDER_POLAR_N = 96                                        # border rays per image edge for the inside test


def border_polar(model: dict, n_per_side: int = BORDER_POLAR_N):
    """The image border (image_border_rays, the one the 3D outline is drawn from) as (azimuth about the optical axis,
    angle from it), sorted by azimuth: the table image_inside interpolates."""
    b = image_border_rays(model, n_per_side)
    phb, thb = np.arctan2(b[:, 1], b[:, 0]), np.arccos(np.clip(b[:, 2], -1, 1))
    order = np.argsort(phb)
    return phb[order], thb[order]


def image_inside(model_or_polar, optical) -> np.ndarray:
    """True where an optical-frame direction lies inside the rendered picture: its angle from the optical axis is at
    most the border's at the same azimuth about the axis (each azimuth meets the border of these cameras once).
    `model_or_polar`: a projection model or its border_polar table."""
    pol = border_polar(model_or_polar) if isinstance(model_or_polar, dict) else model_or_polar
    d = np.asarray(optical, dtype=np.float64).reshape(-1, 3)
    d = d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-12)
    ph, th = np.arctan2(d[:, 1], d[:, 0]), np.arccos(np.clip(d[:, 2], -1, 1))
    return th <= np.interp(ph, pol[0], pol[1], period=2 * math.pi) + 1e-9


def plane_windows(model: dict, mount, step_deg: float = 0.25) -> List[Tuple[float, float, float]]:
    """[(side, el_from, el_to)]: the parts of the vertical plane along the car through the camera that its picture
    holds, as elevations (vehicle frame, degrees, up positive) of the directions (side cos e, 0, sin e), side +1
    forward and -1 backward (the Coverage side view). A camera looking sideways holds none; a forward camera holds
    pitch +- vfov / 2, its centre column. Each edge is refined to 0.001 degrees."""
    fn = camera_inside_fn(model)

    def inside(side, e_deg):
        e = np.radians(np.asarray(e_deg, dtype=np.float64).reshape(-1))
        dv = np.stack([side * np.cos(e), np.zeros_like(e), np.sin(e)], 1)
        return fn(vehicle_to_optical(mount, dv))

    def edge(side, e_in, e_out):                            # bisection between an inside and an outside elevation
        for _ in range(20):
            mid = (e_in + e_out) / 2.0
            if inside(side, mid)[0]:
                e_in = mid
            else:
                e_out = mid
        return e_in

    out = []
    els = np.arange(-90.0, 90.0 + step_deg / 2, step_deg)
    for side in (1.0, -1.0):
        ins = inside(side, els)
        k = 0
        while k < len(els):
            if not ins[k]:
                k += 1
                continue
            j = k
            while j + 1 < len(els) and ins[j + 1]:
                j += 1
            lo = float(els[k]) if k == 0 else edge(side, float(els[k]), float(els[k - 1]))
            hi = float(els[j]) if j == len(els) - 1 else edge(side, float(els[j]), float(els[j + 1]))
            out.append((side, round(lo, 3), round(hi, 3)))
            k = j + 1
    return out


def camera_planes(state, sensors) -> Dict[str, List[Tuple[float, float, float]]]:
    """{camera id: plane_windows}: for the Coverage side view, what each camera of `sensors` holds of the centre plane,
    from what is rendered (its lens, lens.display_model, else the runtime's pinhole camera) on its mount's design pose.
    A camera whose profile or mount is unknown is left out (the side view then skips nothing new for it)."""
    from mybots_runtime.sensors.lens import display_model
    out = {}
    for s in sensors:
        if getattr(s, "type", None) != "camera":
            continue
        p = state.profile_of(s)
        mount = state.vehicle.mounts.get(s.mount)
        if p is None or mount is None:
            continue
        try:
            lm = display_model(s, state.profiles.isaac_version)
        except (AttributeError, KeyError, TypeError):
            lm = None
        out[s.id] = plane_windows(camera_model(p, s.params or {}, lm), mount)
    return out


def camera_inside_fn(model: dict):
    """A function optical-frame directions (N, 3) -> bool: inside the rendered picture of `model`. Exact for a pinhole
    (the projected pixel lies in the image, in front of the camera); a lens: image_inside on its border table (the
    first-branch border the 3D outline is drawn from)."""
    if model["model"] == "pinhole":
        w, h = model["render_wh"]

        def inside(optical):
            d = np.asarray(optical, dtype=np.float64).reshape(-1, 3)
            z = d[:, 2]
            ok = z > 1e-9
            zz = np.where(ok, z, 1.0)
            u = model["fx"] * d[:, 0] / zz + model["cx"]
            v = model["fy"] * d[:, 1] / zz + model["cy"]
            return ok & (u >= 0.0) & (u <= w) & (v >= 0.0) & (v <= h)
        return inside
    pol = border_polar(model)
    return lambda optical: image_inside(pol, optical)


def coverage_map(state, sensors, fovs, half_size_m: float = 15.0, res_m: float = 0.1):
    """The coverage map (mybots_runtime.coverage.compute) of `fovs` with each camera's cells limited to its rendered
    picture (Part 2 view check 2026-12-25). The runtime's map takes a camera as an azimuth / elevation box: that holds
    more than a flat picture (Roof camera 3, rsd455 19 deg up: 24.9 m2 of ground the picture does not show, 17.7 %)
    and less than a wide lens (owl 202.54 deg, box 129.29 deg). Here a lens camera's box is first opened to every
    direction (for this map only; the runtime is not changed), then every camera keeps a cell only where its
    direction lies inside the picture (camera_inside_fn, on the mount's pose as the box test). Body occlusion, range,
    near limit and the zone x sector statistics stay the runtime's own (coverage.compute, coverage.zone_stats)."""
    from dataclasses import replace
    from mybots_runtime import coverage as cov
    from mybots_runtime.sensors.lens import display_model
    by_id = {s.id: s for s in sensors}
    inside, run = {}, []
    for f in fovs:
        s = by_id.get(f.id)
        p = state.profile_of(s) if s is not None else None
        if f.type == "camera" and p is not None:
            try:
                lm = display_model(s, state.profiles.isaac_version)
            except (AttributeError, KeyError, TypeError):
                lm = None
            inside[f.id] = camera_inside_fn(camera_model(p, s.params or {}, lm))
            if lm is not None:
                f = replace(f, hfov_deg=360.0, vmin_deg=-90.0, vmax_deg=90.0)
        run.append(f)
    cm = cov.compute(run, state.vehicle.geometry, half_size_m=half_size_m, res_m=res_m)
    if not inside:
        return cm
    X, Y = np.meshgrid(cm.xs, cm.ys)
    for f in run:
        fn = inside.get(f.id)
        if fn is None:
            continue
        R = np.array(fr.matrix(f.orientation))              # columns: sensor axes in base_link
        p0 = np.array(f.position)
        for h, grid in cm.per_sensor[f.id].items():
            L = (np.stack([X, Y, np.full_like(X, h)], axis=-1) - p0) @ R   # sensor frame: x forward, y left, z up
            opt = np.stack([-L[..., 1], -L[..., 2], L[..., 0]], axis=-1).reshape(-1, 3)
            cm.per_sensor[f.id][h] = grid & fn(opt).reshape(X.shape)
    for h in cm.counts:
        cm.counts[h] = np.sum([cm.per_sensor[i][h] for i in cm.per_sensor], axis=0).astype(cm.counts[h].dtype)
    fx0, fx1, fy0, fy1 = cm.footprint
    cm.stats = cov.zone_stats(cm, X, Y, (X >= fx0) & (X <= fx1) & (Y >= fy0) & (Y <= fy1))
    return cm


def heading_span(dirs_v: Sequence[Sequence[float]], fwd: Sequence[float]):
    """(span_deg, centre_deg) of the headings (seen from above, vehicle frame, positive left) that the closed image
    border `dirs_v` (unit directions in order around the border) covers, relative to the heading of `fwd`; None
    when the border winds around the vertical (the view holds straight up or down: every heading). The headings are
    unwrapped along the border, so a lens wider than 180 degrees keeps its own span."""
    yaw0 = math.atan2(fwd[1], fwd[0])
    seq, prev = [], None
    for d in list(dirs_v) + [dirs_v[0]]:
        a = math.atan2(d[1], d[0]) - yaw0
        a = (a + math.pi) % (2 * math.pi) - math.pi
        if prev is not None:
            while a - prev > math.pi:
                a -= 2 * math.pi
            while a - prev < -math.pi:
                a += 2 * math.pi
        seq.append(a)
        prev = a
    if abs(seq[-1] - seq[0]) > math.pi:                     # winds once around the vertical
        return None
    lo, hi = math.degrees(min(seq)), math.degrees(max(seq))
    if hi - lo >= 360.0:
        return None
    return hi - lo, (hi + lo) / 2.0


def coverage_fov_as_rendered(f, sensor, profile, isaac_version: str = "6.1.0"):
    """The coverage map's FOV of one sensor (mybots_runtime.coverage.sensor_fov result f, a SensorFov) with an NVIDIA
    camera on the runtime's PINHOLE path set to what it renders (rendered_pinhole: the profile's hfov, the square-pixel
    vertical FOV at the rig resolution, else the profile's default). The runtime's sensor_fov takes the profile table's
    vfov_deg for NVIDIA profiles (packages/mybots_runtime/mybots_runtime/coverage.py:58-65: the square-pixel
    recompute only for custom profiles or a rig hfov_deg); the runtime package is outside the UI-only change
    (ui_proof_compare.UI_DIFF_PROTECTED), so the Studio corrects it here. Unchanged: lidars and other types, custom
    cameras (sensor_fov already uses square pixels when the rig gives a resolution), and cameras on a lens path
    (lens.display_model not None): the converted Sensing fisheyes keep sensor_fov's k0 window from the lens table
    (coverage.py:92-101), the other lens-path profiles (hawk, owl, Visionary-T_Mini, safeVisionary2) keep the profile
    table's hfov / vfov window (an approximation of the lens image boundary, as before)."""
    import dataclasses
    if getattr(sensor, "type", None) != "camera" or profile is None or getattr(profile, "source", "") != "isaac_rtx":
        return f
    from mybots_runtime.sensors.lens import display_model
    if display_model(sensor, isaac_version) is not None:
        return f
    r = rendered_pinhole(profile, getattr(sensor, "params", None) or {})
    return dataclasses.replace(f, hfov_deg=r["hfov"], vmin_deg=-r["vfov"] / 2, vmax_deg=r["vfov"] / 2)


def fov_angles(sensor_type: str, profile, params: dict, lengths: dict = None) -> Dict[str, float]:
    """Horizontal FOV, elevation min/max (deg) and display length for a sensor (lengths: per-type display range).
    Cameras: what the runtime's pinhole path renders (rendered_pinhole: square pixels at the rig resolution); a camera
    on the lens path is drawn by fov_geometry from its lens model instead (these angles are then only reported).
    Lidar: `hfov` is the width of the arc that holds every beam and `az_center` the direction it faces (sensor frame,
    degrees, positive left; 0 = straight ahead), both from the profile table (mybots_runtime.sensors.lidar_azimuth)."""
    lengths = lengths or {}
    if sensor_type == "camera":
        r = rendered_pinhole(profile, params)
        return dict(hfov=r["hfov"], el_min=-r["vfov"] / 2, el_max=r["vfov"] / 2,
                    length=float(lengths.get("camera", CAMERA_DRAW_M)), rotary=False, width=r["width"], height=r["height"],
                    az_center=0.0)
    hf = float(profile.hfov_deg or 360.0)
    el_min = profile.raw.get("elevation_min_deg")
    el_max = profile.raw.get("elevation_max_deg")
    if el_min is None or el_max is None:
        vf = float(profile.vfov_deg or 0.0)
        el_min, el_max = -vf / 2, vf / 2
    lim = float(lengths.get("lidar", LIDAR_DRAW_M))
    length = min(float(profile.range_m or lim), lim)
    return dict(hfov=hf, el_min=float(el_min), el_max=float(el_max), length=length, rotary=hf >= lidar_azimuth.ALL_ROUND_DEG,
                az_center=lidar_azimuth.drawn_center_deg(profile.raw))


def fov_geometry(sensor_type: str, profile, params: dict, mount, veh_xyz, veh_yaw_deg, n: int = 24,
                 lengths: dict = None, lens_model: dict = None) -> dict:
    """{'apex', 'loop' (closed boundary at the display length), 'spokes' (apex->corner lines), 'tris' (index triples into
    [apex] + loop for a translucent surface), 'angles'}. Rotary lidars: loop = top ring + bottom ring, no apex fan."""
    a = fov_angles(sensor_type, profile, params, lengths)
    q = fr.normalize(mount.quaternion_wxyz)                 # the design pose of the mount
    apex_v = tuple(mount.translation_m)

    def ray(az_deg, el_deg):
        az, el = math.radians(az_deg), math.radians(el_deg)
        d = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
        dv = fr.rotate(q, d)
        p = tuple(apex_v[k] + a["length"] * dv[k] for k in range(3))
        return vehicle_to_world(p, veh_xyz, veh_yaw_deg)
    apex = vehicle_to_world(apex_v, veh_xyz, veh_yaw_deg)
    if a["rotary"]:
        top = [ray(-180 + 360 * i / (2 * n), a["el_max"]) for i in range(2 * n)]
        bot = [ray(-180 + 360 * i / (2 * n), a["el_min"]) for i in range(2 * n)]
        return dict(apex=apex, loop=top, loop2=bot, spokes=[top[i] for i in range(0, 2 * n, n // 2)] + [bot[i] for i in range(0, 2 * n, n // 2)],
                    tris=[], angles=a)
    if sensor_type == "camera":
        # What is rendered, through the image border: the profile's lens (lens_model), else the runtime's pinhole camera
        # (pinhole_model). A picture is a flat rectangle, so a pinhole camera is NOT drawn with the lidar's az / el
        # formula below: that put its corners at elevation +-vfov / 2 (rsd455: 29.6 deg instead of 21.8 deg, 7.8 deg
        # outside the picture; Part 2 view check 2026-12-25). Every point lies at the display length from the camera,
        # along its own ray, as before; the spokes go to the four image corners.
        lm = lens_model
        dirs, rays = camera_border_dirs(profile, params, mount, lm, max(4, n // 2))
        loop = [vehicle_to_world(tuple(apex_v[k] + a["length"] * b[k] for k in range(3)), veh_xyz, veh_yaw_deg) for b in dirs]
        m = len(loop)
        k = m // 4
        angles = a
        if lm is not None:
            th_max = float(np.degrees(np.arccos(np.clip(rays[:, 2], -1, 1))).max())
            angles = dict(a, lens=lm["model"], max_off_axis_deg=round(th_max, 1))
        return dict(apex=apex, loop=loop, loop2=None, spokes=[loop[0], loop[k], loop[2 * k], loop[3 * k]],
                    tris=[(0, 1 + i, 1 + (i + 1) % m) for i in range(m)], angles=angles, dirs_v=dirs)
    h = a["hfov"] / 2
    c = a["az_center"]                                       # 0.0 for every camera and every lidar that faces straight ahead
    left = (lambda az: az + c) if c else (lambda az: az)     # a centre of 0 leaves the angles as they were, bit for bit
    top = [ray(left(-h + 2 * h * i / n), a["el_max"]) for i in range(n + 1)]
    bot = [ray(left(h - 2 * h * i / n), a["el_min"]) for i in range(n + 1)]
    loop = top + bot
    m = len(loop)
    tris = [(0, 1 + i, 1 + (i + 1) % m) for i in range(m)]
    return dict(apex=apex, loop=loop, loop2=None, spokes=[top[0], top[-1], bot[0], bot[-1]], tris=tris, angles=a)


def sensor_pose_world(mount, veh_xyz, veh_yaw_deg):
    """(position, quaternion wxyz) of the sensor (the design pose of its mount) in the world."""
    q_v = fr.quat_from_rpy_deg((0.0, 0.0, veh_yaw_deg))
    q = fr.multiply(q_v, fr.normalize(mount.quaternion_wxyz))
    t = tuple(mount.translation_m)
    return vehicle_to_world(t, veh_xyz, veh_yaw_deg), fr.normalize(q)
