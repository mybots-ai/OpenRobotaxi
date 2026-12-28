"""Coverage geometry and the top-down coverage map (pure numpy; used by the Studio and rig validation).

For each sensor: pose = vehicle mount pose (base_link) x user RPY (+ sim offset); field of view from the profile table
(or rig params for custom profiles). A lidar's horizontal sector is `hfov_deg` wide about `az_center_deg` (sensor
frame, positive left; both from NVIDIA's beam angles, mybots_runtime.sensors.lidar_azimuth). A grid cell around the vehicle counts as seen by a sensor when a point at a
given height above it (0 m = ground, 0.5 m = low obstacle) is inside the sensor's FOV and range, and the straight line
from the sensor to it does not pass through the vehicle body.

**Approximations (labelled in the UI):** the body is an axis-aligned box from the vehicle's declared core dimensions
(lifted by a ground clearance, roof height ESTIMATE), the ground is flat, and nothing else occludes. Cameras without a range use
``CAMERA_DEFAULT_RANGE_M`` for the map.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from mybots_runtime import frames as fr
from mybots_runtime.sensors import lidar_azimuth

CAMERA_DEFAULT_RANGE_M = 50.0
ZONES = (("0-2 m", 0.0, 2.0), ("2-10 m", 2.0, 10.0), ("10-30 m", 10.0, 30.0))
SECTORS = (("front", -45.0, 45.0), ("left", 45.0, 135.0), ("rear", 135.0, 225.0), ("right", 225.0, 315.0))
HEIGHTS = (0.0, 0.5)


@dataclass(frozen=True)
class SensorFov:
    id: str
    type: str
    position: Tuple[float, float, float]            # base_link
    orientation: Tuple[float, float, float, float]  # sensor body frame (X fwd, Z up) in base_link
    hfov_deg: float
    vmin_deg: float                                 # elevation window (deg, sensor frame)
    vmax_deg: float
    near_m: float
    range_m: float
    range_assumed: bool = False
    az_center_deg: float = 0.0                      # direction the horizontal sector faces (sensor frame, positive left); lidar: profile table


@dataclass
class CoverageMap:
    half_size_m: float
    res_m: float
    xs: np.ndarray
    ys: np.ndarray
    counts: Dict[float, np.ndarray]                 # height -> (ny, nx) number of sensors seeing the cell
    per_sensor: Dict[str, Dict[float, np.ndarray]]  # id -> height -> bool grid
    stats: Dict[float, Dict[str, Dict[str, float]]] = field(default_factory=dict)   # height -> zone -> sector -> %
    profile: List[Tuple[float, float, float]] = field(default_factory=list)          # measured outline (x from, x to, top z), if the vehicle has one
    wheelbase_m: Optional[float] = None
    footprint: Tuple[float, float, float, float] = (0, 0, 0, 0)                     # xmin, xmax, ymin, ymax


def sensor_fov(sensor, mount, profile) -> SensorFov:
    """Build the FOV description of one rig sensor (``mount`` from VehicleRelease, ``profile`` from ProfileTable)."""
    params = dict(getattr(sensor, "params", {}) or {})
    hfov = params.get("hfov_deg", getattr(profile, "hfov_deg", None))
    vfov = params.get("vfov_deg", getattr(profile, "vfov_deg", None))
    res = params.get("resolution")
    if sensor.type == "camera" and hfov is not None and res and "vfov_deg" not in params and \
            (getattr(profile, "source", "") == "custom" or "hfov_deg" in params):
        # a pinhole rendered at this resolution (square pixels): what the runtime records (sensors.models.pinhole_camera)
        vfov = math.degrees(2 * math.atan(math.tan(math.radians(float(hfov)) / 2) * float(res[1]) / float(res[0])))
    k0 = _sensing_fisheye_k0_fov(sensor, profile)
    if k0 is not None:
        # v0.2.0: the 3 Sensing equidistant profiles render NVIDIA's OpenCV fisheye at k = 0 at their own nominal lens
        # (rig hfov is not used by that build path), not the profile table's pinhole hfov (review 2026-12-16)
        hfov, vfov = k0
    rng = params.get("range_m", getattr(profile, "range_m", None))
    near = getattr(profile, "near_m", None) or 0.0
    raw = getattr(profile, "raw", {}) or {}
    if sensor.type == "lidar" and raw.get("elevation_min_deg") is not None and "vfov_deg" not in params:
        vmin, vmax = float(raw["elevation_min_deg"]), float(raw["elevation_max_deg"])
    else:
        v = float(vfov) if vfov is not None else 30.0
        vmin, vmax = -v / 2.0, v / 2.0
    assumed = False
    if rng is None:
        rng, assumed = CAMERA_DEFAULT_RANGE_M, True
    q = fr.normalize(mount.quaternion_wxyz)                 # the design pose of the mount
    pos = list(mount.translation_m)
    # A planar (2D) lidar has vfov 0: give it a thin beam so ground cells at its height can register.
    if vmax - vmin < 0.5:
        vmin, vmax = vmin - 0.25, vmax + 0.25
    centre = lidar_azimuth.drawn_center_deg(raw) if sensor.type == "lidar" else 0.0
    return SensorFov(id=sensor.id, type=sensor.type, position=tuple(pos), orientation=tuple(q),
                     hfov_deg=float(hfov) if hfov is not None else 60.0, vmin_deg=vmin, vmax_deg=vmax,
                     near_m=float(near), range_m=float(rng), range_assumed=assumed, az_center_deg=centre)


def looks_along(f: SensorFov, az_deg: float) -> bool:
    """Does the sensor's horizontal sector hold the sensor-frame azimuth `az_deg` (0 = its forward, 180 = straight back)?"""
    return bool(lidar_azimuth.in_sector(float(az_deg), f.hfov_deg, f.az_center_deg))


def _sensing_fisheye_k0_fov(sensor, profile):
    """(hfov, vfov) deg rendered by a converted Sensing fisheye (lens table opencv_fisheye_k0, written by
    tools/lens_check/apply_sensing_decision.py from the NVIDIA USD values), else None. The az/el window is an
    approximation of the fisheye's image boundary (labelled with the other coverage approximations)."""
    if sensor.type != "camera" or getattr(profile, "source", "") != "isaac_rtx":
        return None
    from mybots_runtime.sensors import lens
    e = lens.table(getattr(profile, "isaac_version", None) or "6.1.0").get(getattr(profile, "name", "")) or {}
    b = e.get("opencv_fisheye_k0") if e.get("simulated_as") == lens.NVIDIA_FISHEYE_K0 else None
    return (float(b["rendered_hfov_deg"]), float(b["rendered_vfov_deg"])) if b else None


ROOF_Z_ESTIMATE_M = 1.85   # ESTIMATE, only for a vehicle without body_profile_m (the OR68 has one): flat roof height of the single occluder box


def _mesh_bounds(geometry: dict) -> Tuple[list, list]:
    """(lo, hi) of the vehicle's geometry.json source_mesh_bounds_m. Without it the car's size is unknown and nothing
    is guessed: ValueError naming the missing field."""
    b = (geometry or {}).get("source_mesh_bounds_m")
    if not b:
        raise ValueError("the vehicle geometry has no source_mesh_bounds_m (geometry.json): the size of the car is "
                         "unknown, so its outline and the coverage map cannot be drawn")
    return b[0], b[1]


def body_box(geometry: dict, clearance_m: float = 0.15) -> Tuple[np.ndarray, np.ndarray]:
    """Occluder box of a vehicle without body_profile_m: the mesh bounds (x, half width), clearance .. a flat roof
    (ROOF_Z_ESTIMATE_M, or the top of the bounds if lower). Approximation, labelled in the UI."""
    lo, hi = _mesh_bounds(geometry)
    return np.array([lo[0], -hi[1], clearance_m]), np.array([hi[0], hi[1], min(ROOF_Z_ESTIMATE_M, hi[2])])


def body_boxes(geometry: dict, clearance_m: float = 0.15) -> List[Tuple[np.ndarray, np.ndarray]]:
    """Occluder boxes. A vehicle with a measured outline (geometry.json body_profile_m, vehicle >= v0.2.0): one box per
    slice along the car, so a roof camera sees the ground over the lower bonnet. Otherwise the single body_box."""
    prof = (geometry.get("body_profile_m") or {}).get("slices")
    if not prof:
        return [body_box(geometry, clearance_m)]
    return [(np.array([x0, -hw, clearance_m]), np.array([x1, hw, top])) for x0, x1, hw, top in prof]


def footprint(geometry: dict) -> Tuple[float, float, float, float]:
    lo, hi = _mesh_bounds(geometry)
    return float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1])


def compute(fovs: Sequence[SensorFov], geometry: dict, half_size_m: float = 30.0, res_m: float = 0.2,
            heights: Sequence[float] = HEIGHTS, clearance_m: float = 0.15) -> CoverageMap:
    n = int(round(2 * half_size_m / res_m))
    xs = (np.arange(n) + 0.5) * res_m - half_size_m
    ys = xs.copy()
    X, Y = np.meshgrid(xs, ys)
    boxes = body_boxes(geometry, clearance_m)
    fx0, fx1, fy0, fy1 = footprint(geometry)
    inside = (X >= fx0) & (X <= fx1) & (Y >= fy0) & (Y <= fy1)
    counts = {h: np.zeros_like(X, dtype=np.int16) for h in heights}
    per_sensor: Dict[str, Dict[float, np.ndarray]] = {}
    for f in fovs:
        R = np.array(fr.matrix(f.orientation))          # columns: sensor axes in base_link
        s = np.array(f.position)
        start = s + R[:, 0] * 0.02                             # rays start on the body surface, not inside a box
        own = next((b for b in boxes if ((start >= b[0]) & (start <= b[1])).all()), None)
        if own is not None:
            start = _outside_start(start, *own, others=boxes)
        per_sensor[f.id] = {}
        for h in heights:
            P = np.stack([X, Y, np.full_like(X, h)], axis=-1)
            D = P - s
            L = D @ R                                   # in the sensor frame
            dist = np.linalg.norm(D, axis=-1)
            az = np.degrees(np.arctan2(L[..., 1], L[..., 0]))
            el = np.degrees(np.arctan2(L[..., 2], np.hypot(L[..., 0], L[..., 1])))
            ok = (dist >= f.near_m) & (dist <= f.range_m) & (el >= f.vmin_deg) & (el <= f.vmax_deg)
            if f.hfov_deg < 359.0:
                ok &= lidar_azimuth.in_sector(az, f.hfov_deg, f.az_center_deg)    # hfov wide about az_center (0 = straight ahead, as before)
            for blo, bhi in boxes:
                ok &= ~_segment_hits_box(start, P, blo, bhi)
            ok &= ~inside
            per_sensor[f.id][h] = ok
            counts[h] += ok
    cm = CoverageMap(half_size_m, res_m, xs, ys, counts, per_sensor,
                     footprint=(fx0, fx1, fy0, fy1), wheelbase_m=geometry.get("wheelbase_m"),
                     profile=[(s[0], s[1], s[3]) for s in (geometry.get("body_profile_m") or {}).get("slices", [])])
    cm.stats = zone_stats(cm, X, Y, inside)
    return cm


def _outside_start(p: np.ndarray, lo: np.ndarray, hi: np.ndarray, eps: float = 0.01, others=()) -> np.ndarray:
    """A sensor inside the (over-approximating) body box starts its rays at the nearest box face instead.

    The boxes over-approximate the body, so a sensor on its surface (e.g. on the roof or a pillar) can sit inside one;
    without this every ray from it would count as occluded.
    others: all body boxes. The nearest face that leads out of every box is taken, not one shared with the next slice."""
    if not ((p >= lo) & (p <= hi)).all():
        return p
    d = np.concatenate([p - lo, hi - p])                # distances to the 6 faces
    cand = []
    for k in np.argsort(d, kind="stable"):
        q = p.copy()
        if k < 3:
            q[k] = lo[k] - eps
        else:
            q[k - 3] = hi[k - 3] + eps
        if not any(((q >= b[0]) & (q <= b[1])).all() for b in others):
            return q
        cand.append(q)
    return cand[0]


def _segment_hits_box(a: np.ndarray, B: np.ndarray, lo: np.ndarray, hi: np.ndarray) -> np.ndarray:
    """Vectorised slab test: does the segment a->B[i,j] intersect the axis-aligned box [lo, hi]?"""
    d = B - a
    tmin = np.zeros(B.shape[:-1]); tmax = np.ones(B.shape[:-1])
    for k in range(3):
        dk = d[..., k]
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo[k] - a[k]) / dk
            t2 = (hi[k] - a[k]) / dk
        par = np.abs(dk) < 1e-12
        outside_par = par & ((a[k] < lo[k]) | (a[k] > hi[k]))
        tlo = np.where(par, -np.inf, np.minimum(t1, t2))
        thi = np.where(par, np.inf, np.maximum(t1, t2))
        tmin = np.maximum(tmin, tlo); tmax = np.minimum(tmax, thi)
        tmax = np.where(outside_par, -1.0, tmax)
    return tmin <= tmax


def _dist_to_footprint(X, Y, lo, hi):
    dx = np.maximum(np.maximum(lo[0] - X, 0), X - hi[0])
    dy = np.maximum(np.maximum(lo[1] - Y, 0), Y - hi[1])
    return np.hypot(dx, dy)


def zone_stats(cm: CoverageMap, X, Y, inside) -> Dict[float, Dict[str, Dict[str, float]]]:
    lo = np.array([cm.footprint[0], cm.footprint[2]]); hi = np.array([cm.footprint[1], cm.footprint[3]])
    dist = _dist_to_footprint(X, Y, lo, hi)
    ang = (np.degrees(np.arctan2(Y, X)) + 360.0) % 360.0
    out = {}
    for h, c in cm.counts.items():
        out[h] = {}
        for zname, z0, z1 in ZONES:
            out[h][zname] = {}
            zmask = (dist >= z0) & (dist < z1) & ~inside & (np.abs(X) <= cm.half_size_m) & (np.abs(Y) <= cm.half_size_m)
            for sname, a0, a1 in SECTORS:
                a = ang if sname != "front" else ((ang + 180.0) % 360.0) - 180.0
                smask = zmask & (a >= a0) & (a < a1)
                tot = int(smask.sum())
                out[h][zname][sname] = round(100.0 * float((c[smask] > 0).sum()) / tot, 1) if tot else 0.0
    return out


def coverage_warnings(cm: CoverageMap, height: float = 0.5, threshold_pct: float = 50.0) -> List[str]:
    """Rig-validation warnings for poorly covered zone/sector pairs (never errors)."""
    w = []
    for zname, sectors in cm.stats.get(height, {}).items():
        for sname, pct in sectors.items():
            if pct < threshold_pct:
                w.append(f"{sname} {zname}: {pct:.0f}% covered at {height:.1f} m height")
    return w


def render_rgb(cm: CoverageMap, height: float = 0.5, colours: Optional[Dict[str, Tuple[int, int, int]]] = None) -> np.ndarray:
    """Top-down image (rows = +Y up): grey = blind, per-sensor colour blend where seen, white = vehicle footprint."""
    colours = colours or {}
    palette = {"camera": (70, 130, 255), "lidar": (60, 200, 90), "radar": (255, 150, 40)}
    img = np.full(cm.counts[height].shape + (3,), 55, dtype=np.float32)
    acc = np.zeros_like(img); n = np.zeros(cm.counts[height].shape, dtype=np.float32)
    for sid, grids in cm.per_sensor.items():
        col = np.array(colours.get(sid, palette.get(sid.split("_")[0], (180, 180, 180))), dtype=np.float32)
        g = grids[height]
        acc[g] += col; n[g] += 1
    seen = n > 0
    img[seen] = acc[seen] / n[seen, None]
    X, Y = np.meshgrid(cm.xs, cm.ys)
    fp = (X >= cm.footprint[0]) & (X <= cm.footprint[1]) & (Y >= cm.footprint[2]) & (Y <= cm.footprint[3])
    img[fp] = 235
    return np.flipud(img).astype(np.uint8)
