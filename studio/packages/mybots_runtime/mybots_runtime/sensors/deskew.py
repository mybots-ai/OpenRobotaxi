"""Lidar de-skew (C5 investigation 2026-11-24, docs/gates_v010/C5_MOTION_OFFSET.md). Pure numpy.

A 10 Hz RTX lidar scan spans 100 ms; the simulator renders it from the scene states of the control ticks inside that
window (30 Hz: up to 4 states). A recording stamps the whole scan with ONE pose (`t_ns` / `pose_map`), so while the
vehicle moves, points rendered from another tick are displaced by v x (that tick - t_ns): up to ~33 ms x speed
(6.7 cm at 2 m/s across the travel direction). Measured rule (corrected 2026-11-24 after the r01_rad_lh investigation; 8 lidars, 1.6 M wall points):

    window start W0 = rtx_scan_end_ns - scan period (100 ms at 10 Hz)
    t_offset < TICK/2:  t_scene = W0                      (between two control ticks: pose interpolated)
    otherwise:          t_scene = W0 + TICK/2 + TICK * floor((t_offset - TICK/2) / TICK)   (a control tick)

with TICK = 1/30 s and t_offset_ns the point's RTX timeOffsetNs (column 4 of the scan array). De-skewed map points use
the base_link pose of that tick (from the scan's `scene_poses`, or from events.jsonl for older recordings).
"""
from __future__ import annotations

import numpy as np

from mybots_runtime import frames

TICK_NS = 1e9 / 30.0


def scene_time_ns(rtx_scan_end_ns: int, t_offset_ns: np.ndarray, tick_ns: float = TICK_NS, scan_period_ns: float = 1e8):
    """Sim time of the scene state each point was rendered from (measured 2026-11-24 on 1.6 M garage-wall points of
    8 lidars, docs/gates_v010/R01_INVESTIGATION.md): the scan window starts scan_period before rtx_scan_end; the first
    half tick of the window is the scene at the window start (between two control ticks: pose interpolated); after that
    the scene changes at every control tick, i.e. at window start + TICK/2 + k TICK. Validated at 10 Hz."""
    t = np.asarray(t_offset_ns, float)
    start = rtx_scan_end_ns - scan_period_ns
    k = np.floor((t - tick_ns / 2) / tick_ns)
    return np.where(t < tick_ns / 2, start, start + tick_ns / 2 + k * tick_ns)


def _pose_lookup(poses):
    """poses: [(t_ns, [x, y, z, qw, qx, qy, qz]), ...] (control ticks) -> function t -> pose, linearly interpolated
    between ticks (normalised quaternion lerp; exact at the ticks)."""
    T = np.array([p[0] for p in poses], float)
    P = np.array([p[1] for p in poses], float)
    o = np.argsort(T); T, P = T[o], P[o]
    for i in range(1, len(P)):                              # same hemisphere for the quaternion lerp
        if np.dot(P[i, 3:], P[i - 1, 3:]) < 0:
            P[i, 3:] = -P[i, 3:]

    def look(ts):
        out = []
        for t in np.atleast_1d(np.asarray(ts, float)):
            j = int(np.clip(np.searchsorted(T, t), 1, len(T) - 1))
            a = float(np.clip((t - T[j - 1]) / (T[j] - T[j - 1]), 0.0, 1.0)) if T[j] != T[j - 1] else 0.0
            q = (1 - a) * P[j - 1] + a * P[j]
            q[3:] /= np.linalg.norm(q[3:])
            out.append(q)
        return np.array(out)
    return look


def scene_time_grid_ns(scan_t_ns: int, t_offset_ns: np.ndarray, grid_hz: float) -> np.ndarray:
    """Any-rate recordings (2026-11-26; t_ns = RTX scan start, t_offset_ns relative to it): the scene a point was rendered
    from is the last render-grid step at or before its RTX time ("grid floor"). Measured: 30 Hz max 0.04 cm, 150 Hz
    0.16 cm, 300 Hz 0.26 cm on moving garage-wall fits."""
    step = 1e9 / float(grid_hz)
    t = scan_t_ns + np.asarray(t_offset_ns, float)
    return np.floor(t / step + 1e-9) * step


def deskew_to_map(points: np.ndarray, row: dict, extrinsic: dict, poses=None, grid_hz: float = None,
                  format_version: int = None) -> np.ndarray:
    """Sensor-frame points (N x >= 5: x, y, z, intensity, t_offset_ns) -> map points, each with the base_link pose of the
    scene that rendered it. `poses` defaults to the scan's recorded `scene_poses`. Any-rate recordings (rows with
    format_version 2) need `grid_hz` (grid floor); version 3 and 4 (motion BVH; 4 = 3 for lidar) place each point with the pose at its
    own time; version 1 uses the 30 Hz tick rule. With grid_hz the version is mandatory; a version-2/3 row under the
    version-1 rule is refused."""
    poses = poses if poses is not None else row["scene_poses"]
    period = float(row.get("scan_period_ns") or 1e8)
    if grid_hz and not format_version:
        raise ValueError("pass format_version (meta['format_version']): versions 2 and 3 de-skew differently")
    v = format_version or 1
    if v not in (1, 2, 3, 4):
        raise ValueError(f"recording format version {v!r}: no de-skew rule known (docs/RECORDING_FORMAT.md, "
                         f"'Format versions')")
    if v in (3, 4):                                        # motion BVH: each point with the pose at its own time
        # format 4 = format 3 for camera / lidar streams (old or internal runs with an ultrasonic stream; D1 option A)
        ts = row["t_ns"] + np.asarray(points[:, 4], float)
        Pb = np.asarray(points[:, :3], float) @ np.array(frames.matrix(extrinsic["quaternion_wxyz"])).T + np.array(extrinsic["translation_m"])
        look = _pose_lookup(poses)
        out = np.empty_like(Pb)
        q = np.round(ts, -4)                               # 10 us groups (0.04 mm at 4 m/s)
        for t in np.unique(q):
            m = q == t
            pose = look([t])[0]
            out[m] = Pb[m] @ np.array(frames.matrix(pose[3:])).T + pose[:3]
        return out
    if v == 1 and "coverage_gap_ns" in row:
        raise ValueError("format-2 (any-rate) lidar row: pass grid_hz / format_version=2 (the version-1 rule would "
                         "place points with wrong scene times)")
    if v == 2:
        if not grid_hz:
            raise ValueError("any-rate recording: pass grid_hz (meta.json timing.grid_hz)")
        ts = scene_time_grid_ns(row["t_ns"], points[:, 4], grid_hz)
    else:
        ts = scene_time_ns(row["rtx_scan_end_ns"], points[:, 4], scan_period_ns=period)
    Pb = np.asarray(points[:, :3], float) @ np.array(frames.matrix(extrinsic["quaternion_wxyz"])).T + np.array(extrinsic["translation_m"])
    look = _pose_lookup(poses)
    out = np.empty_like(Pb)
    for t in np.unique(ts):
        m = ts == t
        pose = look([t])[0]
        R = np.array(frames.matrix(pose[3:]))
        out[m] = Pb[m] @ R.T + pose[:3]
    return out
