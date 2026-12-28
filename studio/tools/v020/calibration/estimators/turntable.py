"""Turntable measurements from read-back poses (rules CAL-T1..T4). Pure numpy, no Kit.

Inputs are the per-physics-step read-backs the runner records: t_s (simulated time), deck_yaw_deg, chassis_yaw_deg,
chassis linear / angular speed. Limits come from the caller (the approved rules), never typed here.
deck_yaw_deg for a judged run = PhysX's own unrounded quaternion, yaw by atan2 (approved read-back fix, user answers
round 2 2026-12-16 item 2; DECK_YAW_SOURCE_PHYSX below), never the deck's USD rotate op.
"""
from __future__ import annotations

import numpy as np


def unwrap_deg(yaw_deg) -> np.ndarray:
    return np.degrees(np.unwrap(np.radians(np.asarray(yaw_deg, dtype=float))))


# ---------------------------------------------------------------------------------------------------------------------
# Approved read-back fix (user answers round 2, 2026-12-16, item 2: "Read-back fix (PhysX orientation for the deck angle
# and the 360° cut): APPROVED"). The judged deck yaw comes from PhysX's own unrounded rigid-body quaternion (x, y, z, w;
# omni.physx get_rigidbody_transformation, _physx.pyi:1606-1619), yaw by atan2; never from the deck's USD rotate op.
DECK_YAW_SOURCE_PHYSX = "physx_quaternion_atan2"


def yaw_deg_from_xyzw(q) -> np.ndarray:
    """Yaw about +Z (deg) of quaternions given as (..., 4) in (x, y, z, w) order, by atan2 (no acos, so no step near
    yaw 0). Same formula as kit_stage.yaw_from_xyzw, vectorised."""
    q = np.asarray(q, dtype=float)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.degrees(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def rotation_angle_deg(q0_xyzw, q1_xyzw) -> np.ndarray:
    """Angle (deg) of the rotation from q0 to q1, quaternions (..., 4) in (x, y, z, w) order (PhysX's order,
    get_rigidbody_transformation, _physx.pyi:1606-1619). Each quaternion is normalised in float64 first; the angle is
    2 atan2(|v|, |w|) of the relative quaternion conj(q0) q1 (v its vector part, w its scalar part).
    Computation fix after C8 (F2, 2026-12-17; rules change log, CAL-T1): the earlier 2 acos(min(1, |q0 . q1|)) on the
    raw float32 PhysX quaternions reads |q|^2 (0.99999976 .. 1.00000009 in C8 run 1) as a rotation, 18-31 deg/s at
    600 Hz for a resting body (acos has infinite slope at 1). Here the vector part is a difference of the components,
    so float32 rounding gives about 1e-7 rad per step (about 0.004 deg/s at 600 Hz), not a fake rotation."""
    a = np.asarray(q0_xyzw, dtype=float)
    b = np.asarray(q1_xyzw, dtype=float)
    a = a / np.linalg.norm(a, axis=-1, keepdims=True)
    b = b / np.linalg.norm(b, axis=-1, keepdims=True)
    x0, y0, z0, w0 = (a[..., i] for i in range(4))
    x1, y1, z1, w1 = (b[..., i] for i in range(4))
    w = w0 * w1 + x0 * x1 + y0 * y1 + z0 * z1                              # scalar part of conj(q0) q1
    vx = w0 * x1 - x0 * w1 - (y0 * z1 - z0 * y1)                          # vector part: w0 v1 - w1 v0 - v0 x v1
    vy = w0 * y1 - y0 * w1 - (z0 * x1 - x0 * z1)
    vz = w0 * z1 - z0 * w1 - (x0 * y1 - y0 * x1)
    return np.degrees(2.0 * np.arctan2(np.sqrt(vx * vx + vy * vy + vz * vz), np.abs(w)))


def windowed_linear_speed(t_s, pos, hold_s: float) -> np.ndarray:
    """CAL-T1 chassis linear speed (m/s) per sample k: the largest distance between any two positions inside the hold
    window [t_k - hold_s, t_k], divided by hold_s (hold_s = the rules' T1_hold_s, frozen_limits_rev8.json, passed by the
    caller):  v(t_k) = max over s, s' in [t_k - hold_s, t_k] of |p(s) - p(s')| / hold_s.
    NaN until a full window exists (t_k - t_0 < hold_s); a NaN never counts as below the limit (settled() compares
    with <).
    History (rules change log row 8, CAL-T1, limit 1 mm/s unchanged; computation fixes, for the lead):
    D1 (2026-12-17): the per-step |p1 - p0| x 600 Hz read the float32 rounding of the PhysX chassis position (1.9e-6 m
    at y = -30 m) as 1.14 mm/s per step; replaced by the end-to-end displacement |p(t) - p(t - hold_s)| / hold_s.
    T1 window fix (lead decision, 2026-12-17): the end-to-end displacement misses motion that returns within the
    window (a 5 mm sine at 1 Hz reads about 0 over 1 s; suspension bounce is what settle must catch). Of the two
    candidates, max over s of |p(s) - p(t - hold_s)| (anchored at the window start) and the max pairwise distance in
    the window, this is the pairwise one: it is never smaller than the anchored one (the anchored pairs are a subset)
    and at most twice it (triangle inequality), so it is the conservative choice. Known limit: it is a window
    diameter, not a speed: a still chassis reads its own position noise (float32 spread, about 4e-6 m/s at
    y = -30 m), and a motion of amplitude a reads up to 2a / hold_s whatever its frequency; motion slower than the
    window reads its displacement within one window.
    The window starts at the sample closest to t_k - hold_s (physics steps are uniform); a sample further than half a
    step from it gives NaN. Exact diameter by intervals: D[a, b] = max(D[a, b-1], D[a+1, b], |p(b) - p(a)|), one
    vectorised pass per window length (O(window samples x samples), no N x N array)."""
    t = np.asarray(t_s, dtype=float)
    p = np.asarray(pos, dtype=float).reshape(len(t), -1)
    n = len(t)
    out = np.full(n, np.nan)
    if n < 2 or not hold_s > 0:
        return out
    half = 0.5 * float(np.median(np.diff(t)))
    j = np.clip(np.searchsorted(t, t - hold_s - half), 0, n - 1)        # first sample at or after t - hold - half
    ok = (t - t[0] >= hold_s - half) & (np.abs(t[j] - (t - hold_s)) <= half)
    if not ok.any():
        return out
    k_ok = np.nonzero(ok)[0]
    length = k_ok - j[k_ok] + 1                                           # samples in the window of k (inclusive)
    want = {}
    for L in np.unique(length):
        want[int(L)] = k_ok[length == L]
    d = np.zeros(n)                                                       # d[a] = diameter of p[a : a + L]
    for L in range(2, int(length.max()) + 1):
        m = n - L + 1
        pair = np.linalg.norm(p[L - 1:] - p[:m], axis=1)                  # |p(a + L - 1) - p(a)|
        d = np.maximum(np.maximum(d[:m], d[1:m + 1]), pair)
        if L in want:
            ks = want[L]
            out[ks] = d[ks - L + 1] / hold_s
    if 1 in want:
        out[want[1]] = 0.0
    return out


def physx_speed_summary(t_s, angvel_z_dps, t_from_s, t_to_s) -> dict:
    """C8 F5 (information, not judged): PhysX's own deck angular velocity about z (deg/s, USD physics:angularVelocity,
    usdPhysics/schema.usda:187-193 "Units: degrees/second") over [t_from_s, t_to_s): mean, extremes, samples and how
    many distinct values (PhysX writes USD on the render grid, not every physics step: C8 run 1 deck pose). NaN samples
    (not written) are counted, not averaged. Plan section 13 item 5: "steady PhysX speed about 6 deg/s (C2 run 3:
    5.999)"."""
    t = np.asarray(t_s, dtype=float)
    w = np.asarray(angvel_z_dps, dtype=float)
    m = (t >= t_from_s) & (t < t_to_s)
    ok = m & np.isfinite(w)
    out = dict(window_s=[float(t_from_s), float(t_to_s)], samples=int(m.sum()), samples_not_written=int((m & ~ok).sum()),
               source="USD physics:angularVelocity z of the deck (PhysX write-back), as tryout_c2_or68_podium.py")
    if not ok.any():
        return dict(out, mean_dps=None, min_dps=None, max_dps=None, distinct_values=0)
    v = w[ok]
    return dict(out, mean_dps=float(v.mean()), min_dps=float(v.min()), max_dps=float(v.max()),
                distinct_values=int(len(np.unique(v))))


def cut_index(deck_yaw_deg, i_start: int, turn_deg: float = 360.0):
    """Index of the first sample after i_start at which the unwrapped |deck angle - angle at i_start| reaches turn_deg
    (the runner's cut: drive target set to 0 there). None if never reached."""
    y = unwrap_deg(deck_yaw_deg)
    a = np.abs(y[i_start:] - y[i_start])
    k = np.nonzero(a >= float(turn_deg))[0]
    return None if not len(k) else int(i_start + k[0])


def require_physx_deck_yaw(source: str | None) -> None:
    """Refuse a judged turntable measurement whose deck yaw is not PhysX's orientation (approved read-back fix)."""
    if source != DECK_YAW_SOURCE_PHYSX:
        raise ValueError(f"deck yaw source {source!r}: judged deck angle and the 360 deg cut must come from PhysX's "
                         f"orientation ({DECK_YAW_SOURCE_PHYSX}), user answers round 2 item 2")


def turn_angle(t_s, deck_yaw_deg) -> float:
    y = unwrap_deg(deck_yaw_deg)
    return float(abs(y[-1] - y[0]))


def speed_windows(t_s, deck_yaw_deg, window_s=0.5):
    """Finite-difference speed over consecutive windows (deg/s). Returns (window start times, speeds)."""
    t = np.asarray(t_s, dtype=float)
    y = unwrap_deg(deck_yaw_deg)
    starts, speeds = [], []
    t0 = t[0]
    while t0 + window_s <= t[-1] + 1e-9:
        i0 = int(np.searchsorted(t, t0))
        i1 = int(np.searchsorted(t, t0 + window_s))
        i1 = min(i1, len(t) - 1)
        if t[i1] > t[i0]:
            starts.append(t[i0])
            speeds.append((y[i1] - y[i0]) / (t[i1] - t[i0]))
        t0 += window_s
    return np.array(starts), np.abs(np.array(speeds))


def ramp_time(t_s, deck_yaw_deg, t_start_s, set_dps, frac=0.95, window_s=0.5):
    """Seconds from the start command until a window speed first reaches frac * set speed (None if never)."""
    ts, v = speed_windows(t_s, deck_yaw_deg, window_s)
    ok = np.nonzero((ts >= t_start_s) & (v >= frac * set_dps))[0]
    return None if not len(ok) else float(ts[ok[0]] + window_s - t_start_s)


def speed_accuracy(t_s, deck_yaw_deg, t_from_s, t_to_s, set_dps, window_s=0.5) -> dict:
    ts, v = speed_windows(t_s, deck_yaw_deg, window_s)
    m = (ts >= t_from_s) & (ts + window_s <= t_to_s)
    v = v[m]
    if not len(v):
        return dict(windows=0)
    return dict(windows=int(len(v)), mean_dps=float(v.mean()), mean_err_pct=float(100 * (v.mean() - set_dps) / set_dps),
                worst_err_pct=float(100 * np.max(np.abs(v - set_dps)) / set_dps))


def stop_time(t_s, deck_yaw_deg, t_stop_seen_s, rest_dps):
    """Simulated seconds from the stop being seen until the per-step deck speed stays below rest_dps to the end of
    the record (None if it never does, or if the record ends while still moving)."""
    t = np.asarray(t_s, dtype=float)
    y = unwrap_deg(deck_yaw_deg)
    v = np.abs(np.diff(y) / np.diff(t))                  # speed between step k and k+1
    i = int(np.searchsorted(t, t_stop_seen_s))
    if i >= len(v):
        return None
    moving = np.nonzero(v[i:] >= rest_dps)[0]
    if not len(moving):
        return 0.0
    k = i + int(moving[-1]) + 1                          # first step after the last moving interval
    if k >= len(t) - 1:
        return None
    return float(t[k] - t_stop_seen_s)


def chassis_drift(deck_yaw_deg, chassis_yaw_deg) -> float:
    """Largest |(chassis - deck) - start value| in deg (CAL-T2 second rule)."""
    rel = unwrap_deg(chassis_yaw_deg) - unwrap_deg(deck_yaw_deg)
    return float(np.max(np.abs(rel - rel[0])))


def settled(t_s, lin_mps, ang_dps, lin_max, ang_max, hold_s):
    """First time (s) from which both speeds stay below their limits for hold_s; None if never (CAL-T1)."""
    t = np.asarray(t_s, dtype=float)
    ok = (np.asarray(lin_mps) < lin_max) & (np.asarray(ang_dps) < ang_max)
    start = None
    for k in range(len(t)):
        if ok[k]:
            start = t[k] if start is None else start
            if t[k] - start >= hold_s:
                return float(start)
        else:
            start = None
    return None


def coverage_gaps(frame_chassis_yaw_deg) -> float:
    """Largest gap (deg) in the chassis yaw covered by a sensor's frames over 0..360 (CAL-F1), wrap included."""
    a = np.sort(np.mod(np.asarray(frame_chassis_yaw_deg, dtype=float), 360.0))
    if not len(a):
        return 360.0
    gaps = np.diff(np.concatenate([a, [a[0] + 360.0]]))
    return float(gaps.max())


# ---------------------------------------------------------------------------------------------------------------------
# Drive law and inertia (C2 diagnosis, 2026-12-16). Units as the UsdPhysics schema states them
# (omni.usd.libs-1.0.3 usdPhysics/schema.usda, sha256 1c7983c6...5bce063): a drive is "an implicit force-limited damped
# spring: Force or acceleration = stiffness * (targetPosition - position) + damping * (targetVelocity - velocity)"
# (:797-799); angular targetVelocity in deg/s (:836-843); angular damping in mass*DIST^2/second/degrees (:846-852), i.e.
# N m s/deg with metersPerUnit 1 and kg; maxForce for an angular drive is a torque, mass*DIST^2/s^2 = N m, default inf
# (:814-821). With stiffness 0 the drive torque is damping * speed error.

DEG_PER_RAD = 180.0 / np.pi


def drive_torque_nm(damping_nms_per_deg, target_dps, actual_dps):
    """Torque of a pure velocity drive (stiffness 0, type force): damping [N m s/deg] * (target - actual) [deg/s]."""
    return float(damping_nms_per_deg) * (np.asarray(target_dps, dtype=float) - np.asarray(actual_dps, dtype=float))


def drive_time_constant_s(inertia_kgm2: float, damping_nms_per_deg: float) -> float:
    """tau = I / D_rad with D_rad = D * 180/pi (N m s/rad): the first-order approach of a pure velocity drive to its
    target when nothing else acts (I dw/dt = D_rad (w_t - w))."""
    return float(inertia_kgm2) / (float(damping_nms_per_deg) * DEG_PER_RAD)


def first_window_fraction(tau_s: float, window_s: float = 0.5) -> float:
    """Mean speed over the first window after a step command, as a fraction of the target, for w = w_t (1 - e^-t/tau)
    (what ramp_time sees in its first 0.5 s window)."""
    if tau_s <= 0:
        return 1.0
    return float(1.0 - (tau_s / window_s) * (1.0 - np.exp(-window_s / tau_s)))


def damping_for_ramp(inertia_kgm2: float, window_s: float = 0.5, frac: float = 0.95) -> float:
    """Smallest damping (N m s/deg) for which ramp_time reports window_s, i.e. the first window's mean speed reaches
    frac of the target, with no resisting torque (bisection on tau; first_window_fraction falls as tau grows)."""
    lo, hi = 0.0, window_s
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        if first_window_fraction(mid, window_s) >= frac:
            lo = mid
        else:
            hi = mid
    return float(inertia_kgm2) / (lo * DEG_PER_RAD)


def steady_speed_dps(target_dps: float, damping_nms_per_deg: float, resisting_torque_nm: float) -> float:
    """Steady speed of a pure velocity drive against a constant resisting torque: D (w_t - w) = T  ->  w = w_t - T / D.
    Inertia does not appear: without resistance the steady speed is the target at any inertia."""
    return float(target_dps) - float(resisting_torque_nm) / float(damping_nms_per_deg)


def damping_for_speed_error(resisting_torque_nm: float, target_dps: float, max_error_frac: float) -> float:
    """Damping that keeps the steady error of a constant resisting torque within max_error_frac of the target."""
    return float(resisting_torque_nm) / (float(target_dps) * float(max_error_frac))


def viscous_coefficient_nms_per_deg(damping_nms_per_deg, target_dps, speed_dps):
    """Resisting coefficient c (N m s/deg) of a viscous load T = c w balanced by the drive: D (w_t - w) = c w ->
    c = D (w_t - w) / w. The same c at every D means a viscous (speed-proportional) resistance (C2 run 2)."""
    w = np.asarray(speed_dps, dtype=float)
    return float(damping_nms_per_deg) * (float(target_dps) - w) / w


def steady_speed_viscous_dps(target_dps: float, damping_nms_per_deg: float, c_nms_per_deg: float) -> float:
    """Steady speed of a pure velocity drive against a viscous load c (N m s/deg): w = w_t D / (D + c)."""
    d = float(damping_nms_per_deg)
    return float(target_dps) * d / (d + float(c_nms_per_deg))


def sticky_tire_yaw_coefficient_nms_per_rad(mass_kg, diagonal_inertia, com_body, row_points_body,
                                            longitudinal_damping, lateral_damping) -> float:
    """MODEL (row form not documented by NVIDIA; matched against C2 run 2): yaw damping of the PhysX vehicle's
    "sticky tire" velocity constraints frozen on a chassis that turns about its vertical body axis. Per wheel two rows
    (longitudinal body x, lateral body y) at row_points_body; each row an implicit damper with coefficient
    damping * m_eff (acceleration-spring form: per step the row velocity falls by d dt / (1 + d dt) when alone),
    m_eff = 1 / (1/m + a^T I^-1 a), a = r x dir, r = point - centre of mass (body frame, principal axes = body axes).
    Yaw coefficient = sum damping * m_eff * a_z^2 (N m s/rad). Damping per second as authored
    (PhysxSchema schema.usda:4176-4219)."""
    inv_i = 1.0 / np.asarray(diagonal_inertia, dtype=float)
    com = np.asarray(com_body, dtype=float)
    tot = 0.0
    for p in row_points_body:
        r = np.asarray(p, dtype=float) - com
        for d, u in ((longitudinal_damping, (1.0, 0.0, 0.0)), (lateral_damping, (0.0, 1.0, 0.0))):
            a = np.cross(r, np.asarray(u))
            m_eff = 1.0 / (1.0 / float(mass_kg) + float(np.sum(a * a * inv_i)))
            tot += float(d) * m_eff * a[2] ** 2
    return tot


def _quat_xyzw_to_matrix(q) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def inertia_about_axis(mass_kg, diagonal_inertia, com_body, principal_axes_xyzw, body_rot, body_pos,
                       axis_point=(0.0, -30.0, 0.0), axis_dir=(0.0, 0.0, 1.0)) -> dict:
    """Moment of inertia of one rigid body about a world axis, from PhysX's mass read-back (kit_stage.
    query_rigid_body_mass: mass, principal moments, centre of mass and principal-axes quaternion x,y,z,w, both in the
    body frame; C1 run 2 deck COM (-0.002, 0.000, 0.016) shows the body frame) and the body's world pose
    (body_rot: 3x3 rotation for column vectors, body_pos: origin). Parallel-axis theorem:
    I_axis = n^T R I_principal R^T n + m |r_perp|^2, r_perp = COM's offset from the axis, normal to it."""
    n = np.asarray(axis_dir, dtype=float)
    n = n / np.linalg.norm(n)
    rb = np.asarray(body_rot, dtype=float).reshape(3, 3)
    r = rb @ _quat_xyzw_to_matrix(principal_axes_xyzw)
    i_world = r @ np.diag(np.asarray(diagonal_inertia, dtype=float)) @ r.T
    com_w = np.asarray(body_pos, dtype=float) + rb @ np.asarray(com_body, dtype=float)
    d = com_w - np.asarray(axis_point, dtype=float)
    perp = d - np.dot(d, n) * n
    about_com = float(n @ i_world @ n)
    offset = float(np.linalg.norm(perp))
    return dict(about_com_kgm2=about_com, com_offset_m=offset, parallel_axis_kgm2=float(mass_kg) * offset ** 2,
                total_kgm2=about_com + float(mass_kg) * offset ** 2, com_world=[float(v) for v in com_w])
