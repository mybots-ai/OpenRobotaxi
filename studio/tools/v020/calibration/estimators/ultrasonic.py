"""Ultrasonic range to the 75 mm pole (rules CAL-U1 / CAL-U2). No position estimate (user decision 2026-12-16).

Pole diameter 0.075 m: Bosch USS Gen 6 factsheet, "Reference object: 75mm standard pole"
(https://www.boschaftermarket.com/xrm/media/images/services/news_3/23_1_ultrasonic_sensors_generation_6/factsheet_bosch_uss6_en.pdf).
The analytic distance is geometry of the surveyed pole, not a sensor model.

Reported range = Agent U's per-ray range [S3r] (lead decision 2026-12-16, L2): range_i = |ray_end_points_world_i -
ray_origins_world_i| (both world, IRaycastSensor.hpp:45-46; bindings/_physics_sensors.pyi:314-323), for a ray whose
hit prim path is non-empty; an empty path is a miss (observed in U's rays1, not documented by NVIDIA). Depth origin =
the mount (U's A1a branch "origin"). NVIDIA's `depths` field is NOT used: in 6.1 it has stride 0 and repeats one value
for all rays (U's [S3d], rays1); it is recorded only as a flagged raw field, and no miss is read from maxRange.

hit_prim_paths exist only when the sensor prim has reportHitPrimPaths = true: NVIDIA's default is false
(generatedSchema.usda:321 `bool reportHitPrimPaths = 0`, isaacsim.robot.schema, sha256 0bfa7cec...5dc9;
impl/raycast.py:129 `_DEFAULT_REPORT_HIT_PRIM_PATHS = False` and :234, sha256 d658187b...a21d; IRaycastSensor.hpp:44
"nullptr unless reportHitPrimPaths", sha256 8e283365...f8c1). Without it a pole hit cannot be identified, so
judge_raycast_frame refuses the frame rather than reporting "no pole hit".

Reference distance for CAL-U1 (Physics Raycast), user answers round 2 (2026-12-16) item 4, verbatim: "the true range
is the shortest distance from the head origin to the pole surface within the 25° half-angle cone (the nearest object in
the beam is what the sensor should report). Apply it to A2 and C30." -> cone_reference_distance (same definition and
result as Agent U's pole_reference.py, U commit 0c1868a). Acoustic (CAL-U2) keeps the axis reference ("Acoustic rows
(B2, CAL-U2) keep the axis reference, because the Acoustic beam is UNKNOWN") -> axis_reference_distance.
Lead/agent detail, PROPOSED (not the user's words): "pole surface" = the side surface of the surveyed vertical cylinder
(radius 0.0375 m, z from the targets file); for a head origin between the pole's z ends and outside its radius, no cap
point can be nearer than a side point in the same direction (the line of sight enters through the side), so caps are
not searched; other geometry is refused (ValueError).

C30 limit term: **e_geom APPROVED by the user in round 3 item 2, labelled PROPOSED** (APPROVAL_BATCH_1_ANSWERS_3.md:
"C30: (b) e_geom APPROVED, labelled PROPOSED, computed from authored ray directions and the surveyed pole only, frozen
before job C4c"). e_geom = (nearest exact intersection of the AUTHORED rays with the surveyed pole) - (cone reference),
at least 0. The revision-7 term e_pattern + e_vertical is NOT approved and not used by judge_raycast_frame (the two
functions stay for the record and their old tests only).
ENFORCED IN CODE: the ray directions of e_geom are the AUTHORED rayDirections (sensor frame, read back from the NVIDIA
prim and kept in the stream's meta.json) composed with the RECORDED head pose (pinned mount pose x chassis pose of the
reading's step, head_pose_world). judge_raycast_frame accepts them only as an AuthoredRays object (built from the meta
by AuthoredRays.from_meta) and a HeadPose; it never takes world directions, and never derives directions from NVIDIA's
measured end points minus origins (those give the reported range only; their angle to the authored directions is
listed as information, `authored_vs_measured_max_deg`).
"""
from __future__ import annotations

import math

import numpy as np

POLE_RADIUS_M = 0.075 / 2
HALF_CONE_DEG = 25.0      # half of the OR68 design_fov_deg 50 (pinned vehicle v0.2.0 data/or68/mounts.json, all 8 heads)


def _unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    n = float(np.linalg.norm(v))
    if n == 0.0:
        raise ValueError("zero vector")
    return v / n


def _check_geometry(origin, axis_xy, z0, z1, radius):
    o = np.asarray(origin, dtype=float)
    if not (z0 <= o[2] <= z1):
        raise ValueError(f"head origin z {o[2]:.4f} outside the pole's z range [{z0}, {z1}]: not supported")
    if math.hypot(o[0] - axis_xy[0], o[1] - axis_xy[1]) <= radius:
        raise ValueError("head origin inside the pole radius")
    return o


def _side_distance(o, b, axis_xy, z0, z1, radius, c, phi):
    """For pole-side vertical lines at angles phi: shortest distance from o to a point of the line inside the cone
    (half-angle acos(c) about unit b) and inside [z0, z1]; inf where the line has no such point. Exact per line:
    g(s) = (v . b) - c |v| is concave along the line (s = z - o_z), so its feasible set is one interval, whose ends are
    the roots of (B^2 - c^2) s^2 + 2 A B s + (A^2 - c^2 H^2) = 0."""
    phi = np.asarray(phi, dtype=float)
    hx = axis_xy[0] + radius * np.cos(phi) - o[0]
    hy = axis_xy[1] + radius * np.sin(phi) - o[1]
    H2 = hx * hx + hy * hy
    A = hx * b[0] + hy * b[1]
    B = b[2]
    k = B * B - c * c                                         # < 0 (checked by the caller)
    rad = A * A + k * H2
    ok = rad >= 0.0
    sq = np.sqrt(np.where(ok, rad, 0.0))
    r1 = (-A * B + c * sq) / k
    r2 = (-A * B - c * sq) / k
    ok &= A + B * 0.5 * (r1 + r2) > 0.0                      # the forward nappe, not the backward one
    lo = np.maximum(np.minimum(r1, r2), z0 - o[2])
    hi = np.minimum(np.maximum(r1, r2), z1 - o[2])
    ok &= lo <= hi
    s = np.clip(0.0, lo, hi)
    d = np.sqrt(H2 + s * s)
    return np.where(ok, d, np.inf), s


def cone_reference_distance(origin, boresight, pole_axis_xy, z0, z1, radius=POLE_RADIUS_M,
                            half_angle_deg=HALF_CONE_DEG, n_phi=3600):
    """User answers round 2, item 4 (CAL-U1 / C30, and U's A2): shortest distance (m) from the head origin to the pole
    surface within the half-angle cone about the head's boresight (all world coordinates, from the recorded pose of the
    frame's own physics step). None when no point of the pole surface lies inside the cone. Sampled over the pole's
    circumference (n_phi) and refined twice locally; exact per vertical line (_side_distance). Returns dict(distance_m,
    point, angle_deg)."""
    o = _check_geometry(origin, pole_axis_xy, z0, z1, radius)
    b = _unit(boresight)
    c = math.cos(math.radians(float(half_angle_deg)))
    if abs(b[2]) >= c:
        raise ValueError("boresight elevation not below the cone half-angle complement: not supported")
    step = 2.0 * math.pi / n_phi
    phi = np.arange(n_phi) * step
    d, _ = _side_distance(o, b, pole_axis_xy, z0, z1, radius, c, phi)
    k = int(np.argmin(d))
    if not np.isfinite(d[k]):
        return None
    best_phi, best_d = float(phi[k]), float(d[k])
    for _ in range(3):                                        # local refinement: +-1 step, 400 samples, three times
        loc = best_phi + np.linspace(-step, step, 401)
        dl, _ = _side_distance(o, b, pole_axis_xy, z0, z1, radius, c, loc)
        j = int(np.argmin(dl))
        if dl[j] <= best_d:
            best_phi, best_d = float(loc[j]), float(dl[j])
        step = step / 200.0
    _, s = _side_distance(o, b, pole_axis_xy, z0, z1, radius, c, np.array([best_phi]))
    p = np.array([pole_axis_xy[0] + radius * math.cos(best_phi), pole_axis_xy[1] + radius * math.sin(best_phi),
                  o[2] + float(s[0])])
    v = p - o
    ang = math.degrees(math.acos(min(1.0, float(np.dot(v, b)) / float(np.linalg.norm(v)))))
    return dict(distance_m=best_d, point=[float(x) for x in p], angle_deg=ang)


def ray_pole_distance(origin, direction, pole_axis_xy, z0, z1, radius=POLE_RADIUS_M):
    """Exact distance along a ray from origin to its first intersection with the surveyed pole's side surface (vertical
    cylinder, z in [z0, z1]); None if the ray misses it. Origin must be outside the radius and between z0 and z1 (then
    a ray cannot reach a cap first)."""
    o = _check_geometry(origin, pole_axis_xy, z0, z1, radius)
    d = _unit(direction)
    px, py = o[0] - pole_axis_xy[0], o[1] - pole_axis_xy[1]
    qa = d[0] * d[0] + d[1] * d[1]
    if qa == 0.0:
        return None
    qb = 2.0 * (px * d[0] + py * d[1])
    qc = px * px + py * py - radius * radius
    disc = qb * qb - 4.0 * qa * qc
    if disc < 0.0:
        return None
    t = (-qb - math.sqrt(disc)) / (2.0 * qa)
    if t <= 0.0:
        return None
    z = o[2] + t * d[2]
    return float(t) if z0 <= z <= z1 else None


def axis_reference_distance(origin, boresight, pole_axis_xy, z0, z1, radius=POLE_RADIUS_M):
    """CAL-U2 (RTX Acoustic) reference, unchanged by round 2 ("Acoustic rows (B2, CAL-U2) keep the axis reference"):
    along the head's axis from the head origin to its first intersection with the surveyed pole; None if the axis
    misses the pole (frame not judged)."""
    return ray_pole_distance(origin, boresight, pole_axis_xy, z0, z1, radius)


def analytic_range(sensor_xy, pole_axis_xy, radius=POLE_RADIUS_M) -> float:
    """Horizontal distance from the sensor origin to the pole surface (the pole is vertical)."""
    return math.hypot(pole_axis_xy[0] - sensor_xy[0], pole_axis_xy[1] - sensor_xy[1]) - radius


def e_pattern(centre_dist_m: float, spacing_rad: float, radius=POLE_RADIUS_M):
    """Revision-7 term, NOT approved and not used by CAL-U1 (round 3 item 2 approved e_geom instead); kept for the
    record. Worst-case extra range when the nearest ray is spacing/2 off the line to the pole axis (exact geometry).
    Returns None if a ray that far off can miss the pole entirely (D sin(d/2) >= a)."""
    D, h = float(centre_dist_m), float(spacing_rad) / 2
    s = D * math.sin(h)
    if s >= radius:
        return None
    return D * math.cos(h) - math.sqrt(radius * radius - s * s) - (D - radius)


def e_vertical(horizontal_range_m: float, elev_rad: float) -> float:
    """Revision-7 term, NOT approved and not used by CAL-U1 (round 3 item 2 approved e_geom instead); kept for the
    record. Extra range along a ray tilted elev_rad from the horizontal onto a vertical pole: R / cos(v) - R (exact).
    elev_rad = the smallest |elevation| among the authored rays in world (from rayDirections and the recorded sensor
    pose), or half the vertical spacing as the worst case when the authored fan spans the horizontal. 0 only if a ray is
    exactly horizontal. Examples: R 3.34 m, v 0.5 deg -> 0.13 mm; v 2.5 deg -> 3.2 mm."""
    return float(horizontal_range_m) / math.cos(float(elev_rad)) - float(horizontal_range_m)


def per_ray_ranges(ray_origins_world, ray_end_points_world):
    """Agent U's [S3r]: |end - origin| per ray, both in world coordinates (NVIDIA's own per-ray outputs)."""
    if ray_origins_world is None or ray_end_points_world is None or \
            len(ray_origins_world) != len(ray_end_points_world):
        raise ValueError("ray_origins_world / ray_end_points_world missing or of different length")
    return [math.dist(o, e) for o, e in zip(ray_origins_world, ray_end_points_world)]


class AuthoredRays:
    """The AUTHORED rayDirections of one NVIDIA IsaacRaycastSensor, sensor frame (+X boresight), normalized as NVIDIA
    does ("normalized before use", generatedSchema.usda). Only from the recorded meta (from_meta) or with a source text
    naming rayDirections: never from measured end points (C30, round 3 item 2)."""

    def __init__(self, dirs_sensor, source: str):
        if "rayDirections" not in str(source):
            raise ValueError("AuthoredRays need the authored rayDirections as their source (C30 e_geom, round 3 item 2)")
        d = np.asarray(dirs_sensor, dtype=float)
        if d.ndim != 2 or d.shape[1] != 3 or not len(d):
            raise ValueError("rayDirections must be N x 3")
        n = np.linalg.norm(d, axis=1)
        if np.any(n == 0.0):
            raise ValueError("zero ray direction")
        self.dirs_sensor = d / n[:, None]
        self.source = str(source)

    @classmethod
    def from_meta(cls, meta: dict) -> "AuthoredRays":
        """From a room Raycast stream's meta.json (room_session: authored_ray_directions_sensor, read back from the prim)."""
        if "authored_ray_directions_sensor" not in meta:
            raise ValueError("stream meta has no authored_ray_directions_sensor")
        return cls(meta["authored_ray_directions_sensor"], meta.get("ray_directions_source", ""))

    def world(self, head) -> np.ndarray:
        return self.dirs_sensor @ np.asarray(head.rotation, dtype=float).T


class HeadPose:
    """A head's origin (world) and rotation (3x3, sensor -> world; column 0 = boresight) from the RECORDED pose."""

    def __init__(self, origin, rotation):
        self.origin = np.asarray(origin, dtype=float)
        self.rotation = np.asarray(rotation, dtype=float)
        if self.origin.shape != (3,) or self.rotation.shape != (3, 3):
            raise ValueError("HeadPose needs a 3-vector and a 3x3 rotation")

    @property
    def boresight(self) -> np.ndarray:
        return self.rotation[:, 0]


def quat_wxyz_to_matrix(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def head_pose_world(chassis_pos, chassis_quat_xyzw, mount_translation_m, mount_quaternion_wxyz) -> HeadPose:
    """Head pose in world = chassis pose (PhysX read-back of the reading's step; quaternion x, y, z, w as omni.physx
    returns it) composed with the pinned mount pose (vehicle mounts.json translation_m, quaternion_wxyz; the NVIDIA
    head prim sits on the mount with identity local pose, checked at load)."""
    x, y, z, w = (float(v) for v in chassis_quat_xyzw)
    Rc = quat_wxyz_to_matrix((w, x, y, z))
    Rm = quat_wxyz_to_matrix(mount_quaternion_wxyz)
    origin = np.asarray(chassis_pos, dtype=float) + Rc @ np.asarray(mount_translation_m, dtype=float)
    return HeadPose(origin, Rc @ Rm)


def judge_raycast_frame(ray_origins_world, ray_end_points_world, hit_paths, pole_paths, head: HeadPose,
                        authored_rays: AuthoredRays, pole_axis_xy, pole_z, base_limit_m, cut_m,
                        half_angle_deg=HALF_CONE_DEG):
    """One reading of one Raycast head (CAL-U1, row C30). None if no ray's hit prim path is a pole collider.
    Reported = the smallest per-ray range [S3r] among rays whose hit prim path is a pole collider (never NVIDIA's
    `depths`, lead decision 2026-12-16 L2). Reference = cone_reference_distance from the recorded head pose (user
    answers round 2, item 4). Judged only where reference <= cut_m (2.0 m, C32). Limit = base (1 cm) + e_geom:
    e_geom APPROVED round 3 item 2, labelled PROPOSED; the authored ray directions (AuthoredRays) composed with the
    recorded head pose (HeadPose), intersected exactly with the surveyed pole, minus the reference. Raises ValueError
    if hit_prim_paths are missing, TypeError if the rays are not AuthoredRays or the pose not a HeadPose."""
    if not isinstance(authored_rays, AuthoredRays):
        raise TypeError("e_geom needs AuthoredRays (the authored rayDirections), never measured or world directions")
    if not isinstance(head, HeadPose):
        raise TypeError("judge_raycast_frame needs the recorded HeadPose")
    ranges = per_ray_ranges(ray_origins_world, ray_end_points_world)
    if hit_paths is None or len(hit_paths) != len(ranges):
        raise ValueError("hit_prim_paths missing or not one per ray: the sensor needs reportHitPrimPaths = true "
                         "(NVIDIA default false, generatedSchema.usda:321)")
    hits = [r for r, p in zip(ranges, hit_paths) if p and p in pole_paths]
    if not hits:
        return None
    z0, z1 = float(pole_z[0]), float(pole_z[1])
    o = head.origin
    reported = min(hits)
    ref = cone_reference_distance(o, head.boresight, pole_axis_xy, z0, z1, half_angle_deg=half_angle_deg)
    dirs_w = authored_rays.world(head)
    rays = [ray_pole_distance(o, d, pole_axis_xy, z0, z1) for d in dirs_w]
    rays = [r for r in rays if r is not None]
    d_rays = min(rays) if rays else None
    info = dict(reported_m=reported, rev7_horizontal_m=analytic_range(o[:2], pole_axis_xy), d_rays_m=d_rays,
                range_method="S3r |end - origin|", reference="cone (round 2 item 4)",
                e_geom_rays="authored rayDirections x recorded head pose (round 3 item 2)",
                authored_vs_measured_max_deg=_max_angle_deg(dirs_w, ray_origins_world, ray_end_points_world),
                origin_offset_m=float(np.max(np.linalg.norm(np.asarray(ray_origins_world, float) - o, axis=1))))
    if ref is None:
        return dict(info, judged=False, reference_m=None, passed=None,
                    reason="pole reported but no pole surface inside the cone (geometry): listed, investigate")
    want = ref["distance_m"]
    if want > float(cut_m):
        return dict(info, judged=False, reference_m=want, passed=None, reason=f"reference above {cut_m} m: listed")
    if d_rays is None:
        return dict(info, judged=False, reference_m=want, passed=None,
                    reason="pole reported but no authored ray meets the surveyed pole (geometry): listed, investigate")
    e_geom = max(0.0, d_rays - want)
    limit = float(base_limit_m) + e_geom
    err = reported - want
    return dict(info, judged=True, reference_m=want, error_m=err, e_geom_m=e_geom, limit_m=limit,
                passed=abs(err) <= limit)


def _max_angle_deg(dirs_w, origins, ends):
    """Information only: largest angle between an authored world direction and NVIDIA's measured end - origin of the
    same ray (shows a pose or ordering problem; never used for e_geom or the range)."""
    if len(dirs_w) != len(origins):
        return None
    m = np.asarray(ends, float) - np.asarray(origins, float)
    n = np.linalg.norm(m, axis=1)
    ok = n > 0
    if not np.any(ok):
        return None
    c = np.clip(np.sum(dirs_w[ok] * (m[ok] / n[ok, None]), axis=1), -1.0, 1.0)
    return float(np.degrees(np.max(np.arccos(c))))


# ---------------------------------------------------------------------------------------------------------------------
# CAL-U2 RTX Acoustic (rules revision 8, APPROVED 2026-12-16, user, round 2 item 1). Processing of NVIDIA's recorded
# acoustic output (GMO elements of the head's own signal way); NVIDIA's output is not a distance, the range below is
# ours. Values: frozen_limits_rev8.json U2_* (C33 2.76 cm, onset above 1.7 = NoiseMax, blanking 2.5 ms when U's B4 run
# says the head has a transmit pulse, c 343 m/s, cut 2.0 m).

JUDGED_ACOUSTIC_HEADS = ("b01_us_slot", "b02_us_slot", "b03_us_slot", "f03_us_slot")   # CAL-U2 "Judged heads"
SAMPLE_DURATION_S = 0.0001024     # Valeo_USV_222.json SampleDuration (:18), CITED in CAL-U2; the recorded authored
                                  # value must equal it (C33's one-sample term c T / 2 is derived from it)
SAMPLE_DURATION_ATTR = "omni:sensor:WpmAcoustic:sampleDuration"


def acoustic_onset(amplitudes, time_offset_ns0: float, T: float, threshold: float, blanking_s: float) -> dict:
    """Onset k* = the first sample, after blanking, whose amplitude is above `threshold` (strictly; CAL-U2 "above 1.7").
    Sample time (A) = timeOffset + k T (time base (ii)); blanking skips samples whose (A) time is below blanking_s.
    -> k, t_A_s, t_B_s ((k + 1) T, judged), and every sample above the threshold before blanking (listed)."""
    a = np.asarray(amplitudes, float)
    t0 = float(time_offset_ns0) * 1e-9
    tA = t0 + np.arange(len(a)) * T
    above = a > threshold
    pre = [dict(k=int(k), t_s=float(tA[k]), amplitude=float(a[k])) for k in np.flatnonzero(above & (tA < blanking_s))]
    abs_only = int(np.sum((np.abs(a) > threshold) & ~above))
    ks = np.flatnonzero(above & (tA >= blanking_s))
    if not len(ks):
        return dict(k=None, t_A_s=None, t_B_s=None, before_blanking=pre, abs_only_samples=abs_only)
    k = int(ks[0])
    return dict(k=k, t_A_s=float(tA[k]), t_B_s=float(t0 + (k + 1) * T), amplitude=float(a[k]), before_blanking=pre,
                abs_only_samples=abs_only)


def own_signal_ways(elements: dict, num_samples_per_sgw: int):
    """The head's own signal ways (transmitter = receiver = the head; one head per prim, so index 0, U's own_echo) and
    the cross ways (listed), split as U's nv_ultrasonic_acoustic.signal_ways (NVIDIA's flat GMO layout)."""
    from mybots_runtime.sensors import nv_ultrasonic_acoustic as NA
    n = len(elements["scalar"])
    ways = NA.signal_ways(elements["scalar"], elements["time_offset_ns"], elements["tx"], elements["rx"],
                          elements["channel"], elements["flags"], n, int(num_samples_per_sgw))
    own = [w for w in ways if w.tx == 0 and w.rx == 0]
    cross = [w for w in ways if not (w.tx == 0 and w.rx == 0)]
    return own, cross


def judge_acoustic_frame(elements: dict, num_samples_per_sgw: int, head: HeadPose, poles, limits: dict,
                         blanking_s: float, T: float = SAMPLE_DURATION_S) -> dict:
    """One NVIDIA acoustic frame of one head (CAL-U2). poles: [(name, axis_xy, (z0, z1))]. Reference = the axis
    reference (along the recorded head axis to the first intersection with a surveyed pole; nearest pole). Judged if
    the axis meets a pole at <= U2_cut_m. Range = c t / 2; (B) judged, (A) listed."""
    if not isinstance(head, HeadPose):
        raise TypeError("judge_acoustic_frame needs the recorded HeadPose")
    c = float(limits["U2_c_mps"])
    refs = []
    for name, axis_xy, z in poles:
        r = axis_reference_distance(head.origin, head.boresight, axis_xy, z[0], z[1])
        if r is not None:
            refs.append((r, name))
    own, cross = own_signal_ways(elements, num_samples_per_sgw)
    info = dict(cross_ways=len(cross), own_ways=len(own))
    if len(own) != 1:
        return dict(info, judged=False, passed=None, reason=f"{len(own)} own signal ways (expected 1): listed")
    w = own[0]
    on = acoustic_onset(w.amplitudes, w.time_offset_ns[0], T, float(limits["U2_onset"]), blanking_s)
    rng_A = None if on["k"] is None else c * on["t_A_s"] / 2
    rng_B = None if on["k"] is None else c * on["t_B_s"] / 2
    info.update(onset=on, range_A_m=rng_A, range_B_m=rng_B, blanking_s=blanking_s)
    if not refs:
        return dict(info, judged=False, passed=None, reference_m=None, reason="axis misses both poles: listed")
    ref, pole = min(refs)
    info.update(reference_m=ref, pole=pole, reference="axis (CAL-U2)")
    if ref > float(limits["U2_cut_m"]):
        return dict(info, judged=False, passed=None, reason=f"reference above {limits['U2_cut_m']} m: listed")
    if on["k"] is None:
        return dict(info, judged=True, passed=False, error_m=None,
                    reason="no sample above the onset threshold after blanking (pole on the axis not detected)")
    err = rng_B - ref
    lim = float(limits["U2_limit_m"])
    return dict(info, judged=True, error_m=err, error_A_m=rng_A - ref, limit_m=lim, passed=abs(err) <= lim)


def judge_acoustic_head(slot: str, frames: list, blanking_s) -> dict:
    """CAL-U2 per head from its judged frames (judge_acoustic_frame outputs). A judged head (b01, b02, b03, f03) FAILS
    on any failed judged frame, and with no judged frame ("no judged frame", approved round 2 item 1). blanking_s None
    = U's B4 result for this head is missing: NOT JUDGED (C4c runs only after it), frames listed."""
    judged = [f for f in frames if f.get("judged")]
    errs = [abs(f["error_m"]) for f in judged if f.get("error_m") is not None]
    out = dict(slot=slot, frames=len(frames), judged_frames=len(judged),
               failed_frames=sum(1 for f in judged if f["passed"] is False),
               max_abs_error_B_m=max(errs) if errs else None, blanking_s=blanking_s)
    if slot not in JUDGED_ACOUSTIC_HEADS:
        return dict(out, state="REPORTED", reason="listed only (in view only beyond 2.0 m)")
    if blanking_s is None:
        return dict(out, state="NOT JUDGED", reason="blanking from Agent U's judged B4 run missing for this head")
    if not judged:
        return dict(out, state="FAIL", reason="no judged frame")
    return dict(out, state="FAIL" if out["failed_frames"] else "PASS")
