"""The ONE place that knows the on-disk recording format (docs/RECORDING_FORMAT.md).

Four format versions are read. The version decides every reading path through ONE table (`FORMATS`, one entry per
version); an unknown or missing version has no entry and is refused, never guessed:
    1  mybots.run/2 + mybots.recording/1 (no format_version field): lidar t_ns = the measured scene's time, scan start =
       rtx_scan_end_ns - period, points x y z intensity [t_offset_ns], poses from the index lines, 30 Hz de-skew rule
    2  mybots.run/3 + mybots.recording/2, format_version 2: lidar t_ns = RTX scan start, points x y z intensity
       t_offset_ns channel, poses from poses.jsonl (run start + every render-grid step), grid-floor de-skew, an
       `incomplete` flag per scan, the verification status in the manifest
    3  mybots.run/4 + mybots.recording/3, format_version 3: as 2, but recorded with motion BVH: each lidar beam is cast
       from the sensor pose at its own firing time, so de-skew places each point with the pose at t_ns + t_offset_ns
       (interpolated); scan_flags.json (severely thinned, insufficient data) written when the stream closes
    4  mybots.run/5 + mybots.recording/4, format_version 4: camera and lidar streams exactly as format 3; a stream of
       any other type is skipped with the runtime's note (mybots_runtime.recording.skip_note) and the rest opens
       (criteria section 19, user-approved 2026-12-22). In formats 1 to 3 such a stream refuses the whole recording.
No other module compares a version number: they ask the table (`fmt(version)`).

Everything else in the adapter uses the typed objects below and never opens a recording file or reads an index key.
When the recording's timing metadata changes (any sensor rate, exact per-frame times), this module is the only one to
update: the rest asks only for

    frame.t_ns                 exact scene time of the measurement (integer ns)
    scan.scan_start_ns / scan_end_ns   the scan window the per-point offsets count from
    frame.pose                 base_link in the map at t_ns
    recording.poses            every recorded base_link pose sample (exact lookup by time)
    stream.extrinsic           base_link -> data frame
    frame.read_*()             the data

Scene time = physics sim time (step count x dt), integer nanoseconds since the timeline start. Never wall time.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

from mybots_runtime import recording as _rec
from mybots_runtime.sensors import deskew as _deskew
from mybots_runtime.sensors import lidar_quality as _quality

DESKEW_VALIDATED_PERIOD_NS = 100_000_000      # deskew.scene_time_ns is validated at 10 Hz only (its docstring)
POINT_TIME_QUANTUM_NS = 1e4                   # format 3: the runtime's de-skew rounds point times to 10 us


class RecordingError(Exception):
    """The recording is missing something the adapter needs, or is in a format this reader does not know."""


@dataclass(frozen=True)
class Format:
    """Everything that depends on the recording format version. THE dispatch table: code asks these fields and never
    compares a version number."""
    version: int
    run_key: Tuple[str, Optional[int]]          # (manifest schema, format_version field); None = no field (format 1)
    stream_key: Tuple[str, Optional[int]]       # (stream meta.json schema, format_version field)
    point_column_counts: Tuple[int, ...]        # allowed column counts of a lidar array
    lidar_t_ns: str                             # "measured_scene" | "scan_start"
    pose_source: str                            # "index" (frame poses + scene_poses) | "poses_jsonl"
    deskew: str                                 # "tick_30hz" | "grid_floor" | "point_time"
    lidar_stamp_text: str
    pose_text: str
    skip_other_types: bool = False              # a stream whose type is not in READ_TYPES: skipped with a note (True)
                                                # or the whole recording refused (False)


FORMATS: Dict[int, Format] = {f.version: f for f in (
    Format(1, ("mybots.run/2", None), ("mybots.recording/1", None), (4, 5), "measured_scene", "index", "tick_30hz",
           "scan start = rtx_scan_end_ns - scan period; per-point field t = ns after the stamp; the scan's single pose "
           "time t_ns is in its scan_info message",
           "frame poses and scan scene_poses"),
    Format(2, ("mybots.run/3", 2), ("mybots.recording/2", 2), (6,), "scan_start", "poses_jsonl", "grid_floor",
           "scan start = the recorded t_ns (RTX scan start, recording format 2); per-point field t = ns after the stamp",
           "poses.jsonl: the run start and every render-grid step"),
    Format(3, ("mybots.run/4", 3), ("mybots.recording/3", 3), (6,), "scan_start", "poses_jsonl", "point_time",
           "scan start = the recorded t_ns (RTX scan start, recording format 3); per-point field t = ns after the "
           "stamp; each point was measured from the sensor pose at stamp + t (motion BVH)",
           "poses.jsonl: the run start and every render-grid step"),
    Format(4, ("mybots.run/5", 4), ("mybots.recording/4", 4), (6,), "scan_start", "poses_jsonl", "point_time",
           "scan start = the recorded t_ns (RTX scan start, recording format 4: camera and lidar streams as format 3); "
           "per-point field t = ns after the stamp; each point was measured from the sensor pose at stamp + t (motion "
           "BVH)",
           "poses.jsonl: the run start and every render-grid step", skip_other_types=True),
)}
READ_TYPES = ("camera", "lidar")                # the stream types this reader exports
# (schema, format_version field) -> recording format version
RUN_VERSIONS = {f.run_key: v for v, f in FORMATS.items()}
STREAM_VERSIONS = {f.stream_key: v for v, f in FORMATS.items()}


def fmt(version) -> Format:
    """The table entry of a format version; a version without an entry is refused."""
    try:
        return FORMATS[version]
    except (KeyError, TypeError):
        raise RecordingError(f"recording format version {version!r} is not supported "
                             f"(supported: {sorted(FORMATS)})") from None


def _version(doc: dict, known: dict, what: str) -> int:
    key = (doc.get("schema"), doc.get("format_version"))
    fv = key[1]
    # a version is an integer, or no field at all (format 1): 3.0 or True would equal 3 or 1 in the table, and an
    # explicit null would read as format 1; each is a damaged file and is refused
    exact = type(fv) is int or (fv is None and "format_version" not in doc)
    try:
        if exact and key in known:
            return known[key]
    except TypeError:                                       # an unhashable format_version (a list, ...)
        pass
    supported = ", ".join(f"{sch} with " + ("no format_version (format 1)" if fv is None else f"format_version {fv}")
                          for sch, fv in known)
    raise RecordingError(f"{what} {key[0]!r} with format_version {key[1]!r} is not supported. "
                         f"Supported: {supported}. Nothing is read with guessed rules")


@dataclass(frozen=True)
class Pose:
    """base_link in the map frame: translation (m) and unit quaternion (w, x, y, z)."""
    xyz: Tuple[float, float, float]
    q_wxyz: Tuple[float, float, float, float]

    @staticmethod
    def from_list(p) -> "Pose":
        if len(p) != 7:
            raise RecordingError(f"pose with {len(p)} values (expected x y z qw qx qy qz)")
        return Pose(tuple(float(v) for v in p[:3]), tuple(float(v) for v in p[3:]))


@dataclass(frozen=True)
class Transform:
    """child frame expressed in the parent frame."""
    parent: str
    xyz: Tuple[float, float, float]
    q_wxyz: Tuple[float, float, float, float]


@dataclass(frozen=True)
class Frame:
    sensor_id: str
    index: int
    t_ns: int                       # exact scene time of the measurement; `pose` is base_link in the map at this time
    pose: Pose
    path: Path


@dataclass(frozen=True)
class CameraFrame(Frame):
    width: int
    height: int
    file_format: str                # "png" (lossless) | "jpeg"

    def read_bytes(self) -> bytes:
        """The recorded image file, byte for byte."""
        return self.path.read_bytes()

    def read_rgb(self) -> np.ndarray:
        """(H, W, 3) uint8 RGB, row 0 = top (ROS optical image convention)."""
        a = _rec.read_image(self.path)
        if a.shape != (self.height, self.width, 3):
            raise RecordingError(f"{self.path}: image shape {a.shape}, index says {(self.height, self.width, 3)}")
        return a


@dataclass(frozen=True)
class LidarPoints:
    array: np.ndarray                       # the recorded array, unchanged
    xyz: np.ndarray                         # (N, 3) float32, sensor frame, metres
    intensity: Optional[np.ndarray]         # (N,) float32, or None when not recorded
    t_offset_ns: Optional[np.ndarray]       # (N,) float32: ns after scan_start_ns; None for older recordings
    ring: Optional[np.ndarray] = None       # (N,) laser line per point. No recording states it: always None today
    #                                         (formats 2, 3 hold RTX's channel id, which is a laser line only for some
    #                                         profiles, and the recording does not say for which)
    channel: Optional[np.ndarray] = None    # (N,) float32, formats 2, 3: RTX channelId per point as recorded (-1: none)


@dataclass(frozen=True)
class LidarScan(Frame):
    scan_start_ns: int              # the scan window start: the per-point t_offset_ns count from here
    scan_end_ns: int
    n_points: int
    collapsed: Optional[bool]       # RTX defect flag (RECORDING_FORMAT.md); None = not computed
    azimuth_max_slice_share: Optional[float]
    thinned: bool                   # listed in the stream's anomaly summary
    skipped_before_t_ns: Tuple[int, ...]    # stamps (t_ns) of the missing scans between the previous scan and this one
    delivered_t_ns: Optional[int]
    scene_poses: Tuple[Tuple[int, Pose], ...]
    _row: dict = field(repr=False, compare=False, default_factory=dict)
    incomplete: Optional[bool] = None       # format 2: RTX left a gap in the scan period; None = not recorded (format 1)
    coverage_gap_ns: Optional[int] = None   # format 2: the length of that gap
    format_version: int = 1
    thinned_provisional: bool = False       # live: `thinned` was computed from the scans so far (the rule also looks at
                                            # the 3 scans after it); the offline export is authoritative
    pose_map_approximate: Optional[bool] = None     # formats with poses.jsonl: the scan's own scene_poses have no entry
                                                    # at or before its start, so its recorded pose_map is not the pose at
                                                    # the stamp (scan 0 of recordings up to v0.1.0). None: format 1
    severely_thinned: Optional[bool] = None         # scan_flags.json (written when the stream closes); None = not known
    insufficient_data: Optional[Tuple[str, ...]] = None   # scan_flags.json: gate checks that found too few points

    def read_points(self) -> LidarPoints:
        a = np.load(self.path)
        cols = fmt(self.format_version).point_column_counts
        if a.dtype != np.float32 or a.ndim != 2 or a.shape[1] not in cols:
            raise RecordingError(f"{self.path}: lidar array {a.dtype} {a.shape} (format {self.format_version}: expected "
                                 f"float32 with {' or '.join(str(c) for c in cols)} columns)")
        if a.shape[0] != self.n_points:
            raise RecordingError(f"{self.path}: {a.shape[0]} points, index says {self.n_points}")
        return LidarPoints(array=a, xyz=a[:, :3], intensity=a[:, 3], t_offset_ns=a[:, 4] if a.shape[1] >= 5 else None,
                           channel=a[:, 5] if a.shape[1] == 6 else None)


@dataclass(frozen=True)
class CameraModel:
    width: int
    height: int
    kind: str                               # "pinhole" | the recorded lens model name (fisheyePolynomial, opencvPinhole, ...)
    projection_model: dict                  # what mybots_runtime.sensors.projection.project() consumes (the EXACT model)
    lens_model: Optional[dict]              # the recorded intrinsics.lens_model, verbatim (None for a pinhole)
    recorded_camera_info: Optional[dict]    # the recording's own CameraInfo-equivalent, verbatim (None in older recordings)
    lens_status: Optional[dict]             # {simulated_as, model, note} (None in older recordings)


@dataclass
class SensorStream:
    id: str
    type: str                               # "camera" | "lidar"
    profile: dict
    mount: Optional[str]
    rate_hz: Optional[float]
    extrinsic: Transform                    # base_link -> data frame (camera: ROS optical frame; lidar: sensor frame)
    data_frame: str                         # "ros_optical" | "sensor"
    frames: List[Frame]
    meta: dict                              # the stream's meta.json, verbatim (for the metadata topic only)
    camera: Optional[CameraModel] = None
    anomalies: Optional[dict] = None        # lidar: the recording's RTX anomaly summary, verbatim
    point_columns: Tuple[str, ...] = ()
    scan_period_ns: Optional[int] = None
    deskew_unavailable: Optional[str] = None    # lidar: why de-skewing is not possible (None = possible)
    output_topic: Optional[str] = None      # the rig's output.topic for this sensor (None: not set)
    _dir: Optional[Path] = field(default=None, repr=False)
    _extrinsic_dict: dict = field(default_factory=dict, repr=False)
    format_version: int = 1
    grid_hz: Optional[float] = None         # formats 2, 3: the render grid (meta.json timing.grid_hz)
    recorded_verification: Optional[dict] = None    # formats 2, 3: {profile, status, reasons} recorded at run time
    recorded_verification_table: Optional[dict] = None
    severe_indices: Optional[frozenset] = None      # lidar: scan indices flagged severely thinned (None: not recorded)
    insufficient: Optional[Dict[str, frozenset]] = None     # lidar: scan_flags.json insufficient_data per check
    flags_source: Optional[str] = None

    @property
    def deskew_rule(self) -> str:
        rule = fmt(self.format_version).deskew
        if rule == "point_time":
            return ("point time (motion BVH): each point takes the base_link pose at its own time (scan start + t, rounded "
                    "to 10 us as the runtime does), linearly interpolated between the two recorded poses around it "
                    "(poses.jsonl)")
        if rule == "grid_floor":
            return (f"grid floor at {self.grid_hz:g} Hz: each point takes the base_link pose of the last render-grid step "
                    f"at or before its time (scan start + t), from the recording's pose track (poses.jsonl)")
        return "mybots_runtime.sensors.deskew.deskew_to_map (30 Hz control-tick rule, validated at 10 Hz)"

    def deskew_to_map(self, scan: LidarScan, poses: Optional["PoseTrack"] = None) -> np.ndarray:
        """(N, 3) float64 map-frame points. Format 1: the recording's own de-skew
        (mybots_runtime.sensors.deskew.deskew_to_map), unchanged. Format 2: the format's grid-floor rule
        (docs/RECORDING_FORMAT.md, "De-skew (any-rate)"). Format 3: the pose at each point's own time."""
        if self.deskew_unavailable:
            raise RecordingError(f"sensor {self.id}: de-skew not available: {self.deskew_unavailable}")
        rule = fmt(self.format_version).deskew
        if rule == "tick_30hz":
            return _deskew.deskew_to_map(scan.read_points().array, scan._row, self._extrinsic_dict)
        if poses is None:
            raise RecordingError(f"format {self.format_version} de-skew needs the recording's pose track")
        if rule == "grid_floor":
            return _deskew_grid_floor(self, scan, poses)
        if rule == "point_time":
            return _deskew_point_time(self, scan, poses)
        raise RecordingError(f"no de-skew rule {rule!r}")


def _matrix(q_wxyz) -> np.ndarray:
    w, x, y, z = (float(v) for v in q_wxyz)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _deskew_grid_floor(s: "SensorStream", scan: LidarScan, poses: "PoseTrack") -> np.ndarray:
    """Format 2. A point at scan start + t_offset was rendered from the scene of the last render-grid step at or before
    that time; it is placed with the base_link pose recorded for that step in the pose track (poses.jsonl: the run
    start and every grid step; a scan's scene_poses are the same poses but lack the run-start pose). A point whose
    grid step has no recorded pose is an error (nothing is interpolated or extrapolated here)."""
    import bisect
    a = scan.read_points().array
    step = 1e9 / float(s.grid_hz)
    k = np.floor((scan.t_ns + a[:, 4].astype(float)) / step + 1e-9).astype(np.int64)      # grid step index per point
    ts = poses.times_ns
    lo, hi = bisect.bisect_left(ts, scan.t_ns - step), bisect.bisect_right(ts, scan.scan_end_ns + step)
    by_step = {int(round(t / step)): poses.pose_at(t) for t in ts[lo:hi] if abs(t - round(t / step) * step) <= 1}
    pb = a[:, :3].astype(float) @ _matrix(s.extrinsic.q_wxyz).T + np.array(s.extrinsic.xyz, float)
    out = np.empty_like(pb)
    for kk in np.unique(k):
        p = by_step.get(int(kk))
        if p is None:
            raise RecordingError(f"lidar {s.id}[{scan.index}]: no recorded pose for render-grid step {int(kk)} "
                                 f"({int(round(kk * step))} ns), which rendered some of its points")
        m = k == kk
        q = np.array(p.q_wxyz, float)
        out[m] = pb[m] @ _matrix(q / np.linalg.norm(q)).T + np.array(p.xyz, float)     # (recorded with 7 decimals)
    return out


def _deskew_point_time(s: "SensorStream", scan: LidarScan, poses: "PoseTrack") -> np.ndarray:
    """Format 3 (motion BVH): each beam was cast from the sensor pose at its firing time. A point at scan start +
    t_offset is placed with the base_link pose at that time, rounded to 10 us (the runtime's own rule,
    mybots_runtime.sensors.deskew.deskew_to_map(format_version=3)): linear interpolation of the position and
    normalised linear interpolation of the quaternion between the two recorded poses around it (poses.jsonl). A time
    before the first / after the last recorded pose takes that pose (as the runtime's rule does; no extrapolation)."""
    a = scan.read_points().array
    T, P = poses.arrays()
    if len(T) < 2:
        raise RecordingError(f"lidar {s.id}[{scan.index}]: the pose track holds {len(T)} pose(s); de-skew needs two")
    ts = np.round(scan.t_ns + a[:, 4].astype(float), -int(np.log10(POINT_TIME_QUANTUM_NS)))
    j = np.clip(np.searchsorted(T, ts), 1, len(T) - 1)
    al = np.clip((ts - T[j - 1]) / (T[j] - T[j - 1]), 0.0, 1.0)[:, None]
    p0, p1 = P[j - 1], P[j].copy()
    flip = np.einsum("ij,ij->i", p0[:, 3:], p1[:, 3:]) < 0          # same hemisphere for the quaternion lerp
    p1[flip, 3:] *= -1
    pose = (1 - al) * p0 + al * p1
    q = pose[:, 3:] / np.linalg.norm(pose[:, 3:], axis=1)[:, None]
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 0, 2] = 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)
    R[:, 1, 0], R[:, 1, 1], R[:, 1, 2] = 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)
    R[:, 2, 0], R[:, 2, 1], R[:, 2, 2] = 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)
    pb = a[:, :3].astype(float) @ _matrix(s.extrinsic.q_wxyz).T + np.array(s.extrinsic.xyz, float)
    return np.einsum("nij,nj->ni", R, pb) + pose[:, :3]


@dataclass(frozen=True)
class EventTick:
    t_ns: int
    v_long_mps: float
    yaw_rate_rps: float


class PoseTrack:
    """Every base_link pose sample the recording holds, by exact time. Format 1: the frame poses and the lidar scans'
    scene_poses. Formats 2, 3: the lines of poses.jsonl (the run start and every render-grid step)."""

    def __init__(self):
        self._poses: Dict[int, Pose] = {}
        self._source: Dict[int, str] = {}
        self._sorted: Optional[List[int]] = None
        self._arrays: Optional[Tuple[np.ndarray, np.ndarray]] = None

    def arrays(self) -> Tuple[np.ndarray, np.ndarray]:
        """(times (N,), poses (N, 7): x y z qw qx qy qz), sorted by time."""
        if self._arrays is None or len(self._arrays[0]) != len(self._poses):
            ts = self.times_ns
            self._arrays = (np.array(ts, float),
                            np.array([list(self._poses[t].xyz) + list(self._poses[t].q_wxyz) for t in ts], float).reshape(-1, 7))
        return self._arrays

    def add(self, t_ns: int, pose: Pose, source: str):
        old = self._poses.get(t_ns)
        if old is not None and old != pose:
            raise RecordingError(f"two different base_link poses at t_ns={t_ns}: {self._source[t_ns]} and {source}")
        if old is None:
            self._poses[t_ns], self._source[t_ns] = pose, source
            self._sorted = None

    @property
    def times_ns(self) -> List[int]:
        if self._sorted is None:
            self._sorted = sorted(self._poses)
        return self._sorted

    def pose_at(self, t_ns: int) -> Pose:
        try:
            return self._poses[t_ns]
        except KeyError:
            raise RecordingError(f"no recorded base_link pose at t_ns={t_ns}") from None

    def __len__(self):
        return len(self._poses)

    def __contains__(self, t_ns: int):
        return t_ns in self._poses

    def at_or_interpolated(self, t_ns: int) -> Tuple[Pose, str]:
        """(pose, how). how = 'exact': a pose was recorded at t_ns. 'interpolated': between the two recorded samples
        around t_ns by tf2's rule (linear translation, shortest-path slerp rotation). 'before_first' / 'after_last':
        t_ns is outside the recorded poses; the nearest recorded pose is returned (nothing is extrapolated, and no TF
        sample exists there)."""
        if t_ns in self._poses:
            return self._poses[t_ns], "exact"
        ts = self.times_ns
        if not ts:
            raise RecordingError("the recording holds no base_link pose")
        import bisect
        j = bisect.bisect_left(ts, t_ns)
        if j == 0:
            return self._poses[ts[0]], "before_first"
        if j == len(ts):
            return self._poses[ts[-1]], "after_last"
        return interpolate_pose(ts[j - 1], self._poses[ts[j - 1]], ts[j], self._poses[ts[j]], t_ns), "interpolated"


def interpolate_pose(t0: int, p0: Pose, t1: int, p1: Pose, t: int) -> Pose:
    """tf2's interpolation: lerp of the translation, slerp (shortest path) of the rotation."""
    a = (t - t0) / (t1 - t0)
    xyz = tuple(u + a * (v - u) for u, v in zip(p0.xyz, p1.xyz))
    q0, q1 = np.array(p0.q_wxyz, float), np.array(p1.q_wxyz, float)
    d = float(np.dot(q0, q1))
    if d < 0:
        q1, d = -q1, -d
    th = float(np.arccos(min(1.0, d)))
    if th < 1e-12:
        q = q0 + a * (q1 - q0)
    else:
        q = (np.sin((1 - a) * th) * q0 + np.sin(a * th) * q1) / np.sin(th)
    q = q / np.linalg.norm(q)
    return Pose(xyz, tuple(float(v) for v in q))


@dataclass
class Recording:
    path: Path
    manifest: dict
    rig: Optional[dict]
    sensors: Dict[str, SensorStream]
    poses: PoseTrack
    events: List[EventTick]
    t_first_ns: Optional[int]               # scene time range over frames, scan windows and events
    t_last_ns: Optional[int]
    format_version: int = 1
    skipped: Dict[str, "SkippedStream"] = field(default_factory=dict)   # streams not exported (format 4), by id


@dataclass(frozen=True)
class SkippedStream:
    """A stream this reader does not export (criteria section 19): never a topic, a frame or a message. Its note is
    the runtime's text (mybots_runtime.recording.skip_note), shown in the log, the export notes and recording_info."""
    id: str
    type: object
    note: str


# --------------------------------------------------------------------------------------------------------- loading
def _json(path: Path):
    try:
        return json.loads(path.read_text())
    except OSError as e:
        raise RecordingError(f"cannot read {path}: {e}") from None
    except ValueError as e:
        raise RecordingError(f"{path} is not valid JSON: {e}") from None
    except RecursionError:                      # bug 67: refused by name, never an uncaught error of the reader
        raise RecordingError(f"{path} is nested too deeply to be read") from None


def _extrinsic(meta: dict, sensor_id: str) -> Tuple[Transform, str]:
    e = meta.get("extrinsic") or {}
    try:
        tr = Transform(e["parent"], tuple(float(v) for v in e["translation_m"]), tuple(float(v) for v in e["quaternion_wxyz"]))
    except (KeyError, TypeError, ValueError):
        raise RecordingError(f"sensor {sensor_id}: meta.json has no usable extrinsic") from None
    if tr.parent != "base_link":
        raise RecordingError(f"sensor {sensor_id}: extrinsic parent {tr.parent!r} (expected base_link)")
    conv = str(e.get("frame", "")).split(" ")[0]
    if conv not in ("ros_optical", "sensor"):
        raise RecordingError(f"sensor {sensor_id}: unknown data-frame convention {e.get('frame')!r}")
    return tr, conv


def _camera_model(meta: dict, sensor_id: str) -> CameraModel:
    intr = meta.get("intrinsics") or {}
    w, h = int(intr["width"]), int(intr["height"])
    lens = intr.get("lens_model")
    if lens:
        proj = {k: v for k, v in lens.items() if k != "schemas"}
        kind = lens["model"]
    elif intr.get("K"):
        K = intr["K"]
        proj = dict(model="pinhole", fx=float(K[0]), fy=float(K[4]), cx=float(K[2]), cy=float(K[5]), render_wh=[w, h])
        kind = "pinhole"
    else:
        raise RecordingError(f"sensor {sensor_id}: intrinsics hold neither K nor lens_model")
    return CameraModel(width=w, height=h, kind=kind, projection_model=proj, lens_model=lens,
                       recorded_camera_info=intr.get("camera_info"), lens_status=meta.get("lens"))


def _output_topic(rig: Optional[dict], sensor_id: str) -> Optional[str]:
    if rig is not None and not isinstance(rig, dict):     # review B-3: refused by name, not AttributeError
        raise RecordingError("rig.json is not a JSON object")
    for s in (rig or {}).get("sensors") or []:
        if isinstance(s, dict) and s.get("id") == sensor_id:
            t = (s.get("output") or {}).get("topic")
            return str(t) if t else None
    return None


def _stream_version(sensor_id: str, meta: dict, version: int):
    """A stream of another version than the manifest's (or of no known version) refuses the whole recording; this
    holds for a stream that would be skipped too."""
    v = _version(meta, STREAM_VERSIONS, f"sensor {sensor_id} (meta.json): stream schema")
    if v != version:
        raise RecordingError(f"sensor {sensor_id}: its meta.json is recording format {v}, the manifest is format "
                             f"{version}: a recording with mixed format versions is not read")


def _skipped_stream(sensor_id: str, meta: dict, version: int) -> Optional[SkippedStream]:
    """The stream's version is checked first; then, in a format that skips other types, a stream whose type is not
    exported is a SkippedStream (nothing else of it is read: no extrinsic, index or data file). Otherwise None: the
    stream is opened (and a type that is not exported refuses the recording there)."""
    if not isinstance(meta, dict):
        raise RecordingError(f"sensor {sensor_id}: meta.json is not a JSON object")
    _stream_version(sensor_id, meta, version)
    typ = meta.get("type")
    if not fmt(version).skip_other_types or typ in READ_TYPES:
        return None
    note = _rec.skip_note(sensor_id, typ)
    if note is None:            # the runtime opens a type this reader does not export: never guessed
        raise RecordingError(f"sensor {sensor_id}: type {typ!r} is not supported (camera, lidar)")
    return SkippedStream(id=sensor_id, type=typ, note=note)


def _open_stream(run_dir: Path, sensor_id: str, meta: dict, rig: Optional[dict], version: int = 1,
                 manifest: Optional[dict] = None) -> SensorStream:
    """The stream's fixed part (from meta.json and the rig); frames are added with _add_row. `version` is the
    manifest's format version: a stream of another version is refused."""
    d = run_dir / "sensors" / sensor_id
    _stream_version(sensor_id, meta, version)
    extr, conv = _extrinsic(meta, sensor_id)
    typ = meta.get("type")
    rate = meta.get("rate_hz")
    s = SensorStream(id=sensor_id, type=typ, profile=meta.get("profile") or {}, mount=meta.get("mount"),
                     rate_hz=float(rate) if rate else None, extrinsic=extr, data_frame=conv, frames=[], meta=meta,
                     _extrinsic_dict=meta["extrinsic"], output_topic=_output_topic(rig, sensor_id), _dir=d,
                     format_version=version)
    F = fmt(version)
    if F.pose_source == "poses_jsonl":
        grid = (meta.get("timing") or {}).get("grid_hz")
        s.grid_hz = float(grid) if grid else None
        sv = (manifest or {}).get("sensor_verification") or {}
        s.recorded_verification = (sv.get("sensors") or {}).get(sensor_id)
        s.recorded_verification_table = sv.get("table")
    if typ == "camera":
        if conv != "ros_optical":
            raise RecordingError(f"camera {sensor_id}: data frame {conv!r} (expected ros_optical)")
        s.camera = _camera_model(meta, sensor_id)
    elif typ == "lidar":
        if conv != "sensor":
            raise RecordingError(f"lidar {sensor_id}: data frame {conv!r} (expected sensor)")
        s.point_columns = tuple((meta.get("points") or {}).get("columns") or ())
        _set_anomalies(s, meta.get("anomalies"))
        _set_flags(s)
        # the stream must not contradict its format version about where a point was cast from (the de-skew rule)
        mapping = (meta.get("timing") or {}).get("deskew_mapping")
        says_point_time = isinstance(mapping, str) and mapping.startswith("point_time")
        if F.deskew == "point_time" and not says_point_time:
            raise RecordingError(f"lidar {sensor_id}: recording format {version} means de-skew by point time, but its "
                                 f"meta.json timing.deskew_mapping is {mapping!r}: the recording contradicts itself and "
                                 f"is not read")
        if F.deskew != "point_time" and says_point_time:
            raise RecordingError(f"lidar {sensor_id}: meta.json timing.deskew_mapping says {mapping!r}, but recording "
                                 f"format {version} does not de-skew by point time: the recording contradicts itself "
                                 f"and is not read")
        if "t_offset_ns" not in s.point_columns:
            s.deskew_unavailable = "the recording has no per-point time column (recorded before 2026-11-24)"
        elif F.deskew == "grid_floor" and not s.grid_hz:
            s.deskew_unavailable = "meta.json has no timing.grid_hz: the render grid of the de-skew rule is unknown"
    else:
        raise RecordingError(f"sensor {sensor_id}: type {typ!r} is not supported (camera, lidar)")
    return s


def _set_anomalies(s: SensorStream, anomalies: Optional[dict]):
    s.anomalies = anomalies
    period = (anomalies or {}).get("period_ns") or (round(1e9 / s.rate_hz) if s.rate_hz else None)
    s.scan_period_ns = int(period) if period else None


def _set_flags(s: SensorStream):
    """Per-scan flags the runtime writes when the stream closes: sensors/<id>/scan_flags.json (an added file: read when
    present, never required), else the anomaly summary's severely_thinned_indices."""
    s.severe_indices = s.insufficient = s.flags_source = None
    fl = s._dir / "scan_flags.json" if s._dir else None
    try:
        doc = json.loads(fl.read_text()) if fl is not None and fl.is_file() else None
    except (OSError, ValueError, RecursionError):   # bug 67: as a missing file (it is never required)
        doc = None
    if isinstance(doc, dict):
        if "severely_thinned" in doc:
            s.severe_indices, s.flags_source = frozenset(int(i) for i in doc["severely_thinned"]), "scan_flags.json"
        if isinstance(doc.get("insufficient_data"), dict):
            s.insufficient = {str(c): frozenset(int(i) for i in v) for c, v in doc["insufficient_data"].items()}
    if s.severe_indices is None and "severely_thinned_indices" in (s.anomalies or {}):
        s.severe_indices = frozenset(int(i) for i in s.anomalies["severely_thinned_indices"])
        s.flags_source = "meta.json anomalies"


def _scan_flags(s: SensorStream, k: int, live: bool) -> dict:
    if live:                                    # the file is written when the stream closes: not known while it runs
        return {}
    return dict(severely_thinned=None if s.severe_indices is None else k in s.severe_indices,
                insufficient_data=None if s.insufficient is None else tuple(sorted(c for c, v in s.insufficient.items() if k in v)))


def _add_row(s: SensorStream, r: dict, poses: PoseTrack, live: bool = False) -> Frame:
    """One index line -> a typed frame appended to the stream; its poses go into the pose track.
    live=True: the stream's anomaly summary does not exist yet (the runtime writes it when the run closes), so the
    skipped stamps before this scan and its thinned flag are computed here with the runtime's own rules
    (lidar_quality.gaps, thinned_indices) from the scans so far. `thinned` is then provisional: the rule looks at the
    3 scans after it too."""
    sid, k = s.id, len(s.frames)
    if r.get("i") != k:
        raise RecordingError(f"sensor {sid}: index line {k} has i={r.get('i')}")
    pose = Pose.from_list(r["pose_map"])
    t = int(r["t_ns"])
    F = fmt(s.format_version)
    if s.type == "camera":
        hh, ww = int(r["shape"][0]), int(r["shape"][1])
        enc = (s.meta.get("encoding") or {}).get("format", "png")
        f = CameraFrame(sensor_id=sid, index=k, t_ns=t, pose=pose, path=s._dir / r["file"], width=ww, height=hh, file_format=enc)
        if F.pose_source == "index":
            poses.add(t, pose, f"{sid}[{k}]")
    elif F.lidar_t_ns == "scan_start":
        # t_ns IS the scan start (RTX's); the pose track comes from poses.jsonl, not from the index lines
        for key in ("rtx_scan_start_ns", "rtx_scan_end_ns", "scan_period_ns", "incomplete", "coverage_gap_ns"):
            if key not in r:
                raise RecordingError(f"lidar {sid}[{k}]: format-{F.version} index line without {key!r}")
        if int(r["rtx_scan_start_ns"]) != t:
            raise RecordingError(f"lidar {sid}[{k}]: t_ns {t} is not the RTX scan start {r['rtx_scan_start_ns']} "
                                 f"(format {F.version} defines t_ns as the scan start)")
        sp = tuple((int(tt), Pose.from_list(pp)) for tt, pp in (r.get("scene_poses") or []))
        prev_t = s.frames[-1].t_ns if s.frames else None
        if live:
            skipped = _quality.gaps([prev_t, t], s.scan_period_ns)[0] if prev_t is not None and s.scan_period_ns else []
            ref = max([x.n_points for x in s.frames[-_quality.THIN_WINDOW:]] + [int(r["n"])])
            thinned = ref > 0 and int(r["n"]) / ref < _quality.THIN_REL
        else:
            an = s.anomalies or {}
            skipped = [int(x) for x in sorted(an.get("skipped_t_ns") or []) if (prev_t is None or x > prev_t) and x < t]
            thinned = k in set(an.get("thinned_indices") or [])
        f = LidarScan(sensor_id=sid, index=k, t_ns=t, pose=pose, path=s._dir / r["file"], scan_start_ns=t,
                      scan_end_ns=int(r["rtx_scan_end_ns"]), n_points=int(r["n"]), collapsed=r.get("collapsed"),
                      azimuth_max_slice_share=r.get("azimuth_max_slice_share"), thinned=bool(thinned),
                      skipped_before_t_ns=tuple(int(x) for x in skipped), delivered_t_ns=r.get("delivered_t_ns"),
                      scene_poses=sp, _row=r, incomplete=bool(r["incomplete"]), coverage_gap_ns=int(r["coverage_gap_ns"]),
                      format_version=F.version, thinned_provisional=live, **_scan_flags(s, k, live),
                      # detected from the data, never from a version: the runtime up to v0.1.0 gave scan 0 the first
                      # grid step's pose and left the run-start pose out of its scene_poses
                      pose_map_approximate=not any(tt <= t for tt, _ in sp))
        if not s.deskew_unavailable and not sp:
            s.deskew_unavailable = "scans without scene_poses"
    else:
        p_ns = int(r.get("scan_period_ns") or s.scan_period_ns or 0)
        if "rtx_scan_end_ns" not in r or not p_ns:
            raise RecordingError(f"lidar {sid}[{k}]: no rtx_scan_end_ns / scan period: the scan window is unknown")
        end = int(r["rtx_scan_end_ns"])
        sp = tuple((int(tt), Pose.from_list(pp)) for tt, pp in (r.get("scene_poses") or []))
        prev_t = s.frames[-1].t_ns if s.frames else None
        if live:
            skipped = _quality.gaps([prev_t, t], s.scan_period_ns)[0] if prev_t is not None and s.scan_period_ns else []
            ref = max([x.n_points for x in s.frames[-_quality.THIN_WINDOW:]] + [int(r["n"])])
            thinned = ref > 0 and int(r["n"]) / ref < _quality.THIN_REL
        else:
            an = s.anomalies or {}
            skipped = [int(x) for x in sorted(an.get("skipped_t_ns") or []) if (prev_t is None or x > prev_t) and x < t]
            thinned = k in set(an.get("thinned_indices") or [])
        f = LidarScan(sensor_id=sid, index=k, t_ns=t, pose=pose, path=s._dir / r["file"], scan_start_ns=end - p_ns,
                      scan_end_ns=end, n_points=int(r["n"]), collapsed=r.get("collapsed"),
                      azimuth_max_slice_share=r.get("azimuth_max_slice_share"), thinned=bool(thinned),
                      skipped_before_t_ns=tuple(int(x) for x in skipped), delivered_t_ns=r.get("delivered_t_ns"),
                      scene_poses=sp, _row=r, format_version=F.version, thinned_provisional=live, **_scan_flags(s, k, live))
        poses.add(t, pose, f"{sid}[{k}]")
        for tt, pp in sp:
            poses.add(tt, pp, f"{sid}[{k}].scene_poses")
        if not s.deskew_unavailable:
            if not sp:
                s.deskew_unavailable = "scans without scene_poses"
            elif int(r.get("scan_period_ns") or s.scan_period_ns or 0) != DESKEW_VALIDATED_PERIOD_NS:
                s.deskew_unavailable = (f"scan period {r.get('scan_period_ns') or s.scan_period_ns} ns: the recording's "
                                        f"de-skew rule is validated at 10 Hz only")
    s.frames.append(f)
    return f


def _line(line: str, what: str):
    """One line of a recording's JSONL file (index.jsonl, events.jsonl, poses.jsonl). Bug 67 (review B-2): a line
    nested too deeply for Python is refused by name, as the recording's other damaged files (RecordingError), never an
    uncaught error of the reader; a line that is not valid JSON stays a ValueError, as before."""
    try:
        return json.loads(line)
    except RecursionError:
        raise RecordingError(f"{what}: a line is nested too deeply to be read") from None


def _event(line: str) -> EventTick:
    e = _line(line, "events.jsonl")
    return EventTick(int(e["t_ns"]), float(e.get("v", "nan")), float(e.get("yaw_rate", "nan")))


def _time_range(rec: "Recording"):
    times = [e.t_ns for e in rec.events] + rec.poses.times_ns
    for s in rec.sensors.values():
        for f in s.frames:
            times.append(f.t_ns)
            if isinstance(f, LidarScan):
                times += [f.scan_start_ns, f.scan_end_ns]
    rec.t_first_ns, rec.t_last_ns = (min(times), max(times)) if times else (None, None)


def _check_manifest(manifest: dict) -> int:
    """The recording format version (a key of FORMATS); refuses anything else."""
    if not isinstance(manifest, dict):                  # review B-3: refused by name, not AttributeError
        raise RecordingError("manifest.json is not a JSON object")
    v = _version(manifest, RUN_VERSIONS, "manifest.json: run schema")
    if fmt(v).pose_source == "index" and "sensor_timing" in manifest:
        # Recordings of 2026-11-26 made between the any-rate change and the versioned format: the format-1 schema
        # names with format-2 meanings (lidar t_ns = scan start, a 6th point column, grid de-skew) and no version
        # field. Read as format 1 they would give wrong stamps and a wrong de-skew without any error.
        raise RecordingError("manifest.json: run schema 'mybots.run/2' with no format_version, but the manifest has "
                             "sensor_timing (any-rate timing format recorded before the format was versioned). It is "
                             "not format 1 and states no version: it is not supported, and is refused rather than "
                             "read with guessed rules. "
                             "Supported: " + ", ".join(f"{k[0]} (format {v})" if k[1] is None else
                                                       f"{k[0]} with format_version {k[1]}" for k, v in RUN_VERSIONS.items()))
    return v


def _pose_line(line: str) -> Tuple[int, Pose, str]:
    r = _line(line, "poses.jsonl")
    return int(r["t_ns"]), Pose.from_list(r["pose_map"]), str(r.get("kind"))


def load(run_dir) -> Recording:
    run_dir = Path(run_dir)
    if not (run_dir / "manifest.json").is_file():
        raise RecordingError(f"{run_dir} is not a recording (no manifest.json)")
    manifest = _json(run_dir / "manifest.json")
    version = _check_manifest(manifest)
    rig = _json(run_dir / "rig.json") if (run_dir / "rig.json").is_file() else None
    poses = PoseTrack()
    if fmt(version).pose_source == "poses_jsonl":
        if not (run_dir / "poses.jsonl").is_file():
            raise RecordingError(f"{run_dir}: a format-{version} recording without poses.jsonl (the base_link pose track)")
        for n, line in enumerate((run_dir / "poses.jsonl").read_text().splitlines()):
            if line.strip():
                t, p, kind = _pose_line(line)
                poses.add(t, p, f"poses.jsonl line {n + 1} ({kind})")
    sensors: Dict[str, SensorStream] = {}
    sdir = run_dir / "sensors"
    skipped: Dict[str, SkippedStream] = {}
    for d in sorted(p for p in sdir.iterdir() if p.is_dir()) if sdir.is_dir() else []:
        meta = _json(d / "meta.json")
        sk = _skipped_stream(d.name, meta, version)
        if sk is not None:
            skipped[d.name] = sk
            _rec.log_skip(run_dir, sk.note)
            continue
        s = sensors[d.name] = _open_stream(run_dir, d.name, meta, rig, version, manifest)
        for line in (d / "index.jsonl").read_text().splitlines():
            if line.strip():
                _add_row(s, _line(line, f"sensors/{d.name}/index.jsonl"), poses)
    events: List[EventTick] = []
    ev = run_dir / "events.jsonl"
    if ev.is_file():
        events = [_event(line) for line in ev.read_text().splitlines() if line.strip()]
    rec = Recording(path=run_dir, manifest=manifest, rig=rig, sensors=sensors, poses=poses, events=events,
                    t_first_ns=None, t_last_ns=None, format_version=version, skipped=skipped)
    _time_range(rec)
    return rec


# ------------------------------------------------------------------------------------------- following a live run
# How the runtime writes (recording.StreamWriter, runlog.RunLog; read 2026-11-26):
#   manifest.json, rig.json   written whole when the session opens; manifest rewritten whole when it closes (then it
#                             has "streams")
#   sensors/<id>/meta.json    written whole when the stream opens; a lidar's is rewritten at close (anomaly summary)
#   <i>.png / .jpg / .npy     written first, in one call, not atomically
#   index.jsonl, events.jsonl one line per frame / control tick, appended AFTER the data file, through Python's
#                             default file buffer: lines reach the disk in blocks of about 8 KiB, cut anywhere
# So a reader may see: a cut last line, a cut JSON file, and (in principle) a data file still being written.
_PNG_END = b"\x00\x00\x00\x00IEND\xaeB`\x82"


def data_file_complete(path: Path, row: dict) -> bool:
    """True when the frame's data file is on disk in full (checked from the file itself, not from timing)."""
    try:
        size = path.stat().st_size
        with open(path, "rb") as f:
            if path.suffix == ".npy":
                npy = np.lib.format.read_magic(f)           # the .npy file format, not the recording format
                shape, _, dtype = (np.lib.format.read_array_header_1_0 if npy == (1, 0) else np.lib.format.read_array_header_2_0)(f)
                return size == f.tell() + int(np.prod(shape)) * dtype.itemsize and shape[0] == int(row["n"])
            if path.suffix == ".png":
                if size < 8 + len(_PNG_END) or f.read(8) != b"\x89PNG\r\n\x1a\n":
                    return False
                f.seek(-len(_PNG_END), 2)
                return f.read() == _PNG_END
            if path.suffix == ".jpg":
                if size < 4 or f.read(2) != b"\xff\xd8":
                    return False
                f.seek(-2, 2)
                return f.read() == b"\xff\xd9"
    except (OSError, ValueError, EOFError, KeyError):
        return False
    raise RecordingError(f"{path}: unknown data file type")


class _Tail:
    """Complete lines of a file that is being appended to. A last line without its newline is kept back."""

    def __init__(self, path: Path):
        self.path, self.pos, self.buf = path, 0, b""

    def lines(self) -> List[str]:
        try:
            with open(self.path, "rb") as f:
                f.seek(self.pos)
                chunk = f.read()
        except OSError:
            return []
        self.pos += len(chunk)
        self.buf += chunk
        *done, self.buf = self.buf.split(b"\n")
        return [l.decode() for l in done if l.strip()]


@dataclass
class Update:
    """What one Follower.poll() found, in the order it should be consumed."""
    streams: List[SensorStream] = field(default_factory=list)     # streams that appeared
    skipped: List[SkippedStream] = field(default_factory=list)    # streams that appeared and are not exported
    frames: List[Tuple[SensorStream, Frame]] = field(default_factory=list)
    events: List[EventTick] = field(default_factory=list)
    poses: List[int] = field(default_factory=list)                # format 2: times of the new poses.jsonl lines
    finished: bool = False                                        # the run has closed and everything has been read


class Follower:
    """Reads a run directory while the runtime is writing it. Opens files read-only; writes, locks and deletes nothing.

    `recording` grows with every poll(). A frame is handed out only when its index line is complete (ends with a
    newline, parses) AND its data file is complete (data_file_complete); a frame that is not ready holds back the
    later frames of its stream, so each stream stays in order.
    """

    def __init__(self, run_dir):
        self.dir = Path(run_dir)
        self.recording: Optional[Recording] = None
        self.closed_manifest = False
        self._tails: Dict[str, _Tail] = {}
        self._pending: Dict[str, List[dict]] = {}
        self._events = _Tail(self.dir / "events.jsonl")
        self._poses = _Tail(self.dir / "poses.jsonl")
        self.finished = False
        self._manifest_key = None
        self._manifest = None

    # -- state the publisher asks for
    def status(self) -> str:
        """'no_run' (no readable manifest yet) | 'no_sensor_data' (the run records no sensors) | 'running' | 'finished'."""
        if self.recording is None:
            return "no_run"
        if self.recording.manifest.get("produces_sensor_data") is False:
            return "no_sensor_data"
        return "finished" if self.finished else "running"

    def _try_json(self, path: Path):
        try:
            return json.loads(path.read_text())
        except (OSError, ValueError, RecursionError):   # missing, cut while being written, or (bug 67) nested too
            return None                                 # deeply to be read: try again at the next poll

    def poll(self) -> Update:
        up = Update()
        if self.finished:
            up.finished = True
            return up
        try:
            st = (self.dir / "manifest.json").stat()
            key = (st.st_mtime_ns, st.st_size)
        except OSError:
            return up
        if key != self._manifest_key or self._manifest is None:     # parsed again only when the file changed
            self._manifest = self._try_json(self.dir / "manifest.json")
            self._manifest_key = key if self._manifest is not None else None
        manifest = self._manifest
        if manifest is None:
            return up
        version = _check_manifest(manifest)
        closing = "streams" in manifest                     # the session's close() adds the stream summary
        if self.recording is None:
            self.recording = Recording(path=self.dir, manifest=manifest, rig=self._try_json(self.dir / "rig.json"),
                                       sensors={}, poses=PoseTrack(), events=[], t_first_ns=None, t_last_ns=None,
                                       format_version=version)
        rec = self.recording
        if rec.rig is None:
            rec.rig = self._try_json(self.dir / "rig.json")
        sdir = self.dir / "sensors"
        ids = sorted(p.name for p in sdir.iterdir() if p.is_dir()) if sdir.is_dir() else []
        for sid in ids:
            if sid not in rec.sensors and sid not in rec.skipped:      # a skipped stream is noted once, not per poll
                meta = self._try_json(sdir / sid / "meta.json")
                if meta is None or (rec.rig is None and (self.dir / "rig.json").exists()):
                    continue
                sk = _skipped_stream(sid, meta, version)
                if sk is not None:
                    rec.skipped[sid] = sk
                    _rec.log_skip(self.dir, sk.note)
                    up.skipped.append(sk)
                    continue
                rec.sensors[sid] = _open_stream(self.dir, sid, meta, rec.rig, version, manifest)
                self._tails[sid], self._pending[sid] = _Tail(sdir / sid / "index.jsonl"), []
                up.streams.append(rec.sensors[sid])
        for line in self._events.lines():
            e = _event(line)
            rec.events.append(e)
            up.events.append(e)
        if fmt(version).pose_source == "poses_jsonl":       # the pose track: read before the frames that need it
            for line in self._poses.lines():
                t, p, kind = _pose_line(line)
                rec.poses.add(t, p, f"poses.jsonl ({kind})")
                up.poses.append(t)
        all_read = not self._poses.buf
        for sid, s in rec.sensors.items():
            pend = self._pending[sid]
            pend += [_line(l, f"sensors/{sid}/index.jsonl") for l in self._tails[sid].lines()]
            while pend and data_file_complete(s._dir / pend[0]["file"], pend[0]):
                up.frames.append((s, _add_row(s, pend.pop(0), rec.poses, live=True)))
            all_read = all_read and not pend and not self._tails[sid].buf
        if closing and all_read and not self._events.buf and set(ids) == set(rec.sensors) | set(rec.skipped):
            # the manifest is final: take it, and each lidar's final meta.json (anomaly summary)
            metas = {sid: self._try_json(sdir / sid / "meta.json") for sid in rec.sensors}
            if all(m is not None and (rec.sensors[sid].type != "lidar" or "anomalies" in m or not rec.sensors[sid].rate_hz)
                   for sid, m in metas.items()):
                # (the runtime closes the index and event files before it writes the final manifest, and the manifest
                # was read before the tails in this poll, so nothing can follow)
                rec.manifest = manifest
                for sid, m in metas.items():
                    rec.sensors[sid].meta = m
                    if rec.sensors[sid].type == "lidar":
                        _set_anomalies(rec.sensors[sid], m.get("anomalies"))
                        _set_flags(rec.sensors[sid])
                self.finished = up.finished = True
        times = [e.t_ns for e in up.events] + list(up.poses)
        for _, f in up.frames:
            times += [f.t_ns] + ([f.scan_start_ns, f.scan_end_ns] + [t for t, _ in f.scene_poses] if isinstance(f, LidarScan) else [])
        if times:
            rec.t_first_ns = min(times) if rec.t_first_ns is None else min(rec.t_first_ns, min(times))
            rec.t_last_ns = max(times) if rec.t_last_ns is None else max(rec.t_last_ns, max(times))
        return up
