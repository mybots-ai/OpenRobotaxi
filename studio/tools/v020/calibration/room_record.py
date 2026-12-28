"""Room-run ultrasonic files and the adapter to S's turntable track (pure python; no Kit). Everything here is NVIDIA
output or a read-back, written unchanged and tagged with the physics step it belongs to; nothing is simulated.

    <run_dir>/calibration/turntable.jsonl     S's P5 track, written by S's mybots_runtime.calibration_record
                                              TurntableTrack (format 4 piece, integration merge 55e86ca) via TrackAdapter
    <run_dir>/calibration/ultrasonic_raycast/<slot>/meta.json, index.jsonl, invalid_reads.jsonl
    <run_dir>/calibration/ultrasonic_acoustic/<slot>/meta.json, index.jsonl, <i:06d>.npz

WHY the ultrasonic files are here and not in S's streams: S's format-4 ultrasonic writer EXISTS
(mybots_runtime/sensors/us_record.py, RaycastStream / AcousticStream, on the integration branch), but S's two
ultrasonic rig types are still REFUSED (rig/sensor_types.py RIG_STATE), so the Session does not create those streams,
and the room adds U's heads itself (`--ultrasonic`, room-only; lead order F3: keep these files for now). Field names
follow S's us_record where it has them: Raycast `read_step`, `nvidia_time_s`, invalid readings in
`invalid_reads.jsonl` ({t_ns, read_step}, plus C's `reason`), `range_method`, `depth_reference`, `hit_positions_frame`,
`read_every_n_steps`, `physics_hz`. Differences (listed in HANDOVER_C_TO_S.md section 8): Raycast arrays stay in the
JSON row (S: npz with `hit_prim_path_idx` into prim_paths.json); Acoustic keeps U's PER-ELEMENT GMO arrays (scalar,
time_offset_ns, tx, rx, channel, flags), which CAL-U2 splits with U's signal_ways, where S's AcousticStream keeps per
signal way only the first element's time_offset_ns / flags plus ragged amplitudes.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

RANGE_METHOD = "per_ray_end_minus_origin"          # S's proposal 3.1 / U [S3r] / lead decision 2026-12-16 L2
DEPTH_REFERENCE = "origin"                         # U's A1a, settled from rays1
HIT_POSITIONS_FRAME = "SENSOR"                     # the authored outputFrameOfReference


def _f(v):
    """JSON-safe float list (NaN never written: None)."""
    if v is None:
        return None
    if isinstance(v, (list, tuple)):
        return [_f(x) for x in v]
    x = float(v)
    return None if math.isnan(x) else x


def physics_step_of(t_ns: int, physics_hz: int) -> int:
    """The physics step a recorded t_ns belongs to (the runtime clock: step x 1/physics_hz since the reset,
    docs/RECORDING_FORMAT.md 'Time'). Raises if t_ns is not on a step."""
    s = int(t_ns) * int(physics_hz) / 1e9
    k = round(s)
    if abs(s - k) > 1e-6:
        raise ValueError(f"t_ns {t_ns} is not on a physics step at {physics_hz} Hz")
    return int(k)


def raycast_row(sample) -> dict:
    """One U Sample (nv_ultrasonic_raycast.Sample, or a dict with its fields) as a JSON row, unchanged."""
    g = (lambda k: sample[k]) if isinstance(sample, dict) else (lambda k: getattr(sample, k))
    return dict(nvidia_time_s=float(g("time_s")), read_step=int(g("read_step")), sim_steps_at_read=int(g("sim_steps_at_read")),
                hit_prim_paths=[str(p) for p in g("hit_prim_paths")],
                ray_origins_world=_f(g("ray_origins_world")), ray_end_points_world=_f(g("ray_end_points_world")),
                ranges=_f(g("ranges")), nearest_m=_f(g("nearest_m")), nearest_prim=g("nearest_prim"),
                depths=_f(g("depths")), depths_stride0=g("depths_stride0"), depths_all_equal=bool(g("depths_all_equal")),
                raw_nearest_m=_f(g("raw_nearest_m")), miss_end_dev_m=_f(g("miss_end_dev_m")),
                hit_positions=_f(g("hit_positions")))


class StreamFiles:
    """meta.json + index.jsonl (+ per-row npz) of one room ultrasonic stream."""

    def __init__(self, run_dir, option: str, slot: str, meta: dict):
        if option not in ("raycast", "acoustic"):
            raise ValueError(option)
        self.dir = Path(run_dir) / "calibration" / f"ultrasonic_{option}" / slot
        self.dir.mkdir(parents=True, exist_ok=True)
        self.meta = dict(meta, option=option, slot=slot)
        (self.dir / "meta.json").write_text(json.dumps(self.meta, indent=1, default=float) + "\n")
        self._index = open(self.dir / "index.jsonl", "w")
        self._invalid = open(self.dir / "invalid_reads.jsonl", "w") if option == "raycast" else None
        self.invalid_count = 0
        self.count = 0
        self._last_key = None

    def row(self, row: dict, arrays: dict | None = None, dedupe_key=None) -> bool:
        """Append one row (and its arrays as <i>.npz, numpy.savez, no pickle). dedupe_key: rows with the same key as the
        previous row are not written again (Acoustic: the same NVIDIA frame read twice); returns False then."""
        if dedupe_key is not None and dedupe_key == self._last_key:
            return False
        self._last_key = dedupe_key
        r = dict(i=self.count, **row)
        if arrays:
            import numpy as np
            name = f"{self.count:06d}.npz"
            np.savez(self.dir / name, **{k: np.asarray(v) for k, v in arrays.items()})
            r["file"] = name
        self._index.write(json.dumps(r, separators=(",", ":"), default=float) + "\n")
        self._index.flush()
        self.count += 1
        return True

    def invalid(self, t_ns: int, read_step: int, reason: str) -> None:
        """A Raycast reading that is not a valid NVIDIA reading (S's us_record invalid_reads.jsonl form, plus reason):
        NVIDIA is_valid false / not numRays depths (U's Reader.invalid), or the read raised."""
        self._invalid.write(json.dumps(dict(t_ns=int(t_ns), read_step=int(read_step), reason=str(reason)),
                                       separators=(",", ":")) + "\n")
        self._invalid.flush()
        self.invalid_count += 1

    def close(self) -> dict:
        self._index.close()
        if self._invalid is not None:
            self._invalid.close()
        return dict(dir=str(self.dir), rows=self.count, invalid_reads=self.invalid_count)


def read_stream(run_dir, option: str, slot: str):
    d = Path(run_dir) / "calibration" / f"ultrasonic_{option}" / slot
    meta = json.loads((d / "meta.json").read_text())
    rows = [json.loads(l) for l in open(d / "index.jsonl")]
    return meta, rows


def read_invalid(stream_dir) -> list:
    p = Path(stream_dir) / "invalid_reads.jsonl"
    return [json.loads(l) for l in open(p)] if p.is_file() else []


class TrackAdapter:
    """Feeds S's calibration_record.TurntableTrack (P5, APPROVED round 2 item 9) from the room's read-back: unwraps the
    PhysX deck yaw with S's unwrap_deg (first row = the measured yaw), deck speed from the previous row, chassis yaw
    relative to the deck. Recording / display only; no CAL rule judges from it (L6)."""

    def __init__(self, run_dir):
        from mybots_runtime import calibration_record as CR
        self.CR = CR
        self.track = CR.TurntableTrack(run_dir)
        self._prev = None              # (t_ns, unwrapped)

    def add(self, physics_step: int, physics_hz: int, deck_yaw_wrapped_deg: float, chassis_yaw_deg: float) -> dict:
        t_ns = int(round(physics_step * 1e9 / physics_hz))
        u = self.CR.unwrap_deg(None if self._prev is None else self._prev[1], deck_yaw_wrapped_deg)
        speed = 0.0 if self._prev is None else (u - self._prev[1]) / ((t_ns - self._prev[0]) * 1e-9)
        self._prev = (t_ns, u)
        rel = (chassis_yaw_deg - deck_yaw_wrapped_deg + 180.0) % 360.0 - 180.0
        return self.track.row(t_ns, physics_step, u, speed, rel)

    def close(self) -> dict:
        return self.track.close()
