"""Calibration-run files of a recording (Agent S; docs/v020_sensors/RECORDING_FORMAT_PROPOSAL.md section 4, P5 APPROVED
2026-12-16, user round 2). Pure: no Kit import.

    <run_dir>/calibration/turntable.jsonl   one row per control tick (30 Hz, P5): t_ns, physics_step, deck_yaw_deg
                                            (measured, unwrapped), deck_speed_deg_s, chassis_yaw_rel_deck_deg
    <run_dir>/calibration/result.json       the runner's result, copied byte for byte
    manifest.json "calibration"             room release, turntable settings with sources, result_sha256

The 30 Hz track is the RECORDED and DISPLAYED track only: C's runner reads the deck and chassis pose every physics step
and judges with those (lead decision 2026-12-16, L6); no check is judged from this file. The hidden shift of C's proof is
never written here (C's rule, docs/GATES_V020_CHANGES.md:318, L4): every writer below refuses such keys.
"""
from __future__ import annotations

import bisect
import hashlib
import json
import math
from pathlib import Path
from typing import Optional

TRACK_HZ = 30                     # P5: every control tick (runtime control rate, sim/timing.py CONTROL_HZ = 30)
TRACK_FIELDS = ("t_ns", "physics_step", "deck_yaw_deg", "deck_speed_deg_s", "chassis_yaw_rel_deck_deg")
FORBIDDEN_KEYS = {"hidden_shift", "shift", "shift_m", "shift_deg"}     # as C's contract.py (result.json)


def _refuse_forbidden(doc, where: str):
    """Refuse a hidden-shift key anywhere in a JSON-like object (any depth)."""
    stack = [doc]
    while stack:
        d = stack.pop()
        if isinstance(d, dict):
            bad = FORBIDDEN_KEYS & set(d)
            if bad:
                raise ValueError(f"{where} must not carry {sorted(bad)} (the hidden shift is never recorded)")
            stack.extend(d.values())
        elif isinstance(d, (list, tuple)):
            stack.extend(d)


def unwrap_deg(prev_unwrapped: Optional[float], yaw_deg: float) -> float:
    """Continue an unwrapped angle with a new reading in any 360-degree range (step taken as the shortest turn)."""
    if prev_unwrapped is None:
        return float(yaw_deg)
    d = (float(yaw_deg) - prev_unwrapped + 180.0) % 360.0 - 180.0
    return prev_unwrapped + d


class TurntableTrack:
    """calibration/turntable.jsonl writer (flushed per line, like index.jsonl) plus deck_yaw_at() for the index rows."""

    def __init__(self, run_dir):
        self.dir = Path(run_dir) / "calibration"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.path = self.dir / "turntable.jsonl"
        self._f = open(self.path, "w")
        self.t: list = []
        self.yaw: list = []

    def row(self, t_ns: int, physics_step: int, deck_yaw_deg: float, deck_speed_deg_s: float,
            chassis_yaw_rel_deck_deg: float) -> dict:
        """One control-tick row. deck_yaw_deg must already be the measured, unwrapped yaw (unwrap_deg)."""
        if self.t and int(t_ns) <= self.t[-1]:
            raise ValueError(f"turntable rows must be in time order ({t_ns} after {self.t[-1]})")
        r = dict(t_ns=int(t_ns), physics_step=int(physics_step), deck_yaw_deg=float(deck_yaw_deg),
                 deck_speed_deg_s=float(deck_speed_deg_s), chassis_yaw_rel_deck_deg=float(chassis_yaw_rel_deck_deg))
        for k in ("deck_yaw_deg", "deck_speed_deg_s", "chassis_yaw_rel_deck_deg"):
            if not math.isfinite(r[k]):
                raise ValueError(f"{k} is not finite")
        self._f.write(json.dumps(r, separators=(",", ":")) + "\n")
        self._f.flush()
        self.t.append(r["t_ns"])
        self.yaw.append(r["deck_yaw_deg"])
        return r

    def deck_yaw_at(self, t_ns: int) -> Optional[float]:
        """deck_yaw_deg at t_ns, linear between the two 30 Hz rows around it; None outside the track. For the index rows
        of the other streams (playback and display only, proposal section 4)."""
        return interpolate(self.t, self.yaw, t_ns)

    def close(self) -> dict:
        self._f.close()
        return dict(file="calibration/turntable.jsonl", rows=len(self.t), rate_hz=TRACK_HZ,
                    t_first_ns=self.t[0] if self.t else None, t_last_ns=self.t[-1] if self.t else None)


def interpolate(ts: list, ys: list, t_ns: int) -> Optional[float]:
    if not ts or t_ns < ts[0] or t_ns > ts[-1]:
        return None
    i = bisect.bisect_left(ts, t_ns)
    if ts[i] == t_ns:
        return float(ys[i])
    t0, t1, y0, y1 = ts[i - 1], ts[i], ys[i - 1], ys[i]
    return float(y0 + (y1 - y0) * (t_ns - t0) / (t1 - t0))


def read_track(run_dir) -> list:
    p = Path(run_dir) / "calibration" / "turntable.jsonl"
    return [json.loads(ln) for ln in open(p)] if p.is_file() else []


def copy_result(run_dir, result_path) -> str:
    """Copy the runner's result.json unchanged into calibration/result.json; returns its sha256. Refuses a result
    that carries a hidden-shift key (it would be recorded)."""
    b = Path(result_path).read_bytes()
    _refuse_forbidden(json.loads(b), "result.json")
    d = Path(run_dir) / "calibration"
    d.mkdir(parents=True, exist_ok=True)
    (d / "result.json").write_bytes(b)
    return hashlib.sha256(b).hexdigest()


def manifest_block(campus_tag: str, campus_commit: str, turntable_settings: dict, result_sha256: Optional[str]) -> dict:
    """manifest.json 'calibration': room release (campus tag + commit), turntable settings each as {value, source},
    result_sha256 (None while the run has no result). A setting without a source is refused."""
    for k, v in turntable_settings.items():
        if not isinstance(v, dict) or "value" not in v or not str(v.get("source", "")).strip():
            raise ValueError(f"turntable setting {k}: needs {{value, source}}")
    doc = dict(room_release=dict(campus_tag=campus_tag, commit=campus_commit),
               turntable_settings=turntable_settings, result_sha256=result_sha256,
               track=dict(file="calibration/turntable.jsonl", rate_hz=TRACK_HZ,
                          note="recorded and displayed track; not judged (C judges with the per-physics-step pose, L6)"))
    _refuse_forbidden(doc, "manifest calibration block")
    return doc
