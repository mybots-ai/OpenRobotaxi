"""Lidar density fingerprint and the session density-shift detector (GATES_V010 R5-fingerprint / R5-M4-guard;
investigation: docs/gates_v010/round4/M4_DENSITY_INVESTIGATION.md). Pure numpy.

Fingerprint per lidar stream, summed over the run: points per 0.25 deg elevation bin (sensor frame) and per range bin.
compare(): two runs with identical inputs; per-scan point counts split into the GRAZING BAND (elevations at which flat
ground lies 30-80 m away for the mount height h: [-atan(h/30), -atan(h/80)]) and the rest.
  outside the band: median relative difference <= 0.2 %, share of scans within 5 % >= 0.95 (the existing guard);
  inside the band:  |median relative difference| <= 3 %; above 0.2 % -> flag "rtx_far_field_density_variation".
"""
from __future__ import annotations

import math
from typing import Dict

import numpy as np

EL_BIN_DEG = 0.25
RANGE_BINS_M = (0.0, 5.0, 10.0, 30.0, 80.0, float("inf"))
RANGE_LABELS = ("0-5", "5-10", "10-30", "30-80", "80+")
OUTSIDE_MEDIAN_REL_MAX, OUTSIDE_SHARE_WITHIN_5PCT_MIN = 0.002, 0.95
BAND_MEDIAN_REL_MAX, BAND_FLAG_ABOVE = 0.03, 0.002
FLAG = "rtx_far_field_density_variation"


def grazing_band_deg(mount_height_m: float):
    """(low, high) elevation in degrees: flat ground 30-80 m away for a sensor h above it."""
    h = float(mount_height_m)
    return -math.degrees(math.atan(h / 30.0)), -math.degrees(math.atan(h / 80.0))


def elevation_deg(xyz: np.ndarray) -> np.ndarray:
    xyz = np.asarray(xyz, float)
    return np.degrees(np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1])))


class Fingerprint:
    def __init__(self):
        self.el: Dict[int, int] = {}
        self.rng = [0] * len(RANGE_LABELS)

    def add(self, xyz: np.ndarray):
        if len(xyz) == 0:
            return
        e = np.floor(elevation_deg(xyz) / EL_BIN_DEG).astype(int)
        for k, c in zip(*np.unique(e, return_counts=True)):
            self.el[int(k)] = self.el.get(int(k), 0) + int(c)
        r = np.linalg.norm(np.asarray(xyz, float), axis=1)
        h, _ = np.histogram(r, bins=RANGE_BINS_M)
        self.rng = [a + int(b) for a, b in zip(self.rng, h)]

    def as_dict(self) -> dict:
        return dict(el_bin_deg=EL_BIN_DEG, elevation={f"{k * EL_BIN_DEG:.2f}": v for k, v in sorted(self.el.items())},
                    range_bins_m=list(RANGE_LABELS), range=self.rng)


def split_counts(xyz: np.ndarray, band) -> tuple:
    """(points inside the grazing band, points outside) of one scan."""
    e = elevation_deg(xyz)
    m = (e >= band[0]) & (e <= band[1])
    return int(m.sum()), int((~m).sum())


def _rel(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return (a - b) / np.maximum(b, 1.0)


def compare(counts_a, counts_b) -> dict:
    """counts_*: [(inside, outside), ...] per paired scan (same timestamps). Returns the guard result and the flag.
    Outside the band: the M4 formula |a - b| / max(a, b) (median and share within 5 %); inside: signed median."""
    A, B = np.asarray(counts_a, float), np.asarray(counts_b, float)
    if len(A) == 0:
        return dict(ok=False, reason="no paired scans")
    rin = _rel(A[:, 0], B[:, 0])
    rout = np.abs(A[:, 1] - B[:, 1]) / np.maximum(np.maximum(A[:, 1], B[:, 1]), 1.0)
    out = dict(paired=len(A),
               outside=dict(median_rel=round(float(np.median(rout)), 5),
                            share_within_5pct=round(float(np.mean(rout <= 0.05)), 4)),
               band=dict(median_rel=round(float(np.median(rin)), 5), points_a=int(A[:, 0].sum()), points_b=int(B[:, 0].sum())))
    ok_out = abs(out["outside"]["median_rel"]) <= OUTSIDE_MEDIAN_REL_MAX and out["outside"]["share_within_5pct"] >= OUTSIDE_SHARE_WITHIN_5PCT_MIN
    ok_band = abs(out["band"]["median_rel"]) <= BAND_MEDIAN_REL_MAX
    out["flag"] = FLAG if abs(out["band"]["median_rel"]) > BAND_FLAG_ABOVE else None
    out["ok"] = bool(ok_out and ok_band)
    return out


def write_flag(run_dir, sensor_id: str, result: dict):
    """Write the session density flag into a run's manifest (rtx_anomalies[sensor].density_variation)."""
    import json
    from pathlib import Path
    f = Path(run_dir) / "manifest.json"
    m = json.loads(f.read_text())
    m.setdefault("rtx_anomalies", {}).setdefault(sensor_id, {})["density_variation"] = dict(result, flag=FLAG)
    f.write_text(json.dumps(m, indent=1) + "\n")
    s = Path(run_dir) / "summary.json"                 # round-5i bug: the summary's copy must match the manifest's
    if s.is_file():
        sm = json.loads(s.read_text())
        sm.setdefault("rtx_anomalies", {}).setdefault(sensor_id, {})["density_variation"] = dict(result, flag=FLAG)
        s.write_text(json.dumps(sm, indent=1, default=str) + "\n")


# GATES_V010 R5j-m4-split: our determinism is judged on the near field; RTX's stochastic far-field / grazing returns are
# reported only (NVIDIA: stochastic BSDF sampling for lidar materials, OMPE-95365)
NEAR_RANGE_M = 30.0
SPLIT_BAND_DEG = (-1.5, -0.5)


def near_far_counts(xyz) -> tuple:
    """(near, far) point counts of one scan: near = range < 30 m and elevation outside -1.5 .. -0.5 deg."""
    xyz = np.asarray(xyz, float)
    r = np.linalg.norm(xyz, axis=1)
    e = elevation_deg(xyz)
    far = (r >= NEAR_RANGE_M) | ((e >= SPLIT_BAND_DEG[0]) & (e <= SPLIT_BAND_DEG[1]))
    return int((~far).sum()), int(far.sum())


def write_entry(run_dir, sensor_id: str, key: str, value: dict):
    """Write a reported entry into rtx_anomalies[sensor][key] of BOTH the manifest and the run summary."""
    import json
    from pathlib import Path
    for name in ("manifest.json", "summary.json"):
        f = Path(run_dir) / name
        if not f.is_file():
            continue
        m = json.loads(f.read_text())
        m.setdefault("rtx_anomalies", {}).setdefault(sensor_id, {})[key] = value
        f.write_text(json.dumps(m, indent=1, default=str) + "\n")
