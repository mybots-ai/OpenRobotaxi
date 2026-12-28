"""Per-scan lidar quality flags (pure numpy). Definitions are owner-approved criteria (docs/RECORDING_FORMAT.md,
docs/RUNTIME_STEPPING.md, docs/CRITERION_PROPOSALS.md P2):

collapsed scan = more than 50 % of a scan's points in ONE 5-degree azimuth slice (fixed slices aligned at multiples of
5 deg; azimuth = atan2(y, x) in the sensor frame, [-180, 180)). Not computed (None) for an empty scan or a profile
whose horizontal FOV is < 20 deg (every scan of such a sensor would exceed 50 % by construction).
"""
from __future__ import annotations

from typing import Optional, Tuple

import numpy as np

SLICE_DEG = 5.0
COLLAPSED_SHARE = 0.50
MIN_HFOV_DEG = 20.0


def azimuth_max_slice_share(xyz) -> Optional[float]:
    P = np.asarray(xyz, dtype=np.float64)
    if P.ndim != 2 or len(P) == 0:
        return None
    az = np.degrees(np.arctan2(P[:, 1], P[:, 0]))
    idx = np.floor((az + 180.0) / SLICE_DEG).astype(np.int64) % int(360 / SLICE_DEG)
    return float(np.bincount(idx, minlength=int(360 / SLICE_DEG)).max() / len(P))


def collapsed_flag(xyz, hfov_deg: Optional[float]) -> Tuple[Optional[float], Optional[bool]]:
    """(azimuth_max_slice_share, collapsed) for the recording's per-scan metadata."""
    if hfov_deg is not None and float(hfov_deg) < MIN_HFOV_DEG:
        return None, None
    share = azimuth_max_slice_share(xyz)
    if share is None:
        return None, None
    return round(share, 4), bool(share > COLLAPSED_SHARE)


# --------------------------------------------------------------------------------------------- per-stream anomalies
# Owner-approved definitions (2026-11-22; docs/RECORDING_FORMAT.md, RUNTIME_STEPPING.md, CRITERION_PROPOSALS.md P2/P3):
#   skipped  = a scan period with no scan; allowed only as an ISOLATED single-scan gap (a gap of exactly 2 periods);
#              any other gap (>= 2 consecutive missing scans, or not a multiple of the period) is a `bad_gap`.
#   thinned  = a scan with < 90 % of the largest point count among its +-3 neighbours (a lost render sub-frame).
#   collapsed = per-scan flag above (> 50 % of the points in one 5-degree azimuth slice).
THIN_REL, THIN_WINDOW = 0.90, 3


def thinned_indices(counts) -> list:
    n = np.asarray(counts, dtype=float)
    out = []
    for i in range(len(n)):
        ref = n[max(0, i - THIN_WINDOW):i + THIN_WINDOW + 1].max()
        if ref > 0 and n[i] / ref < THIN_REL:
            out.append(i)
    return out


def gaps(stamps_ns, period_ns: int, tol_ns: int = 1):
    """(skipped stamps, bad gaps): skipped = the missing stamp of every isolated single-scan gap; bad gaps =
    [(index_before, gap_ns)] for every other gap that is not one period."""
    skipped, bad = [], []
    for i, (a, b) in enumerate(zip(stamps_ns, stamps_ns[1:])):
        g = int(b) - int(a)
        if abs(g - period_ns) <= tol_ns:
            continue
        if abs(g - 2 * period_ns) <= tol_ns:
            skipped.append(int(a) + period_ns)
        else:
            bad.append((i, g))
    return skipped, bad


# Skipped-scan rule (owner decision 2026-11-23, supersedes P3's 0.5 % for short runs): isolated single-scan skips are
# allowed up to 1 for runs under 200 lidar scans, and up to 0.5 % for longer runs; consecutive skips (a bad gap) always
# fail.
SKIP_SHORT_RUN_SCANS, SKIP_SHORT_RUN_MAX, SKIP_LONG_RUN_SHARE = 200, 1, 0.005


def skipped_limit(expected_scans: int) -> float:
    """Isolated skipped scans allowed in a run with this many expected scans (compared as n <= limit; for long runs the
    exact 0.5 % fraction, unchanged from P3)."""
    if expected_scans < SKIP_SHORT_RUN_SCANS:
        return float(SKIP_SHORT_RUN_MAX)
    return SKIP_LONG_RUN_SHARE * expected_scans


def skips_ok(n_skipped: int, expected_scans: int, n_bad_gaps: int) -> bool:
    return n_bad_gaps == 0 and n_skipped <= skipped_limit(expected_scans)


SEVERE_COUNT_SHARE, SEVERE_NEIGHBOURS = 0.70, 5
SEVERE_MAX_SHARE = 0.03             # GATES_V010 R5h-limits (pooled measured rate 0.97 % before the motion-BVH fix)
CONSECUTIVE_FAIL = 3                # R5h-limits: three consecutive flagged scans fail
BAND_EXPECTED_MIN, BAND_MISSING_SHARE = 50, 0.60      # GATES_V010 R5g-band (was 0.10)
EL_BINS_DEG = (-90.0, 90.0, 1.0)


def elevation_hist(xyz) -> list:
    """Points per 1-degree elevation bin (sensor frame), -90..90 deg (R5d-thinned)."""
    import numpy as np
    xyz = np.asarray(xyz, float)
    if not len(xyz):
        return [0] * 180
    el = np.degrees(np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1])))
    return np.histogram(el, bins=np.arange(EL_BINS_DEG[0], EL_BINS_DEG[1] + 1e-9, EL_BINS_DEG[2]))[0].astype(int).tolist()


def severely_thinned_indices(counts, el_hists=None) -> list:
    """GATES_V010 R5d-thinned: count < 70 % of the median of the +-5 neighbours (self excluded), or a missing elevation
    band (a 1-degree bin whose neighbour median is >= 50 points holds < 60 % of it; R5g-band, was 10 %)."""
    import numpy as np
    n = np.asarray(counts, float)
    H = np.asarray(el_hists, float) if el_hists is not None and len(el_hists) else None
    out = []
    for i in range(len(n)):
        nb = [j for j in range(max(0, i - SEVERE_NEIGHBOURS), min(len(n), i + SEVERE_NEIGHBOURS + 1)) if j != i]
        if not nb:
            continue
        if n[i] < SEVERE_COUNT_SHARE * np.median(n[nb]):
            out.append(i); continue
        if H is not None:
            med = np.median(H[nb], axis=0)
            exp = med >= BAND_EXPECTED_MIN
            if np.any(exp & (H[i] < BAND_MISSING_SHARE * med)):
                out.append(i)
    return out


def classify_geometry_scan(n_points: int, min_points: int, incomplete: bool, geometry_ok) -> str:
    """GATES_V010 R5g-insufficient: 'insufficient' (too few points, frame coverage complete), 'fail' (enough points and
    wrong geometry, or too few points WITH a coverage gap = our data loss), else 'pass'."""
    if n_points < min_points:
        return "fail" if incomplete else "insufficient"
    return "pass" if geometry_ok else "fail"


def record_insufficient(run_dir, sensor_id: str, check: str, indices) -> dict:
    """Write a gate check's insufficient-data scans into scan_flags.json and the stream's meta anomalies, and return the
    combined budget verdict with the severely thinned scans (<= 2 % per run, no two consecutive)."""
    import json
    from pathlib import Path
    d = Path(run_dir) / "sensors" / sensor_id
    fl = d / "scan_flags.json"
    flags = json.loads(fl.read_text()) if fl.is_file() else {}
    ins = flags.setdefault("insufficient_data", {})
    ins[check] = sorted(set(ins.get(check, [])) | {int(i) for i in indices})
    fl.write_text(json.dumps(flags) + "\n")
    meta = json.loads((d / "meta.json").read_text())
    an = meta.setdefault("anomalies", {})
    allins = sorted({i for v in ins.values() for i in v})
    an["insufficient_data"] = len(allins); an["insufficient_data_indices"] = allins
    combined = sorted(set(allins) | set(an.get("severely_thinned_indices", [])))
    n = int(an.get("scans") or 0)
    an["combined_excluded"] = combined
    an["combined_ok"] = consecutive_ok(combined) and len(combined) <= SEVERE_MAX_SHARE * max(n, 1)
    (d / "meta.json").write_text(json.dumps(meta, indent=1) + "\n")
    return dict(combined=combined, ok=an["combined_ok"], scans=n)


def consecutive_ok(indices, n: int = None) -> bool:
    """No run of CONSECUTIVE_FAIL (R5h: three) consecutive flagged scans."""
    n = n or CONSECUTIVE_FAIL
    idx = sorted(set(indices)); run = 1
    for a, b in zip(idx, idx[1:]):
        run = run + 1 if b - a == 1 else 1
        if run >= n:
            return False
    return True


def incomplete_ok(flags) -> bool:
    """R5b-incomplete: incomplete scans count like skipped scans (P3 / P7 limit); consecutive incomplete scans fail."""
    idx = [i for i, f in enumerate(flags) if f]
    if any(b - a == 1 for a, b in zip(idx, idx[1:])):
        return False
    return len(idx) <= skipped_limit(len(flags))


def stream_anomalies(rows, rate_hz: float) -> dict:
    """Lidar stream summary for meta.json / manifest / run summary: indices and counts of thinned, collapsed and
    skipped scans, and any bad gap."""
    period = int(round(1e9 / float(rate_hz)))
    stamps = [int(r["t_ns"]) for r in rows]
    skipped, bad = gaps(stamps, period)
    thin = thinned_indices([r["n"] for r in rows])
    coll = [i for i, r in enumerate(rows) if r.get("collapsed")]
    expected = len(rows) + len(skipped) + sum(int(round(g / period)) - 1 for _, g in bad)
    inc = [i for i, r in enumerate(rows) if r.get("incomplete")]
    sev = severely_thinned_indices([r["n"] for r in rows], [r["el_hist"] for r in rows] if rows and "el_hist" in rows[0] else None)
    return dict(scans=len(rows), expected_scans=expected, period_ns=period,
                incomplete=len(inc), incomplete_indices=inc, incomplete_t_ns=[stamps[i] for i in inc],
                incomplete_ok=incomplete_ok([bool(r.get("incomplete")) for r in rows]),
                severely_thinned=len(sev), severely_thinned_indices=sev,
                severely_thinned_ok=consecutive_ok(sev) and len(sev) <= SEVERE_MAX_SHARE * len(rows),   # R5h-limits: <= 3 % (SEVERE_MAX_SHARE), no 3 in a row
                thinned=len(thin), thinned_indices=thin, collapsed=len(coll), collapsed_indices=coll,
                skipped=len(skipped), skipped_t_ns=skipped, bad_gaps=[dict(after_index=i, gap_ns=g) for i, g in bad])
