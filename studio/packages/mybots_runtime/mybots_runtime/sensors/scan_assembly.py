"""RTX lidar scan assembly (any-rate timing, GATES_V010 R5-contract / R5-chunked / R5-stamps). Pure numpy.

RTX generic-model-output is read on every grid step. Measured behaviour (Isaac 6.1, 2026-11-25/26):
- chunked output (SICK): one chunk per render frame [frameStart, frameEnd]; timeOffsetNs relative to frameStart;
- whole-scan output (Example_*, Ouster): one chunk with the whole scan; timeOffsetNs relative to the scan start
  (= frameEnd - scan period);
- the last read of an RTX scan carries scanComplete (it may be empty); a frame can be read twice.
Every chunk between two scanComplete flags is collected (complete scans). The RTX scan (pattern) is then cut into one
output scan per configured period. No Isaac 6.1 profile is interlaced (one emitter state each); see DESIGN.md.
"""
from __future__ import annotations

import os
from typing import List, Optional

import numpy as np


_DEBUG = bool(os.environ.get("MYBOTS_DEBUG_ASM"))


class ScanAssembler:
    """Points are assigned by their absolute RTX time to scan periods [k P, (k+1) P) of the RTX clock (measured: RTX scan
    boundaries lie on k x period from t = 0 for every profile tested). Every chunk is collected; a point delivered twice
    (MRS1000 re-emits part of a scan as one end-of-period chunk) is kept once. Scan k is written once a read with
    frameEnd >= (k+1) P carries scanComplete, or a later frame arrives. No interlace in Isaac 6.1 (DESIGN.md)."""

    def __init__(self, rate_hz: float):
        self.rate_hz = float(rate_hz)
        self.per = 1e9 / self.rate_hz
        self.pending = {}                      # k -> list of chunk parts
        self.seen = set()
        self.frames = set()                    # every RTX frame read, empty ones too (coverage; round-5c bug fix)
        self.first_fs: Optional[int] = None
        self.done = -1                         # last period written

    def _k(self, t):
        return np.floor((np.asarray(t, float) + 0.5) / self.per).astype(np.int64)

    def feed(self, n: int, fs: int, fe: int, complete: bool, xyz=None, intensity=None, toff=None, channel=None,
             frame_id: int = -1, read_t_ns: int = 0, ts_ns: int = 0, extra: Optional[dict] = None) -> List[dict]:
        """ts_ns: the output's timestampNs. GMO definition: timeOffsetNs is relative to it. When RTX leaves it 0, the
        measured fallback applies (chunked: frameStart; whole-scan: frameEnd - period). extra: optional {name: (n,)}
        per-return columns carried through de-duplication and time order and appended after `channel`, in the given
        order (calibration room: matId, obj; D5). Without it the output is unchanged."""
        if fe > fs:
            self.frames.add((int(fs), int(fe)))
            if len(self.frames) > 8192:
                self.frames = {f for f in self.frames if f[1] >= fe - 2_000_000_000}
        if n and (fs, fe) not in self.seen:
            self.seen.add((fs, fe))
            if len(self.seen) > 4096:
                self.seen = {k for k in self.seen if k[1] >= fe - 2_000_000_000}
            self.first_fs = fs if self.first_fs is None else self.first_fs
            toff = np.asarray(toff, np.float64) if toff is not None else np.full(n, np.nan)
            whole = bool(np.nanmax(toff) > (fe - fs) + 1e6) if np.isfinite(toff).any() else False
            if ts_ns:
                base, ref = int(ts_ns), "timestampNs"
            else:
                base, ref = (fe - self.per, "scan_start") if whole else (fs, "frame_start")
            t_abs = base + toff
            xyz = np.asarray(xyz, np.float32).reshape(-1, 3)
            inten = np.asarray(intensity if intensity is not None else np.zeros(n), np.float32)
            ch = np.asarray(channel if channel is not None else np.full(n, -1), np.float32)
            ex = {k: np.asarray(v, np.float32).reshape(-1) for k, v in (extra or {}).items()}
            ks = self._k(np.nan_to_num(t_abs, nan=fs))
            if _DEBUG and n > 200:
                print(f"[asm] n {n} fs {fs/1e6:.2f} fe {fe/1e6:.2f} whole {whole} toff {np.nanmin(toff)/1e6:.2f}..{np.nanmax(toff)/1e6:.2f} k {np.unique(ks).tolist()} done {self.done}", flush=True)
            for k in np.unique(ks):
                m = ks == k
                if k <= self.done:
                    continue                                  # late points of a written scan (should not happen)
                self.pending.setdefault(int(k), []).append(dict(
                    fs=int(fs), fe=int(fe), read_t_ns=int(read_t_ns), frame_id=int(frame_id), xyz=xyz[m], inten=inten[m],
                    t_abs=t_abs[m], ch=ch[m], toff_ref=ref, whole=whole, extra={k: v[m] for k, v in ex.items()}))
        out = []
        for k in sorted(self.pending):
            end = (k + 1) * self.per
            if (complete and fe >= end - 1e5) or fs >= end - 1e5:
                parts = self.pending.pop(k)
                if self.first_fs is not None and k * self.per < self.first_fs - 1e5:
                    continue                                  # began before the sensor's first frame: partial
                out.append(self._scan(k, parts))
                self.done = max(self.done, k)
        return out

    def _scan(self, k: int, parts) -> dict:
        a, b = int(round(k * self.per)), int(round((k + 1) * self.per))
        xyz = np.concatenate([c["xyz"] for c in parts]); inten = np.concatenate([c["inten"] for c in parts])
        t_abs = np.concatenate([c["t_abs"] for c in parts]); ch = np.concatenate([c["ch"] for c in parts])
        key = np.round(np.c_[t_abs / 1e3, xyz * 1e4]).astype(np.int64)       # 1 us, 0.1 mm
        _, keep = np.unique(key, axis=0, return_index=True)
        keep = np.sort(keep)
        dup = len(t_abs) - len(keep)
        names = list(dict.fromkeys(k for c in parts for k in (c.get("extra") or {})))    # -1 where a part lacks one
        ex = [np.concatenate([(c.get("extra") or {}).get(k, np.full(len(c["xyz"]), -1, np.float32)) for c in parts])
              for k in names]
        xyz, inten, t_abs, ch = xyz[keep], inten[keep], t_abs[keep], ch[keep]
        o = np.argsort(t_abs, kind="stable")
        xyz, inten, t_abs, ch = xyz[o], inten[o], t_abs[o], ch[o]
        ex = [v[keep][o][:, None] for v in ex]
        pts = np.concatenate([xyz, inten[:, None], (t_abs - a)[:, None], ch[:, None]] + ex, 1).astype(np.float32)
        chunks = {}
        for c in parts:
            d = chunks.setdefault((c["fs"], c["fe"]), dict(frame_start_ns=c["fs"], frame_end_ns=c["fe"], read_t_ns=c["read_t_ns"],
                                                           frame_id=c["frame_id"], n=0, t_offset_reference=c["toff_ref"]))
            d["n"] += int(len(c["xyz"]))
        # completeness (R5b-incomplete): chunked output must have RTX frames covering [a, b] without a gap
        gaps_ns = 0
        if not any(c["whole"] for c in parts):
            # every RTX frame read counts as delivered, empty ones too (open sky gives frames without returns; round-5c
            # bug: only frames with points were counted, so outdoor scans were flagged incomplete)
            iv = sorted({(max(f0, a), min(f1, b)) for f0, f1 in self.frames if f1 > a and f0 < b})
            cur = a
            for s0, e0 in iv:
                if s0 > cur + 1000:
                    gaps_ns += s0 - cur
                cur = max(cur, e0)
            if cur < b - 1000:
                gaps_ns += b - cur
        return dict(t_ns=a, end_ns=b, points=pts, xyz=xyz, incomplete=bool(gaps_ns), coverage_gap_ns=int(gaps_ns),
                    chunks=sorted(chunks.values(), key=lambda d: d["frame_start_ns"]), duplicates_removed=int(dup))


def scan_pose_and_scene(pose_hist, a_ns: int, b_ns: int, step_ns: float):
    """A scan [a, b)'s pose_map (the pose at its start, interpolated between recorded poses) and its scene_poses (every
    recorded pose within one grid step around the scan). pose_hist: [(t_ns, pose7)] in time order, starting with the
    t0 pose of the reset (v0.1.1 fix: scan 0 starts at t0, before the first grid step)."""
    from mybots_runtime.sensors.deskew import _pose_lookup
    if len(pose_hist) < 2:
        pose = tuple(float(v) for v in pose_hist[-1][1])
    else:
        pose = tuple(float(v) for v in _pose_lookup(pose_hist)([a_ns])[0])
    scene = [[int(t), [round(float(v), 7) for v in ps]] for t, ps in pose_hist if a_ns - step_ns <= t <= b_ns + step_ns]
    return pose, scene
