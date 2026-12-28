"""Preview-drive frame stream (pure numpy; owner decision 2026-11-23, option (c)): the runtime's chase-camera image,
every control tick, to the Studio through a shared-memory file (/dev/shm) instead of PNG snapshots on disk.

NOT sensor data and NOT recorded: Preview drive only (the recording path is untouched). One writer (the runtime), one
reader (the Studio). A seqlock keeps frames whole: the writer makes `seq` odd while it writes and even when done; the
reader copies the pixels and accepts them only if `seq` was even and unchanged.

Layout: header 32 bytes = magic b"MBPS", version u32, seq u64, width u32, height u32, t_ns u64; then RGB8 rows.
"""
from __future__ import annotations

from pathlib import Path
from typing import Optional, Tuple

import numpy as np

MAGIC, VERSION, HEADER = b"MBPS", 1, 32


class FrameStreamWriter:
    def __init__(self, path, width: int, height: int):
        self.path, self.w, self.h = Path(path), int(width), int(height)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.mm = np.memmap(self.path, dtype=np.uint8, mode="w+", shape=(HEADER + self.w * self.h * 3,))
        hdr = self.mm[:HEADER].view(np.uint8)
        hdr[0:4] = np.frombuffer(MAGIC, np.uint8)
        self._u32(4, VERSION); self._u64(8, 0); self._u32(16, self.w); self._u32(20, self.h); self._u64(24, 0)
        self.seq = 0

    def _u32(self, off, v):
        self.mm[off:off + 4] = np.frombuffer(np.uint32(v).tobytes(), np.uint8)

    def _u64(self, off, v):
        self.mm[off:off + 8] = np.frombuffer(np.uint64(v).tobytes(), np.uint8)

    def write(self, rgb: np.ndarray, t_ns: int = 0) -> int:
        a = np.asarray(rgb)
        if a.ndim != 3 or a.shape[0] != self.h or a.shape[1] != self.w:
            raise ValueError(f"frame {a.shape} != ({self.h}, {self.w}, 3)")
        self.seq += 1                                       # odd: writing
        self._u64(8, self.seq)
        self.mm[HEADER:] = np.ascontiguousarray(a[..., :3], dtype=np.uint8).reshape(-1)
        self._u64(24, int(t_ns))
        self.seq += 1                                       # even: complete
        self._u64(8, self.seq)
        return self.seq // 2

    def close(self):
        self.mm.flush()
        del self.mm


class FrameStreamReader:
    def __init__(self, path):
        self.path = Path(path)
        self.mm = None
        self.last_seq = -1

    def _open(self) -> bool:
        if self.mm is None:
            try:
                if self.path.stat().st_size < HEADER:
                    return False
                self.mm = np.memmap(self.path, dtype=np.uint8, mode="r")
                if bytes(self.mm[0:4]) != MAGIC:
                    self.mm = None
            except (OSError, ValueError):
                self.mm = None
        return self.mm is not None

    def read_new(self) -> Optional[Tuple[np.ndarray, int, int]]:
        """(rgb HxWx3 copy, frame number, t_ns) if a new complete frame is there, else None."""
        if not self._open():
            return None
        seq1 = int(np.frombuffer(self.mm[8:16].tobytes(), np.uint64)[0])
        if seq1 % 2 or seq1 == self.last_seq or seq1 == 0:
            return None
        w = int(np.frombuffer(self.mm[16:20].tobytes(), np.uint32)[0]); h = int(np.frombuffer(self.mm[20:24].tobytes(), np.uint32)[0])
        px = np.array(self.mm[HEADER:HEADER + w * h * 3]).reshape(h, w, 3)
        t_ns = int(np.frombuffer(self.mm[24:32].tobytes(), np.uint64)[0])
        seq2 = int(np.frombuffer(self.mm[8:16].tobytes(), np.uint64)[0])
        if seq2 != seq1:
            return None                                     # torn: the writer moved on meanwhile
        self.last_seq = seq1
        return px, seq1 // 2, t_ns
