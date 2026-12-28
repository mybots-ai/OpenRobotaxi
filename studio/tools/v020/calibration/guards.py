"""Hard time limit and disk guard for every calibration job (try-outs included).

Disk: user rule, 10 GB floor (user decision 2026-12-16, item 6). A job prints free disk at start and end and refuses to
start when free - expected < floor.
"""
from __future__ import annotations

import os
import shutil
import sys
import threading
import time
from pathlib import Path

FLOOR_GB = 10.0


def disk_report(label: str, path="/home") -> dict:
    u = shutil.disk_usage(str(path))
    d = dict(label=label, path=str(path), free_gb=round(u.free / 1e9, 2), used_pct=round(100 * u.used / u.total, 1),
             t=time.strftime("%Y-%m-%dT%H:%M:%S"))
    print(f"[disk] {label}: {d['free_gb']} GB free on {path} ({d['used_pct']} % used)", flush=True)
    return d


def require_disk(expected_gb: float, path="/home", floor_gb: float = FLOOR_GB) -> dict:
    d = disk_report("start", path)
    if d["free_gb"] - expected_gb < floor_gb:
        print(f"[disk] REFUSED: {d['free_gb']} GB free - {expected_gb} GB expected < {floor_gb} GB floor", flush=True)
        sys.exit(4)
    return d


def dir_size_gb(path) -> float:
    total = 0
    for root, _dirs, files in os.walk(path):
        for f in files:
            try:
                total += os.lstat(os.path.join(root, f)).st_size
            except OSError:
                pass
    return round(total / 1e9, 3)


class HardTimeLimit:
    """Wall-clock limit that works even when the main thread is inside Kit / PhysX C++ code.

    On expiry: run on_expire (best effort, e.g. write result.json status "timeout"), print the disk, then os._exit(3).
    pause() stops the clock and keeps the time left, resume() starts it again with that time (Q18, review B-4: only
    the app's calibration runs call them, runner --limit-outside-recording); leaving the with-block stops it the same
    way, so a limit that is never resumed ends exactly as before.
    """

    def __init__(self, seconds: float, label: str, on_expire=None, disk_path="/home"):
        self.seconds, self.label, self.on_expire, self.disk_path = float(seconds), label, on_expire, disk_path
        self._timer = None
        self._due = self._left = None

    def _fire(self):
        print(f"[limit] {self.label}: hard time limit {self.seconds:.0f} s reached, exiting", flush=True)
        try:
            if self.on_expire is not None:
                self.on_expire()
        finally:
            try:
                disk_report("at timeout", self.disk_path)
            finally:
                os._exit(3)

    def _arm(self, seconds: float):
        self._due = time.monotonic() + seconds
        self._timer = threading.Timer(seconds, self._fire)
        self._timer.daemon = True
        self._timer.start()

    def pause(self):
        if self._timer is not None and self._left is None:
            self._timer.cancel()
            self._left = max(0.0, self._due - time.monotonic())

    def resume(self):
        if self._left is not None:
            left, self._left = self._left, None
            self._arm(left)

    def __enter__(self):
        self._arm(self.seconds)
        return self

    def __exit__(self, *exc):
        self.pause()
        return False


def repo_root() -> Path:
    return Path(__file__).resolve().parents[3]
