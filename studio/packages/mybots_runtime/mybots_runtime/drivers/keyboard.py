"""Keyboard driver for Preview drive (pure). The Studio writes the held keys to <run_dir>/control.json; the runtime
turns them into Ackermann commands each control tick through the same control API as every other driver.

    W / Up      raise the target speed (1.0 m/s per s, up to the vehicle limit)
    S / Down    lower it (3.0 m/s per s, down to 0 = brake to standstill)
    A / Left    steer left;  D / Right  steer right (ramped; returns to straight when released)
    Space       e-stop (latched until R)
    R           reset to the spawn point
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Optional, Tuple

ACCEL_MPS2, DECEL_MPS2, STEER_RATE_RPS, STEER_FRACTION = 1.0, 3.0, 1.2, 0.7


@dataclass
class KeyCommand:
    steer_rad: float
    speed_mps: float
    estop: bool
    reset: bool


class KeyboardDriver:
    def __init__(self, max_speed_mps: float, max_steer_rad: float, control_hz: float):
        self.vmax, self.smax, self.dt = float(max_speed_mps), float(max_steer_rad) * STEER_FRACTION, 1.0 / float(control_hz)
        self.target, self.steer, self.estopped = 0.0, 0.0, False
        self._seq = None

    def update(self, keys: Iterable[str]) -> KeyCommand:
        k = {x.upper() for x in keys}
        reset = "R" in k
        if reset:
            self.target, self.steer, self.estopped = 0.0, 0.0, False
        if "SPACE" in k:
            self.estopped = True
        if k & {"W", "UP"}:
            self.target = min(self.vmax, self.target + ACCEL_MPS2 * self.dt)
        if k & {"S", "DOWN"}:
            self.target = max(0.0, self.target - DECEL_MPS2 * self.dt)
        want = self.smax if k & {"A", "LEFT"} else (-self.smax if k & {"D", "RIGHT"} else 0.0)
        step = STEER_RATE_RPS * self.dt
        self.steer += max(-step, min(step, want - self.steer))
        if self.estopped:
            self.target = 0.0
        return KeyCommand(self.steer, self.target, self.estopped, reset)


def read_keys(path: Path) -> Tuple[set, Optional[int]]:
    """Held keys from the Studio's control file (atomically replaced); empty when absent or unreadable."""
    try:
        d = json.loads(Path(path).read_text())
        return set(d.get("keys", [])), d.get("seq")
    except (OSError, ValueError):
        return set(), None


class KeySchedule:
    """Scripted held keys by control tick (Preview-drive equivalence gate: the same keys through the CLI and the Studio
    must give byte-identical events). JSON: {"segments": [{"from_tick": 0, "to_tick": 60, "keys": ["W"]}, ...],
    "end_tick": N}; ticks are counted from the first control tick after the reset."""

    def __init__(self, segments, end_tick: int):
        self.segments = [(int(s["from_tick"]), int(s["to_tick"]), frozenset(k.upper() for k in s["keys"])) for s in segments]
        self.end_tick = int(end_tick)

    @classmethod
    def load(cls, path) -> "KeySchedule":
        d = json.loads(Path(path).read_text())
        return cls(d["segments"], d["end_tick"])

    def keys_at(self, tick: int) -> set:
        out = set()
        for a, b, k in self.segments:
            if a <= tick < b:
                out |= k
        return out
