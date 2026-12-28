"""Any-rate sensor timing (docs/ANY_RATE_TIMING.md, contract: GATES_V010 R5-contract). Pure; no Isaac imports.

- Physics always steps at PHYSICS_HZ (P = 600 Hz) - a sensor choice never changes how the car drives.
- The controller runs every 1/CONTROL_HZ (33.3 ms).
- A rig renders on a grid G that divides P: G = lcm(30 Hz, every sensor rate that divides P), and >= 60 Hz when a
  chunked lidar is present (RTX lidar frames are <= 16.67 ms; slower renders lose chunk coverage).
- A camera captures at k / rate after its start; a rate that does not land on G is captured at the nearest grid step,
  with the offset recorded (bound: half a grid step).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from fractions import Fraction
from math import gcd
from typing import Dict, List, Optional

PHYSICS_HZ = 600
CONTROL_HZ = 30
CHUNKED_LIDAR_MIN_RENDER_HZ = 60


def _lcm(a: int, b: int) -> int:
    return a * b // gcd(a, b)


def frac(rate) -> Fraction:
    return Fraction(rate).limit_denominator(64)


def on_grid(rate, grid_hz: int) -> bool:
    """True if k / rate always lands on the 1/grid_hz grid (grid_hz / rate is an integer)."""
    return (Fraction(grid_hz) / frac(rate)).denominator == 1


@dataclass
class SensorTiming:
    sensor_id: str
    type: str
    rate_hz: float
    chunked: bool = False
    on_grid: bool = True
    max_offset_ns: int = 0


@dataclass
class RigTiming:
    physics_hz: int
    control_hz: int
    grid_hz: int
    sensors: Dict[str, SensorTiming] = field(default_factory=dict)
    render_policy: str = "sync_every_grid_step"   # or "event_driven" (no lidar)
    gate_cameras: bool = False

    @property
    def steps_per_tick(self) -> int:
        return self.grid_hz // self.control_hz

    @property
    def substeps_per_grid(self) -> int:
        return self.physics_hz // self.grid_hz

    def manifest(self) -> dict:
        return dict(physics_hz=self.physics_hz, control_hz=self.control_hz, grid_hz=self.grid_hz,
                    grid_step_ns=round(1e9 / self.grid_hz, 3), render_policy=self.render_policy,
                    gate_cameras=self.gate_cameras,
                    sensors={k: dict(type=v.type, rate_hz=v.rate_hz, chunked=v.chunked, on_grid=v.on_grid,
                                     max_offset_ns=v.max_offset_ns) for k, v in self.sensors.items()},
                    deskew_mapping=f"grid_floor@{self.grid_hz}Hz")


def is_chunked(profile) -> bool:
    """RTX lidars that deliver one chunk per render frame (measured round 4: SICK LMS5xx, MRS1000; all SICK profiles in
    Isaac 6.1 share that output path) - they need renders every <= 16.67 ms. Whole-scan lidars (Example_*, Ouster OS0)
    deliver the full scan in one chunk. The session collects chunks for every lidar either way; G2 records the measured
    chunks per scan."""
    raw = getattr(profile, "raw", None) or {}
    return str(raw.get("vendor", "")).upper().startswith("SICK")


def rig_sensors(rig, profiles) -> List[dict]:
    """Enabled RTX camera / lidar sensors of a rig as choose() input (pure)."""
    from mybots_runtime.rig.validate import sensor_rate_hz
    out = []
    for s in rig.sensors:
        if not s.enabled or s.type not in ("camera", "lidar") or s.profile.get("source") == "design_placeholder":
            continue
        p = profiles.get(s.profile.get("source", ""), s.type, s.profile.get("name", "")) if profiles else None
        out.append(dict(id=s.id, type=s.type, rate_hz=float(sensor_rate_hz(s, profiles) or 10),
                        chunked=s.type == "lidar" and p is not None and is_chunked(p)))
    return out


def choose(sensors: List[dict], physics_hz: int = PHYSICS_HZ, control_hz: int = CONTROL_HZ) -> RigTiming:
    """sensors: [{'id', 'type' camera|lidar, 'rate_hz', 'chunked': bool}] (enabled RTX sensors only).
    G = the smallest divisor of P that is a multiple of the control rate, holds every sensor rate that divides P as an
    integer number of steps, is >= 60 Hz when a chunked lidar is present, and is >= every sensor rate."""
    need = [frac(s["rate_hz"]) for s in sensors if (Fraction(physics_hz) / frac(s["rate_hz"])).denominator == 1]
    if any(s["type"] == "lidar" and s.get("chunked") for s in sensors):
        need.append(Fraction(CHUNKED_LIDAR_MIN_RENDER_HZ))
    cands = [d for d in range(control_hz, physics_hz + 1) if physics_hz % d == 0 and d % control_hz == 0]
    # and >= every sensor rate (at most one frame per grid step: no skips / duplicates for off-grid rates)
    top = max([float(s["rate_hz"]) for s in sensors] + [control_hz])
    g = next((d for d in cands if d >= top - 1e-9 and all((Fraction(d) / r).denominator == 1 for r in need)), physics_hz)
    out = RigTiming(physics_hz=physics_hz, control_hz=control_hz, grid_hz=g)
    for s in sensors:
        ok = on_grid(s["rate_hz"], g)
        off = 0
        if not ok:                                                  # worst nearest-grid offset over a long horizon
            step, per = Fraction(1, g), 1 / frac(s["rate_hz"])
            off = int(round(float(max(abs(round(k * per / step) * step - k * per) for k in range(1, 4000))) * 1e9))
        out.sensors[s["id"]] = SensorTiming(s["id"], s["type"], float(s["rate_hz"]), bool(s.get("chunked")), ok, off)
    has_lidar = any(s["type"] == "lidar" for s in sensors)
    out.render_policy = "sync_every_grid_step" if has_lidar or not sensors else "event_driven"
    # cameras gated to their capture steps (render product updates off in between) only where the renderer still has a
    # frame to produce on every step: no lidar (event-driven: no render at all between camera instants), or a chunked
    # lidar on a grid finer than 30 Hz. Measured 2026-11-26 (tools/timing_benchmark.py): gated cameras with only a
    # whole-scan lidar (Example_Solid_State) stall the renderer at 120 / 150 Hz ("renderer failed to advance to the
    # scheduled frame", ~6 s per grid step); so did a 30 Hz grid in the spike. Ungated cameras render every grid step and
    # are read only at their instants.
    # round 5h: with NVIDIA's accumulation on every lidar outputs once per scan, so no lidar keeps the renderer busy on
    # every step any more; gated cameras + a lidar stalled the renderer again (1,996 "failed to advance" in the mixed
    # run). Cameras are gated only in lidar-free rigs (event-driven rendering).
    out.gate_cameras = bool(sensors) and not has_lidar
    return out


def load_benchmark() -> Optional[dict]:
    """data/timing_benchmark.json (tools/timing_benchmark.py; measured, never guessed)."""
    import json
    from pathlib import Path
    f = Path(__file__).resolve().parents[4] / "data" / "timing_benchmark.json"
    try:
        return json.loads(f.read_text())
    except (OSError, ValueError):
        return None


def estimate_rtf(rt: RigTiming, bench: Optional[dict] = None) -> Optional[float]:
    """Estimated real-time factor from a measured benchmark (data/timing_benchmark.json): seconds of wall time per grid
    step for the rig's render policy; None if no benchmark exists (never guessed)."""
    if not bench:
        return None
    short = {"sync_every_grid_step": "sync", "event_driven": "event_driven"}.get(rt.render_policy, rt.render_policy)
    key = f"{short}@{rt.grid_hz}"                       # the benchmark's keys (round-5c bug: never matched before)
    row = (bench.get("results") or {}).get(key)
    if not row:
        return None
    return round(1.0 / (row["wall_s_per_grid_step"] * rt.grid_hz), 3)


def scene_time_ns(t_abs_ns, grid_hz: int):
    """De-skew mapping on the any-rate grid: the scene state a point at absolute RTX time t was rendered from.
    Measured: grid floor at 30 / 150 / 300 Hz (max 0.04 / 0.16 / 0.26 cm); see deskew.scene_time_grid_ns."""
    import numpy as np
    step = 1e9 / grid_hz
    return np.floor(np.asarray(t_abs_ns, float) / step) * step


class CameraSchedule:
    """Capture instants k / rate after `start_ns` (k = 1, 2, ...), each at the nearest grid step; the offset is recorded."""

    def __init__(self, rate_hz, grid_hz: int, start_ns: int):
        self.per = Fraction(10 ** 9) / frac(rate_hz)
        self.step = Fraction(10 ** 9, grid_hz)
        self.start = start_ns
        self.k = 1

    def nominal_ns(self) -> Fraction:
        return self.start + self.k * self.per

    def is_due(self, grid_t_ns: int) -> bool:
        return grid_t_ns + self.step / 2 > self.nominal_ns()

    def due(self, grid_t_ns: int) -> Optional[int]:
        """If the grid step at grid_t_ns is the capture step of the next frame: its offset (ns, grid - nominal); else None."""
        nom = self.nominal_ns()
        if grid_t_ns + self.step / 2 > nom:                         # this is the nearest grid step to the nominal time
            off = int(round(grid_t_ns - nom))
            self.k += 1
            return off
        return None

