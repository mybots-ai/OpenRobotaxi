# Provenance: OR (mybots-vehicle-runtime) @ e9efba96dacd3c4855065a6f8cf630f05957a7b7 : runtime/controllers/types.py  (reuse as-is; imports changed)
"""Command and joint-target data contracts for the vehicle controllers.

Sign conventions (consumed by Tasks 7/8/9):

- ``DriveCommand.steer_rad``: positive = LEFT turn, negative = RIGHT turn.
- ``DriveCommand.speed_mps``: positive = forward, negative = reverse.
- ``JointTargets.steer_pos``: front steer joint position targets in rad,
  keyed ``fl``/``fr`` (matching ``PhysicsLayerInfo.joints`` names
  ``fl_steer``/``fr_steer``).
- ``JointTargets.wheel_vel``: wheel spin velocity targets in rad/s, keyed
  ``fl``/``fr``/``rl``/``rr`` (matching ``*_spin`` joints). Targets are
  computed for all four wheels; the drive I/O layer actuates the front
  only (FWD per ``physics.drive_wheels``).
"""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Limits:
    """Vehicle command limits (from the vehicle release dynamics file, never runtime defaults).

    Moved here from ``runtime/config.py`` of the old runtime (same fields)."""

    max_speed_mps: float
    max_accel_mps2: float
    max_steer_rad: float
    max_steer_rate_rps: float
    brake_decel_mps2: float
    cmd_timeout_s: float


@dataclass(frozen=True)
class DriveCommand:
    """A commanded vehicle motion, pre-saturation."""

    speed_mps: float
    steer_rad: float
    brake: bool = False


@dataclass(frozen=True)
class EffectiveCommand:
    """The arbitrated command in effect at a point in time."""

    cmd: DriveCommand
    stale: bool
    estopped: bool
    source: str | None


@dataclass
class JointTargets:
    """Per-joint position/velocity targets produced by the controller."""

    steer_pos: dict[str, float] = field(default_factory=dict)  # keys: fl, fr (rad)
    wheel_vel: dict[str, float] = field(default_factory=dict)  # keys: fl, fr, rl, rr (rad/s)
