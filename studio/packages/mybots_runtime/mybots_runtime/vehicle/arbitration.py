# Provenance: OR (mybots-vehicle-runtime) @ e9efba96dacd3c4855065a6f8cf630f05957a7b7 : runtime/controllers/arbitration.py  (reuse as-is; imports changed)
"""Command arbitration: one active command source, timeout, and e-stop latch.

Arbitration policy
------------------
- **Last-writer wins.** The most recent :meth:`CommandArbiter.update` call
  (from *any* source) becomes the active source; its saturated command is
  returned by :meth:`current` until it goes stale or another update
  arrives. There is no source priority — recency is the only criterion.
- **Saturation at entry.** ``update()`` clamps ``speed_mps`` to
  ``±limits.max_speed_mps`` and ``steer_rad`` to ``±limits.max_steer_rad``
  before storing; downstream consumers always see in-limits commands.
- **Timeout.** If the active source has not updated within ``timeout_s``
  (strictly: ``now - stamp > timeout_s``), :meth:`current` returns a zero
  command — zero speed AND zero steer — with ``stale=True``. The vehicle
  must not keep steering into a turn on a dead command channel.
- **E-stop.** :meth:`estop` latches: :meth:`current` returns a zero
  command with ``estopped=True`` and further ``update()`` calls are
  ignored until :meth:`reset` clears the latch (and all command state).

Thread safety
-------------
Task 9 review (Important #1): the ROS 2 executor thread calls
:meth:`update`/`:meth:`estop` while the sim thread calls
:meth:`current`/`:meth:`reset`. All four methods are guarded by a
``threading.Lock`` (short pure-python critical sections, so the lock is
cheap); the class does NOT rely on GIL implementation details.
"""
from __future__ import annotations

import math
import threading

from mybots_runtime.vehicle.types import Limits
from mybots_runtime.vehicle.types import DriveCommand, EffectiveCommand

_ZERO_CMD = DriveCommand(0.0, 0.0)


def _finite_or_zero(value: float) -> float:
    """Defensive clamp: NaN/inf command fields become 0."""
    return value if math.isfinite(value) else 0.0


class CommandArbiter:
    """Last-writer-wins arbiter with timeout and latching e-stop."""

    def __init__(self, timeout_s: float, limits: Limits) -> None:
        self._timeout_s = float(timeout_s)
        self._limits = limits
        self._lock = threading.Lock()
        self._estopped = False
        self._source: str | None = None
        self._stamp: float = 0.0
        self._cmd: DriveCommand = _ZERO_CMD

    def update(self, source: str, stamp: float, cmd: DriveCommand) -> None:
        """Record a command from ``source`` at time ``stamp`` (saturated at entry).

        Ignored while the e-stop latch is set. Any accepted update makes
        ``source`` the active source (last-writer wins).
        """
        saturated = DriveCommand(
            speed_mps=self._clamp(
                _finite_or_zero(cmd.speed_mps), self._limits.max_speed_mps
            ),
            steer_rad=self._clamp(
                _finite_or_zero(cmd.steer_rad), self._limits.max_steer_rad
            ),
            brake=bool(cmd.brake),
        )
        with self._lock:
            if self._estopped:
                return
            self._source = source
            self._stamp = float(stamp)
            self._cmd = saturated

    def current(self, now: float) -> EffectiveCommand:
        """Return the effective command at time ``now``.

        Zero command with ``estopped=True`` while estopped; zero command
        with ``stale=True`` when no update has ever arrived or the active
        source's last update is older than ``timeout_s``.
        """
        with self._lock:
            if self._estopped:
                return EffectiveCommand(cmd=_ZERO_CMD, stale=False, estopped=True, source=self._source)
            if self._source is None:
                return EffectiveCommand(cmd=_ZERO_CMD, stale=True, estopped=False, source=None)
            stale = (float(now) - self._stamp) > self._timeout_s
            if stale:
                return EffectiveCommand(cmd=_ZERO_CMD, stale=True, estopped=False, source=self._source)
            return EffectiveCommand(cmd=self._cmd, stale=False, estopped=False, source=self._source)

    def estop(self) -> None:
        """Latch the e-stop: zero command until :meth:`reset`."""
        with self._lock:
            self._estopped = True

    def reset(self) -> None:
        """Clear the e-stop latch and all command state."""
        with self._lock:
            self._estopped = False
            self._source = None
            self._stamp = 0.0
            self._cmd = _ZERO_CMD

    @staticmethod
    def _clamp(value: float, bound: float) -> float:
        return max(-bound, min(bound, value))
