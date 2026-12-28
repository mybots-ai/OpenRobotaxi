# Provenance: OR (mybots-vehicle-runtime) @ e9efba96dacd3c4855065a6f8cf630f05957a7b7 : runtime/controllers/ackermann.py  (reuse as-is; imports changed; + speed_ref property)
"""Bicycle-model Ackermann controller math (pure logic, no Isaac imports).

Converts a :class:`DriveCommand` into per-joint targets:

- Steering: bicycle Ackermann geometry. For a (rate-limited, saturated)
  bicycle steer angle δ > 0 (left turn), the left wheel is inner::

      δ_fl = atan(L·tanδ / (L − (T/2)·tanδ))   (inner, steers more)
      δ_fr = atan(L·tanδ / (L + (T/2)·tanδ))   (outer, steers less)

  Right turns mirror this (swap fl/fr signs). δ = 0 → both 0.

- Wheel speeds: per-side ground speeds for bicycle speed v::

      v_left  = v·(1 − (T/2)·tanδ / L)
      v_right = v·(1 + (T/2)·tanδ / L)
      ω_side  = v_side / wheel_radius

  Targets are computed for all four wheels (fl=rl=left, fr=rr=right); the
  drive I/O layer actuates the front pair only (FWD).

- Longitudinal limits: v is saturated to ±``max_speed_mps`` and
  rate-limited to ``max_accel_mps2 · dt`` per step against an internal
  last-speed state. ``brake=True`` targets speed 0, ramping down at
  ``brake_decel_mps2``; wheel velocity targets are exactly 0 once the
  internal speed reaches 0, and steering holds its last angle.

- Steering limits: δ saturated to ±``max_steer_rad`` and rate-limited to
  ``max_steer_rate_rps · dt`` per step against an internal last-δ state.

Defensive input policy: ``compute`` is total. Non-finite command fields
(NaN/±inf) are clamped to 0, and a non-finite or non-positive ``dt`` is
treated as "no time advance" (rate-limit steps of 0). No exceptions are
raised for any finite or non-finite inputs.
"""
from __future__ import annotations

import math

from mybots_runtime.vehicle.types import Limits
from mybots_runtime.vehicle.types import DriveCommand, JointTargets


def _finite_or_zero(value: float) -> float:
    return value if math.isfinite(value) else 0.0


class AckermannController:
    """Ackermann steering + wheel-speed target generator."""

    def __init__(
        self,
        wheel_base: float,
        track_width: float,
        wheel_radius: float,
        limits: Limits,
    ) -> None:
        self._L = float(wheel_base)
        self._T = float(track_width)
        self._r = float(wheel_radius)
        self._limits = limits
        # Internal rate-limit state: last commanded bicycle steer angle and
        # last commanded longitudinal speed.
        self._last_delta = 0.0
        self._last_speed = 0.0

    @property
    def speed_ref(self) -> float:
        """Rate-limited longitudinal speed reference of the last ``compute`` (used by torque-controlled models)."""
        return self._last_speed

    def reset(self) -> None:
        """Clear internal rate-limit state (steer angle and speed)."""
        self._last_delta = 0.0
        self._last_speed = 0.0

    def compute(self, cmd: DriveCommand, dt: float) -> JointTargets:
        """Compute joint targets for ``cmd`` over timestep ``dt`` (total function)."""
        dt = dt if (math.isfinite(dt) and dt > 0.0) else 0.0
        lim = self._limits

        # --- Steering: saturate, then rate-limit the bicycle angle. ---
        target_delta = _finite_or_zero(cmd.steer_rad)
        target_delta = max(-lim.max_steer_rad, min(lim.max_steer_rad, target_delta))
        if cmd.brake:
            # Hold last steer angle while braking.
            delta = self._last_delta
        else:
            max_dstep = lim.max_steer_rate_rps * dt
            delta = self._last_delta + max(
                -max_dstep, min(max_dstep, target_delta - self._last_delta)
            )
        self._last_delta = delta

        # --- Longitudinal: saturate, then accel/brake rate-limit speed. ---
        if cmd.brake:
            target_speed = 0.0
            rate = lim.brake_decel_mps2
        else:
            target_speed = _finite_or_zero(cmd.speed_mps)
            target_speed = max(-lim.max_speed_mps, min(lim.max_speed_mps, target_speed))
            rate = lim.max_accel_mps2
        max_vstep = rate * dt
        speed = self._last_speed + max(
            -max_vstep, min(max_vstep, target_speed - self._last_speed)
        )
        # Snap to the target when within one step (avoids asymptotic creep
        # and guarantees exact standstill under brake).
        if abs(speed - target_speed) <= max_vstep:
            speed = target_speed
        self._last_speed = speed

        # --- Ackermann geometry. ---
        if delta == 0.0:
            steer_fl = steer_fr = 0.0
            omega_l = omega_r = speed / self._r
        else:
            tan_d = math.tan(delta)
            half_t = self._T / 2.0
            # Inner/outer magnitudes from |tanδ| (the inner denominator is
            # the smaller one); side assignment by turn direction below.
            abs_tan = abs(tan_d)
            inner_mag = math.atan(self._L * abs_tan / (self._L - half_t * abs_tan))
            outer_mag = math.atan(self._L * abs_tan / (self._L + half_t * abs_tan))
            # Inner side of the turn travels slower.
            v_inner = speed * (1.0 - half_t * abs_tan / self._L)
            v_outer = speed * (1.0 + half_t * abs_tan / self._L)
            if delta > 0.0:  # left turn: left wheel inner, angles positive
                steer_fl, steer_fr = inner_mag, outer_mag
                omega_l, omega_r = v_inner / self._r, v_outer / self._r
            else:  # right turn: right wheel inner, angles negative
                steer_fl, steer_fr = -outer_mag, -inner_mag
                omega_l, omega_r = v_outer / self._r, v_inner / self._r

        # Brake at standstill: wheel velocity targets exactly 0.
        if cmd.brake and speed == 0.0:
            omega_l = omega_r = 0.0

        return JointTargets(
            steer_pos={"fl": steer_fl, "fr": steer_fr},
            wheel_vel={"fl": omega_l, "fr": omega_r, "rl": omega_l, "rr": omega_r},
        )
