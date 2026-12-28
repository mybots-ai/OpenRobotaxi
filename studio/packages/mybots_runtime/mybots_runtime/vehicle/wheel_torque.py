"""Per-wheel drive/brake torque for a wheel-controller vehicle model (PhysX Vehicle without engine). Pure logic.

Inputs per step: the controller's rate-limited reference speed (``AckermannController.speed_ref``), the measured
forward speed, whether the brake is commanded, the requested braking deceleration and dt.

- brake commanded: brake torque for the requested deceleration ``m * a * R`` split front/rear by ``brake_balance_front``
  (two wheels per axle), clamped to ``max_brake_torque_per_wheel_nm``; at standstill (|v| < hold_speed) at least
  ``hold_brake_torque_per_wheel_nm`` on all four wheels (standstill hold). No drive torque.
- driving: feed-forward acceleration of the reference + PI on the speed error. Positive -> drive torque on the
  driven (front, FWD) wheels, clamped to ``max_drive_torque_total_nm``; negative -> brake torque as above.
  Reference 0 at standstill -> standstill hold.
All parameters come from the vehicle release (ESTIMATE placeholders until real vehicle data exists), never runtime defaults.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Tuple

WHEELS = ("fl", "fr", "rl", "rr")


@dataclass
class TorqueParams:
    mass_kg: float
    wheel_radius_m: float
    max_drive_torque_total_nm: float
    max_brake_torque_per_wheel_nm: float
    brake_balance_front: float
    hold_brake_torque_per_wheel_nm: float
    hold_speed_mps: float
    speed_kp_per_s: float
    speed_ki_per_s2: float

    @classmethod
    def from_dict(cls, d: dict) -> "TorqueParams":
        return cls(**{k: float(d[k]) for k in cls.__dataclass_fields__})


class WheelTorqueController:
    def __init__(self, p: TorqueParams):
        self.p = p
        self._prev_ref = 0.0
        self._integ = 0.0

    def reset(self):
        self._prev_ref = 0.0
        self._integ = 0.0

    def _brake(self, decel: float, hold: bool) -> Dict[str, float]:
        p = self.p
        total = p.mass_kg * max(decel, 0.0) * p.wheel_radius_m
        front, rear = total * p.brake_balance_front / 2, total * (1 - p.brake_balance_front) / 2
        out = {"fl": front, "fr": front, "rl": rear, "rr": rear}
        if hold:
            out = {k: max(v, p.hold_brake_torque_per_wheel_nm) for k, v in out.items()}
        return {k: min(v, p.max_brake_torque_per_wheel_nm) for k, v in out.items()}

    def compute(self, v_ref: float, v: float, brake: bool, brake_decel: float, dt: float) -> Tuple[Dict[str, float], Dict[str, float]]:
        p = self.p
        zero = {k: 0.0 for k in WHEELS}
        dt = dt if (math.isfinite(dt) and dt > 0) else 0.0
        a_ff = (v_ref - self._prev_ref) / dt if dt else 0.0
        self._prev_ref = v_ref
        standstill = abs(v) < p.hold_speed_mps
        if brake:
            self._integ = 0.0
            return zero, self._brake(brake_decel, hold=standstill)
        if v_ref == 0.0 and standstill:
            self._integ = 0.0
            return zero, self._brake(0.0, hold=True)
        err = v_ref - v
        self._integ = max(-2.0, min(2.0, self._integ + err * dt))      # anti-windup: <= 2 m/s^2 of integral action
        a_cmd = a_ff + p.speed_kp_per_s * err + p.speed_ki_per_s2 * self._integ
        if a_cmd >= 0.0:
            total = min(p.mass_kg * a_cmd * p.wheel_radius_m, p.max_drive_torque_total_nm)
            return {"fl": total / 2, "fr": total / 2, "rl": 0.0, "rr": 0.0}, zero
        return zero, self._brake(-a_cmd, hold=False)
