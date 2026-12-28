"""Test driver: pure pursuit on a route centreline + a curvature-limited speed profile. NOT an autonomy stack.

Uses only what the public control API exposes (pose, speed) and returns what it accepts (bicycle steer angle, speed
target). Kept outside the core API (mybots_runtime.drivers); the runtime never imports it.

    drv = PathFollower(route, wheelbase_m=3.389, max_steer_rad=0.61, cruise_mps=4.0)
    steer, speed, done = drv.update(x, y, yaw, v)
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from mybots_runtime.route import Route


@dataclass
class FollowerParams:
    cruise_mps: float = 4.0
    lookahead_min_m: float = 3.0
    lookahead_gain_s: float = 0.8            # lookahead = max(min, gain * v)
    max_lat_accel_mps2: float = 1.5          # speed limit in curves: v <= sqrt(a_lat / |kappa|)
    curvature_preview_m: float = 12.0        # look this far ahead for the tightest curve
    decel_mps2: float = 1.5                  # planned stop at the route end
    goal_tolerance_m: float = 1.0


class PathFollower:
    def __init__(self, route: Route, wheelbase_m: float, max_steer_rad: float, params: FollowerParams = FollowerParams()):
        self.route, self.L, self.max_steer, self.p = route, float(wheelbase_m), float(max_steer_rad), params
        self.seg = None
        self.s = 0.0
        S = route.s
        self._kappa = np.array([abs(route.curvature_at(s)) for s in S])
        self._S = S

    def speed_profile(self, s: float) -> float:
        p = self.p
        ahead = (self._S >= s) & (self._S <= s + p.curvature_preview_m)
        k = float(self._kappa[ahead].max()) if ahead.any() else 0.0
        v_curve = math.sqrt(p.max_lat_accel_mps2 / k) if k > 1e-6 else p.cruise_mps
        remaining = max(self.route.length_m - s - p.goal_tolerance_m * 0.5, 0.0)
        v_stop = math.sqrt(2.0 * p.decel_mps2 * remaining)
        return max(0.0, min(p.cruise_mps, v_curve, v_stop))

    def update(self, x: float, y: float, yaw: float, v: float):
        """-> (steer_rad, speed_mps, done). Pose of base_link (axle midpoint) in the map frame."""
        s, lat, self.seg = self.route.project((x, y), hint=self.seg)
        self.s = s
        done = self.route.length_m - s <= self.p.goal_tolerance_m and abs(v) < 0.2
        # pure pursuit about the rear axle
        rx, ry = x - math.cos(yaw) * self.L / 2, y - math.sin(yaw) * self.L / 2
        ld = max(self.p.lookahead_min_m, self.p.lookahead_gain_s * abs(v))
        gx, gy = self.route.point_at(s + ld)
        alpha = math.atan2(gy - ry, gx - rx) - yaw
        alpha = (alpha + math.pi) % (2 * math.pi) - math.pi
        dist = max(math.hypot(gx - rx, gy - ry), 1e-3)
        steer = math.atan2(2.0 * self.L * math.sin(alpha), dist)
        steer = max(-self.max_steer, min(self.max_steer, steer))
        return steer, (0.0 if done else self.speed_profile(s)), done
