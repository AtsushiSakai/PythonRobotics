"""Rear-axle Pure Pursuit with proportional speed control (SI units)."""
from dataclasses import dataclass
import math

import numpy as np

from ..vehicle.bicycle_model import ControlCommand, VehicleParams


@dataclass(frozen=True)
class PurePursuit:
    params: VehicleParams = VehicleParams()
    base_distance: float = 2.0
    lookahead_time: float = 0.2
    speed_gain: float = 1.2
    speed_preview: float = 1.0

    def __post_init__(self):
        if not all(math.isfinite(v) and v >= 0 for v in (
                self.base_distance, self.lookahead_time, self.speed_gain, self.speed_preview
        )) or self.base_distance == 0 or self.speed_gain == 0:
            raise ValueError("Invalid lookahead or speed gain")

    def target(self, state, path):
        """First exit of the preview circle after the nearest path sample."""
        dx, dy = path.x - state.x, path.y - state.y
        r2 = dx**2 + dy**2
        nearest = int(np.argmin(r2))
        radius = self.base_distance + self.lookahead_time * state.v
        outside = np.flatnonzero(r2[nearest:] >= radius**2)
        if not outside.size:
            return path.x[-1], path.y[-1]
        j = nearest + int(outside[0])
        if j == nearest:
            return path.x[j], path.y[j]
        # Intersect the bracketing segment with the circle, avoiding index jumps.
        i = j - 1
        u, v = dx[j] - dx[i], dy[j] - dy[i]
        a = u*u + v*v
        b = dx[i]*u + dy[i]*v
        f = (math.sqrt(b*b + a*(radius**2 - r2[i])) - b) / a
        return path.x[i] + f*u, path.y[i] + f*v

    def solve(self, state, path, elapsed=0.0, *, applied_acceleration=None):
        """elapsed is time since the latest plan, not global simulation time."""
        p = self.params
        brake = ControlCommand(-p.max_decel, 0.0)
        if path is None or not 0 <= elapsed < path.t[-1]:
            return brake
        x, y = self.target(state, path)
        dx, dy = x - state.x, y - state.y
        c, s = math.cos(state.yaw), math.sin(state.yaw)
        if dx*c + dy*s <= 0:
            return brake
        lateral = dy*c - dx*s
        steer = math.atan2(2 * p.wheelbase * lateral, dx**2 + dy**2)
        # Preview avoids resetting the speed error to zero at every replan.
        ref = np.interp(elapsed + self.speed_preview, path.t, path.v)
        accel = self.speed_gain * (min(ref, p.max_speed) - state.v)
        return ControlCommand(float(np.clip(accel, -p.max_decel, p.max_accel)),
                              float(np.clip(steer, -p.max_steer, p.max_steer)))
