"""Forward-only rear-axle kinematic bicycle. SI units, angles in radians."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class VehicleParams:
    wheelbase: float = 2.5
    length: float = 4.5
    width: float = 2.0
    rear_overhang: float = 1.0
    max_speed: float = 15.0
    max_accel: float = 2.0
    max_decel: float = 3.0
    max_steer: float = math.radians(35)
    max_steer_rate: float = math.radians(30)

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in vars(self).values()):
            raise ValueError("Vehicle parameters must be positive and finite")
        if self.wheelbase + self.rear_overhang > self.length:
            raise ValueError("Front axle outside body")
        if self.max_steer >= math.pi / 2:
            raise ValueError("Steering limit must be below pi/2")


@dataclass(frozen=True)
class VehicleState:
    x: float
    y: float
    yaw: float
    v: float
    steering: float = 0.0


@dataclass(frozen=True)
class ControlCommand:
    acceleration: float
    steering: float  # target front wheel angle, positive left


def _clip(value, lower, upper):
    return min(upper, max(lower, value))


class BicycleModel:
    def __init__(self, start: VehicleState, params=VehicleParams()):
        if not all(math.isfinite(x) for x in vars(start).values()):
            raise ValueError("Nonfinite initial state")
        if not 0 <= start.v <= params.max_speed or abs(start.steering) > params.max_steer:
            raise ValueError("Initial speed or steering outside limits")
        self.params = params
        self.state = start
        self.applied = ControlCommand(0.0, start.steering)

    @property
    def curvature(self):
        return math.tan(self.state.steering) / self.params.wheelbase

    @property
    def lateral_acceleration(self):
        return self.state.v ** 2 * self.curvature

    def update(self, command: ControlCommand, dt=0.05):
        """Hold the rate-limited steering over dt. Return a new state snapshot."""
        if dt <= 0 or not all(map(math.isfinite, (dt, command.acceleration,
                                                  command.steering))):
            raise ValueError("Expected positive dt and finite inputs")
        p, s = self.params, self.state
        target = _clip(command.steering, -p.max_steer, p.max_steer)
        limit = p.max_steer_rate * dt
        steer = _clip(target, s.steering - limit, s.steering + limit)
        a = _clip(command.acceleration, -p.max_decel, p.max_accel)
        v = _clip(s.v + a * dt, 0.0, p.max_speed)

        # Accelerate until a speed bound is reached, then coast or stand still.
        ramp = min(dt, (v - s.v) / a) if a else 0.0
        distance = (s.v + v) * 0.5 * ramp + v * (dt - ramp)
        # Exact constant-curvature arc, stable even for nearly straight motion.
        turn = distance * math.tan(steer) / p.wheelbase
        half = turn / 2
        chord = distance * (math.sin(half) / half if half else 1.0)
        self.state = VehicleState(
            s.x + chord * math.cos(s.yaw + half),
            s.y + chord * math.sin(s.yaw + half),
            s.yaw + turn, v, steer)
        self.applied = ControlCommand((v - s.v) / dt, steer)
        return self.state

    def footprint(self):
        """Four world-frame corners, starting at front left, counterclockwise."""
        p, s = self.params, self.state
        rear = -p.rear_overhang
        front = rear + p.length
        w = p.width / 2
        corners = np.array([(front, w), (rear, w), (rear, -w), (front, -w)])
        c, sn = math.cos(s.yaw), math.sin(s.yaw)
        return corners @ np.array([[c, sn], [-sn, c]]) + (s.x, s.y)
