"""Rectangular actors. Positions denote geometric centers in metres."""

from dataclasses import dataclass, replace
import math


@dataclass(frozen=True)
class Obstacle:
    x: float
    y: float
    speed: float = 0.0
    yaw: float = 0.0
    length: float = 4.5
    width: float = 2.0

    def __post_init__(self):
        if (not all(map(math.isfinite, vars(self).values()))
                or self.length <= 0 or self.width <= 0 or self.speed < 0):
            raise ValueError("Invalid obstacle geometry or state")

    def at(self, t):
        """Constant Cartesian velocity at absolute simulation time t in seconds."""
        if not math.isfinite(t) or t < 0:
            raise ValueError("Expected nonnegative finite time")
        return replace(self, x=self.x + t * self.speed * math.cos(self.yaw),
                       y=self.y + t * self.speed * math.sin(self.yaw))
