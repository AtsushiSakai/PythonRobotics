"""Deterministic fixtures for planning and tracking experiments."""

from dataclasses import dataclass

from .obstacle import Obstacle
from .road import Road


@dataclass(frozen=True)
class EgoStart:
    """Rear axle center, heading in radians, speed in m/s."""
    x: float
    y: float
    yaw: float
    v: float


@dataclass(frozen=True)
class Scenario:
    name: str
    road: Road
    start: EgoStart
    goal_s: float
    target_speed: float
    obstacles: tuple[Obstacle, ...]

    def obstacles_at(self, t):
        return tuple(actor.at(t) for actor in self.obstacles)


SCENARIOS = ("straight", "s_curve", "static", "slow_car")


def make_scenario(name):
    if name not in SCENARIOS:
        raise ValueError(f"Unknown scenario {name!r}, choose from {SCENARIOS}")
    points = [(0, 0), (220, 0)]
    obstacles = ()
    if name == "s_curve":
        points = [(0, 0), (25, 0), (55, 8), (85, 8), (115, -8),
                  (145, -8), (175, 0), (200, 0), (230, 0)]
    elif name == "static":
        obstacles = (Obstacle(60, 0),)
    elif name == "slow_car":
        obstacles = (Obstacle(40, 0, speed=4.0),)

    road = Road(points, lanes=2 if obstacles else 1)
    p = road.reference(5.0)
    start = EgoStart(p.x, p.y, p.yaw, 8.0)
    # Leave enough reference line beyond the finish for a 5 s lookahead.
    return Scenario(name, road, start, road.length - 60, 10.0, obstacles)
