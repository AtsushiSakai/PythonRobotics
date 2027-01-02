"""Open roads with same-direction lanes, numbered from right to left."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.optimize import minimize_scalar

from PathPlanning.CubicSpline.cubic_spline_planner import CubicSpline2D


@dataclass(frozen=True)
class ReferencePoint:
    x: float
    y: float
    yaw: float
    curvature: float


class Road:
    """s follows CubicSpline2D's cumulative chord lengths. Positive d is left."""

    def __init__(self, waypoints, lanes=1, lane_width=3.5, ds=0.25):
        points = np.asarray(waypoints, dtype=float)
        if (points.ndim != 2 or points.shape[1] != 2 or len(points) < 2
                or not np.isfinite(points).all()
                or np.any(np.linalg.norm(np.diff(points, axis=0), axis=1) == 0)):
            raise ValueError("Expected distinct consecutive (x, y) waypoints")
        if not isinstance(lanes, int) or lanes < 1:
            raise ValueError("Expected a positive lane count")
        if not all(math.isfinite(v) and v > 0 for v in (ds, lane_width)):
            raise ValueError("Invalid sample spacing or lane width")

        self.spline = CubicSpline2D(*points.T)
        self.length = float(self.spline.s[-1])
        self.lane_width = lane_width
        self.lane_centers = np.arange(lanes) * lane_width
        self.edges = (np.arange(lanes + 1) - 0.5) * lane_width
        self.s = np.linspace(0, self.length, math.ceil(self.length / ds) + 1)
        samples = [self.reference(s) for s in self.s]
        self.xy = np.array([(p.x, p.y) for p in samples])
        self.yaw = np.unwrap([p.yaw for p in samples])
        self.curvature = np.array([p.curvature for p in samples])
        self.normals = np.column_stack((-np.sin(self.yaw), np.cos(self.yaw)))

    def reference(self, s):
        if not 0 <= s <= self.length:
            raise ValueError("s outside road")
        # The upstream spline uses half-open polynomial intervals.
        u = math.nextafter(self.length, 0.0) if s == self.length else s
        x, y = self.spline.calc_position(u)
        return ReferencePoint(x, y, self.spline.calc_yaw(u),
                              self.spline.calc_curvature(u))

    def offset_line(self, d):
        """Sample a lane center or boundary, returned as an (N, 2) array."""
        return self.xy + d * self.normals

    def to_xy(self, s, d=0.0):
        p = self.reference(s)
        return p.x - d * math.sin(p.yaw), p.y + d * math.cos(p.yaw)

    def project(self, x, y):
        """Nearest station and signed lateral offset on a simple open road."""
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("Expected finite coordinates")
        i = np.argmin(np.sum((self.xy - (x, y)) ** 2, axis=1))
        lo = self.s[max(0, i - 1)]
        hi = self.s[min(len(self.s) - 1, i + 1)]

        def squared_distance(s):
            p = self.reference(s)
            return (p.x - x) ** 2 + (p.y - y) ** 2

        result = minimize_scalar(squared_distance, bounds=(lo, hi),
                                 method="bounded", options={"xatol": 1e-8})
        s = min((lo, result.x, hi), key=squared_distance)
        p = self.reference(s)
        d = (y - p.y) * math.cos(p.yaw) - (x - p.x) * math.sin(p.yaw)
        return s, d

    def contains(self, x, y):
        """Point test including end caps. Vehicle footprint checks are separate."""
        s, d = self.project(x, y)
        p = self.reference(s)
        along = (x - p.x) * math.cos(p.yaw) + (y - p.y) * math.sin(p.yaw)
        if (s == 0 and along < -1e-7) or (s == self.length and along > 1e-7):
            return False
        return self.edges[0] - 1e-7 <= d <= self.edges[-1] + 1e-7
