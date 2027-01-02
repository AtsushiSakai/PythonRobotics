"""Time-based Frenet sampling for forward cruising on open roads."""
from dataclasses import dataclass, replace
import math

import numpy as np

from PathPlanning.FrenetOptimalTrajectory.frenet_optimal_trajectory import QuarticPolynomial
from PathPlanning.QuinticPolynomialsPlanner.quintic_polynomials_planner import QuinticPolynomial

from ..vehicle.bicycle_model import VehicleParams
from .collision import clearance, envelope, on_road


@dataclass
class Trajectory:
    t: np.ndarray
    s: np.ndarray
    d: np.ndarray
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray
    v: np.ndarray
    a: np.ndarray
    curvature: np.ndarray
    gap: float = math.inf
    cost: float = math.inf
    rejection: str = ""


def derivatives(poly, t):
    return (poly.calc_point(t), poly.calc_first_derivative(t),
            poly.calc_second_derivative(t), poly.calc_third_derivative(t))


@dataclass(frozen=True)
class PlannerOptions:
    predict_motion: bool = True
    gap_cost: bool = True
    headway_cost: bool = True
    fast_settle: bool = True


class FrenetPlanner:
    def __init__(self, scene, params=VehicleParams(), *, margin=0.3, max_lat_acc=3.0,
                 options=PlannerOptions()):
        if not (0 <= margin < math.inf and 0 < max_lat_acc < math.inf):
            raise ValueError("Invalid clearance or lateral acceleration limit")
        self.scene = scene
        self.options = options
        self.params = params
        self.margin = margin
        self.max_lat_acc = max_lat_acc
        road = scene.road
        # The spline parameter uses waypoint chords, not distance travelled.
        self.arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(road.xy, axis=0), axis=1))]
        self.dk = np.gradient(road.curvature, self.arc)
        self.candidates = []

    def _initial(self, state, acceleration):
        road = self.scene.road
        s, d = road.project(state.x, state.y)
        ref = road.reference(s)
        angle = state.yaw - ref.yaw
        k = ref.curvature
        scale = 1 - k * d
        if scale <= 0 or math.cos(angle) <= 0 or state.v <= 0:
            return None
        sd = state.v * math.cos(angle) / scale
        dd = state.v * math.sin(angle)
        # Resolve Cartesian acceleration along the reference tangent and normal.
        lateral = state.v**2 * math.tan(state.steering) / self.params.wheelbase
        tangent = acceleration * math.cos(angle) - lateral * math.sin(angle)
        normal = acceleration * math.sin(angle) + lateral * math.cos(angle)
        dk = np.interp(s, road.s, self.dk)
        sdd = (tangent + dk * d * sd**2 + 2 * k * sd * dd) / scale
        ddd = normal - k * scale * sd**2
        return (np.interp(s, road.s, self.arc), sd, sdd), (d, dd, ddd)

    def _trajectory(self, t, lon, lat):
        road = self.scene.road
        arc, sd, sdd, _ = lon
        s = np.interp(arc, self.arc, road.s)
        d, dd, ddd, _ = lat
        def sample(values):
            return np.interp(s, road.s, values)

        angle = sample(road.yaw)
        x = sample(road.xy[:, 0]) - d * np.sin(angle)
        y = sample(road.xy[:, 1]) + d * np.cos(angle)
        k = sample(road.curvature)
        scale = 1 - k * d
        if scale.min() <= 0:
            return None
        u = scale * sd
        v = np.hypot(u, dd)
        yaw = angle + np.arctan2(dd, u)
        tangent = scale * sdd - sample(self.dk) * d * sd**2 - 2 * k * sd * dd
        normal = ddd + k * sd * u
        a = (u * tangent + dd * normal) / v
        curvature = (u * normal - dd * tangent) / v**3
        return Trajectory(t, s, d, x, y, yaw, v, a, curvature)

    def _check(self, path, obstacles):
        p = self.params
        steer = np.arctan(p.wheelbase * path.curvature)
        if (path.v.max() > p.max_speed + 1e-8 or path.a.max() > p.max_accel + 1e-8
                or path.a.min() < -p.max_decel - 1e-8):
            return "longitudinal"
        if np.max(abs(path.v**2 * path.curvature)) > self.max_lat_acc:
            return "lateral"
        if (np.max(abs(steer)) > p.max_steer or
                np.max(abs(np.diff(steer) / np.diff(path.t))) > p.max_steer_rate + 1e-8):
            return "steering"
        discs = envelope(path.x, path.y, path.yaw, p.length, p.width, p.rear_overhang)
        if not on_road(self.scene.road, path.s, discs):
            return "boundary"
        path.gap = clearance(discs, path.t, obstacles)
        return "collision" if path.gap < self.margin else ""

    def _cost(self, path, jerk, obstacles, target):
        # A short horizon must not hide a slower vehicle just beyond the end.
        yaw = path.yaw[-1]
        speed = path.v[-1]
        headway_penalty = 0.0
        for ob in obstacles:
            end = ob.at(path.t[-1])
            dx, dy = end.x - path.x[-1], end.y - path.y[-1]
            ahead = dx * math.cos(yaw) + dy * math.sin(yaw)
            side = dy * math.cos(yaw) - dx * math.sin(yaw)
            if ahead > 0 and abs(side) < (self.params.width + ob.width) / 2 + self.margin:
                gap = ahead - (self.params.length - self.params.rear_overhang) - ob.length / 2
                closing = max(0, speed - ob.speed * math.cos(ob.yaw - yaw))
                headway_penalty += (max(0, 2 + 1.5 * closing - gap) / 2)**2
        offset = path.d[-1] / self.scene.road.lane_width
        return (0.1 * jerk + (speed - target)**2 + 0.4 * offset**2
                + 0.1 * path.t[-1] + self.options.gap_cost * 2 * math.exp(-path.gap / 3)
                + self.options.headway_cost * headway_penalty)

    def plan(self, state, now=0.0, acceleration=0.0):
        """Plan from measured state at absolute time now. Output times start at zero."""
        self.candidates = []
        if not all(math.isfinite(x) for x in (now, acceleration, state.x, state.y,
                                              state.yaw, state.steering, state.v)) or now < 0:
            raise ValueError("Invalid planning input")
        road = self.scene.road
        initial = self._initial(state, acceleration)
        if initial is None or not road.contains(state.x, state.y):
            return None
        lon0, lat0 = initial
        obstacles = self.scene.obstacles_at(now)
        if not self.options.predict_motion:
            obstacles = tuple(replace(ob, speed=0.0) for ob in obstacles)
        target = min(self.params.max_speed, self.scene.target_speed)
        for duration in (4.0, 4.5, 5.0):
            t = np.linspace(0, duration, round(duration / 0.1) + 1)
            lateral = []
            for d in road.lane_centers:
                # Correct small lane-keeping errors sooner than a full lane change.
                fast = self.options.fast_settle and len(road.lane_centers) == 1
                settle = min(duration, 2.0) if fast else duration
                poly = QuinticPolynomial(*lat0, d, 0, 0, settle)
                lat = derivatives(poly, np.minimum(t, settle))
                lat[3][t > settle] = 0
                lateral.append(lat)
            for speed in (target, target - 2, target - 4):
                if speed <= 0:
                    continue
                lon = derivatives(QuarticPolynomial(*lon0, speed, 0, duration), t)
                if lon[0][-1] > self.arc[-1] or lon[1].min() <= 0:
                    continue
                for lat in lateral:
                    path = self._trajectory(t, lon, lat)
                    if path is None:
                        continue
                    self.candidates.append(path)
                    path.rejection = self._check(path, obstacles)
                    if path.rejection:
                        continue
                    jerk = np.mean(lon[3]**2 + lat[3]**2)
                    path.cost = self._cost(path, jerk, obstacles, target)
        return min((p for p in self.candidates if not p.rejection),
                   key=lambda p: p.cost, default=None)
