"""Compare controllers on an identical timed S-curve, without replanning."""
from dataclasses import replace
from time import perf_counter

import numpy as np

from .control.mpc import MPC
from .control.pure_pursuit import PurePursuit
from .environment.scenarios import make_scenario
from .planning.frenet_planner import Trajectory
from .vehicle.bicycle_model import BicycleModel


def fixed_reference(road):
    # 20 seconds at 9 m/s, including extra preview beyond the evaluation interval.
    t = np.arange(201) * 0.1
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(road.xy, axis=0), axis=1))]
    station = np.interp(5 + 9*t, arc, road.s)
    x, y, yaw, k = (np.interp(station, road.s, values) for values in
                    (road.xy[:, 0], road.xy[:, 1], road.yaw, road.curvature))
    return Trajectory(t, station, t*0, x, y, yaw, t*0+9, t*0, k)


def benchmark(scene, path, controller):
    x, y = scene.road.to_xy(path.s[0], 0.3)
    car = BicycleModel(replace(scene.start, x=x, y=y, yaw=path.yaw[0]))
    errors, timing = [], []
    for i in range(180):
        start = perf_counter()
        cmd = controller.solve(car.state, path, path.t[i],
                               applied_acceleration=car.applied.acceleration)
        timing.append(1000 * (perf_counter() - start))
        for _ in range(2):
            state = car.update(cmd)
        _, d = scene.road.project(state.x, state.y)
        errors.append((d, state.v - path.v[i+1]))
    if getattr(controller, "failures", 0):
        raise RuntimeError("MPC fallback during benchmark")
    lateral, speed = np.sqrt(np.mean(np.square(errors), axis=0))
    return lateral, speed, np.percentile(timing, 95)


if __name__ == "__main__":
    scene = make_scenario("s_curve")
    path = fixed_reference(scene.road)
    for controller in (PurePursuit(), MPC()):
        lateral, speed, p95 = benchmark(scene, path, controller)
        print(f"{type(controller).__name__}: lateral RMSE {lateral:.4f} m, "
              f"speed RMSE {speed:.4f} m/s, P95 {p95:.3f} ms")
