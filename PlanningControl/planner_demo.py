"""Rolling planning with feedforward execution or a feedback controller."""
import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys
from time import perf_counter

import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PlanningControl.environment.scenarios import SCENARIOS, make_scenario
from PlanningControl.planning.collision import clearance, envelope, on_road
from PlanningControl.planning.frenet_planner import FrenetPlanner, PlannerOptions
from PlanningControl.preview import draw
from PlanningControl.vehicle.bicycle_model import BicycleModel, ControlCommand


@dataclass
class Run:
    x: np.ndarray
    y: np.ndarray
    d: np.ndarray
    snapshot: tuple
    gap: float
    samples: list
    yaw: np.ndarray
    plan_ms: list
    control_ms: list
    issues: tuple


def simulate(scene, controller=None, *, options=PlannerOptions(), evaluate=False,
             on_plan=None):
    car = BicycleModel(scene.start) if controller is None else BicycleModel(scene.start, controller.params)
    p = car.params
    planner = FrenetPlanner(scene, p, options=options)
    issues = []
    states = [car.state]
    samples = []
    timings = []
    control_ms = []
    snapshot = None
    for i in range(150):
        now = i * 0.2
        start = perf_counter()
        best = planner.plan(car.state, now, car.applied.acceleration)
        timings.append(1000 * (perf_counter() - start))
        if on_plan is not None:
            on_plan(now, tuple(planner.candidates), best)
        if best is None:
            issues.append(f"no_plan@{now:.1f}s")
            break
        if i == 12:
            snapshot = (now, car.footprint(), planner.candidates, best)
        # Integrate actual controls, never assign the planned position to the car.
        for j in range(4):
            if controller is None:
                mid = (j + 0.5) * 0.05
                a = np.interp(mid, best.t, best.a)
                k = np.interp(mid, best.t, best.curvature)
                command = ControlCommand(a, math.atan(p.wheelbase * k))
            elif j % 2 == 0:
                start = perf_counter()
                command = controller.solve(car.state, best, elapsed=j * 0.05,
                                           applied_acceleration=car.applied.acceleration)
                control_ms.append(1000 * (perf_counter() - start))
            state = car.update(command)
            states.append(state)
            if controller is not None and j % 2 == 1:
                # Measure against the old plan before replanning resets the error.
                elapsed = (j + 1) * 0.05
                rx, ry, yaw_ref, rv = (np.interp(elapsed, best.t, values)
                                       for values in (best.x, best.y, best.yaw, best.v))
                lateral = ((state.y - ry) * math.cos(yaw_ref)
                           - (state.x - rx) * math.sin(yaw_ref))
                samples.append((now + elapsed, lateral, state.v, rv,
                                state.steering, car.applied.acceleration))
        if scene.road.project(car.state.x, car.state.y)[0] >= scene.goal_s:
            break
    else:
        issues.append("timeout")

    x, y, yaw = np.array([(s.x, s.y, s.yaw) for s in states]).T
    discs = envelope(x, y, yaw, p.length, p.width, p.rear_overhang)
    times = np.arange(len(x)) * 0.05
    gap = clearance(discs, times, scene.obstacles)
    stations, offsets = np.array([scene.road.project(xx, yy) for xx, yy in zip(x, y)]).T
    if not on_road(scene.road, stations, discs):
        issues.append("boundary")
    if gap < planner.margin:
        issues.append("overlap" if gap < 0 else "clearance")
    run = Run(x, y, offsets, snapshot, gap, samples, yaw, timings, control_ms, tuple(issues))
    if evaluate:
        return run
    if issues:
        raise RuntimeError(f"{scene.name}: {', '.join(issues)}")
    print(f"{scene.name}: {len(timings)} plans, P95 {np.percentile(timings, 95):.2f} ms,"
          f" min disc gap {gap:.2f} m, final y {y[-1]:.3f} m")
    if control_ms:
        print(f"  controller P95 {np.percentile(control_ms, 95):.2f} ms")
    return run


def rollout(scene):
    run = simulate(scene)
    return run.x, run.y, run.snapshot


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--save", help="Save the comparison without opening a window")
    args = parser.parse_args()
    fig, axes = plt.subplots(4, figsize=(12, 8), height_ratios=[1, 2, 1, 1])
    fig.subplots_adjust(top=0.83, bottom=0.04, hspace=0.6, left=0.04, right=0.96)
    fig.text(0.05, 0.93, "Frenet planning   /   5 Hz replanning", fontsize=18,
             weight="bold", color="#20364d")
    fig.text(0.05, 0.88, "Gold = executed path     Green = plan at 2.4 s     "
             "Gray = alternatives     Orange = obstacle at 2.4 s", color="#405773")
    for ax, name in zip(axes, SCENARIOS):
        scene = make_scenario(name)
        x, y, (now, box, candidates, best) = rollout(scene)
        draw(ax, scene, show_ego=False, obstacle_time=now)
        for path in candidates:
            ax.plot(path.x, path.y, color="#b2c3d2", lw=0.8, alpha=0.6)
        ax.plot(x, y, color="#ffce52", lw=2)
        ax.plot(best.x, best.y, color="#45f0a4", ls="--", lw=2)
        ax.add_patch(Polygon(box, color="#45f0a4", zorder=4))
        count = sum(not path.rejection for path in candidates)
        ax.set_title(f"{name.replace('_', ' ').title()}    /    "
                     f"{count} of {len(candidates)} feasible at 2.4 s",
                     loc="left", fontsize=11, color="#20364d")
    if args.save:
        fig.savefig(args.save, dpi=120)
    else:
        plt.show()


if __name__ == "__main__":
    main()
