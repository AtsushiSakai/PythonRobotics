"""Closed-loop controller comparison on four scenes."""
import argparse
import csv
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PlanningControl.control.pure_pursuit import PurePursuit
from PlanningControl.environment.scenarios import SCENARIOS, make_scenario
from PlanningControl.planner_demo import simulate
from PlanningControl.preview import draw


def rms(values):
    return np.sqrt(np.mean(np.square(values)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--controller", choices=("pp", "mpc"), default="pp")
    parser.add_argument("--save", help="Save figure instead of opening a window")
    parser.add_argument("--csv", help="Write all 10 Hz samples to this CSV file")
    args = parser.parse_args()
    fig, axes = plt.subplots(4, 3, figsize=(14, 8), width_ratios=[2.4, 1, 1])
    fig.subplots_adjust(left=.04, right=.98, top=.83, bottom=.07, wspace=.24, hspace=.65)
    if args.controller == "mpc":
        from PlanningControl.control.mpc import MPC
        factory, label = MPC, "MPC"
    else:
        factory, label = PurePursuit, "Pure Pursuit + P"
    fig.text(.04, .93, label + "    /    Closed-loop simulation",
             fontsize=18, color="#20364d", weight="bold")
    fig.text(.04, .88, "Gold = rear axle path     Teal = road reference     "
             "Orange = obstacle at start     Dashed = cruise speed", color="#405773")
    rows = []
    for name, (road, speed, steer) in zip(SCENARIOS, axes):
        scene = make_scenario(name)
        controller = factory()
        run = simulate(scene, controller)
        if args.controller == "mpc":
            print(f"  MPC fallback count: {controller.failures}")
        t, lateral, v, ref, angle, _ = np.array(run.samples).T
        print(f"  local RMSE: {rms(lateral):.5f} m, {rms(v-ref):.5f} m/s; "
              f"road offset RMS {rms(run.d):.3f} m, final {run.d[-1]:.3f} m")
        rows.extend((name, *sample, x, y, d) for sample, x, y, d in
                    zip(run.samples, run.x[2::2], run.y[2::2], run.d[2::2], strict=True))
        draw(road, scene, show_ego=False, obstacle_time=0)
        road.plot(run.x, run.y, color="#ffce52", lw=1.8)
        road.set_title(name.replace("_", " ").title(), loc="left", weight="bold")
        speed.plot(t, v, color="#077967")
        speed.axhline(scene.target_speed, color="#53718b", ls="--", lw=1)
        speed.set(title="Speed (m/s)", ylim=(7.8, 10.4))
        steer.plot(t, np.degrees(angle), color="#375ea1")
        steer.set(title="Front steering (deg)", ylim=(-5, 5))
        for ax in (speed, steer):
            ax.grid(alpha=.2)
            ax.set_xlim(0, 18)
    for ax in axes[-1, 1:]:
        ax.set_xlabel("Time (s)")
    if args.csv:
        with open(args.csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(("scenario", "time_s", "local_error_m", "speed_mps",
                             "plan_speed_mps", "steering_rad", "accel_mps2",
                             "x_m", "y_m", "road_offset_m"))
            writer.writerows(rows)
    if args.save:
        fig.savefig(args.save, dpi=120)
    else:
        plt.show()


if __name__ == "__main__":
    main()
