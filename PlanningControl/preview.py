"""Preview scenarios as a script or with python -m PlanningControl.preview."""

import argparse
from pathlib import Path
import sys

import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
from matplotlib.transforms import Affine2D

if not __package__:
    # Direct script execution puts PlanningControl, not its parent, on sys.path.
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PlanningControl.environment.scenarios import SCENARIOS, make_scenario
from PlanningControl.vehicle.bicycle_model import BicycleModel


def draw(ax, scene, show_ego=True, obstacle_time=None):
    road = scene.road
    left, right = (road.offset_line(d) for d in (road.edges[-1], road.edges[0]))
    outline = [*left, *right[::-1]]
    ax.fill(*zip(*outline), color="#34475b")
    for d in road.edges[1:-1]:
        ax.plot(*road.offset_line(d).T, "--", color="white", lw=1)
    ax.plot(*road.xy.T, color="#63d6ce", lw=1)
    ax.plot(*road.to_xy(scene.goal_s), marker="D", color="#fbd569", ms=5)

    def vehicle(x, y, yaw, length, width, color, alpha=1):
        transform = Affine2D().rotate(yaw).translate(x, y) + ax.transData
        ax.add_patch(Rectangle((-length / 2, -width / 2), length, width,
                               transform=transform, color=color, alpha=alpha))

    if show_ego:
        ax.add_patch(Polygon(BicycleModel(scene.start).footprint(), color="#4be098"))
    for actor in scene.obstacles:
        times = [0, 2, 4] if actor.speed else [0]
        for t in (times if obstacle_time is None else [obstacle_time]):
            p = actor.at(t)
            vehicle(p.x, p.y, p.yaw, p.length, p.width, "#ff865a",
                    alpha=1 if t == 0 or obstacle_time is not None else 0.45)

    ax.set_aspect("equal")
    ax.set_xlim(-2, 175)
    ax.set_ylim(-14, 14) if scene.name == "s_curve" else ax.set_ylim(-5, 8)
    ax.set_axis_off()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--save", help="Write preview to a file without opening a window")
    args = parser.parse_args()
    fig, axes = plt.subplots(4, figsize=(12, 6.6), height_ratios=[1, 2, 1, 1])
    fig.subplots_adjust(top=0.83, bottom=0.04, hspace=0.65, left=0.04, right=0.96)
    fig.text(0.05, 0.93, "Planning & Control   /   Road scenarios",
             fontsize=18, weight="bold", color="#20364d")
    fig.text(0.05, 0.88, "Green = ego start     Orange = obstacle     "
             "Faded = +2 s, +4 s     Teal = reference     Gold = goal",
             color="#405773")
    titles = ["Straight cruise", "S-curve tracking", "Parked vehicle at 60 m",
              "Lead vehicle at 40 m   /   4 m/s"]
    for i, (ax, name, title) in enumerate(zip(axes, SCENARIOS, titles), 1):
        draw(ax, make_scenario(name))
        ax.set_title(f"0{i}    {title}", loc="left", color="#20364d", fontsize=11)
    if args.save:
        fig.savefig(args.save, dpi=150)
    else:
        plt.show()


if __name__ == "__main__":
    main()
