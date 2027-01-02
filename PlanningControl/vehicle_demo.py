"""Open-loop lane change with a prescribed steering pulse."""

import argparse
import math
from pathlib import Path
import sys

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Polygon
import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PlanningControl.environment.scenarios import make_scenario
from PlanningControl.preview import draw
from PlanningControl.vehicle.bicycle_model import BicycleModel, ControlCommand


def simulate(scene):
    car = BicycleModel(scene.start)
    times = np.linspace(0, 9, 181)
    states = [car.state]
    boxes = [car.footprint()]
    for t in times[1:]:
        steer = 0.054 * math.sin(math.pi * t / 2) if t < 4 else 0.0
        states.append(car.update(ControlCommand(0.0, steer), dt=0.05))
        boxes.append(car.footprint())
    return times, states, boxes


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--save", help="Save a static summary PNG")
    args = parser.parse_args()
    scene = make_scenario("static")
    times, states, boxes = simulate(scene)
    xy = np.array([(s.x, s.y) for s in states])
    fig, (ax, plot) = plt.subplots(2, figsize=(11, 5), layout="constrained")
    fig.suptitle("Open-loop lane change   /   8 m/s", weight="bold")
    draw(ax, scene, show_ego=False)
    ax.set(xlim=(0, 82), ylim=(-3, 6))
    trail, = ax.plot([], [], color="#ffcf56", lw=2)
    body = Polygon(boxes[0], color="#4be098", zorder=3)
    ax.add_patch(body)
    plot.plot(times, np.degrees([s.steering for s in states]),
              label="Front steering (deg)", color="#2463aa")
    plot.plot(times, xy[:, 1], label="Rear axle offset (m)", color="#06866d")
    plot.set(xlabel="Time (s)", xlim=(0, times[-1]))
    plot.grid(alpha=0.2)
    plot.legend(loc="lower right")
    cursor = plot.axvline(0, color="#ef8054")

    def frame(i):
        body.set_xy(boxes[i])
        trail.set_data(*xy[:i + 1].T)
        cursor.set_xdata([times[i]] * 2)
        ax.set_title(f"t = {times[i]:.2f} s     x = {states[i].x:.2f} m"
                     f"     y = {states[i].y:.2f} m")

    if args.save:
        for box in boxes[:-1:40]:
            ax.add_patch(Polygon(box, color="#4be098", alpha=0.5))
        frame(len(times) - 1)
        fig.savefig(args.save, dpi=120)
    else:
        # Keep the animation alive for the lifetime of the window.
        _animation = FuncAnimation(fig, frame, frames=len(times), interval=50)
        plt.show()


if __name__ == "__main__":
    main()
