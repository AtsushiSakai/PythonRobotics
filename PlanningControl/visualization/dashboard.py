"""Render a synchronized dashboard from real planner snapshots and control samples."""
from functools import lru_cache
import math

from matplotlib.font_manager import findfont, FontProperties
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from ..planner_demo import simulate
from ..planning.collision import clearance, envelope

SIZE = (1120, 660)
INK, MUTED = "#102a42", "#516c83"
TEAL, BLUE, ORANGE = "#007d72", "#285eb6", "#f48b48"
GOLD, GREEN = "#ffce64", "#55f0ca"
TITLES = {"straight": "Straight cruise", "s_curve": "S-curve tracking",
          "static": "Parked vehicle", "slow_car": "Overtaking a slow vehicle"}


@lru_cache(None)
def font(size, bold=False):
    prop = FontProperties(family="DejaVu Sans", weight="bold" if bold else "normal")
    return ImageFont.truetype(findfont(prop), size)


def label(draw, xy, text, size=14, color=INK, bold=False, anchor="lm"):
    draw.text(xy, text, font=font(size, bold), fill=color, anchor=anchor)


def car(draw, point, x, y, yaw, length, width, rear, color):
    """Draw a vehicle footprint in world coordinates, with the nose at +x."""
    c, s = math.cos(yaw), math.sin(yaw)

    def panel(a, b, half, fill):
        corners = []
        for u, v in ((a, half), (b, half), (b, -half), (a, -half)):
            u = u * length - rear
            corners.append(point(x + u*c - v*s, y + u*s + v*c))
        draw.polygon(corners, fill, outline="#122236")

    panel(0, 1, width/2, color)
    panel(.15, .76, width*.38, "#12314b")
    panel(.26, .61, width*.34, color)
    panel(.93, 1, width*.33, "#fff6ce")


class Dashboard:
    def __init__(self, scene, controller, name):
        self.scene, self.params, self.name = scene, controller.params, name
        self.plans = []
        self.run = simulate(scene, controller, evaluate=True,
                            on_plan=lambda *args: self.plans.append(args))
        self.fallbacks = getattr(controller, "failures", 0)
        self.duration = len(self.run.samples) / 10
        self.samples = np.asarray([(0, 0, scene.start.v, scene.start.v,
                                    scene.start.steering, 0), *self.run.samples])
        self.road_edges = [scene.road.offset_line(d) for d in scene.road.edges]

    def _map(self, i, candidates, best):
        scene, run, p = self.scene, self.run, self.params
        view = Image.new("RGB", (1056, 218), "#132c40")
        draw = ImageDraw.Draw(view)
        x, y, yaw = run.x[2*i], run.y[2*i], run.yaw[2*i]
        center, scale = float(np.mean(scene.road.lane_centers)), 14
        # Include the full vertical range on the winding road.
        if scene.name == "s_curve":
            center, scale = 0, 6.9

        def point(xx, yy):
            return round(300 + (xx-x)*scale), round(109 - (yy-center)*scale)

        def line(xs, ys, color, width=1):
            pts = list(zip(np.rint(300+(xs-x)*scale).astype(int).tolist(),
                           np.rint(109-(ys-center)*scale).astype(int).tolist()))
            if len(pts) > 1:
                draw.line(pts, fill=color, width=width, joint="curve")

        for m in range(-40, 320, 10):
            px = point(m, 0)[0]
            draw.line((px, 0, px, 218), fill="#1c374b")
        edges = self.road_edges
        outline = np.vstack((edges[0], edges[-1][::-1]))
        draw.polygon([point(*q) for q in outline], fill="#344e62")
        for edge in (edges[0], edges[-1]):
            line(*edge.T, "#bbcad4", 2)
        for edge in edges[1:-1]:
            for j in range(0, len(edge), 20):
                line(*edge[j:j+11].T, "#c9d6e0", 2)
        line(*scene.road.xy.T, "#7292ad")
        gx, gy = point(*scene.road.to_xy(scene.goal_s))
        draw.polygon([(gx-6, gy), (gx, gy-6), (gx+6, gy), (gx, gy+6)], GOLD)
        for path in candidates:
            line(path.x, path.y, "#be8891" if path.rejection else "#a5baca")
        if best is not None:
            line(best.x, best.y, GREEN, 4)
        line(run.x[:2*i+1], run.y[:2*i+1], GOLD, 4)
        for ob in scene.obstacles:
            pose = ob.at(i/10)
            if pose.speed:
                for dt in (1, 2, 3, 4):
                    future = pose.at(dt)
                    fx, fy = point(future.x, future.y)
                    draw.ellipse((fx-4, fy-4, fx+4, fy+4), ORANGE)
            car(draw, point, pose.x, pose.y, pose.yaw, pose.length,
                pose.width, pose.length/2, ORANGE)
        car(draw, point, x, y, yaw, p.length, p.width, p.rear_overhang, GREEN)
        label(draw, (16, 12), f"X {x:6.1f} m     Y {y:5.1f} m", 13, "#d4e2ec")
        draw.line((18, 205, 18+5*scale, 205), "white", 2)
        label(draw, (27+5*scale, 205), "5 m", 12, "white")
        return view

    def _chart(self, draw, left, title, values, i, color, limits, target=None):
        right = left + 340
        draw.rounded_rectangle((left, 406, right, 615), 12, "white")
        label(draw, (left+15, 430), title, 14, INK, True)
        label(draw, (right-15, 430), f"{values[i]:.2f}", 16, color, True, "rm")
        lo, hi = limits
        x0, x1 = left+50, right-17
        tx = lambda j: x0 + (x1-x0)*j/max(1, len(values)-1)
        ty = lambda v: 573 - 111*(v-lo)/(hi-lo)
        for v in (lo, (lo+hi)/2, hi):
            y = ty(v)
            draw.line((x0, y, x1, y), "#dfe7ee")
            label(draw, (x0-7, y), f"{v:g}", 11, MUTED, anchor="rm")
        for j in (0, len(values)//2, len(values)-1):
            label(draw, (tx(j), 594), f"{j/10:g}s", 11, MUTED, anchor="mm")
        if target is not None:
            for x in range(x0, x1, 10):
                draw.line((x, ty(target), x+5, ty(target)), "#829bb0", 2)
        pts = [(tx(j), ty(v)) for j, v in enumerate(values[:i+1])]
        x, y = pts[-1]
        draw.line((x, 462, x, 573), "#a4bacb")
        if i:
            draw.line(pts, color, 3, joint="curve")
        draw.ellipse((x-4, y-4, x+4, y+4), color)

    def frame(self, i):
        if not 0 <= i < len(self.samples):
            raise IndexError(i)
        img = Image.new("RGB", SIZE, "#edf3f7")
        draw = ImageDraw.Draw(img)
        now, _, speed, _, _, accel = self.samples[i]
        plan_t, candidates, best = self.plans[min(i//2, len(self.plans)-1)]
        label(draw, (32, 32), TITLES[self.scene.name], 23, INK, True)
        label(draw, (1088, 32), f"FRENET   /   {self.name}      {now:05.2f} / {self.duration:.1f} s",
              16, TEAL, True, "rm")
        j = 2*i
        p = self.params
        run = self.run
        discs = envelope(run.x[j:j+1], run.y[j:j+1], run.yaw[j:j+1],
                         p.length, p.width, p.rear_overhang)
        gap = clearance(discs, np.array([now]), self.scene.obstacles)
        count = sum(not q.rejection for q in candidates)
        items = [("Speed", f"{speed:.2f} m/s"), ("Acceleration", f"{accel:+.2f} m/s²"),
                 ("Road offset", f"{run.d[j]:+.2f} m"),
                 ("Body clearance", f"{gap:.2f} m" if math.isfinite(gap) else "—"),
                 ("Feasible paths", f"{count} / {len(candidates)}")]
        for k, (key, value) in enumerate(items):
            x = 32 + k*213
            draw.rounded_rectangle((x, 60, x+204, 130), 9, "white")
            label(draw, (x+14, 79), key, 13, MUTED)
            label(draw, (x+14, 108), value, 19, "#b63a42" if k == 3 and gap < .3 else INK, True)
        img.paste(self._map(i, candidates, best), (32, 142))
        for x, col, key in [(32, "#d5951f", "Executed"), (165, TEAL, "Selected plan"),
                            (335, "#8198ad", "Other feasible"), (510, "#ad6570", "Rejected"),
                            (650, "#e06c26", "Obstacle + 1 s forecasts")]:
            draw.line((x, 381, x+20, 381), col, 4)
            label(draw, (x+29, 381), key, 13, MUTED)
        label(draw, (1088, 381), f"Plan at {plan_t:.1f} s", 13, MUTED, anchor="rm")
        errors = self.samples[:, 1]*1000
        bound = max(1, math.ceil(max(abs(errors))))
        speed_range = (min(7, math.floor(min(self.samples[:, 2]))),
                       max(11, math.ceil(max(self.samples[:, 2]))))
        self._chart(draw, 32, "Speed  /  m/s", self.samples[:, 2], i, TEAL, speed_range,
                    self.scene.target_speed)
        angles = np.degrees(self.samples[:, 4])
        limit = max(5, math.ceil(max(abs(angles))))
        self._chart(draw, 390, "Steering  /  deg", angles, i, BLUE, (-limit, limit))
        self._chart(draw, 748, "Local lateral error  /  mm", errors, i, "#a54d72", (-bound, bound))
        label(draw, (32, 638), "Planning 5 Hz     /     Control 10 Hz     /     Vehicle 20 Hz", 13, MUTED)
        status = "REPLAY"
        if i == len(self.samples)-1:
            status = "  ".join(run.issues) or "GOAL REACHED"
        if self.fallbacks:
            status += f"   Run fallbacks: {self.fallbacks}"
        label(draw, (1088, 638), status, 14, TEAL if not run.issues else "#ad314b", True, "rm")
        return img
