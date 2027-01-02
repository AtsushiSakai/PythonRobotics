"""Conservative five-disc vehicle envelopes. All arrays are time-major."""
import math

import numpy as np


def envelope(x, y, yaw, length, width, rear):
    # Each disc covers a full rectangular slice, including its corners.
    step = length / 5
    offsets = (np.arange(5) + 0.5) * step - rear
    cx = x[:, None] + np.cos(yaw)[:, None] * offsets
    cy = y[:, None] + np.sin(yaw)[:, None] * offsets
    return cx, cy, math.hypot(step, width) / 2


def on_road(road, s, discs):
    """Project each disc center locally onto the sampled reference line."""
    x, y, radius = discs
    station = np.broadcast_to(s[:, None], x.shape)
    for _ in range(3):
        yaw = np.interp(station, road.s, road.yaw)
        dx = x - np.interp(station, road.s, road.xy[:, 0])
        dy = y - np.interp(station, road.s, road.xy[:, 1])
        station = station + dx * np.cos(yaw) + dy * np.sin(yaw)
    d = dy * np.cos(yaw) - dx * np.sin(yaw)
    return (station.min() >= radius and station.max() <= road.length - radius
            and d.min() >= road.edges[0] + radius
            and d.max() <= road.edges[-1] - radius)


def clearance(discs, t, obstacles):
    """Minimum swept gap, linearly interpolating relative centers between samples."""
    x, y, radius = discs
    gap = math.inf
    for ob in obstacles:
        ox, oy, r = envelope(ob.x + ob.speed * math.cos(ob.yaw) * t,
                             ob.y + ob.speed * math.sin(ob.yaw) * t,
                             np.full_like(t, ob.yaw, dtype=float),
                             ob.length, ob.width, ob.length / 2)
        rx = x[:, :, None] - ox[:, None, :]
        ry = y[:, :, None] - oy[:, None, :]
        if len(t) == 1:
            gap = min(gap, np.hypot(rx, ry).min() - radius - r)
            continue
        dx, dy = np.diff(rx, axis=0), np.diff(ry, axis=0)
        x0, y0 = rx[:-1], ry[:-1]
        u = -(x0 * dx + y0 * dy) / np.maximum(dx**2 + dy**2, 1e-16)
        u = np.clip(u, 0, 1)
        gap = min(gap, np.hypot(x0 + u * dx, y0 + u * dy).min() - radius - r)
    return gap
