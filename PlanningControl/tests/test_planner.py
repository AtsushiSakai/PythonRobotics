from dataclasses import replace
import math
import unittest

import numpy as np

from PlanningControl.environment.obstacle import Obstacle
from PlanningControl.environment.scenarios import make_scenario
from PlanningControl.planning.collision import clearance, envelope
from PlanningControl.planning.frenet_planner import FrenetPlanner


class TestPlanner(unittest.TestCase):
    def test_cruise(self):
        for name in ("straight", "s_curve"):
            scene = make_scenario(name)
            planner = FrenetPlanner(scene)
            path = planner.plan(scene.start)
            self.assertEqual(len(planner.candidates), 9)
            self.assertEqual(path.cost, min(p.cost for p in planner.candidates))
            self.assertAlmostEqual(path.v[-1], scene.target_speed)
            self.assertAlmostEqual(path.d[-1], 0)
            self.assertLessEqual(max(abs(path.v**2 * path.curvature)), 3)
            np.testing.assert_allclose(np.diff(path.t), 0.1)

    def test_feedback(self):
        scene = make_scenario("s_curve")
        road = scene.road
        x, y = road.to_xy(32, 0.15)
        state = replace(scene.start, x=x, y=y, steering=0.02,
                        yaw=road.reference(32).yaw + 0.03)
        path = FrenetPlanner(scene).plan(state, acceleration=0.2)
        np.testing.assert_allclose(
            [path.x[0], path.y[0], path.yaw[0], path.v[0], path.a[0], path.curvature[0]],
            [x, y, state.yaw, state.v, 0.2, math.tan(0.02)/2.5], atol=0.001)

    def test_lane_change(self):
        for name in ("static", "slow_car"):
            scene = make_scenario(name)
            planner = FrenetPlanner(scene)
            path = planner.plan(replace(scene.start, x=25), now=2.5)
            self.assertAlmostEqual(path.d[-1], 3.5)
            self.assertGreaterEqual(path.gap, planner.margin)
            self.assertTrue(any(p.rejection == "collision" for p in planner.candidates))

    def test_absolute_time(self):
        scene = make_scenario("slow_car")
        planner = FrenetPlanner(scene)
        self.assertAlmostEqual(planner.plan(scene.start).d[-1], 3.5)
        self.assertAlmostEqual(planner.plan(scene.start, now=15).d[-1], 0)

    def test_blocked_and_outside(self):
        scene = make_scenario("straight")
        planner = FrenetPlanner(replace(scene, obstacles=(Obstacle(20, 0),)))
        self.assertIsNone(planner.plan(scene.start))
        self.assertTrue(all(p.rejection == "collision" for p in planner.candidates))
        planner = FrenetPlanner(scene)
        self.assertIsNone(planner.plan(replace(scene.start, y=1.0)))
        self.assertIsNone(planner.plan(replace(scene.start, x=215)))
        self.assertIsNone(planner.plan(replace(scene.start, v=0)))

    def test_between_samples(self):
        t = np.array([0., 1.])
        discs = envelope(t*0, t*0, t*0, 4.5, 2, 1)
        crossing = Obstacle(0, -10, speed=20, yaw=math.pi/2)
        self.assertLess(clearance(discs, t, [crossing]), 0)
