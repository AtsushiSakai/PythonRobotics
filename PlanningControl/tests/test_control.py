import math
from types import SimpleNamespace
import unittest

import numpy as np

from PlanningControl.control.pure_pursuit import PurePursuit
from PlanningControl.environment.scenarios import SCENARIOS, make_scenario
from PlanningControl.planner_demo import simulate
from PlanningControl.vehicle.bicycle_model import VehicleState


class TestPurePursuit(unittest.TestCase):
    def setUp(self):
        self.controller = PurePursuit()
        self.path = SimpleNamespace(t=np.array([0., 2.]), x=np.array([0., 20.]),
                                    y=np.zeros(2), v=np.array([8., 10.]))

    def test_circle_intersection_and_feedback_direction(self):
        for y in (-1, 1):
            state = VehicleState(0, y, 0, 10)
            x, target_y = self.controller.target(state, self.path)
            self.assertAlmostEqual(x, math.sqrt(15))
            self.assertEqual(target_y, 0)
            cmd = self.controller.solve(state, self.path)
            self.assertAlmostEqual(cmd.steering, math.atan(-5*y / 16))

    def test_speed_preview_and_limits(self):
        for speed, expected in [(8, 1.32), (10, -1.08), (1, 2), (15, -3)]:
            cmd = self.controller.solve(VehicleState(0, 0, 0, speed), self.path, 0.1)
            self.assertAlmostEqual(cmd.acceleration, expected)
            self.assertEqual(cmd.steering, 0)

    def test_short_path_and_saturation(self):
        state = VehicleState(19.9, -0.3, 0, 8)
        self.assertEqual(self.controller.target(state, self.path), (20, 0))
        cmd = self.controller.solve(state, self.path)
        self.assertAlmostEqual(cmd.steering, self.controller.params.max_steer)

    def test_missing_expired_or_behind(self):
        for x, path, age in [(0, None, 0), (0, self.path, 2), (21, self.path, 0)]:
            cmd = self.controller.solve(VehicleState(x, 0, 0, 8), path, age)
            self.assertEqual(cmd.acceleration, -3)
            self.assertEqual(cmd.steering, 0)

    def test_closed_loop(self):
        for name in SCENARIOS:
            with self.subTest(name=name):
                scene = make_scenario(name)
                run = simulate(scene, self.controller)
                self.assertEqual(len(run.x), 2 * len(run.samples) + 1)
                self.assertAlmostEqual(run.samples[-1][2], scene.target_speed, delta=0.2)
                if scene.obstacles:
                    self.assertGreater(max(run.d), 3)
                    self.assertLess(abs(run.d[-1]), 0.1)
                    self.assertGreaterEqual(run.gap, 0.3)
                else:
                    self.assertLess(np.sqrt(np.mean(run.d**2)), 0.3)
