from dataclasses import replace
import math
import unittest
from unittest.mock import patch

import numpy as np

from PlanningControl.control.mpc import MPC
from PlanningControl.environment.scenarios import SCENARIOS, make_scenario
from PlanningControl.planner_demo import simulate
from PlanningControl.planning.frenet_planner import FrenetPlanner


class TestMPC(unittest.TestCase):
    def setUp(self):
        scene = make_scenario("straight")
        self.start = scene.start
        self.path = FrenetPlanner(scene).plan(self.start)
        self.mpc = MPC()

    def test_feedback_and_first_step_limits(self):
        for sign in (-1, 1):
            state = replace(self.start, y=sign, steering=0.01*sign, v=5)
            cmd = self.mpc.solve(state, self.path, applied_acceleration=0.1)
            self.assertEqual(self.mpc.status, "solved")
            self.assertLess(cmd.steering * sign, 0)
            self.assertLessEqual(abs(cmd.steering-state.steering), math.radians(3)+1e-8)
            self.assertGreater(cmd.acceleration, 0.1)
            self.assertLessEqual(cmd.acceleration, 0.5)

    def test_yaw_equivalence_and_brake(self):
        state = replace(self.start, yaw=math.tau, v=12)
        cmd = self.mpc.solve(state, self.path)
        self.assertAlmostEqual(cmd.steering, 0, places=5)
        self.assertLess(cmd.acceleration, 0)
        self.assertEqual(self.mpc.status, "solved")

    def test_failure_paths(self):
        with patch.object(self.mpc, "_optimize", side_effect=ValueError):
            for path, elapsed in [(None, 0), (self.path, 3.9), (self.path, 0)]:
                cmd = self.mpc.solve(self.start, path, elapsed)
                self.assertEqual(cmd.acceleration, -3)
        self.assertEqual(self.mpc.failures, 3)

    def test_rolling(self):
        for name in SCENARIOS:
            with self.subTest(name=name):
                mpc = MPC()
                run = simulate(make_scenario(name), mpc)
                self.assertEqual(mpc.failures, 0)
                self.assertLess(abs(run.d[-1]), 0.1)
                samples = np.array(run.samples)
                self.assertLessEqual(max(abs(np.diff(samples[:, 5]))), 0.40001)
                self.assertLessEqual(max(abs(np.diff(samples[:, 4]))), math.radians(3)+1e-7)
                if name == "s_curve":
                    self.assertLess(np.sqrt(np.mean(run.d**2)), 0.3)
                if name in ("static", "slow_car"):
                    self.assertGreater(max(run.d), 3)
                    self.assertGreaterEqual(run.gap, 0.3)
