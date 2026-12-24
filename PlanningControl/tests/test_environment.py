import math
import unittest

import numpy as np

from PlanningControl.environment.road import Road
from PlanningControl.environment.obstacle import Obstacle
from PlanningControl.environment.scenarios import SCENARIOS, make_scenario


class TestEnvironment(unittest.TestCase):
    def test_lane_geometry(self):
        road = Road([(0, 0), (0, 20)], lanes=2)
        np.testing.assert_allclose(road.edges, [-1.75, 1.75, 5.25])
        np.testing.assert_allclose(road.to_xy(20, 3.5), [-3.5, 20])
        self.assertTrue(road.contains(-5.25, 10))
        self.assertFalse(road.contains(-5.26, 10))
        self.assertFalse(road.contains(0, -0.1))
        self.assertFalse(road.contains(0, 20.1))
        self.assertTrue(road.contains(0, 20))

    def test_curve_roundtrip(self):
        road = make_scenario("s_curve").road
        self.assertLess(road.curvature.min(), 0)
        self.assertGreater(road.curvature.max(), 0)
        self.assertLessEqual(max(abs(road.curvature)) * 10**2, 3)
        for s in np.linspace(0, road.length, 23):
            for d in (-1.5, 0, 1.5):
                np.testing.assert_allclose(road.project(*road.to_xy(s, d)),
                                           (s, d), atol=1e-5)

    def test_scenarios(self):
        for name in SCENARIOS:
            scene = make_scenario(name)
            road = scene.road
            self.assertTrue(road.contains(scene.start.x, scene.start.y))
            self.assertTrue(road.contains(*road.to_xy(scene.goal_s)))
            self.assertGreaterEqual(road.length - scene.goal_s, 5 * scene.target_speed)
            if scene.obstacles:
                self.assertTrue(road.contains(60, 3.5))
        self.assertEqual(make_scenario("straight").obstacles, ())
        self.assertEqual(make_scenario("s_curve").obstacles, ())

    def test_motion(self):
        slow = make_scenario("slow_car")
        self.assertEqual(slow.obstacles_at(4)[0].x, 56)
        self.assertEqual(slow.obstacles_at(2)[0].x, 48)
        self.assertEqual(slow.obstacles[0].x, 40)
        parked = make_scenario("static")
        self.assertEqual(parked.obstacles_at(5), (Obstacle(60, 0),))
        self.assertAlmostEqual(Obstacle(0, 0, 2, math.pi / 2).at(3).y, 6)

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            Road([(1, 2), (1, 2)])
        with self.assertRaises(ValueError):
            Road([(0, 0), (1, 1)]).reference(-1)
        with self.assertRaises(ValueError):
            make_scenario("unknown")
        with self.assertRaises(ValueError):
            Obstacle(0, 0).at(-1)
