import math
import unittest

import numpy as np

from PlanningControl.environment.scenarios import make_scenario
from PlanningControl.vehicle.bicycle_model import (
    BicycleModel, ControlCommand, VehicleParams, VehicleState,
)


class TestVehicle(unittest.TestCase):
    def test_straight(self):
        start = make_scenario("straight").start
        car = BicycleModel(start)
        end = car.update(ControlCommand(10, 0), 1)
        self.assertAlmostEqual(end.x, 14)
        self.assertEqual(end.v, 10)
        self.assertEqual(start.v, 8)

    def test_stop_and_speed_limit(self):
        car = BicycleModel(VehicleState(0, 0, 0, 1.5))
        car.update(ControlCommand(-10, 0), 1)
        self.assertAlmostEqual(car.state.x, 0.375)
        self.assertEqual(car.state.v, 0)
        self.assertEqual(car.applied.acceleration, -1.5)
        car.update(ControlCommand(-10, 0))
        self.assertAlmostEqual(car.state.x, 0.375)
        car.update(ControlCommand(2, 0), 8)
        self.assertEqual(car.state.v, 15)
        self.assertAlmostEqual(car.state.x, 0.375 + 56.25 + 7.5)

    def test_quarter_circle(self):
        for side in (-1, 1):
            delta = math.atan(side * 2.5 / 10)
            car = BicycleModel(VehicleState(0, 0, 0, 5, delta))
            for _ in range(100):
                s = car.update(ControlCommand(0, delta), math.pi / 100)
            np.testing.assert_allclose((s.x, s.y, s.yaw),
                                       (10, side * 10, side * math.pi / 2))
            self.assertAlmostEqual(car.lateral_acceleration, side * 2.5)

    def test_steering_limits(self):
        car = BicycleModel(VehicleState(0, 0, 0, 0))
        for i in range(30):
            s = car.update(ControlCommand(0, 1))
            self.assertAlmostEqual(math.degrees(s.steering), min(35, 1.5 * (i+1)))
        s = car.update(ControlCommand(0, -1))
        self.assertAlmostEqual(math.degrees(s.steering), 33.5)
        self.assertEqual(s.yaw, 0)

    def test_footprint(self):
        car = BicycleModel(VehicleState(5, 1, math.pi / 2, 0))
        np.testing.assert_allclose(car.footprint(),
                                   [[4, 4.5], [4, 0], [6, 0], [6, 4.5]], atol=1e-12)

    def test_invalid(self):
        with self.assertRaises(ValueError):
            VehicleParams(wheelbase=5)
        with self.assertRaises(ValueError):
            BicycleModel(VehicleState(0, 0, 0, -1))
        car = BicycleModel(make_scenario("static").start)
        for dt in (0, -1, math.nan):
            with self.assertRaises(ValueError):
                car.update(ControlCommand(0, 0), dt)
        with self.assertRaises(ValueError):
            car.update(ControlCommand(0, math.inf))
