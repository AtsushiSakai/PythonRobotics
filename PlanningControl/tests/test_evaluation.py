import unittest
from dataclasses import replace
from tempfile import TemporaryDirectory
from pathlib import Path
import json

import numpy as np

from PlanningControl.evaluation.benchmark import CASES, trials, metrics, execute
from PlanningControl.evaluation.report import generate, paired, delta
from PlanningControl.environment.obstacle import Obstacle
from PlanningControl.environment.scenarios import make_scenario
from PlanningControl.planner_demo import simulate
from PlanningControl.control.pure_pursuit import PurePursuit


class TestEvaluation(unittest.TestCase):
    def test_design(self):
        jobs = set(trials(CASES))
        self.assertEqual(len(jobs), 70)
        self.assertEqual(len(list(trials(["nominal"]))), 14)
        for scene, case, kind, option in jobs:
            self.assertIn((scene, case, "mpc", "full"), jobs)
            if option != "full":
                self.assertEqual(kind, "mpc")

    def test_no_plan_at_start(self):
        scene = replace(make_scenario("straight"), obstacles=(Obstacle(6, 0),))
        controller = PurePursuit()
        result = metrics(simulate(scene, controller, evaluate=True), scene, controller)
        self.assertFalse(result["success"])
        self.assertIn("overlap", result["issues"])
        self.assertEqual(result["seconds"], 0)
        self.assertNotIn("speed_rmse_mps", result)

    def test_pairing_skips_failures(self):
        rows = [dict(controller="mpc", scene="static", case=case, disabled=option,
                     success=ok, gap_m=gap) for case, option, ok, gap in (
                         ("left", "full", True, 1), ("right", "full", True, 2),
                         ("right", "gap_cost", False, 0), ("left", "gap_cost", True, .5))]
        base, variant, pairs = paired(rows, "gap_cost")
        self.assertEqual((len(base), len(variant), len(pairs)), (2, 2, 1))
        self.assertEqual(delta(pairs, "gap_m"), -.5)
        self.assertIsNone(delta([], "gap_m"))

    def test_trace(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)
            row = execute(out, "straight", "nominal", "pp", "full")
            self.assertTrue(row["success"])
            with np.load(out / row["trace"]) as trace:
                self.assertEqual(len(trace["x"]), 2 * len(trace["samples"]) + 1)
                accel = trace["samples"][:, 5]
                jerk = np.diff(accel, prepend=0) / .1
                self.assertAlmostEqual(np.mean(jerk**2), row["jerk_rms"]**2)

    def test_partial_report_rejected(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)
            (out / "config.json").write_text(json.dumps({"count": 14}))
            (out / "runs.jsonl").write_text("")
            with self.assertRaises(ValueError):
                generate(out)
