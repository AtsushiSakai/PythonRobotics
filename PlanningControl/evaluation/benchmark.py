"""Run deterministic paired trials. Use python -m PlanningControl.evaluation.benchmark."""
import argparse
from dataclasses import asdict, replace
import json
from pathlib import Path
import platform
from time import strftime
import traceback

import numpy as np
import osqp
import scipy

from ..control.mpc import MPC
from ..control.pure_pursuit import PurePursuit
from ..environment.scenarios import SCENARIOS, make_scenario
from ..planner_demo import simulate
from ..planning.frenet_planner import PlannerOptions

CASES = {"nominal": (8, 0), "slower": (7, 0), "faster": (9, 0),
         "right": (8, -0.25), "left": (8, 0.25)}
OBSTACLES = ("static", "slow_car")
ABLATIONS = {"gap_cost": OBSTACLES, "headway_cost": OBSTACLES,
             "predict_motion": ("slow_car",), "fast_settle": ("s_curve",)}
COLUMNS = ("time_s", "lateral_m", "speed_mps", "reference_mps", "steer_rad", "accel_mps2")


def trials(cases):
    for name in SCENARIOS:
        for case in cases:
            yield name, case, "pp", "full"
            yield name, case, "mpc", "full"
            for option, scenes in ABLATIONS.items():
                if name in scenes:
                    yield name, case, "mpc", option


def rms(a):
    return float(np.sqrt(np.mean(np.square(a))))


def metrics(run, scene, controller):
    failures = getattr(controller, "failures", 0)
    issues = list(run.issues)
    if failures:
        issues.append("fallback")
    result = dict(success=not issues, issues=issues, fallbacks=failures,
                  seconds=(len(run.x)-1)*0.05, final_d_m=float(run.d[-1]),
                  gap_m=float(run.gap) if scene.obstacles else None,
                  plan_p95_ms=float(np.percentile(run.plan_ms, 95)),
                  plan_overruns=int(np.sum(np.asarray(run.plan_ms) > 200)))
    if run.samples:
        _, e, v, ref, steer, accel = np.asarray(run.samples).T
        result.update(
            local_rmse_m=rms(e), speed_rmse_mps=rms(v-ref),
            cruise_rmse_mps=rms(v-scene.target_speed),
            road_rmse_m=None if scene.obstacles else rms(run.d),
            jerk_rms=rms(np.diff(accel, prepend=0)/0.1),
            steer_rate_rms=rms(np.diff(steer, prepend=scene.start.steering)/0.1),
            peak_lat_acc=float(np.max(abs(v**2*np.tan(steer)/controller.params.wheelbase))),
            control_p95_ms=float(np.percentile(run.control_ms, 95)),
            control_overruns=int(np.sum(np.asarray(run.control_ms) > 100)))
    return result


def execute(out, name, case, kind, disabled):
    scene = make_scenario(name)
    v, d = CASES[case]
    x, y = scene.road.to_xy(5, d)
    scene = replace(scene, start=replace(scene.start, x=x, y=y, v=v))
    options = PlannerOptions() if disabled == "full" else PlannerOptions(**{disabled: False})
    controller = MPC() if kind == "mpc" else PurePursuit()
    run = simulate(scene, controller, options=options, evaluate=True)
    filename = f"{name}-{case}-{kind}-{disabled}.npz"
    np.savez_compressed(out / filename, x=run.x, y=run.y, yaw=run.yaw, d=run.d,
                        samples=np.asarray(run.samples).reshape(-1, len(COLUMNS)),
                        columns=COLUMNS, plan_ms=run.plan_ms, control_ms=run.control_ms)
    return dict(trace=filename, options=asdict(options), **metrics(run, scene, controller))


def batch(out, cases):
    out.mkdir(parents=True, exist_ok=False)
    jobs = list(trials(cases))
    config = dict(cases={c: CASES[c] for c in cases}, python=platform.python_version(),
                  numpy=np.__version__, scipy=scipy.__version__, osqp=osqp.__version__,
                  count=len(jobs), simulation_dt=0.05, control_dt=0.1, planning_dt=0.2)
    (out / "config.json").write_text(json.dumps(config, indent=2), encoding="utf8")
    with (out / "runs.jsonl").open("w", encoding="utf8") as log:
        for i, job in enumerate(jobs, 1):
            row = dict(zip(("scene", "case", "controller", "disabled"), job))
            try:
                row.update(execute(out, *job))
            except Exception:
                row.update(success=False, issues=["exception"], error=traceback.format_exc())
            print(json.dumps(row, allow_nan=False), file=log, flush=True)
            print(f"{i}/{len(jobs)}", *job, row["issues"] or "OK", flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, help="New output directory")
    parser.add_argument("--quick", action="store_true", help="Use nominal starts only")
    parser.add_argument("--report", type=Path, help="Regenerate reports from an existing run")
    args = parser.parse_args()
    out = args.report or args.out or Path(__file__).parents[1] / "results" / strftime("%Y%m%d-%H%M%S")
    if not args.report:
        batch(out, ["nominal"] if args.quick else CASES)
    from .report import generate
    generate(out)
    print(out)


if __name__ == "__main__":
    main()
