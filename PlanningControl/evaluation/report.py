"""Build tabular and visual comparisons from the persisted trial log."""
import csv
import json
from statistics import mean

import matplotlib.pyplot as plt
import numpy as np


LABELS = {"gap_cost": "间距代价", "headway_cost": "终点跟车代价",
          "predict_motion": "动态预测", "fast_settle": "快速纠偏"}


def average(rows, key):
    values = [r[key] for r in rows if r.get(key) is not None]
    return mean(values) if values else None


def paired(rows, disabled):
    """Match by scene and start condition, including failures in denominators."""
    full = {(r["scene"], r["case"]): r for r in rows
            if r["controller"] == "mpc" and r["disabled"] == "full"}
    variants = [r for r in rows if r["disabled"] == disabled and r["controller"] == "mpc"]
    base = [full[r["scene"], r["case"]] for r in variants]
    pairs = [(a, b) for a, b in zip(base, variants) if a["success"] and b["success"]]
    return base, variants, pairs


def delta(pairs, key):
    values = [b[key] - a[key] for a, b in pairs if a.get(key) is not None and b.get(key) is not None]
    return mean(values) if values else None


def fmt(v):
    return "—" if v is None else f"{v:.4f}"


def score(rows):
    return f"{sum(r['success'] for r in rows)}/{len(rows)}"


def plot(groups, out):
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.6))
    fig.subplots_adjust(top=.81, bottom=.10, hspace=.55, wspace=.23)
    fig.text(.085, .93, "Closed-loop evaluation", fontsize=19, weight="bold", color="#17324d")
    fig.text(.085, .87, "Mean of successful trials by scene", color="#425c72")
    metrics = [("cruise_rmse_mps", "Cruise speed RMSE (m/s)"),
               ("jerk_rms", "Longitudinal jerk RMS (m/s³)"),
               ("peak_lat_acc", "Peak lateral acceleration (m/s²)"),
               ("control_p95_ms", "Controller P95 (ms)")]
    scenes = list(dict.fromkeys(s for s, _ in groups))
    x = np.arange(len(scenes))
    for ax, (key, title) in zip(axes.flat, metrics):
        for i, (kind, label, color) in enumerate([("pp", "Pure Pursuit + P", "#3972aa"),
                                                 ("mpc", "MPC", "#008772")]):
            heights = [average([r for r in groups[s, kind] if r["success"]], key) for s in scenes]
            bars = ax.bar(x + (i-.5)*.36, [np.nan if v is None else v for v in heights],
                          width=.34, color=color, label=label)
            ax.bar_label(bars, fmt="%.2f", padding=2, fontsize=8)
        ax.set_xticks(x, [s.replace("_", " ").title() for s in scenes])
        ax.set_title(title, loc="left", fontsize=11)
        ax.margins(y=.24)
        ax.spines[["top", "right"]].set_visible(False)
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="upper right", ncol=2,
               bbox_to_anchor=(.93, .97), frameon=False)
    fig.savefig(out / "comparison.png", dpi=130)
    plt.close(fig)


def generate(out):
    rows = [json.loads(line) for line in (out / "runs.jsonl").read_text(encoding="utf8").splitlines()]
    config = json.loads((out / "config.json").read_text(encoding="utf8"))
    ids = {(r["scene"], r["case"], r["controller"], r["disabled"]) for r in rows}
    if len(ids) != len(rows) or len(rows) != config["count"]:
        raise ValueError("Incomplete or duplicate trials")
    with (out / "runs.csv").open("w", newline="", encoding="utf-8-sig") as f:
        columns = list(dict.fromkeys(k for r in rows for k in r if k != "options"))
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)

    groups = {}
    for r in rows:
        if r["disabled"] == "full":
            groups.setdefault((r["scene"], r["controller"]), []).append(r)
    plot(groups, out)
    lines = ["# 闭环仿真性能与消融实验", "",
             f"共 {len(rows)} 次运行，每个场景 {len(config['cases'])} 组起始条件。"
             "成功要求到达目标、通过边界与间距检查且没有触发控制器降级。", "",
             "![控制器对比](comparison.png)", "",
             "## 完整配置", "",
             "各栏为成功运行的等权平均，耗时先逐次取 P95。间距列为所有成功运行的最小值。"
             "横向误差相对道路中心线，换道场景不统计。车速误差相对 10 m/s 巡航目标，包含加速阶段。", "",
             "|场景|控制器|成功|横向 RMSE (m)|车速 RMSE (m/s)|Jerk RMS (m/s³)|最小间距 (m)|规划 P95 (ms)|控制 P95 (ms)|",
             "|---|---|---|---|---|---|---|---|---|"]
    for (scene, kind), group in groups.items():
        good = [r for r in group if r["success"]]
        gap = min((r["gap_m"] for r in good if r["gap_m"] is not None), default=None)
        values = [average(good, k) for k in ("road_rmse_m", "cruise_rmse_mps", "jerk_rms")]
        values += [gap, average(good, "plan_p95_ms"), average(good, "control_p95_ms")]
        lines.append(f"|{scene}|{kind.upper()}|{score(group)}|" + "|".join(map(fmt, values)) + "|")
    lines.extend(["", "## 完整配置总体表现", "",
                  "每个成功工况等权。超时次数包含所有运行，规划和控制预算分别为 200 和 100 ms。", "",
                  "|控制器|成功|车速 RMSE (m/s)|纵向 Jerk RMS (m/s³)|转角速率 RMS (rad/s)|规划超时|控制超时|",
                  "|---|---|---|---|---|---|---|"])
    for kind in ("pp", "mpc"):
        group = [r for r in rows if r["controller"] == kind and r["disabled"] == "full"]
        good = [r for r in group if r["success"]]
        values = [fmt(average(good, k)) for k in ("cruise_rmse_mps", "jerk_rms", "steer_rate_rms")]
        values.extend(str(sum(r.get(k, 0) for r in group)) for k in ("plan_overruns", "control_overruns"))
        lines.append(f"|{kind.upper()}|{score(group)}|" + "|".join(values) + "|")
    lines.extend(["", "## MPC 单因素消融", "",
                  "差值为关闭该项后减去完整配置，只统计双方都成功的配对。"
                  "间距增加为改善，Jerk 和误差降低为改善。破折号表示无适用数据。", "",
                  "|关闭项|完整成功|关闭后成功|配对数|间距变化 (m)|Jerk RMS 变化 (m/s³)|横向 RMSE 变化 (m)|",
                  "|---|---|---|---|---|---|---|"])
    for key, label in LABELS.items():
        base, variant, pairs = paired(rows, key)
        changes = [fmt(delta(pairs, k)) for k in ("gap_m", "jerk_rms", "road_rmse_m")]
        lines.append(f"|{label}|{score(base)}|{score(variant)}|{len(pairs)}|" + "|".join(changes) + "|")
    lines.extend(["", "## 未通过的运行", ""])
    failures = [r for r in rows if not r["success"]]
    for r in failures:
        lines.append(f"- {r['scene']} / {r['case']} / {r['controller']} / {r['disabled']}  "
                     + ", ".join(r["issues"]))
    if not failures:
        lines.append("全部通过。")
    lines.extend(["", "这些结果来自确定性仿真。相同初始工况下，两种控制器会影响各自的下一次规划，"
                  "结果代表整体闭环表现。耗时受本机负载影响。", "",
                  "[逐次数据](runs.csv) · [配置](config.json) · [原始日志](runs.jsonl)"])
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf8")
