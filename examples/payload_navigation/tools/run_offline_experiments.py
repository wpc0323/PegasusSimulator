#!/usr/bin/env python3
"""Run the full comparison matrix on the offline mock dynamics.

Usage (from examples/payload_navigation):
    python tools/run_offline_experiments.py

Outputs (results/offline/):
    offline_results.csv   one row per episode
    offline_report.md     markdown summary tables
    trajectories_*.svg    trajectory plots for payload = 1.0 kg

The mock model is NOT Isaac Sim: it validates the navigation/control logic,
produces preliminary numbers and lets the test-suite run without a GPU.
Final numbers for the report must come from run_experiment.py inside Isaac Sim
on the cloud host (tools/run_in_sim_matrix.sh).
"""
from __future__ import annotations

import csv
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(HERE)
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

from config import GOAL_XY, PAYLOAD_MASSES, PLANNERS, SCENARIOS, START_XY  # noqa: E402
from navigation.runner import run_mock_episode  # noqa: E402
from scenarios import build_scenario  # noqa: E402
from tools.render_svg import render_trajectories_svg  # noqa: E402

CSV_COLUMNS = [
    "scenario", "planner", "payload_mass", "compensate_payload", "status", "success",
    "failure_reason", "time_s", "path_length", "planned_length", "min_clearance",
    "rmse_xy", "rmse_z", "mean_thrust_ratio", "max_thrust_ratio", "mean_accel_cmd",
    "control_effort", "hover_thrust_ratio",
]


def fmt(v, nd=3):
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def main():
    out_dir = os.path.join(PROJECT_DIR, "results", "offline")
    os.makedirs(out_dir, exist_ok=True)

    rows = []
    # main matrix: scenario x planner x payload
    for scenario in SCENARIOS:
        for planner in PLANNERS:
            for mass in PAYLOAD_MASSES:
                summary, _ = run_mock_episode(scenario, planner, payload_mass=mass)
                rows.append(summary)

    # ablation: payload compensation switched off (A*, sparse pillars)
    for mass in (0.5, 1.0, 1.5):
        summary, _ = run_mock_episode(
            "sparse_pillars", "astar", payload_mass=mass, compensate_payload=False
        )
        rows.append(summary)

    # optional overload stress test
    for mass in (2.0,):
        summary, _ = run_mock_episode("sparse_pillars", "astar", payload_mass=mass)
        rows.append(summary)

    with open(os.path.join(out_dir, "offline_results.csv"), "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=CSV_COLUMNS, extrasaction="ignore")
        writer.writeheader()
        for r in rows:
            writer.writerow(r)

    # markdown report
    lines = []
    lines.append("# 离线（mock 动力学）对比实验结果")
    lines.append("")
    lines.append("> 由 `tools/run_offline_experiments.py` 自动生成；mock 模型只用于逻辑验证与预实验，")
    lines.append("> 正式数据以主机上 `run_experiment.py`（Isaac Sim + Pegasus）的输出为准。")
    lines.append("")
    lines.append("## 1. 主实验矩阵（3 场景 × 3 规划器 × 4 负载）")
    lines.append("")
    for scenario in SCENARIOS:
        lines.append(f"### {scenario}")
        lines.append("")
        lines.append("| 负载 (kg) | 规划器 | 状态 | 用时 (s) | 路径长 (m) | 最小净空 (m) | xy RMSE (m) | z RMSE (m) | 平均推力占比 | 最大推力占比 |")
        lines.append("|---:|---|---|---:|---:|---:|---:|---:|---:|---:|")
        for mass in PAYLOAD_MASSES:
            for planner in PLANNERS:
                r = next(
                    x for x in rows
                    if x["scenario"] == scenario and x["planner"] == planner
                    and abs(x["payload_mass"] - mass) < 1e-9 and x["compensate_payload"]
                )
                status = "成功" if r["success"] else f"失败({r['failure_reason']})"
                lines.append(
                    "| {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |".format(
                        fmt(mass, 1), planner, status, fmt(r["time_s"], 1),
                        fmt(r["path_length"], 2), fmt(r["min_clearance"], 2),
                        fmt(r["rmse_xy"], 3), fmt(r["rmse_z"], 3),
                        fmt(r["mean_thrust_ratio"], 3), fmt(r["max_thrust_ratio"], 3),
                    )
                )
        lines.append("")

    lines.append("## 2. 消融：负载补偿关闭（A*，sparse_pillars）")
    lines.append("")
    lines.append("| 负载 (kg) | 补偿 | 状态 | 失败原因 | 用时 (s) | 平均推力占比 |")
    lines.append("|---:|---|---|---|---:|---:|")
    for mass in (0.5, 1.0, 1.5):
        r = next(
            x for x in rows
            if x["scenario"] == "sparse_pillars" and x["planner"] == "astar"
            and abs(x["payload_mass"] - mass) < 1e-9 and not x["compensate_payload"]
        )
        status = "成功" if r["success"] else "失败"
        lines.append(
            f"| {fmt(mass,1)} | 否 | {status} | {r['failure_reason']} | {fmt(r['time_s'],1)} | {fmt(r['mean_thrust_ratio'],3)} |"
        )
    lines.append("")

    lines.append("## 3. 超载压力测试（A*，sparse_pillars，2.0 kg）")
    lines.append("")
    r = next(x for x in rows if x["compensate_payload"] and abs(x["payload_mass"] - 2.0) < 1e-9)
    lines.append(
        "- 状态：{}；用时 {} s；最小净空 {} m；平均推力占比 {}；最大推力占比 {}（=1.000 表示触顶饱和）。".format(
            "成功" if r["success"] else "失败(" + str(r["failure_reason"]) + ")",
            fmt(r["time_s"], 1), fmt(r["min_clearance"], 2),
            fmt(r["mean_thrust_ratio"], 3), fmt(r["max_thrust_ratio"], 3),
        )
    )
    lines.append("")

    with open(os.path.join(out_dir, "offline_report.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    # trajectory SVGs for payload = 1.0 kg
    for scenario in SCENARIOS:
        world = build_scenario(scenario)
        traces = {}
        labels = {}
        for planner in PLANNERS:
            s, mission = run_mock_episode(scenario, planner, payload_mass=1.0)
            traces[planner] = mission.trace
            if s["success"]:
                labels[planner] = f"{planner}: OK, {s['time_s']:.1f} s, clr {s['min_clearance']:.2f} m"
            else:
                labels[planner] = f"{planner}: FAIL ({s['failure_reason']}), {s['time_s']:.1f} s"
        render_trajectories_svg(
            world, traces, labels,
            os.path.join(out_dir, f"trajectories_{scenario}.svg"),
            title=f"{scenario}  (payload 1.0 kg, offline mock)",
        )

    # console summary
    print("scenario            planner   mass  result            t(s)  clr(m)  rmse_xy  thr_mean  thr_max")
    for r in rows:
        status = "OK" if r["success"] else "FAIL:" + str(r["failure_reason"])
        print(
            f"{r['scenario']:<19} {r['planner']:<9} {r['payload_mass']:>4.1f}  {status:<16} "
            f"{r['time_s']:>5.1f}  {r['min_clearance']:>6.2f}  {r['rmse_xy']:>7.3f}  "
            f"{r['mean_thrust_ratio']:>8.3f}  {r['max_thrust_ratio']:>7.3f}"
        )
    print("\nwrote results to", out_dir)


if __name__ == "__main__":
    main()
