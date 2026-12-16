#!/usr/bin/env python3
"""Aggregate in-sim episode JSON files (results/episodes/sim_*.json) into CSV + Markdown."""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os

COLUMNS = [
    "scenario", "planner", "payload_mass", "compensate_payload", "status", "success",
    "failure_reason", "time_s", "path_length", "min_clearance", "final_distance_xy",
    "rmse_xy", "rmse_z", "mean_thrust_ratio", "max_thrust_ratio", "mean_accel_cmd",
    "control_effort", "hover_thrust_ratio",
]


def fmt(v, nd=2):
    if v is None:
        return "-"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--in-dir", default=os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "results", "episodes"))
    args = ap.parse_args()

    rows = []
    for path in sorted(glob.glob(os.path.join(args.in_dir, "sim_*.json"))):
        with open(path, encoding="utf-8") as f:
            rows.append(json.load(f))
    if not rows:
        print("no sim_*.json files found in", args.in_dir)
        return
    rows.sort(key=lambda r: (r.get("scenario", ""), r.get("planner", ""), r.get("payload_mass", 0.0), r.get("compensate_payload", True)))

    csv_path = os.path.join(args.in_dir, "in_sim_results.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)

    lines = ["# Isaac Sim（Pegasus）在线实验结果", "",
             "| 场景 | 规划器 | 负载(kg) | 补偿 | 状态 | 原因 | 用时(s) | 路径长(m) | 最小净空(m) | xy RMSE(m) | 平均推力占比 | 最大推力占比 |",
             "|---|---|---:|---|---|---|---:|---:|---:|---:|---:|---:|"]
    for r in rows:
        lines.append("| {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {} |".format(
            r.get("scenario"), r.get("planner"), fmt(r.get("payload_mass"), 1),
            fmt(r.get("compensate_payload")), r.get("status"), r.get("failure_reason") or "-",
            fmt(r.get("time_s"), 1), fmt(r.get("path_length")), fmt(r.get("min_clearance")),
            fmt(r.get("rmse_xy"), 3), fmt(r.get("mean_thrust_ratio"), 3), fmt(r.get("max_thrust_ratio"), 3),
        ))
    md_path = os.path.join(args.in_dir, "in_sim_report.md")
    with open(md_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("read %d episodes -> %s, %s" % (len(rows), csv_path, md_path))


if __name__ == "__main__":
    main()
