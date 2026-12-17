"""Episode-level metrics computed from a Mission trace."""
from __future__ import annotations

import math


def _safe_div(a, b):
    return a / b if b not in (0, 0.0, None) else None


def summarize_trace(trace, start_xy, goal_xy, elapsed: float, goal_time=None) -> dict:
    n = len(trace)
    if n == 0:
        return {
            "time_s": 0.0,
            "path_length": 0.0,
            "straight_distance": math.hypot(goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1]),
            "path_stretch": None,
            "min_clearance": None,
            "final_distance_xy": None,
            "rmse_xy": None,
            "rmse_z": None,
            "rmse_3d": None,
            "max_speed_3d": None,
            "mean_thrust_ratio": None,
            "max_thrust_ratio": None,
            "mean_accel_cmd": None,
            "control_effort": None,
        }

    path_length = 0.0
    for i in range(1, n):
        path_length += math.hypot(
            trace[i]["x"] - trace[i - 1]["x"], trace[i]["y"] - trace[i - 1]["y"]
        )
    straight = math.hypot(goal_xy[0] - start_xy[0], goal_xy[1] - start_xy[1])

    min_clearance = min(e["clearance"] for e in trace)
    last = trace[-1]
    final_distance = math.hypot(last["x"] - goal_xy[0], last["y"] - goal_xy[1])

    se_xy = se_z = se_3d = 0.0
    max_speed = 0.0
    trs, acs = [], []
    for e in trace:
        ex = e["x"] - e["rx"]
        ey = e["y"] - e["ry"]
        ez = e["z"] - e["rz"]
        se_xy += ex * ex + ey * ey
        se_z += ez * ez
        se_3d += ex * ex + ey * ey + ez * ez
        sp = math.sqrt(e["vx"] ** 2 + e["vy"] ** 2 + e["vz"] ** 2)
        if sp > max_speed:
            max_speed = sp
        if e.get("tr") is not None:
            trs.append(e["tr"])
        if e.get("ac") is not None:
            acs.append(e["ac"])

    return {
        "time_s": float(goal_time if goal_time is not None else elapsed),
        "elapsed_s": float(elapsed),
        "path_length": path_length,
        "straight_distance": straight,
        "path_stretch": _safe_div(path_length, straight),
        "min_clearance": min_clearance,
        "final_distance_xy": final_distance,
        "rmse_xy": math.sqrt(se_xy / n),
        "rmse_z": math.sqrt(se_z / n),
        "rmse_3d": math.sqrt(se_3d / n),
        "max_speed_3d": max_speed,
        "mean_thrust_ratio": (sum(trs) / len(trs)) if trs else None,
        "max_thrust_ratio": max(trs) if trs else None,
        "mean_accel_cmd": (sum(acs) / len(acs)) if acs else None,
        "control_effort": (sum(a * a for a in acs) / len(acs)) if acs else None,
    }
