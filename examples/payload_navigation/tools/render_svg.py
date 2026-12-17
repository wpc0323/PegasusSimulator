"""Tiny dependency-free SVG renderer for trajectories (for the report)."""
from __future__ import annotations

import math

PLANNER_COLORS = {
    "straight": "#8a8f98",
    "apf": "#e08a1e",
    "astar": "#2f6fb0",
}
PLANNER_LABELS = {
    "straight": "Straight (no avoidance)",
    "apf": "APF (reactive)",
    "astar": "A* + pure pursuit",
}


def render_trajectories_svg(world, traces_by_planner, labels_by_planner, out_path, title=""):
    min_x, max_x, min_y, max_y = world.bounds
    W, H = 820, 540
    pad_l, pad_r, pad_t, pad_b = 40, 300, 50, 40
    s = min((W - pad_l - pad_r) / (max_x - min_x), (H - pad_t - pad_b) / (max_y - min_y))
    plot_w = (max_x - min_x) * s
    left = pad_l
    top = pad_t

    def X(x):
        return left + (x - min_x) * s

    def Y(y):
        return top + (max_y - y) * s

    out = []
    out.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="Segoe UI, Arial, sans-serif">'
    )
    out.append(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
    if title:
        out.append(f'<text x="{pad_l}" y="30" font-size="17" font-weight="600" fill="#222">{title}</text>')

    # arena
    out.append(
        f'<rect x="{X(min_x):.1f}" y="{Y(max_y):.1f}" width="{plot_w:.1f}" height="{(max_y-min_y)*s:.1f}" '
        f'fill="#fafafa" stroke="#999" stroke-width="1.2"/>'
    )
    # grid every 1 m
    for gx in range(int(math.ceil(min_x)), int(math.floor(max_x)) + 1):
        out.append(
            f'<line x1="{X(gx):.1f}" y1="{Y(max_y):.1f}" x2="{X(gx):.1f}" y2="{Y(min_y):.1f}" stroke="#eee" stroke-width="1"/>'
        )
        out.append(f'<text x="{X(gx):.1f}" y="{Y(min_y)+14:.1f}" font-size="9" fill="#888" text-anchor="middle">{gx}</text>')
    for gy in range(int(math.ceil(min_y)), int(math.floor(max_y)) + 1):
        out.append(
            f'<line x1="{X(min_x):.1f}" y1="{Y(gy):.1f}" x2="{X(max_x):.1f}" y2="{Y(gy):.1f}" stroke="#eee" stroke-width="1"/>'
        )
        out.append(f'<text x="{X(min_x)-6:.1f}" y="{Y(gy)+3:.1f}" font-size="9" fill="#888" text-anchor="end">{gy}</text>')

    # obstacles
    for obs in world.obstacles:
        if obs.kind == "circle":
            out.append(
                f'<circle cx="{X(obs.x):.1f}" cy="{Y(obs.y):.1f}" r="{obs.radius*s:.1f}" fill="#d9534f" fill-opacity="0.55" stroke="#a52a26" stroke-width="1.2"/>'
            )
        else:
            x0 = X(obs.x - obs.hx)
            y0 = Y(obs.y + obs.hy)
            out.append(
                f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{2*obs.hx*s:.1f}" height="{2*obs.hy*s:.1f}" fill="#d9534f" fill-opacity="0.55" stroke="#a52a26" stroke-width="1.2"/>'
            )

    # start / goal
    sx, sy = 0.8, 0.0
    gx, gy = 9.2, 0.0
    out.append(f'<circle cx="{X(sx):.1f}" cy="{Y(sy):.1f}" r="6" fill="#2e9e4f" stroke="#1d6b36" stroke-width="1.2"/>')
    out.append(f'<text x="{X(sx):.1f}" y="{Y(sy)+20:.1f}" font-size="11" fill="#1d6b36" text-anchor="middle">start</text>')
    out.append(f'<rect x="{X(gx)-6:.1f}" y="{Y(gy)-6:.1f}" width="12" height="12" fill="#2f6fb0" stroke="#1c4570" stroke-width="1.2"/>')
    out.append(f'<text x="{X(gx):.1f}" y="{Y(gy)+20:.1f}" font-size="11" fill="#1c4570" text-anchor="middle">goal</text>')

    # traces
    ly = 70
    for planner_name in ("straight", "apf", "astar"):
        trace = traces_by_planner.get(planner_name)
        if not trace:
            continue
        color = PLANNER_COLORS[planner_name]
        pts = " ".join(f"{X(e['x']):.1f},{Y(e['y']):.1f}" for e in trace)
        out.append(f'<polyline points="{pts}" fill="none" stroke="{color}" stroke-width="2.4" stroke-linejoin="round" stroke-linecap="round"/>')
        # legend entry
        out.append(f'<line x1="{W-290}" y1="{ly}" x2="{W-262}" y2="{ly}" stroke="{color}" stroke-width="3"/>')
        label = labels_by_planner.get(planner_name, PLANNER_LABELS[planner_name])
        out.append(f'<text x="{W-255}" y="{ly+4}" font-size="12" fill="#222">{label}</text>')
        ly += 26

    out.append("</svg>")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(out))
