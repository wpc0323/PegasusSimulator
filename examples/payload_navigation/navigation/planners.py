"""Obstacle-avoidance planners producing position/velocity references (2D).

All planners share one interface:
    reset(world, start_xy, goal_xy)
    reference(pos_xy, vel_xy, t) -> PlanarReference

* StraightPlanner : no avoidance (baseline, aims directly at the goal)
* APFPlanner      : reactive artificial potential field with vortex term
* AStarPlanner    : global grid A* + line-of-sight shortcut + carrot following
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from config import PLANNER_PARAMS


@dataclass
class PlanarReference:
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    ax: float = 0.0
    ay: float = 0.0


class BasePlanner:
    name = "base"

    def __init__(self, world=None, start_xy=(0.0, 0.0), goal_xy=(1.0, 0.0), **params):
        self.world = world
        self.start_xy = tuple(start_xy)
        self.goal_xy = tuple(goal_xy)
        self._params = dict(params)

    def _build(self) -> None:
        pass

    def reference(self, pos, vel, t: float) -> PlanarReference:  # pragma: no cover
        raise NotImplementedError

    def info(self) -> dict:
        return {}


class StraightPlanner(BasePlanner):
    """Baseline: fly straight to the goal, ignore obstacles."""
    name = "straight"

    def reference(self, pos, vel, t: float) -> PlanarReference:
        return PlanarReference(self.goal_xy[0], self.goal_xy[1])


class APFPlanner(BasePlanner):
    """Reactive artificial potential field.

    The attractive term is proportional to the goal vector, the repulsive term
    grows as the robot approaches an obstacle surface and includes a tangential
    (vortex) component to break symmetric deadlocks.  The resulting velocity
    command is converted into a short-horizon look-ahead position reference.
    """
    name = "apf"

    def __init__(self, world=None, start_xy=(0.0, 0.0), goal_xy=(1.0, 0.0), **params):
        cfg = dict(PLANNER_PARAMS["apf"])
        cfg.update(params)
        super().__init__(world, start_xy, goal_xy, **params)
        self.k_att = cfg["k_att"]
        self.v_max = cfg["v_max"]
        self.d0 = cfg["d0"]
        self.k_rep = cfg["k_rep"]
        self.k_tan = cfg["k_tan"]
        self.lookahead = cfg["lookahead"]
        self.last_command = (0.0, 0.0)
        self.last_repulsive_mag = 0.0
        self.deadlock = False

    def reference(self, pos, vel, t: float) -> PlanarReference:
        px, py = pos[0], pos[1]
        gx, gy = self.goal_xy
        dx, dy = gx - px, gy - py
        dg = math.hypot(dx, dy)
        if dg <= 1e-3:
            self.last_command = (0.0, 0.0)
            return PlanarReference(gx, gy)

        # attractive velocity, capped at v_max
        vax, vay = dx * self.k_att, dy * self.k_att
        n = math.hypot(vax, vay)
        if n > self.v_max:
            vax, vay = vax / n * self.v_max, vay / n * self.v_max

        rx = ry = 0.0
        max_rep = 0.0
        if self.world is not None:
            for obs in self.world.obstacles:
                d = obs.surface_distance(px, py) - self.world.robot_radius
                if d >= self.d0:
                    continue
                cp = obs.closest_point(px, py)
                ox, oy = px - cp[0], py - cp[1]
                on = math.hypot(ox, oy)
                if on < 1e-6:
                    ox, oy = px - obs.x, py - obs.y
                    on = math.hypot(ox, oy) or 1.0
                ux, uy = ox / on, oy / on
                dc = max(d, 0.02)
                mag = self.k_rep * (1.0 / dc - 1.0 / self.d0)
                mag = min(mag, 2.5 * self.v_max)
                # tangential (vortex) component, direction chosen toward the goal
                tx, ty = -uy, ux
                if tx * dx + ty * dy < 0.0:
                    tx, ty = -tx, -ty
                rx += mag * (ux + self.k_tan * tx)
                ry += mag * (uy + self.k_tan * ty)
                max_rep = max(max_rep, mag)

        vx, vy = vax + rx, vay + ry
        n = math.hypot(vx, vy)
        if n > self.v_max:
            vx, vy = vx / n * self.v_max, vy / n * self.v_max

        self.last_command = (vx, vy)
        self.last_repulsive_mag = max_rep
        self.deadlock = dg > 0.5 and math.hypot(vx, vy) < 0.05

        la = self.lookahead
        return PlanarReference(px + vx * la, py + vy * la, vx, vy)

    def info(self) -> dict:
        return {
            "deadlock": self.deadlock,
            "last_command": self.last_command,
            "last_repulsive_mag": self.last_repulsive_mag,
        }


class AStarPlanner(BasePlanner):
    """Global A* on an occupancy grid, shortcut smoothing, carrot following."""
    name = "astar"

    def __init__(self, world=None, start_xy=(0.0, 0.0), goal_xy=(1.0, 0.0), **params):
        cfg = dict(PLANNER_PARAMS["astar"])
        cfg.update(params)
        super().__init__(world, start_xy, goal_xy, **params)
        self.grid_res = float(cfg["grid_res"])
        self.margin = float(cfg["margin"])
        self.lookahead = float(cfg["lookahead"])
        self.path: List[Tuple[float, float]] = []
        self.expanded = 0
        self._seg = 0
        self._s = 0.0
        self._cum: List[float] = []
        if self.world is not None:
            self._build()
            self._prepare_tracking()

    def _prepare_tracking(self) -> None:
        self._seg = 0
        self._s = 0.0
        self._cum = [0.0]
        for i in range(len(self.path) - 1):
            self._cum.append(
                self._cum[-1]
                + math.hypot(
                    self.path[i + 1][0] - self.path[i][0],
                    self.path[i + 1][1] - self.path[i][1],
                )
            )

    # -- planning ----------------------------------------------------------
    def _build(self) -> None:
        w = self.world
        res = self.grid_res
        x0, x1, y0, y1 = w.bounds
        nx = int(round((x1 - x0) / res)) + 1
        ny = int(round((y1 - y0) / res)) + 1
        margin = self.margin

        def cell_xy(i, j):
            return (x0 + i * res, y0 + j * res)

        def cell_of(x, y):
            i = min(max(int(round((x - x0) / res)), 0), nx - 1)
            j = min(max(int(round((y - y0) / res)), 0), ny - 1)
            return (i, j)

        walk_cache = {}

        def walkable(i, j):
            if i < 0 or i >= nx or j < 0 or j >= ny:
                return False
            key = (i, j)
            val = walk_cache.get(key)
            if val is None:
                val = w.clearance(*cell_xy(i, j)) >= margin
                walk_cache[key] = val
            return val

        start_cell = cell_of(*self.start_xy)
        goal_cell = cell_of(*self.goal_xy)
        forced = {start_cell, goal_cell}

        def free(i, j):
            return (i, j) in forced or walkable(i, j)

        sqrt2 = math.sqrt(2.0)
        octile = lambda a, b: (abs(a[0] - b[0]) + abs(a[1] - b[1])) + (sqrt2 - 2.0) * min(abs(a[0] - b[0]), abs(a[1] - b[1]))

        g_score = {start_cell: 0.0}
        came_from = {}
        heap = [(octile(start_cell, goal_cell), 0.0, start_cell)]
        closed = set()
        expanded = 0
        reached = False
        neighbors = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]
        while heap:
            _, g_cur, cur = heapq.heappop(heap)
            if cur in closed:
                continue
            closed.add(cur)
            expanded += 1
            if cur == goal_cell:
                reached = True
                break
            ci, cj = cur
            for di, dj in neighbors:
                ni, nj = ci + di, cj + dj
                if not free(ni, nj):
                    continue
                if di != 0 and dj != 0:
                    # no corner cutting through inflated cells
                    if not (walkable(ci + di, cj) or (ci + di, cj) in forced):
                        continue
                    if not (walkable(ci, cj + dj) or (ci, cj + dj) in forced):
                        continue
                    step = sqrt2
                else:
                    step = 1.0
                ng = g_cur + step
                nxt = (ni, nj)
                if ng < g_score.get(nxt, float("inf")):
                    g_score[nxt] = ng
                    came_from[nxt] = cur
                    heapq.heappush(heap, (ng + octile(nxt, goal_cell), ng, nxt))

        self.expanded = expanded
        if not reached:
            # No feasible path found: fall back to a straight reference so the
            # episode still terminates instead of crashing.
            self.path = [tuple(self.start_xy), tuple(self.goal_xy)]
            self.feasible = False
            return

        cells = []
        cur = goal_cell
        cells.append(cur)
        while cur != start_cell:
            cur = came_from[cur]
            cells.append(cur)
        cells.reverse()
        pts = [tuple(self.start_xy)]
        for (i, j) in cells[1:-1]:
            pts.append(cell_xy(i, j))
        pts.append(tuple(self.goal_xy))
        self.path = self._smooth(pts)
        self.feasible = True

    def _smooth(self, pts):
        """Greedy line-of-sight shortcutting preserving the clearance margin."""
        margin = self.margin - 0.02
        out = [pts[0]]
        anchor = 0
        n = len(pts)
        while anchor < n - 1:
            j = n - 1
            while j > anchor + 1:
                if self.world.min_clearance_along(
                    pts[anchor][0], pts[anchor][1], pts[j][0], pts[j][1], step=0.08
                ) >= margin:
                    break
                j -= 1
            out.append(pts[j])
            anchor = j
        return out

    # -- online reference --------------------------------------------------
    def _point_at(self, s: float) -> Tuple[float, float]:
        """Interpolate the path at arclength s."""
        path, cum = self.path, self._cum
        if s <= 0.0:
            return path[0]
        if s >= cum[-1]:
            return path[-1]
        # find segment containing s (linear scan; paths are short)
        for k in range(len(path) - 1):
            if cum[k] <= s <= cum[k + 1]:
                seg_len = cum[k + 1] - cum[k]
                if seg_len <= 1e-9:
                    return path[k + 1]
                t = (s - cum[k]) / seg_len
                return (
                    path[k][0] + (path[k + 1][0] - path[k][0]) * t,
                    path[k][1] + (path[k + 1][1] - path[k][1]) * t,
                )
        return path[-1]

    def reference(self, pos, vel, t: float) -> PlanarReference:
        path = self.path
        px, py = pos[0], pos[1]
        gx, gy = self.goal_xy
        if math.hypot(gx - px, gy - py) <= self.lookahead:
            return PlanarReference(gx, gy)

        n = len(path)
        if n < 2:
            return PlanarReference(gx, gy)

        # 1) project the robot onto the path polyline (search a window of segments)
        best_d = float("inf")
        best_seg = self._seg
        best_s = self._s
        hi = min(n - 2, self._seg + 3)
        for k in range(self._seg, hi + 1):
            ax, ay = path[k]
            bx, by = path[k + 1]
            vx, vy = bx - ax, by - ay
            l2 = vx * vx + vy * vy
            if l2 <= 1e-12:
                continue
            tc = ((px - ax) * vx + (py - ay) * vy) / l2
            tc = 0.0 if tc < 0.0 else (1.0 if tc > 1.0 else tc)
            qx, qy = ax + tc * vx, ay + tc * vy
            d = math.hypot(px - qx, py - qy)
            if d < best_d:
                best_d = d
                best_seg = k
                best_s = self._cum[k] + tc * math.sqrt(l2)
        self._seg = best_seg
        self._s = max(self._s, best_s)

        # 2) pure-pursuit carrot at arclength s + lookahead
        target_s = min(self._s + self.lookahead, self._cum[-1])
        cx, cy = self._point_at(target_s)
        return PlanarReference(cx, cy)

    def info(self) -> dict:
        length = self._cum[-1] if self._cum else 0.0
        return {
            "path": [list(p) for p in self.path],
            "planned_length": length,
            "expanded_nodes": self.expanded,
            "feasible": getattr(self, "feasible", False),
        }


def make_planner(name: str, world, start_xy, goal_xy) -> BasePlanner:
    if name == "straight":
        return StraightPlanner(world, start_xy, goal_xy)
    if name == "apf":
        return APFPlanner(world, start_xy, goal_xy)
    if name == "astar":
        return AStarPlanner(world, start_xy, goal_xy)
    raise ValueError("unknown planner: %r" % (name,))
