"""Build the obstacle course inside an Isaac Sim stage (pure USD primitives).

No external assets are downloaded: pillars are UsdGeom.Cylinder prims, walls /
shelves are scaled UsdGeom.Cube prims, all with UsdPhysics.CollisionAPI so the
PhysX solver treats them as static colliders.  Start / goal markers are visual
only (no collision API) and sit 5 mm above the ground plane.
"""
from __future__ import annotations

import math
import os

import carb
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from config import GOAL_XY, START_XY, payload_visual_dims
from scenarios import build_scenario as build_world2d

_OBSTACLE_ROOT = "/World/Obstacles"
_MARKER_ROOT = "/World/Markers"
_DECOR_ROOT = "/World/Decor"
_SIMREADY_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets", "simready"
)


def _ensure_scope(stage, path: str):
    prim = stage.GetPrimAtPath(path)
    if not prim.IsValid():
        UsdGeom.Scope.Define(stage, path)
    return path


def _set_color(prim, rgb):
    try:
        UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(float(rgb[0]), float(rgb[1]), float(rgb[2]))])
    except Exception as exc:  # visual only
        carb.log_warn("scene_builder: could not set display color: %s" % exc)


def _add_circle(stage, obs):
    prim_path = "%s/%s" % (_OBSTACLE_ROOT, obs.name or "pillar")
    cyl = UsdGeom.Cylinder.Define(stage, prim_path)
    cyl.CreateAxisAttr("Z")
    cyl.CreateRadiusAttr(float(obs.radius))
    cyl.CreateHeightAttr(float(obs.height))
    UsdGeom.Xformable(cyl.GetPrim()).AddTranslateOp().Set(
        Gf.Vec3d(float(obs.x), float(obs.y), float(obs.height) * 0.5)
    )
    _set_color(cyl.GetPrim(), (0.72, 0.20, 0.18))
    UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return prim_path


def _add_box(stage, obs):
    prim_path = "%s/%s" % (_OBSTACLE_ROOT, obs.name or "box")
    cube = UsdGeom.Cube.Define(stage, prim_path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube.GetPrim())
    xf.AddTranslateOp().Set(Gf.Vec3d(float(obs.x), float(obs.y), float(obs.height) * 0.5))
    xf.AddScaleOp().Set(Gf.Vec3f(float(obs.hx) * 2.0, float(obs.hy) * 2.0, float(obs.height)))
    _set_color(cube.GetPrim(), (0.72, 0.48, 0.20))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return prim_path


def _add_marker(stage, name: str, x: float, y: float, radius: float, rgb):
    prim_path = "%s/%s" % (_MARKER_ROOT, name)
    cyl = UsdGeom.Cylinder.Define(stage, prim_path)
    cyl.CreateAxisAttr("Z")
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(0.01)
    UsdGeom.Xformable(cyl.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), 0.005))
    _set_color(cyl.GetPrim(), rgb)


def _disable_physics_under(prim) -> None:
    """Best-effort: strip physics APIs from a referenced decoration asset.

    Ground props are decorative (they sit outside the flight corridor), but we
    still try to remove rigid-body / collision APIs so they cannot surprise
    the simulation.  Failures are ignored because the props are placed clear
    of the planned path anyway.
    """
    try:
        for p in Usd.PrimRange(prim):
            for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.CollisionAPI, UsdPhysics.MassAPI):
                try:
                    if p.HasAPI(api):
                        p.RemoveAPI(api)
                except Exception:
                    pass
    except Exception as exc:
        carb.log_warn("scene_builder: could not strip physics from decoration: %s" % exc)


def _reference_visual_asset(
    stage,
    prim_path: str,
    asset_file: str,
    x: float,
    y: float,
    target_height: float,
    z0: float = 0.004,
) -> bool:
    """Reference an OpenUSD prop, normalised by its local bounding box."""
    if not os.path.exists(asset_file):
        carb.log_warn("scene_builder: missing asset, skipped: %s" % asset_file)
        return False
    try:
        xf_gen = UsdGeom.Xform.Define(stage, prim_path)
        prim = xf_gen.GetPrim()
        prim.GetReferences().AddReference(asset_file)
        _disable_physics_under(prim)

        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        rng = cache.ComputeLocalBound(prim).ComputeAlignedRange()
        mn, mx = rng.GetMin(), rng.GetMax()
        if not all(math.isfinite(v) for v in (mn[0], mn[1], mn[2], mx[0], mx[1], mx[2])):
            carb.log_warn("scene_builder: empty bounds for %s" % asset_file)
            return False
        size_z = float(mx[2] - mn[2])
        s = float(target_height) / size_z if size_z > 1e-6 else 1.0
        cx = 0.5 * (mn[0] + mx[0])
        cy = 0.5 * (mn[1] + mx[1])
        xform = UsdGeom.Xformable(prim)
        xform.AddTranslateOp().Set(
            Gf.Vec3d(float(x) - s * cx, float(y) - s * cy, float(z0) - s * mn[2])
        )
        xform.AddScaleOp().Set(Gf.Vec3f(s, s, s))
        return True
    except Exception as exc:
        carb.log_warn("scene_builder: failed to reference %s: %s" % (asset_file, exc))
        return False


def add_payload_visual(stage, body_prim_path: str, payload_mass: float):
    """Attach a visible cargo box (no physics APIs) under the vehicle body.

    The box grows with payload mass and shifts from yellow to orange, giving a
    clear visual cue while the actual load is still modelled by
    PayloadMultirotor's body-frame weight force.
    """
    dims = payload_visual_dims(payload_mass)
    if dims is None:
        return None
    hx, hy, hz = dims
    prim_path = "%s/payload_visual" % body_prim_path
    cube = UsdGeom.Cube.Define(stage, prim_path)
    cube.CreateSizeAttr(1.0)
    gap = 0.055
    xform = UsdGeom.Xformable(cube.GetPrim())
    xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -(gap + hz)))
    xform.AddScaleOp().Set(Gf.Vec3f(2.0 * hx, 2.0 * hy, 2.0 * hz))
    t = min(max(float(payload_mass) / 1.5, 0.0), 1.0)
    _set_color(cube.GetPrim(), (0.95 - 0.10 * t, 0.78 - 0.40 * t, 0.30 - 0.15 * t))
    return prim_path


def add_simready_decor(stage, scenario_name: str) -> int:
    """Place downloaded SimReady ground props (safety cones, cargo crates).

    They are decorative: all positions stay outside the start-goal lane
    (|y| >= 1.7 m for crates, start/goal corners for cones), so the flight
    corridor, clearance metrics and planned paths are unchanged.
    """
    _ensure_scope(stage, _DECOR_ROOT)
    cone_usd = os.path.join(_SIMREADY_DIR, "safety_cone", "simready_usd", "safety_cone.usd")
    crate_usd = os.path.join(_SIMREADY_DIR, "container_box", "simready_usd", "container_box.usd")
    placed = 0
    cone_xy = [(0.28, 0.85), (0.28, -0.85), (9.72, 0.85), (9.72, -0.85)]
    crate_xy = [(0.55, 1.75), (9.45, -1.75)]
    for i, (x, y) in enumerate(cone_xy):
        if _reference_visual_asset(stage, "%s/safety_cone_%02d" % (_DECOR_ROOT, i), cone_usd, x, y, 0.55):
            placed += 1
    for i, (x, y) in enumerate(crate_xy):
        if _reference_visual_asset(stage, "%s/container_box_%02d" % (_DECOR_ROOT, i), crate_usd, x, y, 0.40):
            placed += 1
    carb.log_info("scene_builder: %d SimReady ground props placed for '%s'" % (placed, scenario_name))
    return placed


def build_scene(stage, scenario_name: str, use_simready: bool = True):
    """Create obstacles + markers (+ optional SimReady decor) on `stage`.

    Returns the pure-Python World2D describing the same layout (used by the
    navigation stack and metrics, independent of USD).
    """
    world = build_world2d(scenario_name)
    _ensure_scope(stage, _OBSTACLE_ROOT)
    _ensure_scope(stage, _MARKER_ROOT)

    for idx, obs in enumerate(world.obstacles):
        if not getattr(obs, "name", ""):
            # frozen dataclass: build a named copy for prim naming
            if obs.kind == "circle":
                from navigation.world import CircleObstacle
                obs = CircleObstacle(obs.x, obs.y, obs.radius, obs.height, "pillar_%02d" % idx)
            else:
                from navigation.world import BoxObstacle
                obs = BoxObstacle(obs.x, obs.y, obs.hx, obs.hy, obs.height, "box_%02d" % idx)
        if obs.kind == "circle":
            _add_circle(stage, obs)
        else:
            _add_box(stage, obs)

    _add_marker(stage, "start", START_XY[0], START_XY[1], 0.22, (0.15, 0.65, 0.25))
    _add_marker(stage, "goal", GOAL_XY[0], GOAL_XY[1], 0.22, (0.15, 0.40, 0.80))
    if use_simready:
        add_simready_decor(stage, scenario_name)
    carb.log_info("scene_builder: built scenario '%s' with %d obstacles" % (scenario_name, len(world.obstacles)))
    return world
