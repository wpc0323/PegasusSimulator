"""Build the obstacle course inside an Isaac Sim stage (pure USD primitives).

No external assets are downloaded: pillars are UsdGeom.Cylinder prims, walls /
shelves are scaled UsdGeom.Cube prims, all with UsdPhysics.CollisionAPI so the
PhysX solver treats them as static colliders.  Start / goal markers are visual
only (no collision API) and sit 5 mm above the ground plane.
"""
from __future__ import annotations

import carb
from pxr import Gf, UsdGeom, UsdPhysics

from config import GOAL_XY, START_XY
from scenarios import build_scenario as build_world2d

_OBSTACLE_ROOT = "/World/Obstacles"
_MARKER_ROOT = "/World/Markers"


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


def build_scene(stage, scenario_name: str):
    """Create obstacles + markers for `scenario_name` on `stage`.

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
    carb.log_info("scene_builder: built scenario '%s' with %d obstacles" % (scenario_name, len(world.obstacles)))
    return world
