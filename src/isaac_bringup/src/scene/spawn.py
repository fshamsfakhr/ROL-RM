"""Compose configured tabletop objects in the session layer, leaving the USD files untouched."""

import math

from .glb import convert_glb
from .physics import configure_collisions


def _reference(stage, path, filename):
    from pxr import Sdf, Usd, UsdGeom

    layer = Sdf.Layer.FindOrOpen(str(filename))
    if not layer:
        raise ValueError(f"Cannot read {filename}")
    source = Usd.Stage.Open(layer, load=Usd.Stage.LoadNone)
    prim = source.GetDefaultPrim()
    if not prim:
        roots = source.GetPseudoRoot().GetChildren()
        if len(roots) != 1:
            raise ValueError(f"Set a default prim or supply a single root in {filename}")
        prim = roots[0]
    target = stage.OverridePrim(path)
    if not target.GetReferences().AddReference(str(filename), prim.GetPath()):
        raise ValueError(f"Cannot reference {filename} at {path}")
    if not target.IsLoaded():
        target.Load()
    return target, UsdGeom.GetStageMetersPerUnit(source), UsdGeom.GetStageUpAxis(source)


def _bounds(prim):
    from pxr import Usd, UsdGeom

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if bounds.IsEmpty() or not all(map(math.isfinite, (*bounds.GetMin(), *bounds.GetMax()))):
        raise ValueError(f"No finite visible geometry at {prim.GetPath()}")
    return bounds


def _spawn(stage, name, model, spec, surface_z):
    from pxr import Gf, Kind, Usd, UsdGeom, UsdPhysics

    path = f"/World/{name}"
    if stage.GetPrimAtPath(path):
        raise ValueError(f"{path} is already in the base scene. Choose another object name.")
    root = UsdGeom.Xform.Define(stage, path)
    translation = root.AddTranslateOp()
    root.AddRotateZOp().Set(float(spec["yaw_deg"]))
    geometry = UsdGeom.Xform.Define(stage, path + "/Geometry")
    visual, unit, axis = _reference(stage, path + "/Geometry/Model", model)
    if unit <= 0 or not math.isfinite(unit):
        raise ValueError(f"Invalid metersPerUnit in {model}")
    geometry.AddScaleOp().Set(Gf.Vec3f(*(unit * v for v in spec["scale"])))
    if axis == UsdGeom.Tokens.y:
        geometry.AddRotateXOp().Set(90.)
    collision = spec["model"].with_name("collision.usda")
    custom = None
    if collision.is_file():
        custom, _, _ = _reference(stage, path + "/Geometry/Collision", collision)
        UsdGeom.Imageable(custom).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
    configure_collisions(visual, custom)
    bounds = _bounds(visual)
    cx, cy, _ = bounds.GetMidpoint()
    x, y = spec["xy_m"]
    translation.Set(Gf.Vec3d(x - cx, y - cy, surface_z - bounds.GetMin()[2]))
    # Keep bounds in object space so rotation cannot inflate the reported dimensions.
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    print(f"Loaded {path} from {spec['model'].name} at ({x}, {y}) m", flush=True)


def spawn_objects(app, stage, settings, stopping, deadline):
    from pxr import Sdf, Usd

    support = settings["scene_objects"]["support"]
    surface = stage.GetPrimAtPath(support)
    if not surface:
        raise ValueError(f"Missing support surface {support}")
    surface_z = _bounds(surface).GetMax()[2]
    # Initial poses must be weaker than the transform updates authored by PhysX.
    layer = Sdf.Layer.CreateAnonymous("tabletop.usda")
    stage.GetSessionLayer().subLayerPaths.append(layer.identifier)
    for name, spec in settings["objects"].items():
        model = spec["model"]
        if model.suffix == ".glb":
            model = convert_glb(app, model, stopping, deadline)
        with Usd.EditContext(stage, layer):
            _spawn(stage, name, model, spec, surface_z)
