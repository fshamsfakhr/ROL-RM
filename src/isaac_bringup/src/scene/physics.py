"""Apply each tabletop object's configured mass and contact material before physics starts."""


def apply_object_physics(stage, objects):
    from pxr import Usd, UsdPhysics, UsdShade

    for name, spec in objects.items():
        root = stage.GetPrimAtPath(f"/World/{name}")
        if not root or not root.HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError(f"Expected a rigid body at /World/{name}")
        config = spec["physics"]
        mass = float(config["mass_kg"])
        static = float(config["static_friction"])
        dynamic = float(config["dynamic_friction"])
        UsdPhysics.MassAPI.Apply(root).CreateMassAttr(mass)
        material = UsdShade.Material.Define(stage, "/World/PhysicsMaterials/" + name)
        surface = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        surface.CreateStaticFrictionAttr(static)
        surface.CreateDynamicFrictionAttr(dynamic)
        surface.CreateRestitutionAttr(0.)
        for prim in Usd.PrimRange(root):
            if prim.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                    material, UsdShade.Tokens.strongerThanDescendants, "physics")


def configure_collisions(visual, custom):
    """Prefer a custom collider, then embedded collision geometry, then convex decomposition."""
    from pxr import Usd, UsdGeom, UsdPhysics

    geometry = []
    for prim in Usd.PrimRange(visual):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI) or prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            raise ValueError(f"Expected a static model without nested rigid bodies at {prim.GetPath()}")
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            if custom:
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)
            elif UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
                geometry.append(prim)
    if custom:
        geometry = [p for p in Usd.PrimRange(custom) if p.HasAPI(UsdPhysics.CollisionAPI)
                    and UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get()]
        if not geometry:
            raise ValueError(f"No active collision shapes in {custom.GetPath()}")
    if geometry:
        return
    shapes = (UsdGeom.Mesh, UsdGeom.Cube, UsdGeom.Cylinder, UsdGeom.Sphere, UsdGeom.Capsule, UsdGeom.Cone)
    for prim in Usd.PrimRange(visual):
        if not any(prim.IsA(shape) for shape in shapes):
            continue
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr().Set(True)
        if prim.IsA(UsdGeom.Mesh):
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr().Set("convexDecomposition")
        geometry.append(prim)
    if not geometry:
        raise ValueError(f"No geometry for collision at {visual.GetPath()}")
