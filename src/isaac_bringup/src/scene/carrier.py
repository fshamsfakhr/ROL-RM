"""Attach the D455 housing and mounting hardware to the existing hand rigid body."""


def configure_carrier(stage, robot_path):
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

    hand = stage.GetPrimAtPath(robot_path + "/fr3_hand")
    bracket = hand.GetChild("d455_bracket")
    if not bracket:
        return
    mass = UsdPhysics.MassAPI(hand)
    total = mass.GetMassAttr().Get()
    moment = mass.GetCenterOfMassAttr().Get() * total
    # PhysX derives inertia from the compound shapes. Give the original hand
    # its own share of the mass before increasing the total for the assembly.
    UsdPhysics.MassAPI.Apply(hand.GetChild("collisions")).CreateMassAttr(total)
    shapes = [p for p in bracket.GetChildren() if p.HasAPI(UsdPhysics.CollisionAPI)]
    for shape in shapes:
        total += UsdPhysics.MassAPI(shape).GetMassAttr().Get()
    # CAD centre of mass of the aluminium carrier, steel bolts and elastomer.
    moment += Gf.Vec3f(-.064900, 0., -.003160) * (total - mass.GetMassAttr().Get())
    for name in ("rsd455", "rsd455_2"):
        mount = hand.GetChild(name)
        if not mount:
            continue
        # The native D455 rigid body is disabled. A sibling shape on the
        # hand avoids creating a second rigid body inside the articulation.
        pose = UsdGeom.Xformable(mount).GetLocalTransformation()
        center = pose.Transform(Gf.Vec3d(-.013, 0., 0.))
        path = hand.GetPath().AppendChild(name + "_housing")
        box = UsdGeom.Cube.Define(stage, path)
        box.CreateSizeAttr(1.)
        box.AddTranslateOp().Set(center)
        box.AddOrientOp().Set(Gf.Quatf(pose.ExtractRotationQuat()))
        box.AddScaleOp().Set(Gf.Vec3f(.026, .12376, .029))
        box.CreateVisibilityAttr("invisible")
        shape = box.GetPrim()
        UsdPhysics.CollisionAPI.Apply(shape)
        weight = UsdPhysics.MassAPI(mount.GetChild("RSD455")).GetMassAttr().Get()
        UsdPhysics.MassAPI.Apply(shape).CreateMassAttr(weight)
        moment += Gf.Vec3f(center) * weight
        total += weight
        shapes.append(shape)
    mass.CreateMassAttr(total)
    mass.CreateCenterOfMassAttr(moment / total)
    # A single hull across the bend in link 5 fills the wrist's free space.
    # Decompose the link mesh, retaining contact with the entire forearm.
    elbow = stage.GetPrimAtPath(robot_path + "/fr3_link5")
    for part in _link5_hulls(elbow):
        PhysxSchema.PhysxCollisionAPI.Apply(part).CreateContactOffsetAttr(.001)
    forearm = stage.GetPrimAtPath(robot_path + "/fr3_link6/collisions")
    for shape in [forearm, *shapes]:
        PhysxSchema.PhysxCollisionAPI.Apply(shape).CreateContactOffsetAttr(.001)


def _link5_hulls(elbow):
    """Partition the complete elbow surface along the link's local Z axis."""
    import numpy as np
    from pxr import UsdGeom, UsdPhysics, Vt

    mesh = UsdGeom.Mesh(elbow.GetChild("visuals"))
    points = np.asarray(mesh.GetPointsAttr().Get())
    transform, _ = UsdGeom.XformCache().ComputeRelativeTransform(mesh.GetPrim(), elbow)
    matrix = np.asarray(transform)
    points = (points @ matrix[:3, :3] + matrix[3, :3]).astype("f")
    indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    # Keep triangles intact across the two bends and the narrow waist.
    groups = np.digitize(points[indices, 2].mean(axis=1), [-.18, -.11, -.06])
    for i in range(4):
        ids, faces = np.unique(indices[groups == i].ravel(), return_inverse=True)
        if not ids.size:
            raise ValueError("Unexpected FR3 link 5 mesh")
        piece = UsdGeom.Mesh.Define(elbow.GetStage(), elbow.GetPath().AppendChild(f"wrist_hull_{i}"))
        piece.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points[ids]))
        piece.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.astype("i")))
        piece.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces)//3, 3, "i")))
        piece.CreateSubdivisionSchemeAttr("none")
        piece.CreateVisibilityAttr("invisible")
        UsdPhysics.CollisionAPI.Apply(piece.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(piece.GetPrim()).CreateApproximationAttr("convexHull")
        yield piece.GetPrim()
    UsdPhysics.CollisionAPI(elbow.GetChild("collisions")).CreateCollisionEnabledAttr(False)
