"""Tessellate USD primitives in their own coordinate system for shape analysis."""

import numpy as np


def _cube(size):
    corners = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
                        [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], dtype=np.float32)
    quads = np.array([[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4],
                      [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]])
    return corners * (size / 2), quads[:, [0, 1, 2, 0, 2, 3]].reshape(-1, 3)


def _revolve(profile, axis, n=64):
    """Connect successive [Z, radius] rows, using single triangles at the poles."""
    z, r = np.asarray(profile).T
    theta = np.arange(n) * (2 * np.pi / n)
    points = np.stack([np.outer(r, np.cos(theta)), np.outer(r, np.sin(theta)),
                       np.broadcast_to(z[:, None], (len(z), n))], axis=2).reshape(-1, 3)
    points = np.roll(points, {"X": 1, "Y": 2, "Z": 0}[axis], axis=1)
    start = np.arange(n * (len(z) - 1)).reshape(-1, n)
    end = np.roll(start, -1, axis=1)
    lower = np.stack((start, end, end + n), axis=2)[r[:-1] > 0]
    upper = np.stack((start, end + n, start + n), axis=2)[r[1:] > 0]
    return points.astype(np.float32), np.concatenate([lower, upper]).reshape(-1, 3)


def primitive_mesh(prim):
    """Return unscaled local vertices and triangle indices or None for unsupported types."""
    from pxr import UsdGeom

    if prim.IsA(UsdGeom.Cube):
        return _cube(UsdGeom.Cube(prim).GetSizeAttr().Get())
    if not any(prim.IsA(t) for t in (UsdGeom.Cylinder, UsdGeom.Cone, UsdGeom.Sphere, UsdGeom.Capsule)):
        return None
    sphere = prim.IsA(UsdGeom.Sphere)
    radius = prim.GetAttribute("radius").Get()
    axis = "Z" if sphere else prim.GetAttribute("axis").Get()
    half = 0. if sphere else prim.GetAttribute("height").Get() / 2
    if sphere or prim.IsA(UsdGeom.Capsule):
        angles = np.linspace(0., np.pi / 2, 17)
        cap = [(half + radius * np.sin(t), radius * np.cos(t)) for t in angles[:-1]]
        cap.append((half + radius, 0.))
        profile = [(-z, r) for z, r in reversed(cap)] + (cap[1:] if half == 0 else cap)
    else:
        profile = [(-half, 0.), (-half, radius)]
        if prim.IsA(UsdGeom.Cylinder):
            profile.append((half, radius))
        profile.append((half, 0.))
    return _revolve(profile, axis)
