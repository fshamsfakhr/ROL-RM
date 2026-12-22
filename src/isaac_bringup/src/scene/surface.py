"""Sample visible USD geometry in object-local metres, independently of spawn pose."""
import numpy as np


def _mesh(prim):
    from pxr import UsdGeom

    m = UsdGeom.Mesh(prim)
    vertices = np.asarray(m.GetPointsAttr().Get(), dtype=np.float32)
    counts = np.asarray(m.GetFaceVertexCountsAttr().Get())
    indices = np.asarray(m.GetFaceVertexIndicesAttr().Get())
    if np.all(counts == 3):
        return vertices, indices.reshape(-1, 3)
    # Fan triangulation of convex polygon faces.
    first = np.repeat(np.cumsum(counts) - counts, counts - 2)
    starts = np.cumsum(counts - 2) - (counts - 2)
    i = np.arange(len(first)) - np.repeat(starts, counts - 2) + first + 1
    return vertices, indices[np.column_stack((first, i, i + 1))]


def model_parts(root):
    from pxr import Usd, UsdGeom

    from .primitives import primitive_mesh

    cache = UsdGeom.XformCache()
    visual = root.GetChild("Geometry").GetChild("Model")
    for prim in Usd.PrimRange(visual, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Gprim):
            continue
        item = UsdGeom.Imageable(prim)
        if item.ComputeVisibility() == "invisible" or item.ComputePurpose() not in ("default", "render"):
            continue
        geometry = _mesh(prim) if prim.IsA(UsdGeom.Mesh) else primitive_mesh(prim)
        if geometry is None:
            continue
        vertices, triangles = geometry
        matrix, reset = cache.ComputeRelativeTransform(prim, root)
        if reset:
            raise ValueError("Model transform must be relative to its root")
        matrix = np.asarray(matrix, dtype=np.float32)
        yield vertices @ matrix[:3, :3] + matrix[3, :3], triangles


def sample_surface(parts, count=60000):
    """Area-weighted samples keep tessellation density from biasing shape fitting."""
    rng = np.random.default_rng(41)
    chunks, weights, sizes = [], [], []
    for vertices, faces in parts:
        if not len(faces):
            continue
        batches = []
        for batch in np.array_split(faces, 1 + len(faces) // 100000):
            a, b, c = vertices[batch.T]
            batches.append(np.linalg.norm(np.cross(b - a, c - a), axis=1))
        weights.append(np.concatenate(batches))
        chunks.append((vertices, faces))
        sizes.append([vertices.min(0), vertices.max(0)])
    if not chunks:
        raise ValueError("No visible mesh triangles")
    lower, upper = np.min(sizes, axis=(0, 1)), np.max(sizes, axis=(0, 1))
    shift = np.r_[(lower[:2] + upper[:2]) / 2, lower[2]]
    cdf = np.cumsum(np.concatenate(weights), dtype=np.float64)
    if not np.isfinite(cdf[-1]) or cdf[-1] <= 0:
        raise ValueError("Degenerate surface")
    indices = np.searchsorted(cdf, rng.uniform(0, cdf[-1], count), side="right")
    samples = []
    for vertices, faces in chunks:
        chosen = indices[(indices >= 0) & (indices < len(faces))]
        indices -= len(faces)
        a, b, c = vertices[faces[chosen].T]
        u, v = rng.random((2, len(chosen), 1), dtype=np.float32)
        w = np.sqrt(u)
        samples.extend([a * (1 - w) + w * (b * v + c * (1 - v)),
                        vertices[vertices.argmin(0)], vertices[vertices.argmax(0)]])
    return np.concatenate(samples) - shift
