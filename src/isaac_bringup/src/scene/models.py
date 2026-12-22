"""Export static, scaled geometry for the tracker. Never export scene placements."""
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import numpy as np

from .surface import model_parts, sample_surface


def _store(root):
    parts = list(model_parts(root))
    digest = hashlib.sha256(Path(__file__).with_name("surface.py").read_bytes())
    for part in parts:
        for values in part:
            digest.update(str(values.shape).encode())
            digest.update(np.ascontiguousarray(values))
    cache = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "rol-rm" / "geometry"
    cache.mkdir(parents=True, exist_ok=True)
    path = cache / (digest.hexdigest() + ".npy")
    try:
        points = np.load(path, allow_pickle=False)
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError("Invalid surface cache")
    except (OSError, ValueError, EOFError):
        points = sample_surface(parts)
        with NamedTemporaryFile(dir=cache, delete=False) as stream:
            np.save(stream, points, allow_pickle=False)
        Path(stream.name).replace(path)
    return str(path)


def export_models(stage, objects):
    """Atomically announce the models once all referenced USD payloads are ready."""
    destination = os.environ.get("ROL_RM_MODELS")
    if not destination:
        return
    profiles = {}
    for name, spec in objects.items():
        fields = spec.get("tracking", {})
        if not isinstance(fields, dict):
            print(f"Invalid tracking block for {name}, using 2D only.", flush=True)
            profiles[name] = {}
            continue
        try:
            root = stage.GetPrimAtPath("/World/" + name)
            surface = _store(root)
            profiles[name] = dict(fields, surface=surface)
        except (OSError, ValueError, TypeError, IndexError, RuntimeError) as exc:
            print(f"Could not extract {name} geometry: {exc}", flush=True)
            profiles[name] = fields
    path = Path(destination)
    pending = path.with_suffix(".tmp")
    pending.write_text(json.dumps(profiles))
    pending.replace(path)
