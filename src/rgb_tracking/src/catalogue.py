"""Generate and cache motion profiles from offline surfaces. Isolate invalid targets."""
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import time

import numpy as np

from .geometry import analyse


def read_manifest(filename):
    if not filename:
        return {}
    path = Path(filename)
    deadline = time.monotonic() + 300
    while not path.is_file():
        if time.monotonic() >= deadline:
            raise TimeoutError("Waiting for Isaac to load the scene geometry timed out.")
        time.sleep(.1)
    return json.loads(path.read_text())


def motion_settings(node):
    path = node.parameter("object_config", "")
    overrides = read_manifest(node.parameter("model_manifest", ""))
    try:
        for name, fields in json.loads(node.parameter("profile_overrides", "{}")).items():
            overrides[name] = {**overrides.get(name, {}), **fields}
    except (AttributeError, TypeError, ValueError) as exc:
        node.get_logger().warning(f"Invalid profile overrides, using 2D only: {exc}")
        return path, False
    return path, overrides


def generated(points):
    # Invalidate cached grasps when either the samples or their processing changes.
    digest = hashlib.sha256(points.tobytes())
    for module in ("geometry.py", "grasps.py"):
        digest.update(Path(__file__).with_name(module).read_bytes())
    root = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
    folder = root / "rol-rm" / "geometry"
    path = folder / (digest.hexdigest() + ".json")
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        pass
    values = analyse(points)
    try:
        folder.mkdir(parents=True, exist_ok=True)
        with NamedTemporaryFile("w", dir=folder, delete=False) as stream:
            json.dump(values, stream, allow_nan=False)
        Path(stream.name).replace(path)
    except OSError:
        pass  # A read-only cache should not prevent tracking.
    return values


def prepare(spec, base):
    fields = dict(spec)
    if "surface" in fields:
        path = base / Path(fields.pop("surface")).expanduser()
        points = np.load(path, allow_pickle=False)
        if not isinstance(points, np.ndarray) or points.ndim != 2 or points.shape[1:] != (3,):
            raise ValueError("Surface must be an N x 3 array.")
        values = generated(points)
        values.update(fields)
        if values["asymmetric"]:
            values["points"] = points
        fields = values
    return fields


def profiles_for(catalog, path, overrides, load, warn, workspace):
    base = Path(path).expanduser().parent if path else Path.cwd()
    objects = catalog.get("objects") or {}
    if not isinstance(objects, dict) or not isinstance(overrides, dict):
        raise TypeError("Expected object names mapped to profile settings.")
    profiles, names = {}, {}
    for name in dict.fromkeys([*objects, *overrides]):
        try:
            if not isinstance(name, str) or not name.isascii() or not name.isidentifier():
                raise ValueError("Use letters, numbers and underscores in the object name.")
            fields = {**objects.get(name, {}), **overrides.get(name, {})}
            fields = prepare(fields, base)
            aliases = fields.get("aliases", [])
            if not isinstance(aliases, list):
                raise TypeError("aliases must be a list")
            profile = load(name, dict(catalog, objects={name: fields}))
            hover = profile.plate_top_z_m + profile.height_m + workspace.hover_clearance_m
            if hover >= workspace.verify_z_m:
                raise ValueError(f"Required hover {hover:.4f} m must be below verify_z_m ({workspace.verify_z_m:.4f} m)")
            profiles[name] = profile
            names[name] = name
            for alias in aliases:
                if alias == name:
                    continue
                if not isinstance(alias, str) or not alias.strip() or alias in names or alias in objects or alias in overrides:
                    warn(f"Ignoring ambiguous alias {alias!r} for {name}.")
                    continue
                names[alias] = name
        except (ValueError, TypeError, KeyError, IndexError, OSError, EOFError, ArithmeticError, np.linalg.LinAlgError) as exc:
            warn(f"Disabling motion for {name}: {str(exc).rstrip('.')}. YOLO labels remain available in 2D.")
    default = names.get(catalog.get("default_object"), "")
    return profiles, names, default
