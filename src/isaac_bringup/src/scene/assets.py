"""Resolve one model per configured object before opening Isaac Sim."""

import math
from pathlib import Path
import re

MODEL_NAMES = ("model.usd", "model.usda", "model.usdc", "model.glb")


def _numbers(values, count, label):
    if not isinstance(values, list) or len(values) != count or any(
            type(v) not in (int, float) or not math.isfinite(v) for v in values):
        raise ValueError(f"{label} requires {count} finite numbers")
    return values


def _model(folder):
    candidates = [folder / name for name in MODEL_NAMES if (folder / name).is_file()]
    if len(candidates) != 1:
        raise ValueError(f"Expected exactly one of {', '.join(MODEL_NAMES)} in {folder}")
    path = candidates[0]
    with path.open('rb') as stream:
        if stream.read(48).startswith(b"version https://git-lfs.github.com/"):
            raise ValueError(f"{path} is a Git LFS pointer. Run git lfs pull before launching.")
    return path


def resolve_objects(settings):
    """Derive model paths, scene telemetry and grasp services from the same list."""
    scene = settings["scene_objects"]
    objects = settings.setdefault("objects", {})
    if not isinstance(objects, dict):
        raise ValueError("objects must be a mapping of names to object settings")
    root = Path(settings["scene"]).parent / "assets"
    scene["paths"] = [scene["support"]]
    settings["grasp_forces"] = {}
    for name, spec in objects.items():
        if not isinstance(spec, dict):
            raise ValueError(f"Expected settings for object {name}")
        asset = spec.get("asset", name)
        for key in (name, asset):
            if not isinstance(key, str) or not re.fullmatch(r"[a-zA-Z_][a-zA-Z0-9_]*", key):
                raise ValueError(f"Invalid object or asset name {key!r}")
        spec["model"] = _model(root / asset)
        _numbers(spec.get("xy_m"), 2, f"{name}.xy_m")
        _numbers([spec.setdefault("yaw_deg", 0.)], 1, f"{name}.yaw_deg")
        scale = spec.get("scale", 1.)
        scale = scale if isinstance(scale, list) else [scale] * 3
        if min(_numbers(scale, 3, f"{name}.scale")) <= 0:
            raise ValueError(f"{name}.scale must be positive")
        spec["scale"] = scale
        physics = spec.get("physics")
        if not isinstance(physics, dict):
            raise ValueError(f"Set {name}.physics.mass_kg in the scene configuration")
        mass, static, dynamic = _numbers([physics.get("mass_kg"), physics.setdefault("static_friction", .8),
                                          physics.setdefault("dynamic_friction", .6)], 3, f"{name}.physics")
        if mass <= 0 or not 0 <= dynamic <= static:
            raise ValueError(f"Invalid mass or friction for {name}")
        scene["paths"].append(f"/World/{name}")
        # A friction-based starting force per jaw for the simulated hand, with a safety factor.
        limit = settings["robot"]["finger_max_force"]
        default = min(limit, max(10., 4. * mass * 9.81 / (2 * max(dynamic, .05))))
        force = spec.get("grasp_force_n", default)
        if type(force) not in (int, float) or not 0 < force <= limit:
            raise ValueError(f"{name}.grasp_force_n must be between 0 and {limit} N")
        settings["grasp_forces"][name] = force
