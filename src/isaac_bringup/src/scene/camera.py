"""Apply a configured wrist mount to Isaac's session layer before playback."""

import math
from pathlib import Path
from typing import NamedTuple

import yaml


class CameraMount(NamedTuple):
    translation: tuple
    quaternion: tuple
    horizontal_fov_deg: float | None


def _read_pose(pose, preset):
    if not isinstance(pose, dict):
        raise ValueError(f"RealSense preset {preset!r} requires a mount pose")
    translation = pose.get("translation_m")
    quaternion = pose.get("quaternion_xyzw")
    for key, vector, length in (("translation_m", translation, 3), ("quaternion_xyzw", quaternion, 4)):
        if not isinstance(vector, list) or len(vector) != length or not all(
                type(value) in (float, int) and math.isfinite(value) for value in vector):
            raise ValueError(f"RealSense preset {preset!r} requires {length} finite values for {key}")
    norm = math.hypot(*quaternion)
    if not math.isclose(norm, 1., abs_tol=1e-5):
        raise ValueError(f"RealSense preset {preset!r} requires a unit quaternion")
    fov = pose.get("horizontal_fov_deg")
    if fov is not None and (type(fov) not in (int, float) or not 0 < fov < 180):
        raise ValueError(f"RealSense preset {preset!r} requires horizontal_fov_deg between 0 and 180")
    return CameraMount(tuple(translation), tuple(value / norm for value in quaternion), fov)


def load_realsense_camera_mounts(config_path, preset):
    if preset not in ("optimal", "optimal2"):
        raise ValueError(f"Unknown RealSense preset {preset!r}. Choose optimal or optimal2.")
    with Path(config_path).expanduser().open() as stream:
        presets = yaml.safe_load(stream)
    if not isinstance(presets, dict) or not isinstance(presets.get(preset), dict):
        raise ValueError(f"RealSense preset {preset!r} is missing from {config_path}")
    selected = presets[preset]
    if preset == "optimal2":
        return {"rsd455": _read_pose(selected.get("primary"), "optimal2.primary"),
                "rsd455_2": _read_pose(selected.get("lower"), "optimal2.lower")}
    return {"rsd455": _read_pose(selected, preset)}


def _set_mount_pose(prim, pose):
    translate = prim.GetAttribute("xformOp:translate")
    orient = prim.GetAttribute("xformOp:orient")
    old_translation, old_orientation = translate.Get(), orient.Get()
    if old_translation is None or old_orientation is None:
        raise ValueError(f"Expected translation and orientation ops on {prim.GetPath()}")
    x, y, z, w = pose.quaternion
    quaternion = type(old_orientation)(w, type(old_orientation.GetImaginary())(x, y, z))
    if not translate.Set(type(old_translation)(*pose.translation)) or not orient.Set(quaternion):
        raise RuntimeError(f"Could not position the RealSense mount at {prim.GetPath()}")
    if pose.horizontal_fov_deg is not None:
        from pxr import UsdGeom

        for name in ("Camera_OmniVision_OV9782_Color", "Camera_Pseudo_Depth"):
            path = prim.GetPath().AppendPath("RSD455/" + name)
            camera = UsdGeom.Camera.Get(prim.GetStage(), path)
            if not camera:
                raise ValueError(f"Missing RealSense camera at {path}")
            aperture = camera.GetHorizontalApertureAttr().Get()
            focal = aperture / (2 * math.tan(math.radians(pose.horizontal_fov_deg) / 2))
            camera.GetFocalLengthAttr().Set(focal)


def apply_realsense_camera_mounts(stage, robot_path, preset, mounts):
    from pxr import Usd
    from ..config import package_root

    hand_path = robot_path + "/fr3_hand/"
    primary = stage.GetPrimAtPath(hand_path + "rsd455")
    if not primary:
        raise ValueError(f"The RealSense mount is missing from the scene at {hand_path}rsd455")
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        _set_mount_pose(primary, mounts["rsd455"])
        # The carrier is fixed in hand coordinates. Keep it outside the
        # D455 subtree so the second camera cannot inherit a second bracket.
        asset = package_root() / "sim/assets/d455_bracket/model.usdc"
        bracket = stage.DefinePrim(hand_path + "d455_bracket", "Xform")
        if not bracket.GetReferences().AddReference(str(asset.resolve(strict=True))):
            raise RuntimeError(f"Could not load the D455 bracket at {asset}")
        if "rsd455_2" in mounts:
            # Share the complete D455 assembly and the scene's optical calibration.
            lower = stage.DefinePrim(hand_path + "rsd455_2", "Xform")
            if not lower.GetReferences().AddInternalReference(primary.GetPath()):
                raise RuntimeError(f"Could not reference the primary RealSense at {lower.GetPath()}")
            _set_mount_pose(lower, mounts["rsd455_2"])
    print(f"REALSENSE CAMERA MOUNT: {preset} ({', '.join(mounts)})", flush=True)
