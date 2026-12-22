"""Resolve and validate bringup settings before starting Isaac Sim."""
import math
import os
from pathlib import Path

import yaml

from .constants import ARM_CONTROLLERS, NS
from .control import make_law
from .scene.assets import resolve_objects


def package_root():
    # Isaac's Python is isolated from the ROS workspace during bringup.
    parent = Path(__file__).resolve().parents[1]
    if (parent / "config/bringup.yaml").is_file():
        return parent
    return parent.parent / "share/isaac_bringup"


def _positive(values, keys, section):
    for key in keys:
        value = values[key]
        if type(value) not in (float, int) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{section}.{key} must be finite and positive")


def _controllers(settings, controller):
    config = yaml.safe_load(Path(settings["controller_config"]).read_text())
    limits = config["/target_following"]["ros__parameters"]
    keys = ("max_speed", "max_acceleration")
    _positive(limits, keys, "target_following")
    settings["target_following"] = {key: float(limits[key]) for key in keys}
    rate = config[NS + "/controller_manager"]["ros__parameters"]["update_rate"]
    if not math.isclose(rate * settings["physics"]["time_step"], 1.):
        raise ValueError("Controller update_rate must equal 1 / physics.time_step")
    startup = settings["startup"]
    loaded = startup["active_controllers"] + startup["inactive_controllers"]
    expected = {"joint_state_broadcaster", *ARM_CONTROLLERS.values(), "gripper_controller"}
    if len(loaded) != len(expected) or set(loaded) != expected:
        raise ValueError("Configure each FR3 controller exactly once")
    # Cartesian operation first homes under joint control.
    mode = "effort" if controller == "cartesian" else controller
    active = set(startup["active_controllers"]).difference(ARM_CONTROLLERS.values())
    active.add(ARM_CONTROLLERS[mode])
    startup["active_controllers"] = [name for name in loaded if name in active]
    startup["inactive_controllers"] = [name for name in loaded if name not in active]


def load_settings(filename, controller):
    filename = Path(filename).expanduser().resolve(strict=True)
    settings = yaml.safe_load(filename.read_text())
    if not isinstance(settings, dict):
        raise ValueError("Bringup YAML must contain a mapping")
    for key in ("scene", "controller_config"):
        path = Path(os.path.expandvars(settings[key])).expanduser()
        settings[key] = str((filename.parent / path).resolve(strict=True))
    for key, fields in (("physics", ["time_step"]), ("startup", ["timeout", "asset_loading_timeout"]),
                        ("robot", settings["robot"]), ("scene_objects", ["rate_hz"])):
        _positive(settings[key], fields, key)
    if settings["physics"]["device"] != "cpu":
        raise ValueError("FR3 ros2_control requires CPU physics")
    resolve_objects(settings)
    _positive(settings["grasp_forces"], settings["grasp_forces"], "grasp_forces")
    _controllers(settings, controller)
    make_law(settings["cartesian_impedance"])
    return settings
