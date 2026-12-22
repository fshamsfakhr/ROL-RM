"""Open the configured USD scene and apply the chosen wrist-camera mounts."""
import time

from .camera import apply_realsense_camera_mounts, load_realsense_camera_mounts
from .models import export_models
from .spawn import spawn_objects


def open_scene(app, settings, preset, root, stopping):
    import omni.kit.app
    import omni.usd
    from isaacsim.core.experimental.utils import stage as stage_utils

    # Register the ROS graph interfaces before loading their saved USD nodes.
    manager = omni.kit.app.get_app().get_extension_manager()
    for ext in ("isaacsim.ros2.core", "isaacsim.ros2.bridge"):
        if not manager.set_extension_enabled_immediate(ext, True):
            raise RuntimeError(f"Could not enable {ext}")
    app.update()
    context = omni.usd.get_context()
    scene = settings["scene"]
    if not context.open_stage(scene):
        raise RuntimeError(f"Cannot open Isaac scene {scene}")
    deadline = time.monotonic() + settings["startup"]["asset_loading_timeout"]

    def wait_for_assets():
        while stage_utils.is_stage_loading():
            if stopping():
                return False
            if time.monotonic() > deadline:
                raise TimeoutError(f"Timed out loading scene assets for {scene}")
            app.update()
        return True

    if not wait_for_assets():
        return None
    stage = context.get_stage()
    try:
        spawn_objects(app, stage, settings, stopping, deadline)
    except InterruptedError:
        return None
    robot = settings["robot_prim_path"]
    mounts = load_realsense_camera_mounts(root / "config/realsense_camera_poses.yaml", preset)
    apply_realsense_camera_mounts(stage, robot, preset, mounts)
    if preset == "optimal2":
        graph = root / "sim/cameras/secondary.usda"
        stage.GetSessionLayer().subLayerPaths.insert(0, str(graph.resolve(strict=True)))
    app.update()
    if not wait_for_assets():
        return None
    for path in [robot, *settings["scene_objects"]["paths"]]:
        if not stage.GetPrimAtPath(path).IsValid():
            raise ValueError(f"Missing scene prim {path}")
    export_models(stage, settings["objects"])
    return stage
