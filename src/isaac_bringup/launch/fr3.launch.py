"""Launch Isaac Sim and the FR3 RGB tracking action server."""

import os
import signal
from pathlib import Path
from shlex import quote
from tempfile import TemporaryDirectory

from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handler import EventHandler
from launch.events import Shutdown
from launch.events.process import SignalProcess
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch.event_handlers import OnShutdown


def _isaac_environment(context, root):
    # Use Isaac's bundled ROS libraries and keep the caller's display, GPU and DDS settings.
    env = dict(context.environment)
    for key in ("AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "ROS_PACKAGE_PATH",
                "PYTHONPATH", "OLD_PYTHONPATH", "PYTHONHOME", "PYTHONEXE", "PYTHONUSERBASE", "VIRTUAL_ENV",
                "CONDA_PREFIX", "CONDA_DEFAULT_ENV", "LD_PRELOAD", "QT_PLUGIN_PATH", "QML2_IMPORT_PATH"):
        env.pop(key, None)
    core = root / "exts/isaacsim.ros2.core/jazzy"
    control = root / "exts/isaacsim.ros2.control/jazzy"
    for prefix in (core, control):
        if not (prefix / "lib").is_dir():
            raise RuntimeError(f"Isaac Sim's bundled ROS 2 Jazzy runtime is missing: {prefix}")
    rmw = env.get("RMW_IMPLEMENTATION") or "rmw_fastrtps_cpp"
    if not (core / "lib" / f"lib{rmw}.so").is_file():
        raise RuntimeError(f"Isaac Sim does not bundle the requested RMW implementation: {rmw}")
    env.update(ISAAC_SIM_PATH=str(root), ROS_DISTRO="jazzy", ROS_VERSION="2", ROS_PYTHON_VERSION="3",
               RMW_IMPLEMENTATION=rmw, PYTHONNOUSERSITE="1", PYTHONUNBUFFERED="1",
               LD_LIBRARY_PATH=os.pathsep.join(map(str, (control / "lib", core / "lib"))),
               AMENT_PREFIX_PATH=os.pathsep.join(map(str, (control, core))))
    env["PATH"] = os.pathsep.join(path for path in env.get("PATH", os.defpath).split(os.pathsep)
                                  if path and not path.startswith("/opt/ros/"))
    return env


def _forward_signal(context, process):
    # python.sh starts a child interpreter. Forward shutdown to its entire process group.
    pid = (process.process_details or {}).get("pid")
    event = context.locals.event
    signum = signal.SIGINT if isinstance(event, Shutdown) else event.signal
    if pid:
        try:
            if os.getpgid(pid) == pid:
                os.killpg(pid, getattr(signal, signum) if isinstance(signum, str) else signum)
        except ProcessLookupError:
            pass


def _bringup(context):
    root = Path(LaunchConfiguration("isaac_sim_path").perform(context)).expanduser().resolve()
    python_sh = root / "python.sh"
    if not python_sh.is_file():
        raise RuntimeError(f"Isaac Sim python.sh was not found: {python_sh}")
    config = Path(LaunchConfiguration("config").perform(context)).expanduser().resolve(strict=True)
    controller = LaunchConfiguration("controller").perform(context)
    prefix = Path(get_package_prefix("isaac_bringup"))
    enabled = controller == "cartesian" and LaunchConfiguration("tracking").perform(context) == "true"
    env = _isaac_environment(context, root)
    if enabled:
        folder = TemporaryDirectory(prefix="rol-rm-")
        env["ROL_RM_MODELS"] = str(Path(folder.name) / "models.json")
    process = ExecuteProcess(
        cmd=[str(python_sh), str(prefix / "lib/isaac_bringup/fr3_node"), "bringup", "--config", str(config),
             "--controller", controller, "--realsense-camera-pose", LaunchConfiguration("realsense_camera_pose")],
        prefix=["/usr/bin/setsid"], name="isaac_bringup", env=env, output="screen",
        sigterm_timeout="30", sigkill_timeout="10",
        on_exit=[EmitEvent(event=Shutdown(reason="FR3 Isaac Sim exited"))],
    )
    shutdown_handler = RegisterEventHandler(EventHandler(
        matcher=lambda event: isinstance(event, Shutdown) or (
            isinstance(event, SignalProcess) and event.process_matcher(process)),
        entities=[OpaqueFunction(function=_forward_signal, args=[process])],
    ))
    actions = [shutdown_handler, process]
    if enabled:
        try:
            tracking = Path(get_package_prefix("rgb_tracking"))
        except PackageNotFoundError:
            raise RuntimeError("Build and source rgb_tracking or run with tracking:=false") from None
        params = LaunchConfiguration("params_file").perform(context)
        path = Path(params).expanduser() if params else tracking / "share/rgb_tracking/config/tracking.yaml"
        parameters = [str(path.resolve(strict=True))]
        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: folder.cleanup())])))
        parameters.append({"model_manifest": env["ROL_RM_MODELS"]})
        display = LaunchConfiguration("display").perform(context)
        if display:
            parameters.append({"display": display == "true"})
        python = Path(LaunchConfiguration("python").perform(context)).expanduser()
        actions.append(Node(executable=str(tracking / "lib/rgb_tracking/object_tracking"), name="object_tracking",
                            prefix=quote(str(python)), parameters=parameters, output="screen"))
    return actions


def generate_launch_description():
    bringup = get_package_share_path("isaac_bringup") / "config/bringup.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("controller", default_value="cartesian", choices=["cartesian", "effort", "position"],
                              description="Cartesian impedance, joint effort or joint position control."),
        DeclareLaunchArgument("tracking", default_value="true", choices=["true", "false"],
                              description="Start the RGB action server in Cartesian mode."),
        DeclareLaunchArgument("realsense_camera_pose", default_value="optimal", choices=["optimal", "optimal2"],
                              description="Centred wrist camera (optimal), or add an opposing camera (optimal2)."),
        DeclareLaunchArgument("display", default_value="", choices=["", "true", "false"],
                              description="Show or hide the wrist preview. Defaults to the tracking YAML setting."),
        DeclareLaunchArgument("params_file", default_value="", description="Override rgb_tracking/config/tracking.yaml."),
        DeclareLaunchArgument("python", default_value=str(Path.home() / "yolo_home/.venv/bin/python"),
                              description="Python interpreter with the YOLO dependencies."),
        DeclareLaunchArgument("isaac_sim_path", default_value=EnvironmentVariable(
            "ISAAC_SIM_PATH", default_value=str(Path.home() / "isaacsim")), description="Isaac Sim installation directory."),
        DeclareLaunchArgument("config", default_value=str(bringup), description="FR3 bringup YAML configuration."),
        OpaqueFunction(function=_bringup),
    ])
