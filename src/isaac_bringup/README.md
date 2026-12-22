# Isaac Sim bringup

`isaac_bringup` loads a USD scene and starts the robot, cameras, controllers and
gripper. The [FR3 example](launch/fr3.launch.py) uses Franka joint names, limits
and ROS interfaces. Other robots need their own controller and gripper integration.

## Run the simulator alone

Install [Isaac Sim and ROS 2 Jazzy](../../doc/install.md). From the
repository root, fetch the models and build this package.

```bash
git lfs pull
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select isaac_bringup
source install/setup.bash
ros2 launch isaac_bringup fr3.launch.py tracking:=false
```

Wait for `TARGET FOLLOWING READY`. Select **World → target** in the stage, press
**W** and drag an arrow to move the arm. The target has no visible geometry.
A manual edit takes control from the tracker. Stop and Play restart the controller.

For the [integrated demo](../../README.md#run-the-fr3-example), build and source
`rgb_tracking` too, then omit `tracking:=false`. The launch defaults to
`controller:=cartesian`. Both `controller:=effort` and `controller:=position`
start joint control from the saved scene pose without the action server.

## Launch options

Append options to `ros2 launch isaac_bringup fr3.launch.py`, for example `display:=false`.

| Argument | Values and purpose |
| --- | --- |
| `controller` | `cartesian` (default), `effort` or `position`. Tracking requires Cartesian control. |
| `tracking` | `true` (default) starts the RGB action server in Cartesian mode. Set `false` for simulation alone. |
| `realsense_camera_pose` | `optimal` (default) uses one wrist camera. `optimal2` adds the opposite view. |
| `display` | `true` or `false` overrides the wrist preview setting in the tracking YAML. |
| `params_file` | Tracker parameters. Defaults to [tracking.yaml](../rgb_tracking/config/tracking.yaml). |
| `python` | YOLOE interpreter. Defaults to `~/yolo_home/.venv/bin/python`. |
| `isaac_sim_path` | Isaac Sim directory containing `python.sh`. Defaults to `$ISAAC_SIM_PATH` or `~/isaacsim`. |
| `config` | Simulator configuration. Defaults to [bringup.yaml](config/bringup.yaml). |

## Configure the scene

| File | Purpose |
| --- | --- |
| [bringup.yaml](config/bringup.yaml) | Scene and robot paths, physics, controllers, object placement, label mappings and optional force overrides |
| [optional_objects.yaml](config/optional_objects.yaml) | Example entries for additional models. Copy one under `objects` in `bringup.yaml` to enable it. |
| [controllers.yaml](config/controllers.yaml) | ros2_control and Cartesian target speed and acceleration limits |
| [realsense_camera_poses.yaml](config/realsense_camera_poses.yaml) | Primary camera mount (`optimal`) and optional opposing camera (`optimal2`) |

## Assets and cameras

```text
sim/
├── sim_env.usd    # Base scene, robot, lighting and fixed furniture
├── assets/        # One folder per model, including its textures and optional colliders
└── cameras/       # ROS camera publishing graphs
```

[Add an object](sim/assets/README.md) by dropping a model into its own folder
and adding one entry under `objects` in [bringup.yaml](config/bringup.yaml).
At startup, the simulator loads each movable model, derives its collision shapes
and supplies local surface samples to the tracker. YOLOE uses the object name
as a text prompt unless a more specific description is configured.
The tracker computes the hover, grasp point and
wrist rotation for each object. The configured mass and friction determine a default
simulation force unless `grasp_force_n` is set. Opening
[sim_env.usd](sim/sim_env.usd) directly shows the base scene.

The fixed camera uses [fixed.usda](sim/cameras/fixed.usda). Both wrist presets
use [primary.usda](sim/cameras/primary.usda). Only `optimal2` adds the opposing
D455 and [secondary.usda](sim/cameras/secondary.usda), which publishes separate
RGB, depth and TF data under `/fr3_realsense_camera_lower`. The two wrist cameras
share one sensor model.

The primary [bracket](sim/assets/d455_bracket/model.usdc) is part of the hand assembly.
Keep its geometry and the primary pose in sync. See the [camera mount](../../doc/README.md#camera-mount)
for the STEP file and optical alignment.

## Interfaces

| ROS interface | Purpose |
| --- | --- |
| `/fr3_realsense_camera/color/image_raw`, `/fr3_realsense_camera/color/camera_info`, `/tf` | Wrist RGB, calibration and transforms |
| `/target_following/set_target` | `geometry_msgs/PoseStamped` command in `world`, metres. Position-only commands keep the heading. A downward tool quaternion commands wrist yaw. |
| `/target_following/target_pose` | Requested handle pose in world. The TCP settles 2 cm behind it along the tool axis. |
| `/fr3/cartesian_impedance/current_pose` | Measured TCP pose |
| `/fr3/grasp/<name>`, `/fr3/release` | `std_srvs/Trigger` services for simulated contact and release |
| `/object_tracking/boxes_3d` | Estimated object box through tracking, grasp and lift. An empty array hides it. |
| `/fr3/grasp_ended` | `std_msgs/Empty` event when the gripper releases the object or loses contact. |
| `/fr3/object_names`, `/fr3/object_box_poses`, `/fr3/object_poses`, `/fr3/object_dimensions` | Simulator references for evaluation |

The turquoise wireframe and white centre dot belong to the viewport. They stay
out of the camera images and physics simulation. The overlay also works with
`display:=false`, which hides the separate wrist RGB window.

During pickup, the hand stays vertical and rotates about the world Z axis.
The simulation checks contacts on both fingers and uses USD mass and bounds
for payload compensation. Object poses remain separate from RGB localisation.

## Source layout

`scripts/fr3_node` dispatches bringup and joint commands. Under [src/](src/),
`runtime.py` owns the application and timeline, `scene/` prepares USD assets and
telemetry, `startup/` connects ros2_control and the target follower, and `control/`
implements the Cartesian servo and gripper.
