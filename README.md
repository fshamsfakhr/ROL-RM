<h1 align="center">ROL-RM</h1>

<h3 align="center">
  RGB-Only Object Localisation for Robotic Manipulation
</h3>

A Franka FR3 finds and lifts a requested object in NVIDIA Isaac Sim using one wrist RGB camera. Given the plate elevation and the object's shape, it estimates the object's **3D centre in world coordinates** and uses that estimate to guide a top-down grasp.

[Method](#how-it-works) · [Four picks in Isaac Sim](#four-picks-in-isaac-sim) · [Installation](#run-it) · [ROS 2 action](#launch-and-send-a-goal)

## How it works

1. **Find and track.** The arm surveys the plate with a wrist-mounted RealSense D455. YOLO26s proposes boxes for the requested class. Colour and texture checks help distinguish the cup and fruit. For the dispenser, the tracker also considers the outline of its amber body.
2. **Fit the object to the box.** The calibrated camera projects each box edge into a plane through its optical centre. Using the wrist pose at the image timestamp, the tracker fits a stack of horizontal circles to those planes in world coordinates. The circles have known radii and heights above the plate. A least-squares fit estimates the **(X, Y)** position of their common vertical axis by making the outer profile tangent to at least three visible edge planes. For an upright object resting on the plate, **Z = plate elevation + half the object height**.
3. **Approach, grasp and lift.** The tracker confirms the centre over three consistent frames and guides the open gripper to a hover. On a pick goal, Cartesian impedance control lowers the fingers to the object's configured grasp height. The gripper closes at its configured force, then lifts 10 cm. Isaac verifies contact with the requested object on both fingers before and after the lift.

Depth images and point clouds are unnecessary. The optional ground-truth caption in the wrist preview is a separate simulation reference.

![Two box-edge planes touch the projected cup profile. Horizontal rings share an axis, with the centre half an object height above the plate.](readme_assets/box-geometry.svg)

### Four picks in Isaac Sim

Each sequence shows one successful ROS action from the same fixed overview camera. Below it, the tracker’s wrist detection (left) sits beside a close-up of the grasp (right). Only the wrist view feeds the tracker. Select any image to enlarge it. [Frame timestamps and lift measurements](readme_assets/captures.json)

#### Tea cup · 20 N per finger

[![Tea cup pick, from target acquisition through hover, grasp and lift.](readme_assets/tea-cup/sequence.webp)](readme_assets/tea-cup/sequence.webp)

<a href="readme_assets/tea-cup/wrist.webp"><img src="readme_assets/tea-cup/wrist.webp" width="49%" alt="Wrist RGB with the selected tea cup detection"></a>
<a href="readme_assets/tea-cup/grasp.webp"><img src="readme_assets/tea-cup/grasp.webp" width="49%" alt="Close-up of the FR3 gripping the ceramic wall below the rim"></a>

#### Soap dispenser · 15 N per finger

[![Soap dispenser pick, from target acquisition through hover, grasp and lift.](readme_assets/soap-dispenser/sequence.webp)](readme_assets/soap-dispenser/sequence.webp)

<a href="readme_assets/soap-dispenser/wrist.webp"><img src="readme_assets/soap-dispenser/wrist.webp" width="49%" alt="Wrist RGB with the selected soap dispenser detection"></a>
<a href="readme_assets/soap-dispenser/grasp.webp"><img src="readme_assets/soap-dispenser/grasp.webp" width="49%" alt="Close-up of the FR3 gripping the pump head"></a>

#### Orange · 12 N per finger

The orange extends below the wrist image. Its three visible box edges still constrain the fit.

[![Orange pick, from target acquisition through hover, grasp and lift.](readme_assets/orange/sequence.webp)](readme_assets/orange/sequence.webp)

<a href="readme_assets/orange/wrist.webp"><img src="readme_assets/orange/wrist.webp" width="49%" alt="Wrist RGB with the selected orange detection"></a>
<a href="readme_assets/orange/grasp.webp"><img src="readme_assets/orange/grasp.webp" width="49%" alt="Close-up of the FR3 gripping the upper rind"></a>

#### Apple · 12 N per finger

[![Apple pick, from target acquisition through hover, grasp and lift.](readme_assets/apple/sequence.webp)](readme_assets/apple/sequence.webp)

<a href="readme_assets/apple/wrist.webp"><img src="readme_assets/apple/wrist.webp" width="49%" alt="Wrist RGB with the selected apple detection"></a>
<a href="readme_assets/apple/grasp.webp"><img src="readme_assets/apple/grasp.webp" width="49%" alt="Close-up of the FR3 gripping the upper shoulder"></a>

## Run it

### Install and build

Use **Ubuntu 24.04**, **ROS 2 Jazzy Desktop** and **Isaac Sim 6.1 standalone** with a supported NVIDIA RTX GPU and driver. Install Isaac in `~/isaacsim`, or set `ISAAC_SIM_PATH` to the directory containing `python.sh`. The first launch needs internet access for NVIDIA's FR3 and D455 assets. [ROS 2 installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) · [Isaac Sim installation](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/download.html)

```bash
sudo apt update
sudo apt install git git-lfs curl ros-dev-tools python3-venv
git lfs install
git clone https://github.com/fshamsfakhr/ROL-RM.git
cd ROL-RM
git lfs pull

source /opt/ros/jazzy/setup.bash
test -f /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

Install the detector with the system Python so it can also import ROS 2 packages. These are the versions used for the four picks.

```bash
/usr/bin/python3 -m venv --system-site-packages ~/yolo_home/.venv
~/yolo_home/.venv/bin/pip install torch==2.8.0 torchvision==0.23.0 --index-url https://download.pytorch.org/whl/cu128
~/yolo_home/.venv/bin/pip install ultralytics==8.4.203 numpy==1.26.4 opencv-python==4.11.0.86
mkdir -p ~/yolo_home/checkpoints
curl -fL https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26s.pt -o ~/yolo_home/checkpoints/yolo26s.pt
```

### Launch and send a goal

From the repository root, start Isaac Sim, the Cartesian controller and the tracking action server together.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch fr3_isaac fr3.launch.py
```

The default wrist pose centres the primary camera at hover. This command adds the opposing wrist camera.

```bash
ros2 launch fr3_isaac fr3.launch.py realsense_camera_pose:=optimal2
```

<details>
<summary>Launch arguments</summary>

| Argument | Values and purpose |
| --- | --- |
| `controller` | `cartesian` (default) starts impedance control and the RGB tracking action. `effort` and `position` select joint control. |
| `realsense_camera_pose` | `optimal` (default) uses one wrist camera. `optimal2` adds a second wrist camera on the opposite side of the hand. |
| `display` | `true` shows the wrist RGB preview and `false` hides it. Defaults to the tracking YAML setting. |
| `params_file` | Path to the YOLO tracking parameters. Defaults to the packaged `tracking.yaml`. |
| `python` | Python executable for YOLO. Defaults to `~/yolo_home/.venv/bin/python`. |
| `isaac_sim_path` | Isaac Sim directory containing `python.sh`. Defaults to `$ISAAC_SIM_PATH` or `~/isaacsim`. |
| `config` | Simulator bringup YAML, including the scene path. Defaults to the packaged `bringup.yaml`. |

</details>

Wait for `TARGET FOLLOWING READY`. In a second terminal at the repository root, select **cup**, **soap**, **orange** or **apple**.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 action send_goal /object_tracking rgb_tracking/action/ObjectTracking '{object: apple, pick: true}' --feedback
```

Omit `pick: true` to stop at hover. The action returns the estimated centre of the object on the plate, in metres. For manual control, select **World → target** in Isaac's Stage panel, press **W** and drag a translation arrow.

### Configuration

| File | Settings |
| --- | --- |
| [Object catalogue](src/rgb_tracking/config/tabletop_objects.yaml) | Default target, plate elevation, object heights and radii, grasp heights, force per finger, simulation mass and friction. |
| [Tracking parameters](src/rgb_tracking/config/tracking.yaml) | RGB and camera-info topics, weights, confidence, timeout and preview. Load a custom file with `params_file:=/path/to/tracking.yaml`. |
| [Wrist camera mounts](src/fr3_isaac/config/realsense_camera_poses.yaml) | Mounts for the `optimal` and `optimal2` presets. |
| [Controller settings](src/fr3_isaac/config/controllers.yaml) | Cartesian target speed and acceleration under `/target_following`, in m/s and m/s². |

[Manual control and ROS topics](src/fr3_isaac/README.md)

Project code is licensed under [Apache 2.0](LICENSE). Third-party assets and dependencies retain their own licences.
