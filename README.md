# ROL-RM

**RGB-Only Object Localisation for Robotic Manipulation**

Specify a manipulation goal in ROS 2 by naming the object you want to pick up. In NVIDIA Isaac Sim, the [Franka Research 3 (FR3)](https://franka.de/research) explores the workspace, finds the target and tracks its 3D position as it approaches. The robot uses the object’s shape to decide where to place its fingers and how to turn its wrist for the pickup.

ROL-RM uses **one wrist-mounted RGB camera**. It combines the calibrated image with a scaled object model and the known tabletop height to estimate position in metres, **without depth images or sensor point clouds**.

<a href="doc/README.md#camera-mount"><img src="readme_assets/d455-bracket/wrist.webp" width="35%" alt="RealSense D455 mounted on the FR3 hand"></a>
<a href="readme_assets/tea-cup/wrist.webp"><img src="readme_assets/tea-cup/wrist.webp" width="31%" alt="Target detected in the wrist RGB image"></a>
<a href="readme_assets/tea-cup/grasp.webp"><img src="readme_assets/tea-cup/grasp.webp" width="31%" alt="FR3 fingertips gripping the object just below its rim"></a>

## Run the FR3 example

The default scene contains four objects. Complete the [one-time setup](doc/install.md) for ROS 2 Jazzy, Isaac Sim 6.1 and YOLOE, then build and launch from the repository root.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select isaac_bringup rgb_tracking
source install/setup.bash
ros2 launch isaac_bringup fr3.launch.py
```

Wait for `TARGET FOLLOWING READY` and the list of `Motion profiles`. In a second terminal at the repository root, run the following command to track, grasp and lift the soap dispenser.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 action send_goal /object_tracking rgb_tracking/action/ObjectTracking \
  '{object: soap_dispenser, pick: true}' --feedback
```

To pick up another object, replace `soap_dispenser` with its name or alias from [bringup.yaml](src/isaac_bringup/config/bringup.yaml). Omit `pick: true` to stop at hover.

### Live 3D tracking in Isaac Sim

The turquoise box follows the **Average** position in the RGB window and stays visible as the fingers close. Once both fingers make contact, the tracker uses measured wrist and finger motion to follow the object through the lift.

<a href="readme_assets/banana/estimated-box.png"><img src="readme_assets/banana/estimated-box.png" width="32%" alt="Turquoise 3D box around the banana on the work surface"></a>
<a href="readme_assets/banana/estimated-grasp.png"><img src="readme_assets/banana/estimated-grasp.png" width="32%" alt="FR3 fingers closing around the banana with the estimated box still visible"></a>
<a href="readme_assets/banana/estimated-lift.png"><img src="readme_assets/banana/estimated-lift.png" width="32%" alt="The 3D box following the banana above the work surface after pickup"></a>

## Add an object in three steps

Try a different shape from the [asset library](src/isaac_bringup/sim/assets/), such as a curved object or a rectangular carton. Copy its entry from [optional_objects.yaml](src/isaac_bringup/config/optional_objects.yaml) under `objects` in [bringup.yaml](src/isaac_bringup/config/bringup.yaml), then rebuild and relaunch.

For your own object, follow the [asset guide](src/isaac_bringup/sim/assets/README.md).

1. **Add the model.** Create `src/isaac_bringup/sim/assets/<name>/`. Export one correctly scaled `model.usd`, `model.usda`, `model.usdc` or `model.glb` into that folder. Keep optional CAD sources in `cad/`.
2. **Define the workspace.** Keep the defaults for the supplied 45 × 45 cm plate. For another surface, set the centre, half-width, surface elevation and scan height in [tabletop_objects.yaml](src/rgb_tracking/config/tabletop_objects.yaml). All distances are in metres.
3. **Register the object.** Add the entry below under `objects` in [bringup.yaml](src/isaac_bringup/config/bringup.yaml). Replace `object_name` with the folder name and set the initial coordinates and mass.

```yaml
  object_name:
    xy_m: [0.40, -0.06]
    physics: {mass_kg: 0.24}
```

**`xy_m` sets the object’s initial position in Isaac Sim. The tracker estimates the object’s position from RGB images.**

Rebuild and relaunch, then send a hover goal with the new name. Check that the full object is visible in the wrist image before requesting a pickup.

[Standalone RGB tracking](src/rgb_tracking/README.md) · [Launch options](src/isaac_bringup/README.md#launch-options) · [Troubleshooting](src/isaac_bringup/sim/assets/README.md#check-the-wrist-view)

**Keywords** · Franka Research 3 · FR3 · ROS 2 · Isaac Sim · YOLOE · RGB-only localisation · robotic grasping

[Apache 2.0](LICENSE) covers the code. Third-party models and dependencies retain their own licences.
