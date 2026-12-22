# RGB tracking

Track objects in ROS 2 colour images by describing them to YOLOE.
The standalone tracker needs only RGB frames and weights. A separate action server adds
calibrated localisation, camera-guided approach and optional pickup.

## Run on your own camera

Install the [ROS and YOLOE dependencies](../../doc/install.md).
From the workspace root, build just this package and choose the camera topic.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select rgb_tracking
source install/setup.bash
ros2 run --prefix ~/yolo_home/.venv/bin/python rgb_tracking track_2d --ros-args \
  -p image_topic:=/camera/color/image_raw -p display:=true
```

The tracker uses the checkpoint’s built-in labels by default. Append
`-p "target:=metal can"` for a text prompt, `-p confidence:=0.4` for a different threshold or `-p weights:=/path/to/model.pt`
for a custom detector. The default checkpoint is `yoloe-26s-seg.pt`. Put it and
`mobileclip2_b.ts` under `$YOLO_ROOT/checkpoints` (default `~/yolo_home/checkpoints`).
Preview is off unless enabled.

Subscribe to `/track_2d/detections` (`vision_msgs/msg/Detection2DArray`). Each message
carries the source image header and current detections with class, confidence, pixel
box and track ID. IDs associate nearby boxes of the same class in consecutive frames.
A missed frame produces an empty array if no selected objects are detected. IDs may
change after occlusion or when objects cross.

## Use the action server

Run `ros2 launch isaac_bringup fr3.launch.py` for the [FR3 example](../isaac_bringup/README.md).
The action server publishes `/object_tracking/detections` during tracking.

```bash
ros2 action send_goal /object_tracking rgb_tracking/action/ObjectTracking '{object: apple, pick: true}' --feedback
```

- A text prompt without a profile requests a 2D result. The camera must already see
  the object. The action waits for three consecutive detections of the same track.
- A configured profile or alias requests camera-guided hover. The action needs
  camera intrinsics, timestamped optical-frame TF, a horizontal support surface,
  an upright, stationary object and compatible motion feedback. After multiple
  consistent fits, the approach can use the last confirmed position for up to
  four seconds of camera time if the gripper obscures the object. The live
  detection topic still reports only current YOLOE boxes.
- `pick: true` requests a grasp and lift. The simulator provides the model and gripper
  service. The tracker chooses the grasp automatically. The returned metric point
  describes the resting object.

Rebuild existing action clients after updating the [interface](action/ObjectTracking.action).
Read `result.has_position` before using `result.position`. The `result.detections`
array contains the boxes from the frame that supplied the position, or the final
frame for a 2D goal. Use `track_2d` for continuous observation without robot motion,
even for labels with a profile.

### Live object pose

For calibrated targets, `/<object>/position` and `/object_tracking/boxes_3d`
share the same world-frame centre in metres. The box uses
`vision_msgs/msg/BoundingBox3DArray`. Asymmetric models also publish
`/<object>/pose` as a `geometry_msgs/msg/PoseStamped`. Topic names use the
object key, so `apple` publishes under `/red_apple`.

The box follows the **Average** RGB position and fitted yaw. It holds that
estimate through occlusion and descent. After both fingers confirm contact,
each measured tool pose updates the box, including after the action finishes.
The estimate accounts for unequal finger travel. Release, lost contact, a
simulation reset or a new accepted goal clears the box. The action result
keeps the resting position. Use the live topics to follow the lift.

## Model geometry and overrides

For Isaac Sim, follow the [asset guide](../isaac_bringup/sim/assets/README.md).
The [method](../../doc/README.md) describes the wrist camera, geometric fit and grasp selection.
The tracker receives local surface samples and text prompts. The tracker splits
object names at underscores and capital letters to generate the prompts.
`tracking.detector_classes` overrides the prompts. `tracking.aliases` adds
alternative action names. The tracker encodes the whole scene vocabulary
together so it can check for nearby objects as it approaches. A model's
initial XY and yaw stay in the simulator. The optional red reference in the
preview is for comparison only.

- **Round bodies.** The tracker fits a common axis through horizontal slices,
  tolerating local features such as handles. At least three bounding box edges
  must agree with the projected radii.
- **Asymmetric bodies.** The tracker fits XY and yaw to a fully visible mask.
  It prefers a wider reachable camera view and merges duplicate detections
  of a face inside the same object's mask. It checks the overlap with the
  projected model and rejects footprints that extend beyond the plate.
- **Grasps.** The planner checks opposing contacts, height above the plate,
  opening width and approach clearance. It can move away from the centre and
  turn the wrist. Repeated overlap with a nearby detection can abort a pick.
  This image check cannot detect every obstruction.

Text prompts can confuse similar objects. Check the wrist view with a
hover goal before pickup. With fixed-class weights, use exact labels.
For a box-only detector the tracker tries a sibling `<stem>-seg.pt` or
estimates foreground with GrabCut.

The demo assumes stationary objects resting as modelled on a known horizontal
surface. Z is the plate elevation plus half the model height. It does not
estimate roll, pitch or arbitrary support heights. Keep objects separated
and give the open fingers room to approach. The FR3 hand opens to 80 mm.

For each target, the finger marker hovers at the higher of `hover_z_m`
(120 mm minimum) and the model top plus `hover_clearance_m` (30 mm).
The TCP sits 20 mm above the marker. Travel between targets clears the
tallest enabled profile. A required hover at or above `verify_z_m` disables
motion for that target.

An invalid motion profile falls back to 2D by detector label. A shape without
a feasible grasp can still be localised, and pick requests are rejected.

### Independent configuration

For your own camera and controller, copy [tabletop_objects.yaml](config/tabletop_objects.yaml)
and set the measured table height and workspace. Under `objects`, supply a local
surface file or an explicit round profile. The following are alternatives.

```yaml
objects:
  banana:
    surface: banana.npy
  sample_can:
    detector_classes: [can]
    height_m: 0.10
    profile_m: [[0.0, 0.03], [0.10, 0.03]]
    grasp_height_m: 0.07
```

Use dense, area-weighted XYZ surface samples in a NumPy array of shape
`(N, 3)` in metres, with the bounding box centred in XY and its base at Z=0.
Paths are relative to the catalogue. Each profile pair is a height above the
base and a radius in metres. `grasp_offset_m` is a local XY offset.
`grasp_yaw_rad` specifies the closing axis from local +X. Explicit fields
override generated values. Set `grasp_height_m: null` for hover only.

Set the `object_config` ROS parameter to the catalogue path in
[tracking.yaml](config/tracking.yaml) or pass `-p object_config:=/path/to/catalogue.yaml`
to the action server. Use `params_file:=/path/to/tracking.yaml` to select a
different parameter file at launch.
