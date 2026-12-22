# From a wrist image to a grasp

[Run the FR3 example](../README.md#run-the-fr3-example) · [Add an object](../src/isaac_bringup/sim/assets/README.md)

A pixel gives a direction from the camera. ROL-RM recovers distances in metres by combining the calibrated view with two known quantities, the size of the object and the elevation of the surface it rests on. The object must be stationary and resting in its modelled orientation.

## From a goal to a grasp

1. **Explore and track.** The [camera mount](#camera-mount) angles the RealSense D455 towards the grasp area while leaving room for the forearm to move. The arm scans the workspace and [YOLOE](https://docs.ultralytics.com/models/yoloe/) detects and segments the requested object by name.
2. **Estimate the position.** The tracker fits the model to the detected box or silhouette by least squares. This gives X and Y, plus yaw for asymmetric objects. The centre’s Z coordinate is half the model height above the surface.
3. **Grasp and lift.** The planner finds opposing contact points that fit the FR3 gripper. The arm moves above the target, aligns the fingers and descends. Once both fingers make contact, the arm lifts the object 10 cm.

[Localisation method](#localisation-from-rgb) · [Camera bracket (STEP)](../src/isaac_bringup/sim/assets/d455_bracket/cad/d455_bracket.step) · [Pickup gallery](gallery.md)

## Camera mount

The D455 sits to one side of the Franka Research 3 hand. This leaves space between the open fingers and lets the camera see the intended contact area. Placing the camera higher risks contact with the forearm as the wrist turns. Moving it towards the fingers reduces that risk but leaves less space above neighbouring objects.

<a href="../readme_assets/d455-bracket/wrist.webp"><img src="../readme_assets/d455-bracket/wrist.webp" width="49%" alt="D455 and slotted bracket mounted to the FR3 hand"></a>
<a href="../readme_assets/d455-bracket/detail.webp"><img src="../readme_assets/d455-bracket/detail.webp" width="49%" alt="Side view showing clearance between the camera and the forearm"></a>

The [default mount](../src/isaac_bringup/config/realsense_camera_poses.yaml) places the housing at **[−120, 0, −16] mm** in the `fr3_hand` frame. With the gripper pointing down, the optical axis tilts **35.93°** from vertical. At the reference hover, the tool centre point (TCP) is 140 mm above world zero and the cup rim centre projects to pixel **(320, 240)** in the 640 × 480 image.

That alignment holds at one height. Raising the hand moves the centre of the tilted view across the table. The [survey planner](../src/rgb_tracking/src/survey.py) projects the four image corners onto the target height to space the search views. During confirmation it offsets the wrist to centre the object, then places the TCP above the estimated position. The fit uses `CameraInfo` and the optical frame’s world transform at the image timestamp. Even with `optimal2`, only the primary RGB stream drives localisation.

The [STEP assembly](../src/isaac_bringup/sim/assets/d455_bracket/cad/d455_bracket.step) uses millimetres in the hand frame. The [simulation model](../src/isaac_bringup/sim/assets/d455_bracket/model.usdc) connects the hand flange to the camera’s tripod socket. PhysX includes the 48 g bracket and 103 g camera in the hand’s mass and collision geometry. If you change the mount, update both the model and the camera transform, then recheck clearance over the full motion.

## Search and detection

The [workspace](../src/rgb_tracking/config/tabletop_objects.yaml) describes a square search area on a horizontal surface. For the supplied scene, the centre is `[0.36905, -0.06544]` m, the half-width is 0.225 m and the surface is at Z = 0.001824 m. The nominal survey height is 0.635 m. The confirmation view uses at most 0.45 m. Both are world heights of a marker 20 mm below the TCP. Changing them leaves the physical USD plate in place.

[YOLOE](https://docs.ultralytics.com/models/yoloe/) provides real-time open-vocabulary detection and segmentation. The tracker derives a text prompt from the object name, then matches detections across frames by label, size and proximity. Override `tracking.detector_classes` if the detector identifies only one part of the object.

## Localisation from RGB

At launch, the [geometry analyser](../src/rgb_tracking/src/geometry.py) samples the scaled model in local coordinates. It chooses one of two fits.

**Round bodies.** Each visible edge of the detection box defines a plane through the camera centre. For a candidate vertical axis, the object’s horizontal rings must lie inside those planes. The outermost ring in each direction touches its plane. A [least-squares fit](../src/rgb_tracking/src/vision.py) solves for the common axis in X and Y using at least three edges. A clipped edge contributes no constraint.

![Vertical section through two planes tangent to a cup, alongside its horizontal model rings](../readme_assets/box-geometry.svg)

**Asymmetric bodies.** A bounding box alone cannot tell which way a banana bends. The [silhouette solver](../src/rgb_tracking/src/silhouette.py) compares the full RGB mask with the model at candidate yaw angles. It refines X, Y and yaw by weighted least squares and checks the projected overlap. If another object hides part of the outline, detection may succeed while the fit fails.

For both fits, **centre Z = surface Z + half the model height**. The tracker requires three consistent fits for the same track. It publishes a resting position in world metres and, for asymmetric models, yaw about world Z. Roll and pitch follow the model. Spawn coordinates, simulator object poses, depth images and measured point clouds never enter the fit. The red preview caption is a simulator reference for comparison.

## Grasp and lift

The [grasp planner](../src/rgb_tracking/src/grasps.py) checks opposing surfaces against the FR3’s 80 mm opening, allowing up to 77 mm for the object. For round profiles it searches down from the top for accessible side walls. For other shapes it tests different closing angles and offsets, so a banana can be grasped across the curved body even when its bounding-box centre lies in empty space.

The arm clears the tallest configured model during travel. At hover it aligns the fingers, descends under Cartesian impedance control and closes the gripper. Isaac checks contact on both fingers before the 100 mm lift. The [action result](../src/rgb_tracking/action/ObjectTracking.action) describes the resting position. The image-based clearance check can miss hidden obstacles. Porting pickup to another robot requires its hand geometry, reach limits, controller and gripper interfaces.

### Tracking through pickup

The white dot at the centre of the viewport box follows the running mean of accepted RGB positions. The box uses the scaled model dimensions and fitted yaw. For round objects it covers the fitted body, excluding features such as handles whose direction is unknown.

The object stays at its estimated resting pose while the hand descends. Once both fingers confirm contact, the tracker records the object's position and orientation relative to the tool centre point (TCP). Each measured TCP pose then moves and rotates the box. The midpoint between the FR3 fingers can shift under load, so the tracker adds half the difference between the two finger joint positions along the tool's Y axis. Slip or rotation inside the grasp can still cause error.
