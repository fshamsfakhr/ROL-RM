# FR3 in Isaac Sim

Build and source the simulation package:

```bash
cd ~/ROL-RM
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to fr3_isaac
source install/setup.bash
```

Pick one controller in the shared launch:

```bash
ros2 launch fr3_isaac fr3.launch.py                       # Cartesian impedance and RGB tracking
ros2 launch fr3_isaac fr3.launch.py controller:=effort     # Joint effort control
ros2 launch fr3_isaac fr3.launch.py controller:=position   # Joint position control
```

Effort and position modes start from the pose saved in the scene. The fixed and primary wrist
cameras start in all three modes. Cartesian mode also starts the RGB tracking action server.

The wrist RealSense publishes color and depth on `/fr3_realsense_camera/color` and
`/fr3_realsense_camera/depth`. The default `optimal` mount aims its optical axis at the cup rim at the standard TCP hover.
With `realsense_camera_pose:=optimal2`, the second D455 sits against the opposite
side of the hand, tilted 13.9° inward from the fingertip direction. At the 140 mm
TCP hover its 55.5° horizontal field of view frames the cup body and handle.
The primary camera centers the rim. The second camera publishes
under `/fr3_realsense_camera_lower` with its own color and depth optical frames.

## Cartesian target following

Wait for `TARGET FOLLOWING READY`. The arm first moves to its normal bent home pose
with open fingers, then switches to Cartesian impedance.

Select **World → target** in Isaac's Stage panel, press **W** (Move), and drag
its arrows. The handle starts unselected, 2 cm beyond the finger TCP.
It is a transform that you can edit in the viewport while the wrist cameras
see only the scene. Dragging it takes control from an active RGB tracking goal.
The arm follows while keeping its starting hand orientation and offset. Move within the
arm's reachable workspace. Slow and moderate drags track closely. Rapid drags
and reversals are softened: the arm accelerates and brakes gradually instead
of copying sudden target jumps. Its reference is limited to **0.35 m/s** and
**0.8 m/s²**, both in simulation time. It catches up smoothly when you stop.

To tune the Cartesian reference, edit `max_speed` and `max_acceleration` under
`/target_following` in the [controller YAML](config/controllers.yaml) and relaunch.

Stop → Play resets the handle beside the fingers and reactivates Cartesian
control. Ctrl+C closes the simulation and tracking node together.

For scripts, publish `geometry_msgs/PoseStamped` to
`/target_following/set_target` with `header.frame_id: world` and a position in
metres (orientation is ignored). `/target_following/target_pose` reports the
handle position; `/fr3/cartesian_impedance/current_pose` reports the actual TCP.
