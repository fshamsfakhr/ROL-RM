# RealSense camera visualisation

This optional ROS 2 package filters a depth point cloud and opens RViz with RGB,
depth, filtered points and transforms. The [FR3 simulator](../isaac_bringup/README.md)
publishes the camera streams. The [RGB tracker](../rgb_tracking/README.md) runs
independently of this package.

Start the example with `ros2 launch isaac_bringup fr3.launch.py`.
In a second terminal at the repository root, run the visualiser.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select realsense_camera
source install/setup.bash
ros2 launch realsense_camera realsense_camera.launch.py
```

The filter subscribes to `/fr3_realsense_camera/depth/points_raw` and publishes
`/fr3_realsense_camera/depth/points`. The [RViz configuration](rviz/realsense_camera.rviz)
uses the `world` frame. Closing RViz stops the filter.

| Launch argument | Default | Meaning |
| --- | --- | --- |
| `use_sim_time` | `true` | Use the simulator clock |
| `max_range_m` | `1.2` | Maximum point range in metres |
| `point_stride` | `4` | Sampling stride |
