"""Publish simulator references for evaluation, independent of RGB tracking."""
import json

import numpy as np


class SceneTelemetry:
    """Share the controller's ROS context and skip USD work without subscribers."""

    def __init__(self, stage, node, config):
        from geometry_msgs.msg import PoseArray
        from std_msgs.msg import Float64MultiArray, String

        self.stage = stage
        self.paths = config["paths"]
        self.names = String(data=json.dumps([path.rsplit("/", 1)[-1] for path in self.paths]))
        self.period = 1. / config["rate_hz"]
        self.last_time = None
        self.last_error = None
        self.labels = node.create_publisher(String, "object_names", 1)
        self.origins = node.create_publisher(PoseArray, "object_poses", 1)
        self.boxes = node.create_publisher(PoseArray, "object_box_poses", 1)
        self.sizes = node.create_publisher(Float64MultiArray, "object_dimensions", 1)

    def update(self):
        from isaacsim.core.simulation_manager import SimulationManager

        now = SimulationManager.get_simulation_time()
        if self.last_time is not None and 0 <= now - self.last_time < self.period - 1e-9:
            return
        self.last_time = now
        if not any(p.get_subscription_count() for p in (self.labels, self.origins, self.boxes, self.sizes)):
            return
        try:
            self.publish(now)
            self.last_error = None
        except Exception as exc:
            # A missing object in an edited scene should not interrupt a controller.
            if str(exc) != self.last_error:
                import carb
                carb.log_error(f"Scene telemetry: {exc}")
                self.last_error = str(exc)

    def publish(self, now):
        from geometry_msgs.msg import PoseArray
        from pxr import Gf, Usd, UsdGeom
        from std_msgs.msg import Float64MultiArray, MultiArrayDimension

        time = Usd.TimeCode(now * self.stage.GetTimeCodesPerSecond())
        xforms = UsdGeom.XformCache(time)
        bounds = UsdGeom.BBoxCache(time, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        origins = PoseArray()
        origins.header.frame_id = "world"
        stamp = origins.header.stamp
        stamp.sec, stamp.nanosec = divmod(round(now * 1e9), 1_000_000_000)
        boxes = PoseArray(header=origins.header)
        sizes = Float64MultiArray()
        count = len(self.paths)
        sizes.layout.dim = [MultiArrayDimension(label="objects", size=count, stride=3 * count),
                            MultiArrayDimension(label="xyz", size=3, stride=3)]
        for path in self.paths:
            prim = self.stage.GetPrimAtPath(path)
            if not prim or not prim.IsActive():
                raise ValueError(f"Missing object at {path}")
            local = bounds.ComputeUntransformedBound(prim).ComputeAlignedRange()
            if local.IsEmpty():
                raise ValueError(f"No geometry at {path}")
            transform = xforms.GetLocalToWorldTransform(prim)
            orientation = transform.RemoveScaleShear().ExtractRotationQuat().GetNormalized()
            origins.poses.append(_pose(transform.ExtractTranslation(), orientation))
            boxes.poses.append(_pose(transform.Transform(local.GetMidpoint()), orientation))
            sizes.data.extend(float(local.GetSize()[i] * transform.TransformDir(Gf.Vec3d.Axis(i)).GetLength())
                              for i in range(3))
        if not np.isfinite(sizes.data).all():
            raise ValueError("Invalid USD bounds")
        self.labels.publish(self.names)
        self.origins.publish(origins)
        self.boxes.publish(boxes)
        self.sizes.publish(sizes)


def _pose(position, quaternion):
    from geometry_msgs.msg import Pose

    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    pose.orientation.x, pose.orientation.y, pose.orientation.z = map(float, quaternion.GetImaginary())
    pose.orientation.w = float(quaternion.GetReal())
    return pose
