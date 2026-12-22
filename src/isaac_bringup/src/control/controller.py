"""Bridge ROS parameters and pose topics to the PhysX pre-step servo."""
from ..constants import NS, PREFIX
from .arm import Arm
from .gripper import Gripper
from .impedance import parameter_callback
from .modes import ControllerModes
from .reference import normalize_quaternion


class CartesianImpedanceController:
    def __init__(self, robot_path, stage_id, settings):
        import omni.physics.tensors as tensors
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions

        self.robot_path = robot_path
        self.context = Context()
        self.node = self.executor = self.callback = None
        self.gripper = self.modes = None
        self.closed = False
        self.last_error = None
        self._publish_elapsed = self._ros_elapsed = 0.
        self._simulation_time = SimulationManager.get_simulation_time
        self._PoseStamped = PoseStamped
        self.sim = tensors.create_simulation_view("numpy", stage_id=stage_id)
        self.view = self.sim.create_articulation_view(robot_path)
        try:
            rclpy.init(context=self.context, signal_handler_options=SignalHandlerOptions.NO)
            self.node = rclpy.create_node("cartesian_impedance", namespace=NS, context=self.context)
            defaults = {"velocity_feedforward": 0., "max_linear_acceleration": 0.,
                        **settings["cartesian_impedance"]}
            parameters = {k: self.node.declare_parameter(k, v).value for k, v in defaults.items()}
            self.arm = Arm(self.view, parameters)
            self.tcp, self.base = self.arm.tcp, self.arm.base
            self.node.add_on_set_parameters_callback(parameter_callback(self.arm))
            self.node.create_subscription(PoseStamped, PREFIX + "/target_pose", self._target, 1)
            self.publisher = self.node.create_publisher(PoseStamped, PREFIX + "/current_pose", 1)
            # A service awaiting a controller-manager response must allow its client's callback.
            group = ReentrantCallbackGroup()
            self.modes = ControllerModes(self.node, self.arm, group, self._simulation_time)
            self.gripper = Gripper(self, group, settings)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            # Apply after ros2_control writes and pending drive-gain switches, before integration.
            self.callback = SimulationManager.register_callback(
                self._step, SimulationEvent.PHYSICS_PRE_STEP, order=10000)
        except BaseException:
            self.close()
            raise

    @property
    def owner_active(self):
        return self.modes.active

    @property
    def enabled(self):
        return not self.closed and self.arm.enabled

    def _target(self, message):
        try:
            self.arm.set_target(message)
        except (ValueError, TypeError) as error:
            self.node.get_logger().warning("Rejected Cartesian target: " + str(error))

    def _publish(self, pose):
        message = self._PoseStamped()
        message.header.frame_id = "world"
        stamp = round(self._simulation_time() * 1e9)
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        p, q = message.pose.position, message.pose.orientation
        p.x, p.y, p.z = map(float, pose[:3])
        q.x, q.y, q.z, q.w = map(float, normalize_quaternion(pose[3:]))
        self.publisher.publish(message)

    def _step(self, dt, _context):
        if self.closed:
            return
        try:
            # Run ROS callbacks at 250 Hz and publish at 100 Hz without slowing the torque loop.
            self._ros_elapsed += dt
            if self.modes.switching or self._ros_elapsed >= .004:
                self._ros_elapsed %= .004
                for _ in range(3 if self.modes.switching else 1):
                    self.executor.spin_once(timeout_sec=0)
            self.gripper.step(dt)
            pose = self.arm.pose()
            self._publish_elapsed += dt
            if self._publish_elapsed >= .01:
                self._publish_elapsed %= .01
                self._publish(pose)
            if self.enabled and self.owner_active:
                self.arm.step(dt, pose, self.gripper.payload)
        except Exception as error:
            import omni.timeline
            self.arm.disable()
            if str(error) != self.last_error:
                self.node.get_logger().error("Cartesian controller stopped: " + str(error))
                self.last_error = str(error)
            omni.timeline.get_timeline_interface().pause()

    def close(self):
        from isaacsim.core.simulation_manager import SimulationManager
        self.closed = True
        if self.callback is not None:
            SimulationManager.deregister_callback(self.callback)
            self.callback = None
        for component in (self.gripper, self.modes):
            if component is not None:
                component.close()
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        self.context.try_shutdown()
