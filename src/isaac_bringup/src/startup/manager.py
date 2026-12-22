"""Export Isaac's control URDF and start ros2_control on the simulation thread."""

import time

from ..constants import JOINTS, NS


def setup_control(stage, robot_path, directory):
    from isaacsim.asset.exporter.urdf.converter.usd_to_urdf import UsdToUrdfConverter
    from isaacsim.ros2.control import urdf_synth
    from isaacsim.ros2.control.bindings import _isaacsim_ros2_control as backend

    def postprocess(root):
        # Isaac 6.1 normally drops the fixed arm-to-hand link. Keep the full subtree.
        urdf_synth._prune_to_control_tree(root, [JOINTS[0]])
        urdf_synth._fix_joint_limits(root)
        urdf_synth._fix_root_link_inertia(root)
        block = urdf_synth.synthesize_hardware_block(
            stage, urdf_synth.discover_articulations(stage, robot_path)[0],
            joint_scope=stage.GetPrimAtPath(robot_path))
        root.append(urdf_synth.hardware_block_to_xml(block))

    urdf = directory / "robot.urdf"
    UsdToUrdfConverter(stage, robot_path, mesh_path_prefix="file://").convert(
        str(urdf), postprocess=postprocess)
    result = backend.setup_cm(
        articulation_path=robot_path, urdf_xml=urdf.read_text(),
        controller_yaml_path=str(directory / "controllers.yaml"), ns_name=NS.strip("/"),
        publish_robot_description=True, use_sim_time=True)
    if result != 0:
        raise RuntimeError(f"FR3 controller manager setup failed ({result})")


async def start_controllers(stage, settings, directory):
    import omni.kit.app
    import omni.timeline
    import omni.usd
    import rclpy
    from controller_manager_msgs.srv import ConfigureController, LoadController, SwitchController
    from isaacsim.ros2.control import Ros2ControlManager
    from isaacsim.ros2.control.bindings import _isaacsim_ros2_control as backend
    from rclpy.context import Context
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    app = omni.kit.app.get_app()
    timeline = omni.timeline.get_timeline_interface()
    context = Context()
    startup = settings["startup"]
    robot_path = settings["robot_prim_path"]
    configured = False
    node = executor = None

    async def wait_for(condition, label):
        deadline = time.monotonic() + startup["timeout"]
        while not condition():
            if omni.usd.get_context().get_stage() != stage or timeline.is_stopped():
                raise RuntimeError("FR3 startup interrupted by timeline or stage change")
            executor.spin_once(timeout_sec=0)
            # Process replies queued during a long render before judging the deadline.
            if condition():
                return
            if time.monotonic() > deadline:
                raise TimeoutError(f"FR3 startup timed out waiting for {label}")
            await app.next_update_async()

    async def call(kind, service, **kwargs):
        client = node.create_client(kind, NS + "/controller_manager/" + service)
        try:
            await wait_for(client.service_is_ready, service)
            future = client.call_async(kind.Request(**kwargs))
            await wait_for(future.done, service)
            if not future.result().ok:
                raise RuntimeError(service + " failed")
        finally:
            node.destroy_client(client)

    rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node("fr3_startup", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        timeline.play()
        for _ in range(5):
            await app.next_update_async()
        await wait_for(backend.is_ready, "ROS 2 control backend")
        timeline.pause()
        await app.next_update_async()
        if omni.usd.get_context().get_stage() != stage:
            raise RuntimeError("FR3 startup interrupted by a scene change")
        setup_control(stage, robot_path, directory)
        configured = True
        timeline.play()
        active = startup["active_controllers"]
        for name in active + startup["inactive_controllers"]:
            await call(LoadController, "load_controller", name=name)
            await call(ConfigureController, "configure_controller", name=name)
        await call(SwitchController, "switch_controller", activate_controllers=active,
                   strictness=SwitchController.Request.STRICT,
                   timeout=Duration(seconds=startup["timeout"]).to_msg())
    except BaseException:
        if configured and omni.usd.get_context().get_stage() == stage:
            timeline.stop()
            Ros2ControlManager.teardown(robot_path)
        raise
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        context.try_shutdown()
