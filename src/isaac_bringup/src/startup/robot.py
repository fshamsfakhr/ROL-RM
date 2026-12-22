"""Temporary USD overrides for the FR3 and its ros2_control settings."""

from ..constants import FINGER_JOINTS, JOINTS, NS
from ..control import configure_grasp
from ..scene import apply_object_physics
from ..scene.carrier import configure_carrier


def configure_robot(stage, settings, config_path):
    """Write asset-specific effort limits and suspend gravity until control is active."""
    import yaml
    from pxr import Gf, PhysxSchema, Usd, UsdPhysics

    physics = settings["robot"]
    robot_path = settings["robot_prim_path"]
    robot = stage.GetPrimAtPath(robot_path)
    if not robot.IsValid():
        raise ValueError(f"No robot at {robot_path}")
    with open(settings["controller_config"]) as stream:
        config = yaml.safe_load(stream)
    gains = config[NS + "/arm_controller"]["ros__parameters"]["gains"]
    bodies, driven = [], set()
    roots = 0
    for prim in Usd.PrimRange(robot):
        name = prim.GetName()
        if name in FINGER_JOINTS:
            if not prim.IsA(UsdPhysics.PrismaticJoint):
                raise ValueError(f"Expected a prismatic finger joint at {prim.GetPath()}")
            # Command both fingers independently so both report measured feedback.
            prim.RemoveAPI(PhysxSchema.PhysxMimicJointAPI, "rotX")
            drive = UsdPhysics.DriveAPI.Apply(prim, "linear")
            drive.CreateMaxForceAttr(physics["finger_max_force"])
        elif name in JOINTS:
            if name in driven or not prim.HasAPI(UsdPhysics.DriveAPI, "angular"):
                raise ValueError(f"Expected one driven {name} under {robot_path}")
            driven.add(name)
            drive = UsdPhysics.DriveAPI(prim, "angular")
            limit = float(drive.GetMaxForceAttr().Get())
            gains[name].update(i_clamp_max=limit, i_clamp_min=-limit,
                               u_clamp_max=limit, u_clamp_min=-limit)
        if name in FINGER_JOINTS or name in JOINTS:
            # The backend zeros the cached position gains while effort control is active.
            drive.CreateStiffnessAttr(physics["drive_stiffness"])
            drive.CreateDampingAttr(physics["drive_damping"])
            drive.CreateTypeAttr("force")
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            if name in ("fr3_link8", "fr3_hand_tcp"):
                # Prevent PhysX from giving a coordinate frame a 1 kg fallback mass.
                mass = UsdPhysics.MassAPI.Apply(prim)
                mass.CreateMassAttr(physics["frame_mass"])
                mass.CreateDiagonalInertiaAttr(Gf.Vec3f(physics["frame_inertia"]))
            body = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            body.CreateDisableGravityAttr(True)
            bodies.append(body)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            roots += 1
            phys = PhysxSchema.PhysxArticulationAPI.Apply(prim)
            phys.CreateSolverPositionIterationCountAttr(physics["solver_position_iterations"])
            phys.CreateSolverVelocityIterationCountAttr(physics["solver_velocity_iterations"])
            phys.CreateEnabledSelfCollisionsAttr(True)
    if roots != 1 or driven != set(JOINTS):
        raise ValueError(f"Expected one articulation root and all seven driven joints under {robot_path}")
    wrist = stage.GetPrimAtPath(robot_path + "/fr3_link7")
    UsdPhysics.FilteredPairsAPI.Apply(wrist).CreateFilteredPairsRel().AddTarget(robot_path + "/fr3_hand")
    configure_carrier(stage, robot_path)
    apply_object_physics(stage, settings.get("objects", {}))
    configure_grasp(stage, robot_path)
    with open(config_path, "w") as stream:
        yaml.safe_dump(config, stream)
    return bodies


def ensure_clock(stage):
    """Publish /clock once per physics tick unless the stage already supplies it."""
    import omni.graph.core as og

    clock = "isaacsim.ros2.bridge.ROS2PublishClock"
    if any(prim.GetAttribute("node:type").Get() == clock for prim in stage.Traverse()):
        return
    path = "/FR3Clock"
    while stage.GetPrimAtPath(path).IsValid():
        path += "_"
    keys = og.Controller.Keys
    og.Controller.edit({
        "graph_path": path, "evaluator_name": "execution",
        "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
    }, {
        keys.CREATE_NODES: [("Tick", "isaacsim.core.nodes.OnPhysicsStep"),
                            ("Time", "isaacsim.core.nodes.IsaacReadSimulationTime"), ("Publish", clock)],
        keys.CONNECT: [("Tick.outputs:step", "Publish.inputs:execIn"),
                       ("Time.outputs:simulationTime", "Publish.inputs:timeStamp")],
    })
