"""FR3 joint names, controller interfaces and settling tolerances."""

JOINTS = [f"fr3_joint{i}" for i in range(1, 8)]
FINGER_JOINTS = ["fr3_finger_joint1", "fr3_finger_joint2"]
NS = "/fr3"
POSITION_TOL = 0.001
STOP_TOL = 0.005
GRIPPER_TOL = 0.0005
GRIPPER_STOP_TOL = 0.005
OWNER = "arm_cartesian_controller"
PREFIX = NS + "/cartesian_impedance"
ARM_CONTROLLERS = {"effort": "arm_controller", "position": "arm_position_controller", "cartesian": OWNER}
