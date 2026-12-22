"""Validate joint and gripper command requests against the published URDF."""

import argparse
import math
import signal
import xml.etree.ElementTree as ET

from ..constants import FINGER_JOINTS, GRIPPER_STOP_TOL, GRIPPER_TOL, JOINTS, POSITION_TOL, STOP_TOL
from .feedback import JointMonitor
from .trajectory import JointGroup, run_trajectories


def gripper_target(value):
    if value in ("open", "close"):
        return value
    try:
        width = float(value)
    except ValueError:
        raise argparse.ArgumentTypeError("Use open, close, or a gripper width in metres") from None
    if not math.isfinite(width) or not 0 <= width <= 0.08:
        raise argparse.ArgumentTypeError("Gripper width must be between 0 and 0.08 metres")
    return width


def joint_groups(description, q, grip, mode):
    limits = {j.attrib["name"]: j.find("limit") for j in ET.fromstring(description).findall("joint")}
    groups = {}
    if q is not None:
        for name, value in zip(JOINTS, q):
            limit = limits[name].attrib
            lo, hi = float(limit["lower"]) + 0.01, float(limit["upper"]) - 0.01
            if not lo <= value <= hi:
                raise ValueError(f"{name}: {value} outside permitted range [{lo:.4f}, {hi:.4f}]")
        velocity, acceleration, jerk = 0.35, 0.7, 2.
        if mode == "position":
            velocity = min(1.5, *(float(limits[j].attrib["velocity"]) for j in JOINTS))
            acceleration, jerk = 3., 12.
        groups["arm"] = JointGroup(JOINTS, q, POSITION_TOL, STOP_TOL, velocity, acceleration, jerk)
    if grip is not None:
        if any(limits.get(name) is None for name in FINGER_JOINTS):
            raise RuntimeError("Gripper control is not loaded")
        lower = max(float(limits[name].attrib["lower"]) for name in FINGER_JOINTS)
        upper = min(float(limits[name].attrib["upper"]) for name in FINGER_JOINTS)
        width = 2 * upper if grip == "open" else 2 * lower if grip == "close" else grip
        if not 2 * lower - 1e-8 <= width <= 2 * upper + 1e-8:
            raise ValueError(f"Gripper width must be between {2*lower:.6f} and {2*upper:.6f} m")
        position = min(upper, max(lower, width / 2))
        groups["gripper"] = JointGroup(FINGER_JOINTS, [position, position], GRIPPER_TOL,
                                        GRIPPER_STOP_TOL, 0.02, 0.1, 0.5)
    return groups


def execute(args):
    import rclpy
    from rclpy.signals import SignalHandlerOptions

    q = args.q if args.command == "move" else None
    mode = "position" if q is not None and args.controller == "position" else "effort"
    minimum = 0.2 if mode == "position" else 3.
    seconds = args.seconds if args.seconds is not None else (1. if mode == "position" else 5.)
    grip = args.gripper if args.command == "move" else args.target
    read_only = args.command == "gripper" and grip == "state"
    if q is not None and (len(q) != len(JOINTS) or not all(math.isfinite(v) for v in q)):
        raise ValueError("Use seven finite joint angles")
    if not math.isfinite(seconds) or seconds < minimum:
        raise ValueError(f"Use --seconds >= {minimum:g} for {mode} control")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("fr3_command")
    previous_handler = signal.getsignal(signal.SIGINT)
    try:
        monitor = JointMonitor(node)
        signal.signal(signal.SIGINT, monitor.interrupt)
        monitor.wait_for(lambda: monitor.msg is not None and (read_only or monitor.description), 20)
        if read_only:
            monitor.print_gripper()
            return
        groups = joint_groups(monitor.description, q, grip, mode)
        start, _ = monitor.settle(groups)
        if q is not None and monitor.switch_arm(mode):
            # Activation uses the measured pose. Re-read after the new mode settles.
            start, _ = monitor.settle(groups)
        run_trajectories(monitor, groups, start, mode, seconds)
        positions, worst = monitor.settle(groups, check_targets=True, hold=0.5)
        for name, (error, speed) in worst.items():
            unit = "rad" if name == "arm" else "m"
            print(f"PASS {name}: 0.5 s hold, max error={error:.7f} {unit}, max speed={speed:.7f} {unit}/s")
        if q is not None:
            print("Measured q:", [round(v, 7) for v in positions["arm"]])
        if grip is not None:
            monitor.print_gripper()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        signal.signal(signal.SIGINT, previous_handler)
