#!/usr/bin/env python3
"""
Sideways joint-space control demo for the Franka Panda 7-DOF arm.

Demonstrates explicit joint control of `panda_joint1` (base yaw joint) to swing
the robot sideways to the left (+Y), sideways to the right (-Y), or sweep both
sides and return to the baseline `ready` configuration.
"""

import argparse
import math
import sys
import time

from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
import rclpy
from rclpy.node import Node
from panda_moveit2_tutorials.moveit_config_helper import (
    clean_exit,
    ensure_valid_start_state,
    execute_trajectory,
    get_moveit_config_dict,
)


READY_JOINTS = [
    0.0,
    -math.pi / 4.0,
    0.0,
    -3.0 * math.pi / 4.0,
    0.0,
    math.pi / 2.0,
    math.pi / 4.0,
]

MAX_SAFE_JOINT1_RAD = 2.80  # Soft URDF limit for panda_joint1 is +/- 2.8973 rad


def _read_options(cli_args):
    """Read direction and angle_rad from ROS parameters or CLI flags."""
    parser = argparse.ArgumentParser(description="Move Franka Panda sideways via panda_joint1")
    parser.add_argument(
        "--direction",
        choices=("sweep", "left", "right", "center"),
        default="sweep",
        help="Motion direction: sweep (left->right->center), left, right, or center",
    )
    parser.add_argument(
        "--angle",
        type=float,
        default=0.7854,
        help="Absolute yaw angle in radians for panda_joint1 (default: 0.7854 rad / 45 deg)",
    )
    known, _ = parser.parse_known_args(cli_args)

    param_node = Node("sideways_joint_control")
    param_node.declare_parameter("direction", known.direction)
    param_node.declare_parameter("angle_rad", float(known.angle))

    direction = str(param_node.get_parameter("direction").value).strip().lower()
    angle_rad = float(param_node.get_parameter("angle_rad").value)
    param_node.destroy_node()

    if direction not in ("sweep", "left", "right", "center"):
        print(f"[WARN] Unknown direction '{direction}', defaulting to 'sweep'.")
        direction = "sweep"

    angle_rad = min(abs(angle_rad), MAX_SAFE_JOINT1_RAD)
    return direction, angle_rad


def _move_to_joint_target(moveit, panda_arm, robot_model, joint_values, label):
    """Plan and execute a joint-space motion for `panda_arm`."""
    rs = RobotState(robot_model)
    rs.set_to_default_values()
    rs.set_joint_group_positions("panda_arm", joint_values)
    rs.update()

    deg = math.degrees(joint_values[0])
    print(f"[INFO] Moving to {label} (panda_joint1 = {joint_values[0]:+.4f} rad / {deg:+.1f} deg)...")

    panda_arm.set_start_state_to_current_state()
    panda_arm.set_goal_state(robot_state=rs)

    plan_res = panda_arm.plan()
    if not (plan_res and plan_res.trajectory and len(plan_res.trajectory) > 0):
        print(f"[ERROR] Failed planning joint motion for '{label}'.")
        return False

    print(f"[SUCCESS] Planned '{label}' trajectory ({len(plan_res.trajectory)} waypoints).")
    if not execute_trajectory(moveit, plan_res.trajectory):
        print(f"[ERROR] Failed executing joint motion for '{label}'.")
        return False

    time.sleep(0.3)
    return True


def main():
    cli_args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    rclpy.init()

    direction, angle_rad = _read_options(cli_args)

    print("[INFO] Initializing MoveItPy for sideways_joint_control...")
    moveit = MoveItPy(node_name="sideways_joint_control", config_dict=get_moveit_config_dict())
    panda_arm = moveit.get_planning_component("panda_arm")
    robot_model = moveit.get_robot_model()

    ensure_valid_start_state(panda_arm)

    # Establish known 'ready' pose before executing sideways sweep
    if not _move_to_joint_target(moveit, panda_arm, robot_model, list(READY_JOINTS), "ready (center)"):
        clean_exit(1)

    sequence = []
    if direction == "left":
        sequence.append((+angle_rad, "sideways LEFT (+Y)"))
    elif direction == "right":
        sequence.append((-angle_rad, "sideways RIGHT (-Y)"))
    elif direction == "sweep":
        sequence.extend([
            (+angle_rad, "sideways LEFT (+Y)"),
            (-angle_rad, "sideways RIGHT (-Y)"),
            (0.0, "center (ready)"),
        ])
    # direction == "center" already completed above

    all_ok = True
    for j1_angle, label in sequence:
        target_joints = list(READY_JOINTS)
        target_joints[0] = j1_angle
        if not _move_to_joint_target(moveit, panda_arm, robot_model, target_joints, label):
            all_ok = False
            break

    if all_ok:
        print(f"[INFO] sideways_joint_control ({direction}) completed successfully.")
    clean_exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
