"""
moveit_config_helper.py
Helper functions to build and configure MoveIt 2 parameters for Franka Panda on ROS 2 Humble.
"""

import copy
import os
import sys
import time
from moveit_configs_utils import MoveItConfigsBuilder


def get_moveit_config_dict():
    """Build and return complete MoveIt 2 configuration dictionary for Franka Panda on ROS 2 Humble."""
    builder = MoveItConfigsBuilder("moveit_resources_panda")
    builder.trajectory_execution(file_path="config/gripper_moveit_controllers.yaml")
    mc = builder.to_dict()

    # MoveItPy (MoveItCpp) requires planning_pipelines.pipeline_names rather than the list format
    # returned by Humble's MoveItConfigsBuilder for move_group.
    mc["planning_pipelines"] = {
        "pipeline_names": ["ompl", "pilz_industrial_motion_planner", "chomp"]
    }

    # Configure projection evaluator for OMPL projection-based planners (LBKPIECE, KPIECE, BKPIECE).
    # Upstream moveit_resources_panda_moveit_config ompl_planning.yaml omits projection_evaluator
    # for panda_arm, causing LBKPIECE to fail immediately with 'No projection evaluator specified'.
    if "ompl" in mc:
        if "panda_arm" not in mc["ompl"]:
            mc["ompl"]["panda_arm"] = {}
        mc["ompl"]["panda_arm"]["projection_evaluator"] = "joints(panda_joint1,panda_joint2)"

    # Default motion plan request parameters (used by MoveItCpp PlanningComponent)
    default_request_params = {
        "planning_pipeline": "ompl",
        "planner_id": "RRTConnectkConfigDefault",
        "planning_time": 5.0,
        "planning_attempts": 5,
        "max_velocity_scaling_factor": 0.5,
        "max_acceleration_scaling_factor": 0.5,
    }
    mc["plan_request_params"] = copy.deepcopy(default_request_params)
    mc["ompl"]["plan_request_params"] = copy.deepcopy(default_request_params)

    # Pilz industrial motion planner parameters for linear/Cartesian motions
    mc["pilz_industrial_motion_planner"]["plan_request_params"] = {
        "planning_pipeline": "pilz_industrial_motion_planner",
        "planner_id": "LIN",
        "planning_time": 5.0,
        "planning_attempts": 5,
        "max_velocity_scaling_factor": 0.1,
        "max_acceleration_scaling_factor": 0.1,
    }

    return mc


def ensure_valid_start_state(panda_arm, timeout_sec=3.0):
    """
    Ensure the planning component has received a valid start state from /joint_states,
    and allow time for action server discovery to settle.
    """
    start_time = time.time()
    while time.time() - start_time < timeout_sec:
        curr = panda_arm.get_start_state()
        if curr and curr.joint_positions:
            panda_arm.set_start_state_to_current_state()
            # Allow FastDDS action client/server endpoints for controllers to settle
            time.sleep(1.2)
            return True
        time.sleep(0.1)

    # Fallback to safe known ready state if /joint_states has not arrived yet
    curr = panda_arm.get_start_state()
    if curr:
        curr.set_to_default_values()
        if "ready" in getattr(panda_arm, "named_target_states", []):
            curr.set_to_default_values(panda_arm.planning_group_name, "ready")
        curr.update()
        panda_arm.set_start_state(robot_state=curr)
    else:
        panda_arm.set_start_state(configuration_name="ready")
    time.sleep(1.0)
    return True


def execute_trajectory(moveit, trajectory, group_name=None):
    """
    Safely execute a planned RobotTrajectory via MoveItPy in ROS 2 Humble.
    Note: Humble's MoveItPy.execute takes (group_name, robot_trajectory, blocking=True).
    """
    if group_name is None:
        group_name = trajectory.joint_model_group_name

    tem = moveit.get_trajectory_execution_manager()
    if not tem or not tem.is_managing_controllers():
        print("[WARN] Trajectory execution manager is not active or not managing controllers.")
        print("[INFO] Trajectory planned successfully, but skipping live execution.")
        return False

    print("[INFO] Submitting trajectory to execution manager...")
    try:
        status = moveit.execute(group_name, trajectory)
        if status:
            print(f"[SUCCESS] Trajectory executed successfully: {status.status}")
            return True
        else:
            print(f"[WARN] Trajectory execution completed with status: {status.status}")
            return False
    except Exception as e:
        print(f"[WARN] Execution could not be completed: {e}")
        return False


def clean_exit(code=0):
    """
    Cleanly terminate MoveItPy process in ROS 2 Humble without triggering a native
    C++ destructor/class_loader segmentation fault (exit code 139) during Python shutdown.

    Flushes sys.stdout and sys.stderr before invoking os._exit(code) so all tutorial
    logs and benchmark CSV outputs are preserved while propagating non-zero failure codes.
    """
    try:
        sys.stdout.flush()
        sys.stderr.flush()
    finally:
        os._exit(code)
