"""Shared MoveIt configuration for the launch files in this package."""
import os
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def build_moveit_config(use_sim: bool):
    xacro_file = os.path.join(get_package_share_directory("arm6_description"), "urdf", "arm6.urdf.xacro")
    controllers = os.path.join(get_package_share_directory("arm6_gazebo"), "config", "controllers.yaml")
    return (
        MoveItConfigsBuilder("arm6", package_name="arm6_moveit_config")
        .robot_description(file_path=xacro_file,
                           mappings={"use_sim": "true" if use_sim else "false",
                                     "controllers_file": controllers})
        .robot_description_semantic(file_path="config/arm6.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"], default_planning_pipeline="ompl")
        .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
        .to_moveit_configs()
    )
