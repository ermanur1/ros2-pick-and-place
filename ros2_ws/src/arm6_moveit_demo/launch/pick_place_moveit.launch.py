"""
Run AFTER the simulation and MoveIt are up:
    ros2 launch arm6_gazebo sim.launch.py
    ros2 launch arm6_moveit_config moveit_sim.launch.py
    ros2 launch arm6_moveit_demo pick_place_moveit.launch.py
"""
import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.append(os.path.join(get_package_share_directory("arm6_moveit_config"), "launch"))
from common import build_moveit_config  # noqa: E402


def generate_launch_description():
    cfg = build_moveit_config(use_sim=True)
    return LaunchDescription([
        Node(package="arm6_moveit_demo", executable="pick_place_moveit", output="screen",
             parameters=[cfg.robot_description, cfg.robot_description_semantic,
                         cfg.robot_description_kinematics, cfg.joint_limits,
                         {"use_sim_time": True}]),
    ])
