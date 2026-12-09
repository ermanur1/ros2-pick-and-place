"""
MoveIt + RViz connected to the robot in GAZEBO.
Start the simulation first:
    ros2 launch arm6_gazebo sim.launch.py
then:
    ros2 launch arm6_moveit_config moveit_sim.launch.py
"""
import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from common import build_moveit_config  # noqa: E402


def generate_launch_description():
    cfg = build_moveit_config(use_sim=True)
    rviz_cfg = os.path.join(get_package_share_directory("arm6_moveit_config"), "config", "moveit.rviz")
    sim_time = {"use_sim_time": True}
    return LaunchDescription([
        Node(package="moveit_ros_move_group", executable="move_group",
             parameters=[cfg.to_dict(), sim_time], output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg],
             parameters=[cfg.robot_description, cfg.robot_description_semantic,
                         cfg.robot_description_kinematics, cfg.planning_pipelines,
                         cfg.joint_limits, sim_time]),
    ])
