"""
MoveIt + RViz with a FAKE robot (no Gazebo). Good for learning MoveIt on its own:
drag the interactive marker in RViz, press "Plan & Execute".
    ros2 launch arm6_moveit_config demo.launch.py
"""
import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from common import build_moveit_config  # noqa: E402


def generate_launch_description():
    cfg = build_moveit_config(use_sim=False)
    controllers = os.path.join(get_package_share_directory("arm6_gazebo"), "config", "controllers.yaml")
    rviz_cfg = os.path.join(get_package_share_directory("arm6_moveit_config"), "config", "moveit.rviz")

    # --param-file passes each controller its settings (needed on Lyrical, fine on Jazzy)
    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    arguments=[name, "--param-file", controllers])

    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[cfg.robot_description]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers], remappings=[("~/robot_description", "/robot_description")],
             output="screen"),
        spawner("joint_state_broadcaster"),
        spawner("arm_controller"),
        spawner("gripper_controller"),
        Node(package="moveit_ros_move_group", executable="move_group",
             parameters=[cfg.to_dict()], output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg],
             parameters=[cfg.robot_description, cfg.robot_description_semantic,
                         cfg.robot_description_kinematics, cfg.planning_pipelines, cfg.joint_limits]),
    ])
