"""
Run AFTER the simulation is up:
    ros2 launch arm6_pick_place pick_place_own_ik.launch.py
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="arm6_pick_place", executable="pick_place_own_ik",
             parameters=[{"use_sim_time": True}], output="screen"),
    ])
