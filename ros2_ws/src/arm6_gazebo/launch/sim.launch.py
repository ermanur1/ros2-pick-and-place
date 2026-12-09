"""
Start Gazebo with the pick-and-place world, spawn ARM6 and start its controllers.
    ros2 launch arm6_gazebo sim.launch.py

What starts, in order:
  1. Gazebo (gz sim) with worlds/pick_place.sdf
  2. robot_state_publisher  (publishes /robot_description and TF)
  3. ros_gz_sim create      (puts the robot from /robot_description into Gazebo)
  4. /clock bridge          (Gazebo time -> ROS)
  5. controller spawners    (joint_state_broadcaster, arm_controller, gripper_controller)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory("arm6_description")
    gz_pkg = get_package_share_directory("arm6_gazebo")
    xacro_file = os.path.join(desc, "urdf", "arm6.urdf.xacro")
    controllers = os.path.join(gz_pkg, "config", "controllers.yaml")
    world = os.path.join(gz_pkg, "worlds", "pick_place.sdf")

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " use_sim:=true controllers_file:=", controllers]),
        value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": f"-r {world}", "on_exit_shutdown": "true"}.items())

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               parameters=[{"robot_description": robot_description, "use_sim_time": True}],
               output="screen")

    spawn = Node(package="ros_gz_sim", executable="create",
                 arguments=["-topic", "robot_description", "-name", "arm6"], output="screen")

    clock_bridge = Node(package="ros_gz_bridge", executable="parameter_bridge",
                        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"], output="screen")

    # --param-file passes each controller its settings. Lyrical requires it;
    # Jazzy accepts it too.
    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    arguments=[name, "--controller-manager", "/controller_manager",
                               "--param-file", controllers], output="screen")

    jsb = spawner("joint_state_broadcaster")
    arm = spawner("arm_controller")
    grip = spawner("gripper_controller")

    return LaunchDescription([
        gazebo, rsp, spawn, clock_bridge,
        # start the controllers only after the robot exists in Gazebo
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, grip])),
    ])
