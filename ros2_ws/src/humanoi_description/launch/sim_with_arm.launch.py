"""Start Gazebo + spawn the full Humanoi robot (mecanum base + mast, head, camera + two AR4 arms + hands)
+ ros_gz bridge + robot_state_publisher + controllers for both arms

  ros2 launch humanoi_description sim_with_arm.launch.py
  ros2 launch humanoi_description sim_with_arm.launch.py world:=room
  ros2 launch humanoi_description sim_with_arm.launch.py gui:=false     # save CPU

Drive the base with keyboard_teleop / Nav2 as before (/cmd_vel); drive the arms with MoveIt in another window:

  ros2 launch humanoi_description moveit_full.launch.py

or the program player (controllers are named left_arm_controller / right_arm_controller, same as the real arms):

  ros2 launch ar_program arm_program.launch.py

The simulated camera publishes the same topic names as the real driver: /camera/color/image_raw, /camera/color/camera_info,
/camera/depth/image_raw (32FC1 in meters — the real one is 16UC1 in mm), /camera/depth/points

Source both workspaces first (ar4_ws first, then ros2_ws), because this file references ar_dual from the AR4 side:
  source /mnt/c/Users/User/Desktop/ar4/ar4_ws/install/setup.bash
  source /mnt/c/Users/User/Desktop/Humanoi/ros2_ws/install/setup.bash
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def controllers_file() -> str:
    """Controllers for both arms — the same file as the real-arm setup (ar_dual)"""
    return os.path.join(get_package_share_directory("ar_dual"), "config", "controllers.yaml")


def full_robot_description(controllers_path: str = "") -> str:
    """Full-robot URDF (also used by moveit_full.launch.py, so MoveIt and Gazebo see the same robot)"""
    return xacro.process_file(
        os.path.join(
            get_package_share_directory("humanoi_description"),
            "urdf",
            "humanoi_full.urdf.xacro",
        ),
        mappings={"controllers": controllers_path or controllers_file()},
    ).toxml()


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory("humanoi_description")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world = LaunchConfiguration("world").perform(context)
    world_file = os.path.join(pkg, "worlds", f"{world}.sdf")
    gui = LaunchConfiguration("gui").perform(context) == "true"
    gz_args = f"-r -v3 {world_file}" if gui else f"-r -s -v3 {world_file}"

    robot_description = {
        "robot_description": full_robot_description(),
        "use_sim_time": True,
    }

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "humanoi", "-z", "0.0"],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[
            {"config_file": os.path.join(pkg, "config", "gz_bridge.yaml"),
             "use_sim_time": True}
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", os.path.join(pkg, "rviz", "view.rviz")],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    # the arm controllers must wait until the model is spawned in gz (controller_manager comes from the
    # gz_ros2_control plugin inside the model, not from a separately run node)
    controllers = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "left_arm_controller", "right_arm_controller",
                   "--controller-manager-timeout", "60"],
    )

    return [
        gz,
        robot_state_publisher,
        spawn,
        bridge,
        rviz,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false",
                              description="also start the base/Nav2 RViz"),
        DeclareLaunchArgument("world", default_value="empty",
                              description="world file name in worlds/ (empty | room | room_obstacle | room_walker)"),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"],
                              description="open the Gazebo 3D window"),
        OpaqueFunction(function=launch_setup),
    ])
