"""Demo: real hardware lidar -> Nav2 -> robot in Gazebo avoids real-world obstacles

Put a hand in front of the real lidar and watch whether the simulated robot swerves around it

  # window 1 — sim (moves the simulated scan to /scan_sim so the real lidar is the sole owner of /scan)
  ros2 launch humanoi_description sim.launch.py scan_source:=real rviz:=true
  # window 2 — real lidar + timestamp converter + Nav2 (no map)
  ros2 launch humanoi_nav lidar_demo.launch.py

  RViz: Fixed Frame = odom (no map in this mode) -> 2D Goal Pose about 1.5-2 m from the robot

Data flow:
  STL-19P --usbip--> ldlidar_ros2 --/scan_real (wall clock)-->
  scan_restamp --/scan (sim clock)--> Nav2 costmap --/cmd_vel--> robot in Gazebo

Inherent limitation of this demo: the real lidar stands still while the simulated robot moves, so what the lidar sees
"moves with the robot" — good for testing reactions to obstacles that pop up (a hand), but it isn't real
navigation. Give the lidar about 1 m of clear space around it and set short goals
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory("humanoi_nav")
    desc_share = get_package_share_directory("humanoi_description")

    # order matters: nav2.yaml first, then the demo overrides on top
    params = [
        os.path.join(nav_share, "config", "nav2.yaml"),
        os.path.join(nav_share, "config", "nav2_lidar_demo.yaml"),
        {"use_sim_time": True},
    ]

    # no map_server / amcl — see config/nav2_lidar_demo.yaml for why
    lifecycle_nodes = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "lidar.launch.py")),
        launch_arguments={
            "port": LaunchConfiguration("port"),
            "scan_topic": "scan_real",
            "standalone": "false",  # the laser_link TF comes from the sim's robot_state_publisher
        }.items(),
    )

    restamp = Node(
        package="humanoi_base",
        executable="scan_restamp",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "in_topic": "/scan_real",
            "out_topic": "/scan",
        }],
    )

    def nav_node(package, executable, name):
        return Node(package=package, executable=executable, name=name,
                    output="screen", parameters=params)

    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0",
                              description="serial port of the real lidar"),
        lidar,
        restamp,
        nav_node("nav2_controller", "controller_server", "controller_server"),
        nav_node("nav2_planner", "planner_server", "planner_server"),
        nav_node("nav2_behaviors", "behavior_server", "behavior_server"),
        nav_node("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_nav",
            output="screen",
            parameters=[{"use_sim_time": True, "autostart": True,
                         "node_names": lifecycle_nodes}],
        ),
    ])
