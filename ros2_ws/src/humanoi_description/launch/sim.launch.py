"""Start Gazebo + spawn the mecanum robot + ros_gz bridge + robot_state_publisher

  ros2 launch humanoi_description sim.launch.py
  ros2 launch humanoi_description sim.launch.py rviz:=true
  ros2 launch humanoi_description sim.launch.py world:=room       # room + obstacles
  ros2 launch humanoi_description sim.launch.py scan_source:=real # use the real hardware lidar instead

scan_source:=real — moves the simulated lidar scan to /scan_sim instead of /scan so that
the real lidar (via humanoi_base scan_restamp) is the sole owner of /scan. If both sources
publish /scan at once, the costmap takes them in turn and the sim scan (which sees an empty world) raytraces
away the obstacles the real lidar just saw on every cycle, so real obstacles flicker on and off
"""
import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    pkg = get_package_share_directory("humanoi_description")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")

    xacro_file = os.path.join(pkg, "urdf", "mecanum_base.urdf.xacro")
    bridge_cfg = os.path.join(pkg, "config", "gz_bridge.yaml")
    rviz_file = os.path.join(pkg, "rviz", "view.rviz")

    # scan_source:=real -> simulated scan goes to /scan_sim (still viewable in RViz for comparison)
    #                     and use the RViz config with Fixed Frame = odom
    # (view.rviz uses map, which comes from AMCL — real-lidar mode doesn't run AMCL, so there's no map frame;
    #  RViz can't transform anything and drops every message with "discarding message because the
    #  queue is full", both scan and odom — the screen looks as if the data just vanished while it's still flowing)
    if LaunchConfiguration("scan_source").perform(context) == "real":
        rviz_file = os.path.join(pkg, "rviz", "view_lidar_demo.rviz")
        with open(bridge_cfg, encoding="utf-8") as f:
            entries = yaml.safe_load(f)
        for e in entries:
            if e.get("gz_topic_name") == "/scan":
                e["ros_topic_name"] = "/scan_sim"
        tmp = tempfile.NamedTemporaryFile(
            "w", suffix="_gz_bridge.yaml", delete=False, encoding="utf-8"
        )
        yaml.safe_dump(entries, tmp, allow_unicode=True)
        tmp.close()
        bridge_cfg = tmp.name

    world = LaunchConfiguration("world").perform(context)
    world_file = os.path.join(pkg, "worlds", f"{world}.sdf")
    gui = LaunchConfiguration("gui").perform(context) == "true"

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file]), value_type=str
    )

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        # gui:=false -> run only the server (-s), no 3D window; saves a lot of CPU
        # measured with Gazebo GUI + RViz + Nav2 all open: the gz GUI eats ~145% CPU and the sim
        # runs at only 0.61x real time; RViz shows the robot/scan/costmap just as well
        launch_arguments={"gz_args": f"-r -v3 {world_file}" if gui
                          else f"-r -s -v3 {world_file}"}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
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
        parameters=[{"config_file": bridge_cfg, "use_sim_time": True}],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rviz_file],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return [gz, robot_state_publisher, spawn, bridge, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false",
                              description="also start RViz"),
        DeclareLaunchArgument("world", default_value="empty",
                              description="world file name in worlds/ (empty | room)"),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"],
                              description="open the Gazebo 3D window (false = save CPU)"),
        DeclareLaunchArgument("scan_source", default_value="sim", choices=["sim", "real"],
                              description="sim = simulated lidar on /scan, real = use the real hardware lidar"),
        OpaqueFunction(function=launch_setup),
    ])
