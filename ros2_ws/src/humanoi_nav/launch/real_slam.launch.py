"""SLAM with the real lidar (no encoders yet) — runs on the Pi in the humanoi_ros container

  ros2 launch humanoi_nav real_slam.launch.py

STL-19P lidar -> /scan_raw -> scan_mask (removes points on the robot body) -> /scan -> rf2o_laser_odometry -> /odom
                                                                    +-> slam_toolbox -> /map + TF map->odom
View in Foxglove (ws://EIT-Raspberry-Pi-5.local:8765): 3D panel, Display frame = map, enable /map and /scan

Carry the lidar slowly (or drive the base) around the whole room — rf2o estimates motion from consecutive scans
and loses track if you turn or walk too fast, so take it slowly, then save the map:
  ros2 run nav2_map_server map_saver_cli -f /humanoi_ws/src/humanoi_nav/maps/real_room

standalone:=true (default) = no robot_state_publisher on the Pi yet
  lidar.launch.py publishes the static TF base_footprint->laser_link itself
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LIDAR_BY_ID = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def generate_launch_description():
    desc_share = get_package_share_directory("humanoi_description")
    nav_share = get_package_share_directory("humanoi_nav")
    slam_share = get_package_share_directory("slam_toolbox")

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "lidar.launch.py")),
        launch_arguments={
            "port": LaunchConfiguration("lidar_port"),
            "standalone": LaunchConfiguration("standalone"),
        }.items(),
    )

    # init_pose_from_topic must be empty, otherwise it waits for /base_pose_ground_truth (only in the author's sim)
    rf2o = Node(
        package="rf2o_laser_odometry",
        executable="rf2o_laser_odometry_node",
        name="rf2o_laser_odometry",
        output="screen",
        parameters=[{
            "laser_scan_topic": "/scan",
            "odom_topic": "/odom",
            "publish_tf": True,
            "base_frame_id": "base_footprint",
            "odom_frame_id": "odom",
            "init_pose_from_topic": "",
            "freq": 10.0,  # matches the lidar rate
        }],
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "online_async_launch.py")),
        launch_arguments={
            "use_sim_time": "false",
            "slam_params_file": os.path.join(nav_share, "config", "slam.yaml"),
        }.items(),
    )

    # watch the map being built from the PC: Foxglove -> ws://<Pi>:8765 (turn off if something else already uses this port)
    # start the node directly — including foxglove_bridge_launch.xml from Python turns port into a string and the node crashes immediately
    foxglove = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge",
        parameters=[{"port": 8765, "address": "0.0.0.0"}],
        condition=IfCondition(LaunchConfiguration("foxglove")),
    )

    return LaunchDescription([
        DeclareLaunchArgument("foxglove", default_value="true", choices=["true", "false"],
                              description="also start foxglove_bridge (port 8765)"),
        DeclareLaunchArgument("lidar_port", default_value=LIDAR_BY_ID,
                              description="lidar port (by-id, so it never swaps with the Mega / hand board)"),
        DeclareLaunchArgument("standalone", default_value="true", choices=["true", "false"],
                              description="true = no robot_state_publisher, so the lidar publishes the TF itself"),
        lidar,
        rf2o,
        slam,
        foxglove,
    ])
