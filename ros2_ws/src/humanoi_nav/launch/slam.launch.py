"""SLAM (slam_toolbox online async) — builds a map from /scan while you drive the robot

  # window 1
  ros2 launch humanoi_description sim.launch.py world:=room rviz:=true
  # window 2
  ros2 launch humanoi_nav slam.launch.py
  # window 3
  ros2 run humanoi_teleop keyboard_teleop

Drive around the whole room, then save the map:
  ros2 run nav2_map_server map_saver_cli -f src/humanoi_nav/maps/room --ros-args -p use_sim_time:=true

Uses slam_toolbox's own launch file (it handles the configure/activate lifecycle)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    slam_params = os.path.join(
        get_package_share_directory("humanoi_nav"), "config", "slam.yaml"
    )
    slam_toolbox_launch = os.path.join(
        get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py"
    )

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_toolbox_launch),
            launch_arguments={
                "use_sim_time": "true",
                "slam_params_file": slam_params,
            }.items(),
        ),
    ])
