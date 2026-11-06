"""M4 — run Gazebo + relay_bridge together, one keyboard drives both

  ros2 launch humanoi_base sim_and_motor.launch.py
  ros2 launch humanoi_base sim_and_motor.launch.py port:=/dev/ttyACM0

Then open another terminal window for the keyboard (it needs its own tty):
  ros2 run humanoi_teleop keyboard_teleop

Press w/s -> robot in Gazebo drives forward/back  and  the real motor drives forward/back at the same time
Press a/d -> Gazebo strafes sideways (single motor doesn't respond — linear.y not used yet)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_share = get_package_share_directory("humanoi_description")
    port = LaunchConfiguration("port")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_share, "launch", "sim.launch.py")
        ),
    )

    relay_bridge = Node(
        package="humanoi_base",
        executable="relay_bridge",
        output="screen",
        parameters=[{
            "port": port,
            "baudrate": 115200,
            "protocol": LaunchConfiguration("protocol"),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("protocol", default_value="mecanum4",
                              description="mecanum4 (4 wheels) | single (1 motor)"),
        sim,
        relay_bridge,
    ])
