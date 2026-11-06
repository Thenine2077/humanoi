"""Calibrate the color camera lens: Astra Pro camera + calibrate_color + Foxglove in one command (runs in the container)

  bash ~/Humanoi/scripts/calibrate_camera.sh square:=0.03 cols:=8 rows:=5   # on the Pi: shows an image window on the Pi screen
  docker exec -it humanoi_ros /entrypoint.sh ros2 launch humanoi_vision calibrate_color.launch.py   # view in Foxglove

Board: docs/calibration/checkerboard_9x6_25mm.pdf printed on A4 at 100%, stuck to a flat rigid sheet
Square size does not affect the lens values, but set it to the real size anyway (measure 10 squares and divide by 10) — cols/rows = number of "inner corners"
View in Foxglove (ws://EIT-Raspberry-Pi-5.local:8765): Image panel on /calibration/image/compressed
When done you get humanoi_description/config/astra_color.yaml — colcon build humanoi_description once
and camera.launch.py will load this file into the driver itself
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("humanoi_description"), "launch", "camera.launch.py"])),
        # Calibration needs the raw lens image — don't load the old lens values, no depth (off to save CPU)
        launch_arguments={"color_info_url": "", "enable_ir": "false",
                          "enable_point_cloud": "false"}.items(),
    )
    calibrate = Node(
        package="humanoi_vision",
        executable="calibrate_color",
        name="calibrate_color",
        output="screen",
        parameters=[{
            "square": ParameterValue(LaunchConfiguration("square"), value_type=float),
            "cols": ParameterValue(LaunchConfiguration("cols"), value_type=int),
            "rows": ParameterValue(LaunchConfiguration("rows"), value_type=int),
            "show": ParameterValue(LaunchConfiguration("show"), value_type=bool),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("square", default_value="0.025",
                              description="Actual printed square size (meters), e.g. 0.03"),
        DeclareLaunchArgument("cols", default_value="9", description="Inner corners across (number of squares - 1)"),
        DeclareLaunchArgument("rows", default_value="6", description="Inner corners down (number of squares - 1)"),
        DeclareLaunchArgument("show", default_value="false", choices=["true", "false"],
                              description="Open an image window on the Pi screen (used via scripts/calibrate_camera.sh)"),
        camera,
        calibrate,
    ])
