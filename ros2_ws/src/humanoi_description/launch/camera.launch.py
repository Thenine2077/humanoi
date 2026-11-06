"""Orbbec Astra Pro depth camera + compressed color image + Foxglove bridge in one command (runs on the Pi)

  # inside the humanoi_ros container on the Pi
  docker exec -it humanoi_ros /entrypoint.sh ros2 launch humanoi_description camera.launch.py

  # foxglove_bridge already running elsewhere — start only the camera + compression
  ros2 launch humanoi_description camera.launch.py foxglove:=false

View from the PC: Foxglove -> Open connection -> Foxglove WebSocket -> ws://EIT-Raspberry-Pi-5.local:8765
then open an Image panel on /camera/color/image_raw/compressed

Why compress: the Pi is on WiFi only, and raw color 640x480@30 at ~27 MB/s can't get through (SSH may drop)
JPEG brings it down to ~2.5 MB/s. The driver doesn't publish /compressed itself, hence the republish
Don't open /camera/depth/points in Foxglove over WiFi — far too heavy

The astra_camera driver isn't in ros2_ws; it's built into the image at /opt/astra_ws
(see docker/Dockerfile), so this file only runs on the Pi — the PC/WSL has no driver

Careful: only one program at a time can open the color camera; never run guvcview on the Pi's screen alongside it
(it once looped on errors until ~/.xsession-errors grew to 6 GB and filled the disk)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("astra_camera"), "launch", "astra_pro.launch.xml"])),
        launch_arguments={
            "enable_ir": LaunchConfiguration("enable_ir"),
            "enable_point_cloud": LaunchConfiguration("enable_point_cloud"),
            "depth_registration": LaunchConfiguration("depth_registration"),
            "color_info_url": LaunchConfiguration("color_info_url"),
        }.items(),
    )

    # raw color -> JPEG on /camera/color/image_raw/compressed
    # must remap "out/compressed" literally — a ROS 2 remap of the whole name "out:=" has no effect on the plugin's topic
    compress = Node(
        package="image_transport",
        executable="republish",
        name="color_compress",
        output="screen",
        parameters=[{"in_transport": "raw", "out_transport": "compressed"}],
        remappings=[("in", "/camera/color/image_raw"),
                    ("out/compressed", "/camera/color/image_raw/compressed")],
    )

    foxglove = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("foxglove_bridge"), "launch", "foxglove_bridge_launch.xml"])),
        launch_arguments={"port": LaunchConfiguration("foxglove_port")}.items(),
        condition=IfCondition(LaunchConfiguration("foxglove")),
    )

    return LaunchDescription([
        DeclareLaunchArgument("foxglove", default_value="true", choices=["true", "false"],
                              description="also start foxglove_bridge"),
        DeclareLaunchArgument("foxglove_port", default_value="8765",
                              description="Foxglove WebSocket port"),
        DeclareLaunchArgument("enable_ir", default_value="true", choices=["true", "false"],
                              description="infrared image — nothing uses it yet, can be turned off to save CPU"),
        DeclareLaunchArgument("enable_point_cloud", default_value="true", choices=["true", "false"],
                              description="point cloud /camera/depth/points — Nav2 will use it later"),
        # true = the camera aligns depth to the color image pixel by pixel (frame_id = camera_color_optical_frame)
        # must be on to read depth at YOLO pixel coordinates (from the color image) — humanoi_vision relies on this
        DeclareLaunchArgument("depth_registration", default_value="true", choices=["true", "false"],
                              description="align depth to the color image (required for YOLO 3D coordinates)"),
        # this camera has no factory intrinsics (get_camera_params returns NaN), so the driver uses generic fx=fy=570.34
        # our own calibration (humanoi_vision calibrate_color) is in config/astra_color.yaml — if the file doesn't exist yet,
        # the driver warns that it can't find it and keeps the generic values, nothing breaks (a new file needs one colcon build of this package)
        DeclareLaunchArgument("color_info_url", default_value=[
                                  "file://", PathJoinSubstitution([FindPackageShare("humanoi_description"),
                                                                   "config", "astra_color.yaml"])],
                              description="color camera intrinsics file (empty = driver's generic values)"),
        camera,
        compress,
        foxglove,
    ])
