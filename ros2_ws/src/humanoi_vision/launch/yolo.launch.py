"""Astra Pro camera + YOLO (Hailo-10H) + Foxglove in one command (runs in the humanoi_ros container)

The Hailo card inference server (scripts/hailo_yolo_server.py) starts by itself when the Pi boots, via systemd
(scripts/hailo-yolo-server.service) — check with systemctl status hailo-yolo-server on the Pi

In the container:
  docker exec -it humanoi_ros /entrypoint.sh ros2 launch humanoi_vision yolo.launch.py
  ros2 launch humanoi_vision yolo.launch.py classes:=bottle,cup conf:=0.5   # bottles/cups only
  ros2 launch humanoi_vision yolo.launch.py camera:=false                   # camera already running from elsewhere
  bash ~/Humanoi/scripts/yolo_view.sh        # on the Pi outside the container: image window + list of detections on the Pi screen

View results in Foxglove (ws://EIT-Raspberry-Pi-5.local:8765): Image panel on /yolo/image/compressed (boxes + distance)
3D panel: /yolo/markers + /camera/depth/points (Display frame = camera_color_optical_frame)
Detected boxes (pixels) are on /yolo/detections · 3D positions (meters, camera frame) are on /yolo/detections_3d
If the hand-eye file exists (humanoi_description/config/camera_to_left_arm.yaml from hand_eye_calibrate) -> also publishes the TF
arm base -> camera_link, so camera positions can be converted to arm positions through tf2
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from humanoi_vision.launch_tools import camera_tf


def generate_launch_description():
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("humanoi_description"), "launch", "camera.launch.py"])),
        condition=IfCondition(LaunchConfiguration("camera")),
    )

    yolo = Node(
        package="humanoi_vision",
        executable="yolo_node",
        name="yolo_node",
        output="screen",
        parameters=[{
            # Force the types: so conf:=1 doesn't become an int and classes:=person is always a string
            "conf": ParameterValue(LaunchConfiguration("conf"), value_type=float),
            "classes": ParameterValue(LaunchConfiguration("classes"), value_type=str),
            "server_port": ParameterValue(LaunchConfiguration("server_port"), value_type=int),
            "show": ParameterValue(LaunchConfiguration("show"), value_type=bool),
            "depth_offset": ParameterValue(LaunchConfiguration("depth_offset"), value_type=float),
            "table_mode": ParameterValue(LaunchConfiguration("table_mode"), value_type=str),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true", choices=["true", "false"],
                              description="Also start the camera + Foxglove (humanoi_description camera.launch.py)"),
        DeclareLaunchArgument("conf", default_value="0.4",
                              description="Minimum confidence 0-1"),
        DeclareLaunchArgument("classes", default_value="",
                              description="Only these classes, comma-separated, e.g. bottle,cup — empty = all classes (COCO 80)"),
        DeclareLaunchArgument("server_port", default_value="5555",
                              description="Port of scripts/hailo_yolo_server.py on the Pi"),
        DeclareLaunchArgument("depth_offset", default_value="0.03",
                              description="Meters added to the depth distance — Astra Pro reads ~3 cm short (measured 15 Oct)"),
        DeclareLaunchArgument("camera_tf", default_value=PathJoinSubstitution(
                                  [FindPackageShare("humanoi_description"), "config", "camera_to_left_arm.yaml"]),
                              description="hand_eye_calibrate result file ('' = don't publish the TF arm base -> camera)"),
        DeclareLaunchArgument("table_mode", default_value="auto", choices=["auto", "always", "off"],
                              description="Objects depth can't measure (closer than ~60 cm) are located from the table surface: auto = only then"),
        DeclareLaunchArgument("show", default_value="false", choices=["true", "false"],
                              description="Open an image window on the Pi screen (needs DISPLAY — use scripts/yolo_view.sh)"),
        camera,
        OpaqueFunction(function=camera_tf),
        yolo,
    ])
