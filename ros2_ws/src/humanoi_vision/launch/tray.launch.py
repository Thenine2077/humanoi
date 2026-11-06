"""Astra Pro camera + TF arm base -> camera (hand-eye result) + tray_detector in one command (runs in the humanoi_ros container)

  docker exec -it humanoi_ros /entrypoint.sh ros2 launch humanoi_vision tray.launch.py
  ros2 launch humanoi_vision tray.launch.py marker_size:=0.118     # printed marker is not exactly 120 mm
  ros2 launch humanoi_vision tray.launch.py camera:=false          # camera already running from elsewhere (e.g. yolo.launch.py)

Foxglove (ws://EIT-Raspberry-Pi-5.local:8765): Image panel -> /tray/image/compressed
Marker: docs/calibration/aruco_tray_id1_120mm.pdf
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
        launch_arguments={"enable_point_cloud": "false"}.items(),
        condition=IfCondition(LaunchConfiguration("camera")),
    )
    detector = Node(
        package="humanoi_vision",
        executable="tray_detector",
        name="tray_detector",
        output="screen",
        parameters=[{
            "marker_id": ParameterValue(LaunchConfiguration("marker_id"), value_type=int),
            "marker_size": ParameterValue(LaunchConfiguration("marker_size"), value_type=float),
            "target_frame": ParameterValue(LaunchConfiguration("target_frame"), value_type=str),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true", choices=["true", "false"],
                              description="Also start the camera + Foxglove (humanoi_description camera.launch.py)"),
        DeclareLaunchArgument("marker_id", default_value="1", description="ArUco 4x4_50 marker id on the tray floor"),
        DeclareLaunchArgument("marker_size", default_value="0.120",
                              description="Measured side of the black square after printing (meters)"),
        DeclareLaunchArgument("target_frame", default_value="left_base_link",
                              description="Frame the tray pose is published in (/tray/pose_arm)"),
        DeclareLaunchArgument("camera_tf", default_value=PathJoinSubstitution(
                                  [FindPackageShare("humanoi_description"), "config", "camera_to_left_arm.yaml"]),
                              description="hand_eye_calibrate result file ('' = don't publish the TF arm base -> camera)"),
        camera,
        OpaqueFunction(function=camera_tf),
        detector,
    ])
