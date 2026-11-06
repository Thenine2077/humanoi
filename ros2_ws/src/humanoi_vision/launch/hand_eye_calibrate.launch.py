"""hand-eye calibration: Astra Pro camera + hand_eye_calibrate in one command (runs in the container)

  bash ~/Humanoi/scripts/hand_eye_calibrate.sh          # on the Pi: shows an image window on the Pi screen
Start the arm system first (arm start) for the TF base_link -> link_6, and MoveIt (arm moveit) to move the arm to each pose
When done you get humanoi_description/config/camera_to_left_arm.yaml — colcon build humanoi_description once
and yolo.launch.py will publish the TF arm base -> camera itself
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
        # Use the calibrated lens values + depth aligned to the color image (camera.launch.py defaults), same as when running yolo
        launch_arguments={"foxglove": "false", "enable_ir": "false", "enable_point_cloud": "false"}.items(),
    )
    calibrate = Node(
        package="humanoi_vision",
        executable="hand_eye_calibrate",
        name="hand_eye_calibrate",
        output="screen",
        parameters=[{
            "marker_size": ParameterValue(LaunchConfiguration("marker_size"), value_type=float),
            "marker_id": ParameterValue(LaunchConfiguration("marker_id"), value_type=int),
            "samples": ParameterValue(LaunchConfiguration("samples"), value_type=int),
            "depth_offset": ParameterValue(LaunchConfiguration("depth_offset"), value_type=float),
            "measure": ParameterValue(LaunchConfiguration("measure"), value_type=str),
            "show": ParameterValue(LaunchConfiguration("show"), value_type=bool),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("marker_size", default_value="0.040",
                              description="Measured side of the black square (meters)"),
        DeclareLaunchArgument("marker_id", default_value="0", description="ArUco 4x4_50 marker id (-1 = any)"),
        DeclareLaunchArgument("samples", default_value="15", description="Number of poses to collect before solving"),
        DeclareLaunchArgument("depth_offset", default_value="0.03",
                              description="Must equal the depth_offset of yolo.launch.py"),
        DeclareLaunchArgument("measure", default_value="pnp", choices=["pnp", "depth"],
                              description="Measure the marker position from its size in the image (pnp, any distance) or depth (needs > 0.6 m away)"),
        DeclareLaunchArgument("show", default_value="false", choices=["true", "false"],
                              description="Open an image window on the Pi screen (used via scripts/hand_eye_calibrate.sh)"),
        camera,
        calibrate,
    ])
