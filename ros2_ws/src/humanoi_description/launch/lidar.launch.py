"""Driver for the real LDROBOT STL-19P lidar (Waveshare D500 kit) on the Humanoi robot

  # attached to the robot (robot_state_publisher already running from sim.launch.py / sim_with_arm.launch.py)
  ros2 launch humanoi_description lidar.launch.py

  # test the lidar on its own, no robot — adds a static TF so RViz has a reference frame
  ros2 launch humanoi_description lidar.launch.py standalone:=true

Differs from the vendor's ldlidar_ros2/launch/ld19.launch.py in 3 ways (that file is left untouched):
  1. frame_id = "laser_link" to match our mecanum_base.urdf.xacro (the vendor uses "base_laser")
  2. no static TF when attached to the real robot — robot_state_publisher already provides the TF
     base_footprint -> chassis_link -> laser_link; publishing it again would conflict
  3. range_min = 0.03 per the STL-19P's actual spec (the vendor sets 0.02, below spec)

Note: the STL-19P uses the same protocol frames and baud rate as the LD19, hence product_name 'LDLiDAR_LD19'
Verified on hardware: 501 points/rev, 0.720°/point, 10.000 Hz, 89% of all points measured

USB: the lidar uses a CP2102 chip -> /dev/ttyUSB0; on WSL, run usbipd attach first (busid of 10c4:ea60)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# lidar position on the real base: humanoi_base/config/lidar_mount.yaml (arm lidar-check records the angle)
try:
    from humanoi_base import lidar_mount
    MOUNT = lidar_mount.load()
except ImportError:  # humanoi_base not built yet
    MOUNT = {"x": 0.175, "y": 0.0, "z": 0.235, "yaw": 0.0}


def driver_and_mask(context):
    """mask:=true -> the driver publishes <scan_topic>_raw, then scan_mask (humanoi_base) removes points on the robot body and republishes as <scan_topic>"""
    scan = LaunchConfiguration("scan_topic").perform(context)
    mask = LaunchConfiguration("mask").perform(context) == "true"
    raw = scan + "_raw" if mask else scan
    lidar = Node(
        package="ldlidar_ros2",
        executable="ldlidar_ros2_node",
        name="ldlidar_publisher",
        output="screen",
        parameters=[{
            "product_name": "LDLiDAR_LD19",
            "laser_scan_topic_name": raw,
            "point_cloud_2d_topic_name": "pointcloud2d",
            "frame_id": LaunchConfiguration("frame_id"),
            "port_name": LaunchConfiguration("port"),
            "serial_baudrate": 230400,
            "laser_scan_dir": True,
            # crop the angle range where the beam hits the robot itself (AR4 arms / base top plate) — off for now
            # because where the lidar mounts on the real base hasn't been measured yet. Without cropping, Nav2's costmap
            # sees the robot's own arms as permanent obstacles and the robot can't move at all
            "enable_angle_crop_func": LaunchConfiguration("angle_crop"),
            "angle_crop_min": LaunchConfiguration("angle_crop_min"),
            "angle_crop_max": LaunchConfiguration("angle_crop_max"),
            "range_min": 0.03,
            "range_max": 12.0,
        }],
    )
    if not mask:
        return [lidar]
    # posts/objects on the base plate sit in the lidar plane 10-18 cm away — these points don't move with the robot, so rf2o thinks the robot is standing still
    return [lidar, Node(package="humanoi_base", executable="scan_mask", name="scan_mask", output="screen",
                        remappings=[("scan_raw", raw), ("scan", scan)],
                        parameters=[{k: float(LaunchConfiguration(k).perform(context))
                                     for k in ("lidar_x", "lidar_y", "lidar_yaw")}])]


def generate_launch_description():
    # real robot (arm model without a base) / standalone lidar test with no robot_state_publisher
    standalone_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_footprint_to_laser_link",
        arguments=["--x", LaunchConfiguration("lidar_x"), "--y", LaunchConfiguration("lidar_y"),
                   "--z", LaunchConfiguration("lidar_z"), "--yaw", LaunchConfiguration("lidar_yaw"),
                   "--frame-id", "base_footprint", "--child-frame-id", "laser_link"],
        condition=IfCondition(LaunchConfiguration("standalone")),
    )

    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/ttyUSB0",
                              description="lidar serial port (CP2102)"),
        DeclareLaunchArgument("scan_topic", default_value="scan",
                              description="output scan topic — when feeding the simulated robot use scan_real "
                                          "and let scan_restamp restamp it onto /scan"),
        DeclareLaunchArgument("frame_id", default_value="laser_link",
                              description="frame of /scan, must match the URDF"),
        DeclareLaunchArgument("standalone", default_value="false", choices=["true", "false"],
                              description="true = standalone test with no robot, also publishes a static TF"),
        DeclareLaunchArgument("angle_crop", default_value="false", choices=["true", "false"],
                              description="crop the angle range that sweeps over the robot itself"),
        DeclareLaunchArgument("angle_crop_min", default_value="135.0"),
        DeclareLaunchArgument("angle_crop_max", default_value="225.0"),
        DeclareLaunchArgument("mask", default_value="true", choices=["true", "false"],
                              description="drop points that land on the robot itself (humanoi_base scan_mask)"),
        DeclareLaunchArgument("lidar_x", default_value=str(MOUNT["x"]),
                              description="m from base center -> lidar center (default = humanoi_base/config/lidar_mount.yaml)"),
        DeclareLaunchArgument("lidar_y", default_value=str(MOUNT["y"]), description="m to the left"),
        DeclareLaunchArgument("lidar_z", default_value=str(MOUNT["z"]), description="m above the floor"),
        DeclareLaunchArgument("lidar_yaw", default_value=str(MOUNT["yaw"]),
                              description="rad lidar yaw offset, counter-clockwise = positive (arm lidar-check)"),
        OpaqueFunction(function=driver_and_mask),
        standalone_tf,
    ])
