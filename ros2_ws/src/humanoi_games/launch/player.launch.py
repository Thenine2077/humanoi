"""Arm program player (ar_program) + hand controller (amazinghand_node) — plays programs including hand gestures

  ros2 launch humanoi_games player.launch.py                 # = arm player
  ros2 launch humanoi_games player.launch.py hand:=false     # no real hand (the hand controller only logs gestures)

The hand controller opens the hand port — don't run it together with the game (arm rps) or arm hand-calibrate (same port)
Two hands: one hand controller per arm listed in humanoi_games/config/hand_boards.yaml (no file = left arm as before)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def hand_nodes(context):
    from humanoi_games.amazinghand_node import hand_boards, node_name
    dry_run = LaunchConfiguration("hand").perform(context) != "true"
    boards = hand_boards()
    groups = {}  # board serial -> arms on it (both hands on one board = one process, it owns the port)
    for arm in sorted(boards) or ["left"]:
        groups.setdefault(boards[arm]["board"] if arm in boards else arm, []).append(arm)
    out = []
    for arms in groups.values():
        if len(arms) == 1:
            out.append(Node(package="humanoi_games", executable="amazinghand_node", output="screen",
                            name=node_name(arms[0]), parameters=[{"arm": arms[0], "dry_run": dry_run}]))
        else:
            out.append(Node(package="humanoi_games", executable="amazinghand_node", output="screen",
                            arguments=["--arms", ",".join(arms)], parameters=[{"dry_run": dry_run}]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("speed", default_value="0.19", description="arm speed rad/s (max 0.19)"),
        DeclareLaunchArgument("hand", default_value="true", description="false = no real hand"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("ar_program"), "launch", "arm_program.launch.py"])),
            launch_arguments={"speed": LaunchConfiguration("speed")}.items()),
        OpaqueFunction(function=hand_nodes),
    ])
