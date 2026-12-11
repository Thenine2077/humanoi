"""Rock-paper-scissors game: rps_game + hand (amazinghand_node) + eyes that read the player's hand (rps_vision + Astra camera)

The arm system must already be running (arm start / arm start sim) with the ready pose taught (arm teach left rps_ready)

  ros2 launch humanoi_games rps.launch.py                                # everything real
  ros2 launch humanoi_games rps.launch.py player:=random hand:=false     # test: no camera, no hand
  ros2 launch humanoi_games rps.launch.py camera:=false                  # camera already running elsewhere (e.g. yolo)
  ros2 topic pub --once /rps/play std_msgs/msg/Empty "{}"                # play 1 round

  player:=camera  read the player's hand from the camera (default) · random = random stand-in for the player · topic = no eyes, waits for
                  /rps/player_gesture messages from elsewhere (e.g. typed by hand: ros2 topic pub -r 5 /rps/player_gesture ...)
  hand:=false     no real hand (amazinghand_node in dry_run, only logs gestures)
  hand_node:=false  the program player (arm player) is already running with the hand controller — share it, so the
                  game and programs can run side by side (one at a time: arm remote "hello rps" / arm up demo)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ARGS = {
    "arm": ("left", "arm that has the hand"),
    "player": ("camera", "camera | random | topic"),
    "camera": ("true", "also start the Astra camera (false if it's already running) — only for player:=camera"),
    "hand": ("true", "false = no real hand"),
    "hand_node": ("true", "false = don't start a hand controller, use the one already running (arm player)"),
    "hand_port": ("auto", "hand port (auto = this arm's board per hand_boards.yaml / no file = find it automatically)"),
    "hand_side": ("auto", "hand kit right/left — auto = per hand_boards.yaml / arm hand-side"),
    "ready_pose": ("rps_ready", "ready pose before the chant"),
    "pump_deg": ("5.0", "how many degrees joint 1 lifts (8° = 11.6 s, 5° = 8.6, 4° = 7.7, 3° = 6.7)"),
    "pump_count": ("3", "how many up-down strokes"),
    "robot_choice": ("random", "random | rock | paper | scissors (forces the robot's gesture, for testing/shows)"),
    "replay_timeout": ("60.0", "after the game, how many seconds to wait for a raised index finger (= play again) — 0 = wait forever"),
    "replay_gesture": ("point", "player gesture that starts the next round: point (index finger) | paper (open hand) | ..."),
    "replay_hold": ("0.8", "how long that gesture must be held (s)"),
    "max_distance": ("1.5", "hands farther than this from the camera (m, depth) are ignored — people walking past behind · 0 = off"),
    "rival_gap": ("0.25", "another hand within this (m) of the player's distance = 'one player only' warning on the game screen"),
}


def generate_launch_description():
    cfg = {name: LaunchConfiguration(name) for name in ARGS}
    use_camera = PythonExpression(["'", cfg["player"], "' == 'camera'"])
    camera_launch = PathJoinSubstitution([FindPackageShare("humanoi_description"), "launch", "camera.launch.py"])
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=desc)
         for name, (default, desc) in ARGS.items()] + [
            Node(package="humanoi_games", executable="rps_game", output="screen", parameters=[{
                "arm": cfg["arm"],
                "ready_pose": cfg["ready_pose"],
                "pump_deg": cfg["pump_deg"],
                "pump_count": cfg["pump_count"],
                "robot_choice": cfg["robot_choice"],
                "replay_timeout": cfg["replay_timeout"],
                "replay_gesture": cfg["replay_gesture"],
                "replay_hold": cfg["replay_hold"],
                "player_source": PythonExpression(
                    ["'random' if '", cfg["player"], "' == 'random' else 'camera'"]),
            }]),
            Node(package="humanoi_games", executable="amazinghand_node", output="screen", parameters=[{
                "arm": cfg["arm"],
                "port": cfg["hand_port"],
                "side": cfg["hand_side"],
                "dry_run": PythonExpression(["'", cfg["hand"], "' != 'true'"]),
            }], condition=IfCondition(cfg["hand_node"])),
            Node(package="humanoi_games", executable="rps_vision", output="screen", condition=IfCondition(use_camera),
                 parameters=[{name: PythonExpression(["float(", cfg[name], ")"])  # float() so max_distance:=2 isn't an int
                              for name in ("max_distance", "rival_gap")}]),
            Node(package="humanoi_games", executable="rps_hud", output="screen"),  # status screen (Foxglove)
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(camera_launch),
                condition=IfCondition(PythonExpression([use_camera, " and '", cfg["camera"], "' == 'true'"]))),
        ])
