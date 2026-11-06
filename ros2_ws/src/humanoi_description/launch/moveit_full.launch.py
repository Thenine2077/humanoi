"""MoveIt2 + RViz for the full Humanoi robot in simulation (start after sim_with_arm.launch.py)

  ros2 launch humanoi_description moveit_full.launch.py

Differs from ar_dual/launch/dual_moveit.launch.py (real-arm setup) only in the model:
  - robot_description / robot_description_semantic come from the full robot (base, wheels, lidar, camera)
  - kinematics / joint_limits / ompl / moveit_controllers are taken straight from ar_dual (same joint/controller names)
In RViz: pick Planning Group left_arm / right_arm / both_arms -> drag the ball or use the Joints tab -> Plan & Execute

⚠️ RViz is deliberately started "bare"; never pass -d at launch — under WSLg, -d makes the window
   show up late, clashing with the moment WSLg registers for input, and mouse clicks then do nothing for the window's whole life
   load the config afterwards via File > Recent Configs / Open Config: ~/.rviz2/dual_moveit.rviz
   (a link to <ar4_ws>/install/ar_dual/share/ar_dual/config/dual_moveit.rviz)
"""
import importlib.util
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time")
    pkg = get_package_share_directory("humanoi_description")
    dual = get_package_share_directory("ar_dual")

    # same URDF generator as sim_with_arm.launch.py — MoveIt and Gazebo see exactly the same robot
    spec = importlib.util.spec_from_file_location(
        "sim_with_arm_launch", os.path.join(pkg, "launch", "sim_with_arm.launch.py")
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    robot_description = {"robot_description": mod.full_robot_description()}
    robot_description_semantic = {"robot_description_semantic": xacro.process_file(
        os.path.join(pkg, "srdf", "humanoi_full.srdf.xacro")).toxml()}

    # list parameters come straight from the YAML files (stops launch_ros turning them into !!python/tuple)
    kinematics = os.path.join(dual, "config", "kinematics.yaml")
    with open(os.path.join(dual, "config", "joint_limits.yaml"), encoding="utf-8") as f:
        planning = {"robot_description_planning": yaml.safe_load(f)}
    ompl = os.path.join(dual, "config", "ompl_planning_pipeline.yaml")
    controllers = os.path.join(dual, "config", "moveit_controllers.yaml")

    trajectory_execution = {
        "moveit_manage_controllers": False,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.1,
    }
    scene_monitor = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }
    common = [robot_description, robot_description_semantic, kinematics, planning, ompl,
              {"use_sim_time": use_sim_time}]

    move_group = Node(
        package="moveit_ros_move_group", executable="move_group", output="screen",
        parameters=common + [trajectory_execution, controllers, scene_monitor])
    rviz = Node(package="rviz2", executable="rviz2", name="rviz2_moveit", output="log",
                parameters=common)

    # robot_state_publisher isn't run here — sim_with_arm.launch.py already runs its own
    return [rviz, move_group]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true",
                              description="let MoveIt use sim time"),
        OpaqueFunction(function=launch_setup),
    ])
