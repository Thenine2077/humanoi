"""Shared helpers used by several launch files"""
import os

import yaml
from launch.actions import LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def camera_tf(context):
    """TF arm base -> camera_link from the hand_eye_calibrate result (no file = skip, just say so in the log) — for OpaqueFunction"""
    path = LaunchConfiguration("camera_tf").perform(context)
    if not path or not os.path.exists(path):
        return [LogInfo(msg=f"No hand-eye result yet ({path}) — positions are in the camera frame only")]
    with open(path) as f:
        c = yaml.safe_load(f)
    args = []
    for k in ("x", "y", "z", "qx", "qy", "qz", "qw"):
        args += [f"--{k}", str(c[k])]
    return [Node(package="tf2_ros", executable="static_transform_publisher", name="camera_tf",
                 arguments=args + ["--frame-id", c["parent_frame"], "--child-frame-id", c["child_frame"]])]
