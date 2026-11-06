#!/usr/bin/env python3
"""base_move — drive the base a set distance / turn a set angle, then stop (encoders measure distance + lidar guard)

  arm drive forward 1.0     forward 1 m             arm drive back 0.5      back 0.5 m
  arm drive left 0.3        strafe left 0.3 m       arm drive right 0.3     strafe right
  arm drive turn 90         turn left 90°           arm drive turn -90      turn right 90°

  ros2 run humanoi_base base_move forward 1.0 --ros-args -p base.odom_topic:=/odom   (sim)

Needs: relay_bridge (arm base) + lidar · RC remote on, SWA down, sticks released (Mega in ROS mode)
Obstacle in the path = stop and wait (no detour) · move a stick / release SWA / Ctrl+C = stop at once
At the end it reports how far it really went — overshoots every time = raise base.stop_early (wheels coast after the relays cut)
"""
import sys
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from humanoi_base.base_motion import KINDS, BaseMotion, MoveError, declare


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 2 or args[0] not in KINDS:
        print(__doc__)
        return 1
    try:
        amount = float(args[1])
    except ValueError:
        print(f"✗ '{args[1]}' is not a number")
        return 1
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C must reach this code so the base can be stopped in time
    node = Node("base_move")
    motion = BaseMotion(node, declare(node))
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    rc = 0
    try:
        unit = "°" if args[0] == "turn" else " m"
        print(f"Base: {args[0]} {amount:g}{unit} (odometry {motion.cfg['odom_topic']}, "
              f"guard {'on' if motion.cfg['guard'] else 'off'}) · Ctrl+C = stop")
        res = motion.move(args[0], amount)
        print("✓ " + motion.describe(res))
    except MoveError as exc:
        print(f"✗ {exc}")
        rc = 1
    except KeyboardInterrupt:
        motion.halt(0.3)
        print("\n✗ stopped (Ctrl+C)")
        rc = 1
    finally:
        motion.halt(0.2)
        ex.shutdown()
        spin.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
