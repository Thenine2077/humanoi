#!/usr/bin/env python3
"""Walk forward and back repeatedly (patrol) for the walker model in worlds/room_walker.sdf
Replaces running `ros2 topic pub` by hand each time — walks toward +y then back toward -y, alternating in a loop

  ros2 run humanoi_teleop walker_patrol
  ros2 run humanoi_teleop walker_patrol --ros-args -p loops:=3
  ros2 run humanoi_teleop walker_patrol --ros-args -p speed:=0.5 -p distance:=5.5 -p pause:=1.5

Parameters
  speed     (m/s)  walking speed                       default 0.8
  distance  (m)    distance per leg (one direction)    default 5.5  (enough for y=-2.5 -> +3.0)
  pause     (s)    pause at each end                   default 1.0
  loops     (int)  number of round trips (0 = forever)  default 0
  topic     (str)  velocity topic (Twist)              default walker/cmd_vel

Ctrl-C stops (always sends a zero Twist before exiting so the walker doesn't keep walking)
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class WalkerPatrol(Node):
    def __init__(self):
        super().__init__("walker_patrol")
        self.declare_parameter("speed", 0.8)
        self.declare_parameter("distance", 5.5)
        self.declare_parameter("pause", 1.0)
        self.declare_parameter("loops", 0)
        self.declare_parameter("topic", "walker/cmd_vel")

        self.speed = float(self.get_parameter("speed").value)
        self.distance = float(self.get_parameter("distance").value)
        self.pause = float(self.get_parameter("pause").value)
        self.loops = int(self.get_parameter("loops").value)
        topic = str(self.get_parameter("topic").value)

        self.pub = self.create_publisher(Twist, topic, 10)

        leg = self.distance / self.speed
        # phases in one cycle : walk +y, pause, walk -y, pause
        self.phases = [(leg, self.speed), (self.pause, 0.0),
                        (leg, -self.speed), (self.pause, 0.0)]
        self.cycle_len = sum(d for d, _ in self.phases)

        self.t0 = self.get_clock().now()
        self.done = False

        self.timer = self.create_timer(0.05, self._tick)
        loop_desc = "forever" if self.loops <= 0 else f"{self.loops} times"
        self.get_logger().info(
            f"walker_patrol ready — walking {self.distance:.1f} m at {self.speed:.1f} m/s "
            f"({leg:.1f}s/leg), looping {loop_desc} on '{topic}' — Ctrl-C to stop"
        )

    def _elapsed(self):
        return (self.get_clock().now() - self.t0).nanoseconds * 1e-9

    def _tick(self):
        if self.done:
            return

        el = self._elapsed()
        cycles_done = int(el // self.cycle_len)
        if self.loops > 0 and cycles_done >= self.loops:
            self.pub.publish(Twist())
            self.get_logger().info(f"finished {self.loops} loops — stopping walker")
            self.done = True
            return

        t_in_cycle = el % self.cycle_len
        acc, vy = 0.0, 0.0
        for d, v in self.phases:
            if t_in_cycle < acc + d:
                vy = v
                break
            acc += d

        tw = Twist()
        tw.linear.y = vy
        self.pub.publish(tw)


def main():
    rclpy.init()
    node = WalkerPatrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
