#!/usr/bin/env python3
"""rc_arm_trigger — flip a switch on the FlySky RC remote to make the AR4 arm play a program / stop

  SWB up -> down : play a program (parameter program_swb, default "1") via /arm/run
  SWD up -> down : stop the arm (/arm/stop) — and while SWD stays down, SWB does nothing

Switch positions come from the Mega (firmware/humanoi_base_mega) as "SW:BxDy" lines that relay_bridge
forwards on /motor_state  x, y = U (up) | D (down) | - (unknown: remote off, receiver sending failsafe values)

Guards against accidental commands
  - fires only on a "flip" up -> down; a switch held down doesn't fire again — to fire again, flip it up and back down
  - must see the switch "up" once first, after the node starts or after the remote drops out
    (system started with the switch down, or signal returns with the switch down = no command)
  - "-" on both (remote lost) clears the state; must see up again first
  - a 3-position switch can be used instead (e.g. SWC set as CH6): middle position is ignored, top = ready, bottom = fire

relay_bridge (Mega) and arm_program (arm) must be running too
  ros2 run humanoi_base rc_arm_trigger --ros-args -p program_swb:=1
"""
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from std_msgs.msg import Empty, String


class Switch:
    """2-position switch state + must see 'up' first before a flip down counts"""

    def __init__(self):
        self.pos = None     # 'U' | 'D' | None (unknown)
        self.ready = False  # has seen up, ready to count the next flip down

    def update(self, p):
        """Take the latest position; return True if this is a countable up -> down flip"""
        fired = p == "D" and self.pos == "U" and self.ready
        if p == "U":
            self.ready = True
        elif p not in ("U", "D"):
            self.ready = False
        self.pos = p if p in ("U", "D") else None
        return fired


class RcArmTrigger(Node):
    def __init__(self):
        super().__init__("rc_arm_trigger")
        # dynamic_typing: program names can be numbers ("-p program_swb:=1" ROS reads it as int, not string)
        self.declare_parameter("program_swb", "1", ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("state_topic", "motor_state")
        self.program = str(self.get_parameter("program_swb").value)

        self.swb = Switch()
        self.swd = Switch()
        self.last_raw = None

        self.run_pub = self.create_publisher(String, "/arm/run", 10)
        self.stop_pub = self.create_publisher(Empty, "/arm/stop", 10)
        self.create_subscription(
            String, self.get_parameter("state_topic").value, self.on_state, 50)
        self.create_subscription(String, "/arm/done", self.on_done, 10)
        self.get_logger().info(
            f"rc_arm_trigger ready — SWB flip down = play program '{self.program}', SWD flip down = stop arm")

    def on_state(self, msg):
        line = msg.data.strip()
        if not line.startswith("SW:B") or len(line) < 7 or line[5] != "D":
            return
        b, d = line[4], line[6]
        if line != self.last_raw:
            self.last_raw = line
            mid = lambda p: "mid" if (p == "-" and (b, d) != ("-", "-")) else p
            self.get_logger().info(f"switches SWB={mid(b)} SWD={mid(d)}")

        # "-" on both = remote off/lost (Mega detects it from SWA and sends "-" for all) -> clear state, must see up again
        # "-" on one while the other is normal = middle position of a 3-position switch (e.g. SWC ~1500) or a single misread
        #   -> skip it, treat it as still in the previous position: top -> middle -> bottom still counts as 1 flip down
        #      and a momentary misread while held down doesn't fire again
        lost = b == "-" and d == "-"
        if not lost and b == "-":
            b = None
        if not lost and d == "-":
            d = None

        # SWD first — if both flip in the same cycle, stop wins
        if d is not None and self.swd.update(d):
            self.stop_pub.publish(Empty())
            self.get_logger().warn("SWD flipped down -> stop arm (/arm/stop)")
        if b is not None and self.swb.update(b):
            if self.swd.pos == "D":
                self.get_logger().warn("SWB flipped down but SWD is down (stop) -> not firing; raise SWD first")
            else:
                self.run_pub.publish(String(data=self.program))
                self.get_logger().info(f"SWB flipped down -> play program '{self.program}'")

    def on_done(self, msg):
        self.get_logger().info(f"arm reports: {msg.data}")


def main():
    rclpy.init()
    node = RcArmTrigger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
