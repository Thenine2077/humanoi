#!/usr/bin/env python3
"""rc_arm_trigger — flip a switch on the FlySky RC remote to make the AR4 arm play a program / stop

  SWB up -> down : play the next item of the playlist (parameter playlist, default = program_swb = "1")
                   item = arm program name (/arm/run) or "rps" = one rock-paper-scissors round (/rps/play)
  SWD up -> down : stop everything (/arm/stop + /rps/stop) — and while SWD stays down, SWB does nothing

Playlist (demo_playlist.py): moves to the next item only when one finishes OK — after a stop or an error the next
SWB replays the same item · while an item runs, SWB is ignored · state on /demo/state (String) for a status screen

Switch positions come from the Mega (firmware/humanoi_base_mega) as "SW:BxDy" lines that relay_bridge
forwards on /motor_state  x, y = U (up) | D (down) | - (unknown: remote off, receiver sending failsafe values)

Guards against accidental commands
  - fires only on a "flip" up -> down; a switch held down doesn't fire again — to fire again, flip it up and back down
  - must see the switch "up" once first, after the node starts or after the remote drops out
    (system started with the switch down, or signal returns with the switch down = no command)
  - "-" on both (remote lost) clears the state; must see up again first
  - a 3-position switch can be used instead (e.g. SWC set as CH6): middle position is ignored, top = ready, bottom = fire

relay_bridge (Mega) and arm_program (arm) must be running too (+ the game for "rps": arm rps)
  ros2 run humanoi_base rc_arm_trigger --ros-args -p program_swb:=1
  ros2 run humanoi_base rc_arm_trigger --ros-args -p playlist:="hello wave rps"

swb_action:=rps_session (arm up greet) — show modes instead of a playlist (humanoi_base/show_modes.py):
  SWB down = rock-paper-scissors session (arm to its ready pose, a raised hand starts each round) · SWB up = back to
  greeting (humanoi_vision/greeter plays a program when someone faces the robot) · SWD down = stop everything, held
  down = nothing starts · mode on /show/mode (String, latched): greet | rps | stopped
  ros2 run humanoi_base rc_arm_trigger --ros-args -p swb_action:=rps_session
"""
import time

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String

from humanoi_base.demo_playlist import RPS, Playlist, parse_items, program_ok, rps_ok
from humanoi_base.show_modes import ShowModes

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # late subscribers get the current mode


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
        self.declare_parameter("playlist", "", ParameterDescriptor(dynamic_typing=True))  # "a b rps" — empty = program_swb
        self.declare_parameter("busy_timeout", 300.0)  # s without a result = assume lost, accept SWB again
        self.declare_parameter("state_topic", "motor_state")
        self.declare_parameter("swb_action", "playlist")  # playlist | rps_session (show modes, see the header)
        self.session = self.get_parameter("swb_action").value == "rps_session"
        self.modes = ShowModes()
        items = parse_items(self.get_parameter("playlist").value) or [str(self.get_parameter("program_swb").value)]
        self.playlist = Playlist(items, float(self.get_parameter("busy_timeout").value))

        self.swb = Switch()
        self.swd = Switch()
        self.last_raw = None
        self.rps_state = ""

        self.run_pub = self.create_publisher(String, "/arm/run", 10)
        self.stop_pub = self.create_publisher(Empty, "/arm/stop", 10)
        self.rps_play_pub = self.create_publisher(Empty, "/rps/play", 10)
        self.rps_stop_pub = self.create_publisher(Empty, "/rps/stop", 10)
        self.demo_pub = self.create_publisher(String, "/demo/state", 10)
        self.session_pub = self.create_publisher(String, "/rps/session", 10)
        self.mode_pub = self.create_publisher(String, "/show/mode", LATCHED)
        if self.session:
            self.mode_pub.publish(String(data=self.modes.mode))
        self.create_subscription(
            String, self.get_parameter("state_topic").value, self.on_state, 50)
        self.create_subscription(String, "/arm/done", self.on_done, 10)
        self.create_subscription(String, "/rps/result", self.on_rps_result, 10)
        self.create_subscription(String, "/rps/state", self.on_rps_state, 10)
        self.create_timer(1.0, self.publish_state)
        if self.session:
            self.get_logger().info("rc_arm_trigger ready (show modes) — SWD up = greeting · SWB down = rock-paper-scissors "
                                   "· SWB up = back to greeting · SWD down = stop everything · now: stopped until SWD is seen up")
        else:
            self.get_logger().info(
                f"rc_arm_trigger ready — SWB flip down = play next: {self.playlist.describe()} · SWD flip down = stop")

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

        if self.session:
            self.apply_modes(self.modes.update(b, d, lost))
            return

        # SWD first — if both flip in the same cycle, stop wins
        if d is not None and self.swd.update(d):
            self.stop_pub.publish(Empty())
            self.rps_stop_pub.publish(Empty())
            self.playlist.stopped()
            self.get_logger().warn(f"SWD flipped down -> stop arm + game · next SWB: {self.playlist.current()}")
        if b is not None and self.swb.update(b):
            if self.swd.pos == "D":
                self.get_logger().warn("SWB flipped down but SWD is down (stop) -> not firing; raise SWD first")
            else:
                self.fire()

    def apply_modes(self, actions):
        for act in actions:
            if act == "stop_arm":
                self.stop_pub.publish(Empty())
            elif act == "rps_stop":
                self.rps_stop_pub.publish(Empty())
            elif act in ("rps_start", "rps_end"):
                if act == "rps_start" and self.session_pub.get_subscription_count() == 0:
                    self.get_logger().error("SWB: rock-paper-scissors game is not running (arm rps) — nothing to start")
                self.session_pub.publish(String(data=act[4:]))
            elif isinstance(act, tuple) and act[0] == "mode":
                self.mode_pub.publish(String(data=act[1]))
                text = {"greet": "greeting (someone facing the robot = a program)",
                        "rps": "rock-paper-scissors (arm to ready pose, raised hand = play)",
                        "stopped": "STOPPED (arm + game stopped)"}[act[1]]
                (self.get_logger().warn if act[1] == "stopped" else self.get_logger().info)(f"mode -> {text}")

    def fire(self):
        nxt = self.playlist.current()
        pub, who = (self.rps_play_pub, "game (arm rps)") if nxt == RPS else (self.run_pub, "program player (arm player)")
        if pub.get_subscription_count() == 0 and not self.playlist.busy(time.monotonic()):
            self.get_logger().error(f"SWB: can't play '{nxt}' — {who} is not running")
            return
        item = self.playlist.start(time.monotonic())
        if item is None:
            self.get_logger().warn(f"SWB ignored — '{self.playlist.running}' is still playing (SWD = stop it)")
            return
        if item == RPS:
            self.rps_play_pub.publish(Empty())
        else:
            if self.rps_state.startswith("waiting_replay"):  # game waits for a raised finger — end that first
                self.rps_stop_pub.publish(Empty())
            self.run_pub.publish(String(data=item))
        self.get_logger().info(f"SWB flipped down -> play '{item}'   ({self.playlist.describe()})")
        self.publish_state()

    def on_done(self, msg):
        self.get_logger().info(f"arm reports: {msg.data}")
        if self.playlist.running not in (None, RPS):
            ok = program_ok(msg.data, self.playlist.running)
            if ok is not None:
                self.finish(ok)

    def on_rps_result(self, msg):
        self.get_logger().info(f"game reports: {msg.data}")
        if self.playlist.running == RPS:
            self.finish(rps_ok(msg.data))

    def on_rps_state(self, msg):
        self.rps_state = msg.data

    def finish(self, ok):
        self.playlist.finished(ok)
        self.get_logger().info(("✓ done" if ok else "✗ didn't finish — next SWB plays it again")
                               + f" · next: {self.playlist.current()}")
        self.publish_state()

    def publish_state(self):
        if self.session:
            self.demo_pub.publish(String(data=f"mode:{self.modes.mode}"))
            return
        now = time.monotonic()
        state = f"playing:{self.playlist.running}" if self.playlist.busy(now) else "ready"
        self.demo_pub.publish(String(data=f"{state} next:{self.playlist.current()} list:{' '.join(self.playlist.items)}"))


def main():
    rclpy.init()
    node = RcArmTrigger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
