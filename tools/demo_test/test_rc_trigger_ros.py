#!/usr/bin/env python3
"""ROS test of rc_arm_trigger's playlist: fake RC switches (/motor_state) + fake player / game results

  source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
  ROS_DOMAIN_ID=77 python3 tools/demo_test/test_rc_trigger_ros.py
  (own ROS_DOMAIN_ID so it can't reach a real robot; nothing else needs to run)
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from std_msgs.msg import Empty, String

results = []


def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name + ("" if ok else f"   {detail}"))
    results.append(ok)


def main():
    rclpy.init()
    node = rclpy.create_node("rc_trigger_test")
    got = []
    node.create_subscription(String, "/arm/run", lambda m: got.append(("run", m.data)), 10)
    node.create_subscription(Empty, "/arm/stop", lambda m: got.append(("stop", "")), 10)
    node.create_subscription(Empty, "/rps/play", lambda m: got.append(("rps", "")), 10)
    node.create_subscription(Empty, "/rps/stop", lambda m: got.append(("rps_stop", "")), 10)
    state = []
    node.create_subscription(String, "/demo/state", lambda m: state.append(m.data), 10)
    sw = node.create_publisher(String, "/motor_state", 10)
    done = node.create_publisher(String, "/arm/done", 10)
    rps_result = node.create_publisher(String, "/rps/result", 10)
    rps_state = node.create_publisher(String, "/rps/state", 10)

    proc = subprocess.Popen(["ros2", "run", "humanoi_base", "rc_arm_trigger", "--ros-args",
                             "-p", "playlist:=hello rps"], start_new_session=True)

    def spin(secs):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def send(pub, text, wait=0.6):
        pub.publish(String(data=text))
        spin(wait)

    def flip(b_down=True):  # SWB (or SWD) up then down
        if b_down:
            send(sw, "SW:BUDU"); send(sw, "SW:BDDU")
        else:
            send(sw, "SW:BUDU"); send(sw, "SW:BUDD"); send(sw, "SW:BUDU")

    try:
        for _ in range(100):  # wait for the node to connect both ways
            spin(0.1)
            if sw.get_subscription_count() and node.count_publishers("/demo/state"):
                break
        spin(1.0)

        got.clear(); flip()
        check("SWB #1 plays 'hello'", got == [("run", "hello")], got)
        got.clear(); flip()
        check("SWB while 'hello' runs is ignored", got == [], got)
        send(done, "other:ok")
        got.clear(); flip()
        check("another program's result doesn't count", got == [], got)
        send(done, "hello:ok")
        got.clear(); flip()
        check("after hello:ok, SWB plays the game round", got == [("rps", "")], got)
        send(rps_result, "rock:none:stopped")
        got.clear(); flip()
        check("stopped round -> SWB replays the game", got == [("rps", "")], got)
        send(rps_result, "paper:rock:robot_win")
        send(rps_state, "waiting_replay:60")
        got.clear(); flip()
        check("finished round -> back to 'hello', game's replay wait ended first",
              sorted(got) == [("rps_stop", ""), ("run", "hello")], got)  # 2 topics: order not guaranteed
        got.clear(); flip(b_down=False)
        check("SWD stops arm + game", sorted(got) == [("rps_stop", ""), ("stop", "")], got)
        send(sw, "SW:BUDU")
        send(rps_state, "idle")  # the game reports idle after /rps/stop
        got.clear(); flip()
        check("after SWD, SWB plays the same item again", got == [("run", "hello")], got)
        send(sw, "SW:BDDD"); got.clear(); send(sw, "SW:BUDD"); send(sw, "SW:BDDD")
        check("SWB does nothing while SWD is down", got == [], got)
        spin(1.2)
        check("/demo/state published", any(s.startswith(("ready", "playing")) for s in state), state[-3:])
    finally:
        os.killpg(proc.pid, signal.SIGINT)  # ros2 run + the node itself
        proc.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
    print(f"{sum(results)}/{len(results)} passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
