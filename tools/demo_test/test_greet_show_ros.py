#!/usr/bin/env python3
"""ROS test of the greet show: RC show modes -> rps session on simulated arms, greeter gating

Starts simulated arms (ar_dual, mock hardware), rps_game (player gestures from this test), rc_arm_trigger in
show-mode, and the greeter; drives fake RC switches (/motor_state) and fake player gestures.

  source /opt/ros/jazzy/setup.bash && source <workspace>/install/setup.bash
  ROS_DOMAIN_ID=77 python3 tools/demo_test/test_greet_show_ros.py <programs.yaml>
  (own ROS_DOMAIN_ID so it can't reach a real robot · the greeter part needs opencv-data)
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, String

results = []


def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name + ("" if ok else f"   {detail}"), flush=True)
    results.append(ok)


def start(cmd):
    return subprocess.Popen(cmd, shell=True, preexec_fn=os.setsid,
                            stdout=open(f"/tmp/greet_test_{len(procs)}.log", "w"), stderr=subprocess.STDOUT)


procs = []


def main():
    programs = sys.argv[1] if len(sys.argv) > 1 else ""
    pf = f"-p programs_file:={programs}" if programs else ""
    procs.append(start("ros2 launch ar_dual dual_hardware.launch.py left_port:=none right_port:=none "
                       "left_hw:=mock right_hw:=mock"))
    time.sleep(12)
    procs.append(start(f"ros2 run humanoi_games rps_game --ros-args {pf} -p replay_gesture:=paper "
                       "-p replay_timeout:=0.0 -p start_delay:=0.2"))
    procs.append(start("ros2 run humanoi_base rc_arm_trigger --ros-args -p swb_action:=rps_session"))
    greeter = os.path.exists("/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml")
    if greeter:
        procs.append(start("ros2 run humanoi_vision greeter --ros-args -p programs:='hello_pose' "
                           "-p image_topic:=/test/color -p depth_topic:=/test/depth"))
    time.sleep(6)

    rclpy.init()
    node = rclpy.create_node("greet_show_test")
    seen = {"mode": [], "rps": [], "session": [], "greeter": [], "run": []}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, "/show/mode", lambda m: seen["mode"].append(m.data), latched)
    node.create_subscription(String, "/rps/state", lambda m: seen["rps"].append(m.data), 50)
    node.create_subscription(String, "/rps/session", lambda m: seen["session"].append(m.data), 10)
    node.create_subscription(String, "/greeter/state", lambda m: seen["greeter"].append(m.data), 50)
    node.create_subscription(String, "/arm/run", lambda m: seen["run"].append(m.data), 10)
    sw = node.create_publisher(String, "/motor_state", 10)
    gest = node.create_publisher(String, "/rps/player_gesture", 50)
    img = node.create_publisher(Image, "/test/color", 10)

    def spin(secs, every=None):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            if every:
                every()
            rclpy.spin_once(node, timeout_sec=0.05)

    def switches(b, d, secs=1.0):
        spin(secs, lambda: sw.publish(String(data=f"SW:B{b}D{d}")))

    def blank():
        m = Image(height=48, width=64, encoding="rgb8", step=64 * 3)
        m.data = bytes(64 * 48 * 3)
        img.publish(m)

    spin(2)
    check("starts stopped", seen["mode"][-1:] == ["stopped"], seen["mode"])
    switches("U", "U")
    check("SWD up -> greet", seen["mode"][-1:] == ["greet"], seen["mode"])
    if greeter:
        spin(2, blank)
        check("greeter watching in greet mode", any(s.startswith("watching") for s in seen["greeter"][-5:]),
              seen["greeter"][-5:])
        check("blank images -> no greeting", not seen["run"], seen["run"])

    switches("D", "U")
    check("SWB down -> rps", seen["mode"][-1:] == ["rps"], seen["mode"])
    check("rps session start sent", "start" in seen["session"], seen["session"])
    t_end = time.monotonic() + 90
    while time.monotonic() < t_end and "waiting_replay:0" not in seen["rps"]:
        switches("D", "U", 0.5)
    check("arm reached ready pose, game waits for a hand", "waiting_replay:0" in seen["rps"], seen["rps"][-6:])
    if greeter:
        spin(1.5, blank)
        check("greeter off during rps", seen["greeter"][-1:] in (["off:mode rps"], ["off:game active"]),
              seen["greeter"][-3:])

    n = len(seen["rps"])
    spin(2.0, lambda: gest.publish(String(data="paper")))   # hand up since before the wait began: must not start
    check("hand held up from before doesn't start a round", seen["rps"][n:] == [], seen["rps"][n:])
    spin(1.0, lambda: gest.publish(String(data="none")))    # lower it
    spin(1.5, lambda: gest.publish(String(data="paper")))   # raise and hold
    t_end = time.monotonic() + 15                            # round: ready -> (start_delay) -> pump
    while time.monotonic() < t_end and not any(s.startswith(("pump", "beat")) for s in seen["rps"][n:]):
        spin(0.2)
    started = any(s.startswith(("pump", "beat")) for s in seen["rps"][n:])
    check("raised open hand starts a round", started, seen["rps"][n:][:6])

    t_end = time.monotonic() + 120
    while time.monotonic() < t_end and seen["rps"][-1:] != ["waiting_replay:0"]:
        spin(0.5, lambda: gest.publish(String(data="rock")))
    check("round finished, waiting for the next hand", seen["rps"][-1:] == ["waiting_replay:0"], seen["rps"][-4:])

    switches("U", "U")
    check("SWB up -> greet + session end", seen["mode"][-1:] == ["greet"] and "end" in seen["session"],
          (seen["mode"][-2:], seen["session"]))
    spin(1.5)
    check("game idle after session end", seen["rps"][-1:] == ["idle"], seen["rps"][-3:])

    switches("U", "D")
    check("SWD down -> stopped", seen["mode"][-1:] == ["stopped"], seen["mode"])
    if greeter:
        spin(1.5, blank)
        check("greeter off when stopped", seen["greeter"][-1:] == ["off:mode stopped"], seen["greeter"][-3:])

    node.destroy_node()
    rclpy.shutdown()


try:
    main()
finally:
    for p in procs:
        try:
            os.killpg(p.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    time.sleep(3)
    for p in procs:
        try:
            os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
print(f"{sum(results)}/{len(results)} passed")
sys.exit(0 if results and all(results) else 1)
