#!/usr/bin/env python3
"""End-to-end lidar guard test with no hardware
  mega_sim (the real Mega firmware) <-pty-> relay_bridge (the real one) <- fake /scan + /cmd_vel + fake RC remote (file)

Runs on Linux/WSL with ROS 2 Jazzy (via tools/mega_sim/run_tests.sh, which builds everything first):
  python3 tools/mega_sim/test_guard_e2e.py <mega_sim> <guard_test>
"""
import math
import os
import re
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt8

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, "..", "..", "ros2_ws", "src", "humanoi_base")
sys.path.insert(0, PKG)
from humanoi_base import lidar_mount  # noqa: E402
from humanoi_base.guard import ALL, BACK, FWD, LEFT, RIGHT, TURN, GuardLogic  # noqa: E402
from humanoi_base.relay_bridge import RelayBridge  # noqa: E402

FRONT, SIDE = 0.265, 0.2125   # footprint in base.yaml
MOUNT = lidar_mount.load()    # no TF -> relay_bridge assumes the lidar sits where this file says
RC_CENTER, SWA_UP, SWA_DOWN = 1500, 2000, 1000

results = []


def check(name, ok, detail=""):
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  {name}{('  — ' + detail) if detail else ''}", flush=True)


# ------------------------------------------------------------------ parts that need nothing running
def unit_tests(guard_test):
    # the relay_bridge and Mega wheel formulas must agree on direction
    rb = SimpleNamespace(geom=0.385, r=0.0725)
    for name, twist, bit in (("forward", (0.2, 0, 0), FWD), ("back", (-0.2, 0, 0), BACK),
                             ("left", (0, 0.2, 0), LEFT), ("right", (0, -0.2, 0), RIGHT),
                             ("turn left", (0, 0, 0.5), TURN), ("turn right", (0, 0, -0.5), TURN)):
        w = RelayBridge._mecanum_wheels(rb, *twist)
        pat = "".join("F" if v > 0.05 else ("B" if v < -0.05 else "S") for v in w)
        got = int(subprocess.check_output([guard_test, "dirs", pat]).decode())
        check(f"relay_bridge {name} -> wheels {pat} -> Mega sees direction {got}", got == bit)

    # GuardLogic: block immediately, release slowly (no flicker)
    g = GuardLogic({})
    check("initially all directions blocked until lidar is seen", g.mask == ALL)
    clear = {"forward": None, "back": None, "left": None, "right": None, "turn": None}
    check("clear, but not for clear_time yet = still blocked", g.update(clear, 0.0) == ALL and g.update(clear, 0.4) == ALL)
    check("clear for 0.5 s = released", g.update(clear, 0.51) == 0)
    check("obstacle 0.25 m ahead = blocked immediately", g.update(dict(clear, forward=0.25), 0.6) == FWD)
    check("obstacle moves out to 0.32 m (hysteresis band) = still blocked", g.update(dict(clear, forward=0.32), 2.0) == FWD)
    g.update(dict(clear, forward=0.40), 2.1)
    check("out at 0.40 m, not yet 0.5 s = still blocked", g.update(dict(clear, forward=0.40), 2.5) == FWD)
    check("out at 0.40 m for 0.5 s = released", g.update(dict(clear, forward=0.40), 2.61) == 0)
    check("turn: gap < 0 = turning blocked", g.update(dict(clear, turn=-0.01), 3.0) == TURN)
    check("lidar lost = all directions blocked", g.lost() == ALL)


# ------------------------------------------------------------------ real loop
class Rig(Node):
    """fake /scan (a single point in the base frame) + /cmd_vel + records /base_guard"""

    def __init__(self):
        super().__init__("guard_e2e")
        self.obstacle = None   # (x, y) in the base frame
        self.scan_on = True
        self.cmd = None        # (vx, vy, wz) or None = don't send
        self.guard = []
        self.scan_pub = self.create_publisher(LaserScan, "scan", 5)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(UInt8, "base_guard", lambda m: self.guard.append(m.data), 10)
        self.create_timer(0.1, self.tick)

    def tick(self):
        if self.scan_on:
            n = 360
            msg = LaserScan()
            msg.header.frame_id = "laser_link"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.angle_min, msg.angle_max = -math.pi, math.pi
            msg.angle_increment = 2 * math.pi / n
            msg.range_min, msg.range_max = 0.03, 12.0
            ranges = [float("inf")] * n
            if self.obstacle:
                dx, dy = self.obstacle[0] - MOUNT["x"], self.obstacle[1] - MOUNT["y"]
                c, s = math.cos(MOUNT["yaw"]), math.sin(MOUNT["yaw"])
                lx, ly = c * dx + s * dy, -s * dx + c * dy  # base frame -> lidar frame
                i = round((math.atan2(ly, lx) - msg.angle_min) / msg.angle_increment) % n
                ranges[i] = math.hypot(lx, ly)
            msg.ranges = ranges
            self.scan_pub.publish(msg)
        if self.cmd:
            t = Twist()
            t.linear.x, t.linear.y, t.angular.z = self.cmd
            self.cmd_pub.publish(t)


class MegaLog:
    def __init__(self, proc):
        self.lines = []  # (time, line)
        self.lock = threading.Lock()
        threading.Thread(target=self._read, args=(proc,), daemon=True).start()

    def _read(self, proc):
        for raw in proc.stdout:
            line = raw.decode(errors="replace").strip().split(" ", 1)[-1]
            with self.lock:
                self.lines.append((time.monotonic(), line))

    def mark(self):
        with self.lock:
            return len(self.lines)

    def wait(self, pattern, timeout, since):
        """wait for a line matching pattern (counting from since) -> time it was found, or None"""
        rx = re.compile(pattern)
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            with self.lock:
                for t, line in self.lines[since:]:
                    if rx.search(line):
                        return t
            time.sleep(0.02)
        return None

    def state(self):
        with self.lock:
            for _, line in reversed(self.lines):
                if line.startswith("STATE:"):
                    return line[6:]
        return "SSSS"

    def tail(self, n=8):
        with self.lock:
            return " | ".join(line for _, line in self.lines[-n:])


def e2e(mega_sim):
    tmp = tempfile.mkdtemp(prefix="guard_e2e_")
    port_file, rc_file = os.path.join(tmp, "port"), os.path.join(tmp, "rc")

    def rc(ch1=RC_CENTER, ch2=RC_CENTER, ch4=RC_CENTER, swa=SWA_DOWN):
        with open(rc_file + ".tmp", "w") as f:
            f.write(f"{ch1} {ch2} {ch4} {swa} 1000 1000\n")
        os.replace(rc_file + ".tmp", rc_file)

    rc(swa=SWA_UP)
    mega = subprocess.Popen([mega_sim, port_file, rc_file], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    log = MegaLog(mega)
    time.sleep(0.6)
    rc(swa=SWA_DOWN)  # SWA seen up then down = ARM, sticks centered = ROS in control
    port = open(port_file).read().strip()

    env = dict(os.environ, PYTHONPATH=PKG + os.pathsep + os.environ.get("PYTHONPATH", ""))
    params = os.path.join(PKG, "config", "base.yaml")

    def start_bridge(*extra):
        return subprocess.Popen([sys.executable, "-m", "humanoi_base.relay_bridge", "--ros-args",
                                 "--params-file", params, "-p", f"port:={port}", *extra],
                                env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    bridge = start_bridge()
    rclpy.init()
    rig = Rig()
    ex = SingleThreadedExecutor()
    ex.add_node(rig)
    spinner = threading.Thread(target=ex.spin, daemon=True)
    spinner.start()
    procs = [mega, bridge]
    try:
        m = log.mark()
        ok = log.wait(r"^GUARD:ON -----$", 10.0, m)
        check("relay_bridge connects to the simulated Mega + lidar clear -> GUARD:ON -----", ok is not None, log.tail())
        check("MODE:ROS (SWA down, sticks centered)", log.wait(r"^MODE:ROS$", 2.0, 0) is not None, log.tail())

        # 1) ROS forward, path clear
        m = log.mark()
        rig.cmd = (0.2, 0.0, 0.0)
        check("ROS forward, path clear -> wheels FFFF", log.wait(r"^STATE:FFFF$", 3.0, m) is not None, log.tail())

        # 2) obstacle appears 0.15 m ahead -> stop immediately
        m = log.mark()
        t0 = time.monotonic()
        rig.obstacle = (FRONT + 0.15, 0.0)
        t = log.wait(r"^STATE:SSSS$", 2.0, m)
        check("obstacle appears 0.15 m ahead while moving -> stop", t is not None,
              f"{(t - t0) * 1000:.0f} ms after the obstacle appeared (incl. the 10 Hz lidar cycle)" if t else log.tail())
        check("Mega reports GUARD:ON F---- + HOLD F----",
              log.wait(r"^GUARD:ON F----$", 0.5, m) is not None and log.wait(r"^GUARD:HOLD F----$", 0.5, m) is not None,
              log.tail())

        # 3) can still back away while the obstacle is still ahead
        m = log.mark()
        rig.cmd = (-0.2, 0.0, 0.0)
        check("ROS reverse (rear clear) -> wheels BBBB", log.wait(r"^STATE:BBBB$", 3.0, m) is not None, log.tail())

        # 4) forward again = blocked; obstacle gone = carries on once clear for clear_time
        m = log.mark()
        rig.cmd = (0.2, 0.0, 0.0)
        time.sleep(1.5)
        check("ROS forward into the obstacle -> wheels don't drive forward", "F" not in log.state(), f"STATE {log.state()}")
        m = log.mark()
        t0 = time.monotonic()
        rig.obstacle = None
        t = log.wait(r"^STATE:FFFF$", 3.0, m)
        check("obstacle gone -> carries on forward (waits 0.5 s clear + 0.5 s reverse delay)", t is not None and t - t0 >= 0.5,
              f"{(t - t0) * 1000:.0f} ms" if t else log.tail())

        # 5) obstacle on the left: strafe left/turn blocked, strafe right allowed
        m = log.mark()
        rig.obstacle = (0.0, SIDE + 0.15)
        check("obstacle 0.15 m on the left -> left + turn blocked", log.wait(r"^GUARD:ON --L-T$", 2.0, m) is not None, log.tail())
        rig.cmd = (0.0, 0.2, 0.0)
        time.sleep(1.5)
        check("ROS strafe left into the obstacle -> wheels stay stopped", log.state() == "SSSS", f"STATE {log.state()}")
        m = log.mark()
        rig.cmd = (0.0, -0.2, 0.0)
        check("ROS strafe right away from the obstacle -> wheels FBBF", log.wait(r"^STATE:FBBF$", 3.0, m) is not None, log.tail())
        rig.cmd = None
        rig.obstacle = None
        time.sleep(1.5)

        # 6) the RC remote is guarded too
        m = log.mark()
        rig.obstacle = (FRONT + 0.10, 0.0)
        log.wait(r"^GUARD:ON F", 2.0, m)
        m = log.mark()
        rc(ch2=2000)  # right stick up = forward
        check("RC takes over (MODE:RC)", log.wait(r"^MODE:RC$", 2.0, m) is not None, log.tail())
        time.sleep(1.0)
        check("RC forward into the obstacle -> wheels stay stopped + HOLD", log.state() == "SSSS"
              and log.wait(r"^GUARD:HOLD F", 0.1, m) is not None, f"STATE {log.state()} · {log.tail()}")
        m = log.mark()
        rc(ch2=1000)  # pull down = reverse
        check("RC reverses away from the obstacle -> wheels BBBB", log.wait(r"^STATE:BBBB$", 3.0, m) is not None, log.tail())

        # 7) lidar goes silent -> relay_bridge blocks all directions
        m = log.mark()
        rig.scan_on = False
        t0 = time.monotonic()
        t = log.wait(r"^STATE:SSSS$", 3.0, m)
        check("lidar goes silent while RC is reversing -> stop + GUARD:ON FBLRT",
              t is not None and log.wait(r"^GUARD:ON FBLRT$", 0.5, m) is not None,
              f"{(t - t0) * 1000:.0f} ms" if t else log.tail())
        check("/base_guard = 31 with no lidar", bool(rig.guard) and rig.guard[-1] == ALL, str(rig.guard[-3:]))

        # 8) relay_bridge dies (kill -9) -> Mega goes LOST on its own; RC can't drive until SWA is flicked up-down
        rc()  # release the sticks
        rig.scan_on = True
        time.sleep(1.0)
        m = log.mark()
        bridge.kill()
        bridge.wait()
        t0 = time.monotonic()
        t = log.wait(r"^GUARD:LOST$", 2.0, m)
        check("relay_bridge dead -> GUARD:LOST", t is not None, f"{(t - t0) * 1000:.0f} ms" if t else log.tail())
        m = log.mark()
        rc(ch2=2000)
        time.sleep(1.2)
        check("LOST: RC forward -> wheels stay stopped", log.state() == "SSSS", f"STATE {log.state()}")
        rc(ch2=2000, swa=SWA_UP)
        check("SWA flicked up -> GUARD:OFF (released)", log.wait(r"^GUARD:OFF$", 2.0, m) is not None, log.tail())
        m = log.mark()
        rc(ch2=1500, swa=SWA_DOWN)
        time.sleep(0.4)
        rc(ch2=2000, swa=SWA_DOWN)
        check("SWA down + RC forward -> wheels FFFF (driving without lidar)",
              log.wait(r"^STATE:FFFF$", 3.0, m) is not None, log.tail())
        rc()
        time.sleep(1.0)

        # 9) noguard -> G OFF; relay_bridge dying doesn't cause LOST
        m = log.mark()
        bridge = start_bridge("-p", "guard.enabled:=false")
        procs.append(bridge)
        time.sleep(4.0)
        rig.obstacle = (FRONT + 0.05, 0.0)
        rig.cmd = (0.2, 0.0, 0.0)
        check("noguard: ROS can drive forward into the obstacle (G OFF)", log.wait(r"^STATE:FFFF$", 4.0, m) is not None, log.tail())
        rig.cmd = None
        m = log.mark()
        bridge.kill()
        bridge.wait()
        time.sleep(1.2)
        check("noguard: relay_bridge dead, no LOST", log.wait(r"^GUARD:LOST$", 0.1, m) is None, log.tail())
    finally:
        for p in procs:
            if p.poll() is None:
                p.kill()
        ex.shutdown()
        spinner.join(timeout=2.0)  # shutting down ROS while the spin thread is still running = crash on exit (terminate called ...)
        rig.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    unit_tests(sys.argv[2])
    e2e(sys.argv[1])
    bad = results.count(False)
    print(f"\n{len(results) - bad}/{len(results)} passed" + (f" — {bad} FAIL" if bad else ""))
    sys.exit(1 if bad else 0)
