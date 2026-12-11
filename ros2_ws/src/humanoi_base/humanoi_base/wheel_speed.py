#!/usr/bin/env python3
"""wheel_speed — live wheel rpm + robot speed from the base encoders — arm wheel-speed

  arm wheel-speed [FL|FR|RL|RR ...] [150]     wheels to show (default all 4) · wheel diameter in mm (default 150)
  ros2 run humanoi_base wheel_speed --wheels FL --diameter 0.150 [--log /tmp/wheel_speed.csv]

Every 0.5 s: what the Mega is commanding (FL FR RL RR), the chosen wheels' rpm, their mean, and the robot speed
(driving straight: speed = wheel rpm x pi x diameter / 60). Each stretch of driving forward or back gets a summary when it
ends (spin-up excluded) · Ctrl+C = summary of all stretches + the fastest 0.5 s.
Needs relay_bridge running (arm base) and the Mega sending ENC. Read-only: sends nothing to the wheels — drive with the remote.
rpm uses counts_per_rev from relay_bridge (config/base.yaml) — check it once: turn a wheel exactly 1 turn by hand, the count
in /encoder_raw should change by that much.
"""
import argparse
import collections
import csv
import math
import re
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Int64MultiArray, String

WHEELS = ("FL", "FR", "RL", "RR")
PRINT_S = 0.5   # print every / rpm over the last
SETTLE_S = 0.8  # spin-up left out of a stretch's average
MIN_S = 0.5     # stretches shorter than this (after spin-up) aren't summarised
TAIL_S = 0.15   # last samples before the stop left out (the stop line and an encoder line can arrive in either order)
STRAIGHT = {"FFFF": "forward", "BBBB": "back"}
STATUS = re.compile(r"FL ([FBS]) FR ([FBS]) RL ([FBS]) RR ([FBS])")


class Monitor(Node):
    def __init__(self, diameter, sel, log):
        super().__init__("wheel_speed")
        self.d = diameter
        self.sel = sel  # wheel indices shown / averaged
        self.samples = collections.deque(maxlen=4000)  # (arrival s, Mega t_ms, counts E1-E4)
        self.state, self.mode = "????", "?"
        self.stretch = None  # (state, arrival time it started)
        self.done = []       # (kind, seconds, rpm[4])
        self.best = {}       # kind -> best 0.5 s mean rpm
        self.t0 = time.monotonic()
        self.map, self.signs, self.cpr = [3, 1, 2, 0], [1, 1, 1, 1], 720.0
        self.log = None
        if log:
            self.log_file = open(log, "w", newline="")
            self.log = csv.writer(self.log_file)
            self.log.writerow(["t_s", "state", "mode"] + [f"{WHEELS[i]}_rpm" for i in sel] + ["mean_rpm", "speed_m_s"])
        self.create_subscription(Int64MultiArray, "encoder_raw", self.on_enc, 50)
        self.create_subscription(String, "motor_state", self.on_state, 50)
        self.create_timer(PRINT_S, self.tick)

    def read_params(self):
        client = AsyncParameterClient(self, "relay_bridge")
        if not client.wait_for_services(timeout_sec=3.0):
            return False
        fut = client.get_parameters(["encoder_map", "encoder_signs", "counts_per_rev"])
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        if not fut.done() or fut.result() is None:
            return False
        v = [parameter_value_to_python(x) for x in fut.result().values]
        self.map, self.signs, self.cpr = [int(x) for x in v[0]], [int(x) for x in v[1]], float(v[2])
        return True

    def on_enc(self, msg):
        d = list(msg.data)
        if len(d) != 9:
            return
        if self.samples and d[0] < self.samples[-1][1]:  # Mega reset
            self.samples.clear()
        self.samples.append((time.monotonic(), d[0], d[1:5]))

    def on_state(self, msg):
        s = msg.data
        if s.startswith("MODE:"):
            self.mode = s[5:]
        elif s.startswith("STATE:") and len(s) >= 10:
            self.set_state(s[6:10])
        else:
            m = STATUS.search(s)  # status line every 0.5 s — gives the state/mode when started mid-drive
            if m:
                self.set_state("".join(m.groups()))
                for key, mode in (("| ROS", "ROS"), ("| RC", "RC"), ("| NO SIGNAL", "NO_SIGNAL"), ("| disarmed", "DISARMED")):
                    if key in s:
                        self.mode = mode
                        break

    def set_state(self, new):
        if new == self.state:
            return
        self.end_stretch()
        self.state = new
        if new in STRAIGHT:
            self.stretch = (new, time.monotonic())

    def rpm(self, a, b):
        """rpm of wheels FL FR RL RR between samples a and b (+ = forward, - = back)"""
        dt = (b[1] - a[1]) / 1000.0
        if dt <= 0:
            return None
        return [self.signs[i] * (b[2][self.map[i]] - a[2][self.map[i]]) / self.cpr / dt * 60.0 for i in range(4)]

    def mean(self, rpm):
        return sum(rpm[i] for i in self.sel) / len(self.sel)

    def speed(self, rpm_mean):
        return abs(rpm_mean) / 60.0 * math.pi * self.d

    def end_stretch(self):
        if not self.stretch or not self.samples:
            self.stretch = None
            return
        kind, start = self.stretch
        self.stretch = None
        now = time.monotonic()
        after = [s for s in self.samples if start + SETTLE_S <= s[0] <= now - TAIL_S]
        if len(after) < 2 or (after[-1][1] - after[0][1]) / 1000.0 < MIN_S:
            return
        rpm = self.rpm(after[0], after[-1])
        secs = (after[-1][1] - after[0][1]) / 1000.0
        self.done.append((STRAIGHT[kind], secs, rpm))
        print("  → " + self.summary_line(STRAIGHT[kind], secs, rpm), flush=True)

    def tick(self):
        if len(self.samples) < 2:
            return
        last = self.samples[-1]
        first = next((s for s in self.samples if s[1] >= last[1] - PRINT_S * 1000), self.samples[0])
        rpm = self.rpm(first, last)
        if rpm is None:
            return
        mean = self.mean(rpm)
        t = time.monotonic() - self.t0
        straight = self.state in STRAIGHT
        if straight and self.stretch and time.monotonic() - self.stretch[1] >= SETTLE_S:
            kind = STRAIGHT[self.state]
            self.best[kind] = max(self.best.get(kind, 0.0), abs(mean))
        spd = f"{self.speed(mean):.3f} m/s ({self.speed(mean) * 3.6:.2f} km/h)" if straight else "-"
        avg = f" | mean {mean:6.1f} rpm" if len(self.sel) > 1 else ""
        print(f"[{t:6.1f}s] {self.state} {self.mode:<9} "
              + "  ".join(f"{WHEELS[i]} {rpm[i]:6.1f} rpm" for i in self.sel) + f"{avg} | {spd}", flush=True)
        if self.log:
            self.log.writerow([f"{t:.2f}", self.state, self.mode] + [f"{rpm[i]:.2f}" for i in self.sel]
                              + [f"{mean:.2f}", f"{self.speed(mean):.4f}" if straight else ""])

    def summary_line(self, kind, secs, rpm):
        mean = self.mean(rpm)
        v = self.speed(mean)
        line = f"{kind} {secs:.1f} s: " + "  ".join(f"{WHEELS[i]} {rpm[i]:.1f}" for i in self.sel) + " rpm"
        if len(self.sel) > 1:
            spread = (max(rpm[i] for i in self.sel) - min(rpm[i] for i in self.sel)) / abs(mean) * 100.0 if abs(mean) > 1e-6 else 0.0
            line += f" | mean {mean:.1f} rpm, wheel spread {spread:.1f}%"
        return line + f" | {v:.3f} m/s = {v * 3.6:.2f} km/h"

    def final(self):
        self.end_stretch()
        print("\n==== summary ====")
        print(f"wheel diameter {self.d * 1000:.0f} mm · {self.cpr:.0f} counts per wheel rev · wheels {' '.join(WHEELS[i] for i in self.sel)}")
        if not self.done:
            print("no forward/back stretch long enough to measure (drive straight for 2 s or more)")
        for kind in ("forward", "back"):
            rows = [r for r in self.done if r[0] == kind]
            if not rows:
                continue
            total = sum(r[1] for r in rows)
            avg = [sum(r[2][i] * r[1] for r in rows) / total for i in range(4)]
            print(f"{kind}: {len(rows)} stretches, {total:.1f} s in all")
            print("  average " + self.summary_line(kind, total, avg))
            if kind in self.best:
                b = self.best[kind]
                print(f"  fastest 0.5 s: {b:.1f} rpm = {self.speed(b):.3f} m/s ({self.speed(b) * 3.6:.2f} km/h)")
        if self.log:
            self.log_file.close()


def main():
    ap = argparse.ArgumentParser(description="Live wheel rpm + robot speed from the base encoders")
    ap.add_argument("--wheels", default="", help="wheels to show, e.g. FL or FL,RR (default all 4)")
    ap.add_argument("--diameter", type=float, default=0.150, help="wheel diameter in m (default 0.150)")
    ap.add_argument("--log", default="", help="also write every printed line to this CSV file")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    sel = []
    for w in args.wheels.replace(",", " ").split():
        if w.upper() not in WHEELS:
            sys.exit(f"✗ unknown wheel '{w}' — use FL FR RL RR")
        sel.append(WHEELS.index(w.upper()))
    sel = sorted(set(sel)) or [0, 1, 2, 3]
    if not 0.03 <= args.diameter <= 0.5:
        sys.exit(f"✗ diameter {args.diameter} m — give it in metres (0.150) or as mm to arm wheel-speed (150)")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Monitor(args.diameter, sel, args.log)
    if not node.read_params():
        print("! can't read encoder_map/counts_per_rev from relay_bridge — using [3, 1, 2, 0] / 720 (is arm base running?)")
    print(f"wheel_speed: {' '.join(WHEELS[i] for i in sel)} · diameter {args.diameter * 1000:.0f} mm · {node.cpr:.0f} counts per "
          "wheel rev — drive straight with the remote (2 s or more), Ctrl+C = summary", flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.final()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
