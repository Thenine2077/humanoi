#!/usr/bin/env python3
"""wheel_tune — check the 4 wheel encoders + tune the speed knobs (HW-687) so all 4 wheels turn at the same speed

  arm wheel-check              spin one wheel at a time FL FR RL RR, 2 s each -> see which encoder counts, and which way
                               -> gives encoder_map / encoder_signs (can be saved to config/base.yaml)
  arm wheel-tune [back] [rpm]  keep all 4 wheels spinning, show each wheel's rpm every second + which wheel's knob to turn up/down
                               rpm = target speed (omitted = compare with the 4-wheel mean) · Ctrl+C = stop + summary
  arm wheel-tune both [rpm]    motors often run at different speeds each way, but one knob sets both: measure forward+back
                               once (3 s each way) -> work out a per-wheel forward target (a wheel slower in reverse than the others must
                               run faster forward to compensate) -> keep spinning forward, tune to target, updates every second like normal tune

Needs: relay_bridge running (arm base) + humanoi_base_mega firmware that sends ENC
        RC remote on, SWA down, sticks released (Mega in ROS mode — otherwise the wheels won't turn)
Lift the base so the wheels are off the floor first (wheel-tune on the floor: use --seconds to limit the time)
Drives the wheels via /wheel_cmd ("W F F F F"), skipping mixing — relay_bridge stops the wheels itself if this program dies (cmd_timeout)
"""
import argparse
import collections
import os
import sys
import threading
import time

import rclpy
import yaml
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Int64MultiArray, String

WHEELS = ("FL", "FR", "RL", "RR")
TH = {"FL": "front-left", "FR": "front-right", "RL": "rear-left", "RR": "rear-right"}
STOP = "W S S S S"
OK_PCT = 1.5        # within this (%) of the target = good enough
SPIN_S = 2.0        # wheel-check: seconds to spin each wheel
COAST_S = 1.0       # wait for the wheel to stop before reading
MIN_COUNTS = 50     # the commanded wheel must count at least this many to count as turning/encoder connected
CROSS = 0.2         # another encoder counting more than this fraction of the main one = crossed wires/noise
SPINUP_S = 1.0      # spin-up period, left out of the calculation
BOTH_PHASE_S = 3.0  # wheel-tune both: seconds to measure each direction
REVERSE_PAUSE_S = 0.8  # pause before reversing — relays flipping polarity while the motor still turns = current surge
SAME_PCT = 3.0      # all wheels differ between the two directions by about the same (within this %) = drives straight both ways


def config_file():
    """The package's config/base.yaml (symlink-install = the file in src)"""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("humanoi_base"), "config", "base.yaml")
    except Exception:  # noqa: BLE001
        path = os.path.join(os.path.dirname(os.path.realpath(__file__)), "..", "config", "base.yaml")
    return os.path.realpath(path)


class Tuner(Node):
    def __init__(self):
        super().__init__("wheel_tune")
        self.cmd_pub = self.create_publisher(String, "wheel_cmd", 10)
        self.create_subscription(Int64MultiArray, "encoder_raw", self.on_raw, 50)
        self.create_subscription(String, "motor_state", self.on_state, 50)
        self.line = STOP
        self.lock = threading.Lock()
        self.samples = collections.deque(maxlen=2000)  # (t_ms Mega, [c1..c4], [e1..e4])
        self.mode = "?"
        self.create_timer(0.05, lambda: self.cmd_pub.publish(String(data=self.line)))

    def on_raw(self, msg):
        d = list(msg.data)
        if len(d) == 9:
            with self.lock:
                if self.samples and d[0] < self.samples[-1][0]:  # Mega reset
                    self.samples.clear()
                self.samples.append((d[0], d[1:5], d[5:9]))

    def on_state(self, msg):
        s = msg.data
        if s.startswith("MODE:"):
            self.mode = s[5:]
        elif s.startswith("RC CH1"):  # status line every 0.5 s "... | ROS       | FL S ..."
            for key, mode in (("| ROS", "ROS"), ("| RC", "RC"), ("| NO SIGNAL", "NO_SIGNAL"),
                              ("| disarmed", "DISARMED"), ("| SWA up first", "DISARMED")):
                if key in s:
                    self.mode = mode
                    break

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None

    def window(self, seconds):
        """(dt s, Δcounts E1-E4, Δmissed counts) over the last `seconds` — uses the Mega's clock"""
        with self.lock:
            if len(self.samples) < 2:
                return None
            last = self.samples[-1]
            first = next((s for s in self.samples if s[0] >= last[0] - seconds * 1000), self.samples[0])
        dt = (last[0] - first[0]) / 1000.0
        if dt <= 0:
            return None
        return dt, [a - b for a, b in zip(last[1], first[1])], [a - b for a, b in zip(last[2], first[2])]

    def bridge_params(self):
        """encoder_map / encoder_signs / counts_per_rev that relay_bridge is using (can't ask = None)"""
        client = AsyncParameterClient(self, "relay_bridge")
        if not client.wait_for_services(timeout_sec=3.0):
            return None
        fut = client.get_parameters(["encoder_map", "encoder_signs", "counts_per_rev"])
        t_end = time.monotonic() + 3.0
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.05)
        if not fut.done() or fut.result() is None:
            return None
        vals = [parameter_value_to_python(v) for v in fut.result().values]
        return {"map": [int(v) for v in vals[0]], "signs": [int(v) for v in vals[1]], "cpr": float(vals[2])}


def wait_ready(node):
    t_end = time.monotonic() + 4.0
    while node.latest() is None and time.monotonic() < t_end:
        time.sleep(0.1)
    if node.latest() is None:
        sys.exit("✗ no encoder values (/encoder_raw) — is relay_bridge running (arm base) "
                 "and is the Mega flashed with the humanoi_base_mega firmware that sends ENC?")
    if node.mode not in ("ROS", "?"):
        print(f"! Mega is in {node.mode} mode — the wheels won't turn until it's in ROS mode: RC remote on, SWA down, sticks released")


def stop(node):
    node.line = STOP
    time.sleep(0.3)  # let the timer send STOP a few times


def confirm(text):
    try:
        input(text)
    except EOFError:
        sys.exit(1)


def ask_yes(text, default=True):
    try:
        a = input(text).strip().lower()
    except EOFError:  # nobody to answer — don't guess (don't save, don't continue)
        sys.exit("\n✗ no answer — stopping")
    return default if not a else a in ("y", "yes", "ใช่", "ช")


# ---------------------------------------------------------------- check
def run_check(node):
    params = node.bridge_params()
    confirm("wheel-check: spins one wheel at a time FL FR RL RR, 2 s each (forward)\n"
            "Lift the base so the wheels are off the floor and watch which wheel turns — press Enter when ready (Ctrl+C to cancel) ")
    enc_map, signs, problems = [], [], []
    for i, w in enumerate(WHEELS):
        line = ["S"] * 4
        line[i] = "F"
        before = node.latest()
        print(f"  {w} ({TH[w]}) spinning...", end="", flush=True)
        node.line = "W " + " ".join(line)
        time.sleep(SPIN_S)
        node.line = STOP
        time.sleep(COAST_S)
        after = node.latest()
        d = [a - b for a, b in zip(after[1], before[1])]
        e = [a - b for a, b in zip(after[2], before[2])]
        j = max(range(4), key=lambda k: abs(d[k]))
        if node.mode not in ("ROS", "?"):
            print(f" ✗ Mega is in {node.mode} mode — the wheels aren't taking commands (RC remote on, SWA down, sticks released)")
            return
        if abs(d[j]) < MIN_COUNTS:
            print(f" ✗ no encoder counted (max E{j + 1} {d[j]:+d}) — is the {TH[w]} wheel turning? Not turning = relay/motor/"
                  "knob · turning = this wheel's encoder isn't connected/powered")
            problems.append(w)
            enc_map.append(None)
            signs.append(1)
            continue
        forward = ask_yes(f" E{j + 1} counted {d[j]:+d} — did the wheel turn forward? [Y/n] ")
        # encoder direction relative to the wheel's real rotation — valid both before and after fixing the motor INVERT
        sign = (1 if d[j] > 0 else -1) * (1 if forward else -1)
        enc_map.append(j)
        signs.append(sign)
        if not forward:
            print(f"    ! {TH[w]} wheel turns backwards — fix INVERT for {w} in the humanoi_base_mega firmware "
                  "(the encoder values found are still valid, no need to re-check)")
        others = [f"E{k + 1} {d[k]:+d}" for k in range(4) if k != j and abs(d[k]) > CROSS * abs(d[j])]
        if others:
            problems.append(w)
            print(f"    ! other encoders counted too ({', '.join(others)}) — A/B wires crossed between wheels, or noise")
        if any(e):
            print(f"    ! missed counts {e} — encoder wiring/power, or the opto board is too slow (try ENC_EDGES = 2)")
    stop(node)
    if None in enc_map or sorted(enc_map) != [0, 1, 2, 3]:
        print(f"\n✗ got encoder_map {enc_map} — incomplete/duplicated, not one per wheel; fix the wiring and check again")
        return
    print(f"\nencoder_map: {enc_map}    (wheels FL FR RL RR use E{', E'.join(str(j + 1) for j in enc_map)})")
    print(f"encoder_signs: {signs}")
    if params and params["map"] == enc_map and params["signs"] == signs:
        print("✓ already matches what relay_bridge is using")
        return
    if params:
        print(f"(relay_bridge is using: encoder_map {params['map']} · encoder_signs {params['signs']})")
    if problems:
        print("Fix the problems above first, then save")
        return
    if ask_yes(f"Save to {config_file()}? [Y/n] "):
        save_encoder_config(enc_map, signs)
        print("Saved — restart arm base so relay_bridge reads the new values")


def save_encoder_config(enc_map, signs):
    path = config_file()
    with open(path, encoding="utf-8") as f:
        text = f.read()
    data = yaml.safe_load(text)
    p = data["relay_bridge"]["ros__parameters"]
    p["encoder_map"], p["encoder_signs"] = enc_map, signs
    # edit only those two lines; the comments in the file stay intact
    out = []
    for ln in text.splitlines():
        key = ln.strip().split(":")[0]
        if key in ("encoder_map", "encoder_signs"):
            indent = ln[:len(ln) - len(ln.lstrip())]
            comment = ln[ln.index("#"):] if "#" in ln else ""
            ln = f"{indent}{key}: {p[key]}" + (f"  {comment}" if comment else "")
        out.append(ln)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write("\n".join(out) + "\n")
    os.replace(tmp, path)


# ---------------------------------------------------------------- tune
def run_tune(node, back, target, seconds, win, ask=True):
    """target: one rpm for all wheels / 0 = compare with the 4-wheel mean / list = per-wheel targets (from both)"""
    params = node.bridge_params()
    if params is None:
        sys.exit("✗ can't read encoder_map from relay_bridge — start arm base first")
    cpr = params["cpr"]
    d = "B" if back else "F"
    where = f"wheels off the floor, or on the floor with room to drive for {seconds:g} s" if seconds else "lift the base so the wheels are off the floor"
    if ask:
        confirm(f"wheel-tune: spins all 4 wheels {'backward' if back else 'forward'} "
                f"{f'for {seconds:g} s' if seconds else 'until Ctrl+C'} ({where})\n"
                "While spinning, adjust the knob of the wheel shown a little at a time, then wait 2-3 s for new readings — press Enter when ready ")
    node.line = "W " + " ".join([d] * 4)
    t0 = time.monotonic()
    start = end = None
    time.sleep(SPINUP_S)
    try:
        while not seconds or time.monotonic() - t0 < seconds:
            time.sleep(1.0)
            w = node.window(win)
            if w is None:
                continue
            if start is None:
                start = node.latest()
            dt, dc, de = w
            rpm = [params["signs"][i] * dc[params["map"][i]] / cpr / dt * 60.0 for i in range(4)]
            if back:
                rpm = [-v for v in rpm]
            print_rpm(time.monotonic() - t0, rpm, target, de, node.mode)
    except KeyboardInterrupt:
        pass
    finally:
        end = node.latest()  # before stopping — the stopping period isn't averaged in
        stop(node)
    if start is None or end is None or end[0] <= start[0]:
        return
    print(f"\nSummary over {(end[0] - start[0]) / 1000.0:.0f} s (spin-up excluded):")
    print_rpm(None, wheel_rpm(params, start, end, back), target, [b - a for a, b in zip(start[2], end[2])], None)


def wheel_rpm(params, start, end, back):
    """rpm of wheels FL FR RL RR between /encoder_raw samples start-end (back = sign flipped to positive)"""
    k = 60.0 / params["cpr"] / ((end[0] - start[0]) / 1000.0) * (-1 if back else 1)
    return [params["signs"][i] * (end[1][params["map"][i]] - start[1][params["map"][i]]) * k for i in range(4)]


def spin_phase(node, params, back, secs):
    """Spin all 4 wheels one way for secs s, then stop and let them settle -> (rpm, missed counts), spin-up excluded · no data = (None, None)"""
    node.line = "W " + " ".join(["B" if back else "F"] * 4)
    spinup = min(SPINUP_S, secs / 2.0)
    time.sleep(spinup)
    start = node.latest()
    time.sleep(secs - spinup)
    end = node.latest()
    node.line = STOP
    time.sleep(REVERSE_PAUSE_S)
    if start is None or end is None or end[0] <= start[0]:
        return None, None
    return wheel_rpm(params, start, end, back), [b - a for a, b in zip(start[2], end[2])]


def run_both(node, target, seconds, win):
    """Measure forward/back once -> per-wheel forward targets -> keep spinning forward to tune to target (updates every second)"""
    params = node.bridge_params()
    if params is None:
        sys.exit("✗ can't read encoder_map from relay_bridge — start arm base first")
    phase = seconds or BOTH_PHASE_S
    then = ("then stop (on a clear floor = goes out and comes back to the same spot)" if seconds
            else "then keep spinning forward to tune to the per-wheel targets (lift the base so the wheels are off the floor)")
    confirm(f"wheel-tune both: measures forward {phase:g} s + backward {phase:g} s, {then}\n"
            "Don't touch the knobs while measuring — press Enter when ready ")
    fwd, ef = spin_phase(node, params, False, phase)
    back, eb = spin_phase(node, params, True, phase)
    if fwd is None or back is None:
        print("✗ no encoder values — is relay_bridge (arm base) still running?")
        return
    errs = [a + b for a, b in zip(ef, eb)]
    if min(fwd + back) < 5.0:
        print_both(fwd, back, None, errs, node.mode)
        print("✗ a wheel isn't turning (below 5 rpm) — check that wheel first")
        return
    goal = both_targets(fwd, back, target)
    print_both(fwd, back, goal, errs, node.mode)
    if all(abs(f - g) / g * 100.0 <= OK_PCT for f, g in zip(fwd, goal)):
        print("✓ all wheels already on the forward target — no knob adjustment needed")
        return
    if seconds:
        print("Adjust the knobs a little at a time toward the forward targets above, then run both again to check")
        return
    print("\nSpinning forward — adjust the knobs until each shows ✓ for its per-wheel target, then Ctrl+C · then run both again to check")
    run_tune(node, False, goal, 0.0, win, ask=False)


def both_targets(fwd, back, target):
    """Per-wheel forward rpm targets: a wheel slower in reverse than the others must run faster forward, so the two-way mean is equal for all 4 wheels
    (each wheel's reverse/forward ratio is taken as constant) · mean forward target = target, or the current speed"""
    k = [1.0 + b / f for f, b in zip(fwd, back)]  # two-way mean = forward x k / 2
    mean_fwd = target or sum(fwd) / 4.0
    c = mean_fwd / (sum(1.0 / x for x in k) / 4.0)
    return [c / x for x in k]


def print_both(fwd, back, goal, errs, mode):
    """Each wheel's rpm in both directions + how many % reverse differs from forward + per-wheel forward targets"""
    print()
    for name, vals in (("forward", fwd), ("reverse", back)):
        mean = sum(vals) / 4.0
        spread = (max(vals) - min(vals)) / mean * 100.0 if mean > 1e-6 else 0.0
        print(f"{name:<9}" + "  ".join(f"{w} {v:6.1f}" for w, v in zip(WHEELS, vals))
              + f"  | max spread across 4 wheels {spread:.1f}%")
    gap = [(b - f) / f * 100.0 if f > 1e-6 else 0.0 for f, b in zip(fwd, back)]
    print("rev diff " + "  ".join(f"{w} {g:+5.1f}%" for w, g in zip(WHEELS, gap)) + "  (vs forward)")
    print_warnings(fwd + back, errs, mode)
    if goal is None:
        return
    width = max(gap) - min(gap)
    if width <= SAME_PCT:
        print(f"  → all wheels are about equally {'slower' if sum(gap) < 0 else 'faster'} in reverse than forward — drives straight both ways "
              "(reverse and forward just run at different speeds, that's fine) · just tune the 4 wheels equal going forward")
    else:
        odd = WHEELS[max(range(4), key=lambda i: abs(gap[i] - sum(gap) / 4.0))]
        print(f"  → {odd} ({TH[odd]}) differs from the others in reverse — set this wheel's forward speed apart from the others to compensate; "
              f"then each direction's 4 wheels will differ by about {width / 2:.1f}% (the best one knob can do)")
    print("fwd target " + "  ".join(f"{w} {g:5.1f}" for w, g in zip(WHEELS, goal)))


def print_rpm(t, rpm, target, errs, mode):
    """target: one rpm for all wheels / 0 = compare with the 4-wheel mean / list = per-wheel targets"""
    per_wheel = isinstance(target, (list, tuple))
    refs = list(target) if per_wheel else [target or sum(rpm) / 4.0] * 4
    cells = []
    for w, v, ref in zip(WHEELS, rpm, refs):
        pct = (v - ref) / ref * 100.0 if abs(ref) > 1e-6 else 0.0
        hint = "✓" if abs(pct) <= OK_PCT else ("lower" if pct > 0 else "raise")
        cells.append(f"{w} {v:6.1f}" + (f"→{ref:.1f}" if per_wheel else "") + f" ({pct:+5.1f}% {hint})")
    if per_wheel:
        tail = "per-wheel target (compensating reverse)"
    else:
        ref = refs[0]
        spread = (max(rpm) - min(rpm)) / ref * 100.0 if abs(ref) > 1e-6 else 0.0
        tail = f"{'target' if target else 'mean'} {ref:.1f} rpm, max spread {spread:.1f}%"
    head = f"[{t:4.0f}s] " if t is not None else ""
    print(f"{head}{'  '.join(cells)}  | {tail}")
    print_warnings(rpm, errs, mode)


def print_warnings(rpm, errs, mode):
    if any(errs):
        print(f"        ! missed counts E1-E4 {errs} — this reading may be lower than real")
    if mode not in (None, "ROS", "?"):
        print(f"        ! Mega is in {mode} mode — ROS isn't controlling the wheels")
    if all(abs(v) < 1.0 for v in rpm):
        print("        ! no wheel turning — RC remote on, SWA down, sticks released? Motor power on? "
              "lidar guard blocking? (wheels lifted: arm base noguard)")


def main():
    ap = argparse.ArgumentParser(description="Check encoders + tune the speed of the 4 wheels")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("check", help="spin one wheel at a time, find encoder_map / encoder_signs")
    t = sub.add_parser("tune", help="spin all 4 wheels, show each wheel's rpm")
    t.add_argument("--back", action="store_true", help="backward")
    t.add_argument("--both", action="store_true", help="measure forward+back once, then tune forward to per-wheel targets (--seconds = measure only, seconds per direction)")
    t.add_argument("--target", type=float, default=0.0, help="target rpm (0 = compare with the mean)")
    t.add_argument("--seconds", type=float, default=0.0, help="how many seconds to spin (0 = until Ctrl+C)")
    t.add_argument("--window", type=float, default=1.0, help="measure rpm over the last this many seconds")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    # Ctrl+C must reach this code (don't let rclpy close the context first) so STOP can be sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Tuner()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    try:
        wait_ready(node)
        if args.cmd == "check":
            run_check(node)
        elif args.both:
            run_both(node, args.target, args.seconds, args.window)
        else:
            run_tune(node, args.back, args.target, args.seconds, args.window)
    except KeyboardInterrupt:
        print()
    finally:
        stop(node)
        executor.shutdown()  # stop the spin thread before shutting down, otherwise the program crashes on exit
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
