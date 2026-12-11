#!/usr/bin/env python3
"""wheel_tune — check the 4 wheel encoders + tune the speed knobs (HW-687) so all 4 wheels turn at the same speed

  arm wheel-check              spin one wheel at a time FL FR RL RR, 2 s each -> see which encoder counts, and which way
                               -> gives encoder_map / encoder_signs (can be saved to config/base.yaml)
  arm wheel-tune [back] [rpm]  keep all 4 wheels spinning, show each wheel's rpm every second + which wheel's knob to turn up/down
                               rpm = target speed (omitted = compare with the 4-wheel mean) · Ctrl+C = stop + summary
  arm wheel-tune both [rpm]    motors often run at different speeds each way, but one knob sets both: measure forward+back
                               once (3 s each way) -> work out a per-wheel forward target (a wheel slower in reverse than the others must
                               run faster forward to compensate) -> keep spinning forward, tune to target, updates every second like normal tune

  One side at a time (base too heavy to lift all 4 wheels — tilt it so one side is off the floor):
  arm wheel-check left / right       check only that side's 2 wheels (the other wheels stay stopped); the other side's values are
                                     kept from relay_bridge, so each side can be checked and saved on its own
  arm wheel-tune left [rpm]          spin only that side, then  arm wheel-tune right <same rpm>  so all 4 end up at the same speed
                                     (the summary prints the command for the other side) · front / rear / FL FR RL RR work too

Needs: relay_bridge running (arm base) + humanoi_base_mega firmware that sends ENC
        RC remote on, SWA down, sticks released (Mega in ROS mode — otherwise the wheels won't turn)
Lift the base so the wheels being spun are off the floor first (wheel-tune on the floor: use --seconds to limit the time)
Drives the wheels via /wheel_cmd ("W F F F F"), skipping mixing — relay_bridge stops the wheels itself if this program dies (cmd_timeout)
"""
import argparse
import collections
import json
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
ALL = (0, 1, 2, 3)
SIDES = {"left": (0, 2), "right": (1, 3), "front": (0, 1), "rear": (2, 3)}  # base tilted onto one side = the other side is off the floor
PENDING = "/tmp/wheel_check_side.json"  # one side's wheel-check values that clash with the saved ones — merged with the next side's check


def parse_wheels(text):
    """'left' / 'right' / 'front' / 'rear' / 'FL,RL' ... -> wheel indices in order FL FR RL RR (empty = all 4)"""
    if not text:
        return list(ALL)
    sel = set()
    for part in text.replace(",", " ").split():
        if part.lower() in SIDES:
            sel.update(SIDES[part.lower()])
        elif part.upper() in WHEELS:
            sel.add(WHEELS.index(part.upper()))
        else:
            sys.exit(f"✗ unknown wheel '{part}' — use left / right / front / rear or FL FR RL RR")
    return sorted(sel)


def wheel_names(sel):
    return " ".join(WHEELS[i] for i in sel)


def drive_line(sel, d):
    """/wheel_cmd line: direction d (F/B) for the chosen wheels, S (stopped) for the rest"""
    return "W " + " ".join(d if i in sel else "S" for i in ALL)


def lift_text(sel):
    if len(sel) == 4:
        return "lift the base so the wheels are off the floor"
    return f"tilt/lift the base so {wheel_names(sel)} are off the floor (the other wheels stay stopped)"


def spin_text(sel):
    return "all 4 wheels" if len(sel) == 4 else f"only {wheel_names(sel)}"


def next_hint(sel, cmd, rpm=None):
    """After one side: the command for the rest, with the same target rpm so all 4 wheels end up equal"""
    rest = [i for i in ALL if i not in sel]
    if not rest:
        return
    side = next((k for k, v in SIDES.items() if list(v) == rest), None)
    which = side or wheel_names(rest)
    same = f" {rpm:.1f}" if rpm else ""
    print(f"\nNext: tilt the other way so {wheel_names(rest)} are off the floor, then  arm {cmd} {which}{same}"
          + ("   (same target rpm so all 4 wheels match)" if same else ""))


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
def run_check(node, sel=ALL):
    params = node.bridge_params()
    confirm(f"wheel-check: spins one wheel at a time {wheel_names(sel)}, 2 s each (forward)\n"
            f"First {lift_text(sel)} and watch which wheel turns — press Enter when ready (Ctrl+C to cancel) ")
    found, problems = {}, []  # wheel index -> (encoder, sign) / None = no encoder counted
    for i in sel:
        w = WHEELS[i]
        before = node.latest()
        print(f"  {w} ({TH[w]}) spinning...", end="", flush=True)
        node.line = drive_line([i], "F")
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
            found[i] = None
            continue
        forward = ask_yes(f" E{j + 1} counted {d[j]:+d} — did the wheel turn forward? [Y/n] ")
        # encoder direction relative to the wheel's real rotation — valid both before and after fixing the motor INVERT
        sign = (1 if d[j] > 0 else -1) * (1 if forward else -1)
        found[i] = (j, sign)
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
    enc_map, signs = [None] * 4, [1] * 4
    partial = len(sel) < 4
    if partial:  # the wheels not checked keep relay_bridge's values (or a clashing earlier side, see PENDING)
        if params is None:
            print("\n✗ can't read the other wheels' values from relay_bridge — is arm base still running?")
            return
        enc_map, signs = list(params["map"]), list(params["signs"])
        for i, (j, s) in load_pending().items():
            if i not in found:
                enc_map[i], signs[i] = j, s
    for i, v in found.items():
        enc_map[i], signs[i] = v if v else (None, 1)
    if None in enc_map:
        print(f"\n✗ got encoder_map {enc_map} — a wheel's encoder wasn't found; fix it and check again")
        return
    if sorted(enc_map) != [0, 1, 2, 3]:
        if partial and not problems:
            save_pending({i: (enc_map[i], signs[i]) for i in ALL if i in found or i in load_pending()})
            print(f"\n! {wheel_names(sel)} now use E{', E'.join(str(enc_map[i] + 1) for i in sel)} — that clashes with the encoders the other "
                  f"wheels use now (encoder_map would be {enc_map}): wires were moved between sides\n"
                  "  Kept for now — check the other wheels too; all 4 get saved together once they make one encoder per wheel")
            next_hint(sel, "wheel-check")
        else:
            print(f"\n✗ got encoder_map {enc_map} — duplicated, not one per wheel; fix the wiring and check again")
        return
    print(f"\nencoder_map: {enc_map}    (wheels FL FR RL RR use E{', E'.join(str(j + 1) for j in enc_map)})")
    print(f"encoder_signs: {signs}")
    if partial:
        print(f"(checked {wheel_names(sel)} · {wheel_names([i for i in ALL if i not in sel])} kept as they are)")
    if params and params["map"] == enc_map and params["signs"] == signs:
        print("✓ already matches what relay_bridge is using")
        clear_pending()
        if partial:
            next_hint(sel, "wheel-check")
        return
    if params:
        print(f"(relay_bridge is using: encoder_map {params['map']} · encoder_signs {params['signs']})")
    if problems:
        print("Fix the problems above first, then save")
        return
    if ask_yes(f"Save to {config_file()}? [Y/n] "):
        save_encoder_config(enc_map, signs)
        clear_pending()
        print("Saved — restart arm base so relay_bridge reads the new values")


def load_pending():
    try:
        with open(PENDING, encoding="utf-8") as f:
            return {int(i): tuple(v) for i, v in json.load(f).items()}
    except (OSError, ValueError):
        return {}


def save_pending(found):
    with open(PENDING, "w", encoding="utf-8") as f:
        json.dump({str(i): list(v) for i, v in found.items()}, f)


def clear_pending():
    try:
        os.remove(PENDING)
    except OSError:
        pass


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
def run_tune(node, back, target, seconds, win, sel=ALL, ask=True):
    """target: one rpm for all wheels / 0 = compare with the mean of the wheels spun / list = per-wheel targets (from both)
    sel = which wheels spin (the others stay stopped)"""
    params = node.bridge_params()
    if params is None:
        sys.exit("✗ can't read encoder_map from relay_bridge — start arm base first")
    cpr = params["cpr"]
    d = "B" if back else "F"
    if seconds and len(sel) == 4:
        where = f"wheels off the floor, or on the floor with room to drive for {seconds:g} s"
    else:
        where = lift_text(sel)
    if ask:
        confirm(f"wheel-tune: spins {spin_text(sel)} {'backward' if back else 'forward'} "
                f"{f'for {seconds:g} s' if seconds else 'until Ctrl+C'} ({where})\n"
                "While spinning, adjust the knob of the wheel shown a little at a time, then wait 2-3 s for new readings — press Enter when ready ")
    node.line = drive_line(sel, d)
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
            print_rpm(time.monotonic() - t0, rpm, target, de, node.mode, sel)
    except KeyboardInterrupt:
        pass
    finally:
        end = node.latest()  # before stopping — the stopping period isn't averaged in
        stop(node)
    if start is None or end is None or end[0] <= start[0]:
        return
    print(f"\nSummary over {(end[0] - start[0]) / 1000.0:.0f} s (spin-up excluded):")
    rpm = wheel_rpm(params, start, end, back)
    print_rpm(None, rpm, target, [b - a for a, b in zip(start[2], end[2])], None, sel)
    if ask:  # (both prints its own hint)
        same = target if not isinstance(target, (list, tuple)) and target else sum(rpm[i] for i in sel) / len(sel)
        next_hint(sel, "wheel-tune" + (" back" if back else ""), same)


def wheel_rpm(params, start, end, back):
    """rpm of wheels FL FR RL RR between /encoder_raw samples start-end (back = sign flipped to positive)"""
    k = 60.0 / params["cpr"] / ((end[0] - start[0]) / 1000.0) * (-1 if back else 1)
    return [params["signs"][i] * (end[1][params["map"][i]] - start[1][params["map"][i]]) * k for i in range(4)]


def spin_phase(node, params, back, secs, sel=ALL):
    """Spin the chosen wheels one way for secs s, then stop and let them settle -> (rpm, missed counts), spin-up excluded · no data = (None, None)"""
    node.line = drive_line(sel, "B" if back else "F")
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


def run_both(node, target, seconds, win, sel=ALL):
    """Measure forward/back once -> per-wheel forward targets -> keep spinning forward to tune to target (updates every second)"""
    params = node.bridge_params()
    if params is None:
        sys.exit("✗ can't read encoder_map from relay_bridge — start arm base first")
    phase = seconds or BOTH_PHASE_S
    if seconds:
        then = ("then stop (on a clear floor = goes out and comes back to the same spot)" if len(sel) == 4
                else f"then stop ({lift_text(sel)})")
    else:
        then = f"then keep spinning forward to tune to the per-wheel targets ({lift_text(sel)})"
    confirm(f"wheel-tune both: measures {spin_text(sel)} forward {phase:g} s + backward {phase:g} s, {then}\n"
            "Don't touch the knobs while measuring — press Enter when ready ")
    fwd, ef = spin_phase(node, params, False, phase, sel)
    back, eb = spin_phase(node, params, True, phase, sel)
    if fwd is None or back is None:
        print("✗ no encoder values — is relay_bridge (arm base) still running?")
        return
    errs = [a + b for a, b in zip(ef, eb)]
    if min([fwd[i] for i in sel] + [back[i] for i in sel]) < 5.0:
        print_both(fwd, back, None, errs, node.mode, sel)
        print("✗ a wheel isn't turning (below 5 rpm) — check that wheel first")
        return
    goal = both_targets(fwd, back, target, sel)
    print_both(fwd, back, goal, errs, node.mode, sel)
    hint_rpm = target or sum(goal[i] for i in sel) / len(sel)
    if all(abs(fwd[i] - goal[i]) / goal[i] * 100.0 <= OK_PCT for i in sel):
        print(f"✓ {'all wheels' if len(sel) == 4 else wheel_names(sel)} already on the forward target — no knob adjustment needed")
        next_hint(sel, "wheel-tune both", hint_rpm)
        return
    if seconds:
        print("Adjust the knobs a little at a time toward the forward targets above, then run both again to check")
        return
    print("\nSpinning forward — adjust the knobs until each shows ✓ for its per-wheel target, then Ctrl+C · then run both again to check")
    run_tune(node, False, goal, 0.0, win, sel, ask=False)
    next_hint(sel, "wheel-tune both", hint_rpm)


def both_targets(fwd, back, target, sel=ALL):
    """Per-wheel forward rpm targets: a wheel slower in reverse than the others must run faster forward, so the two-way mean is equal for all chosen
    wheels (each wheel's reverse/forward ratio is taken as constant) · mean forward target = target, or the current speed · unchosen wheels = None"""
    k = {i: 1.0 + back[i] / fwd[i] for i in sel}  # two-way mean = forward x k / 2
    mean_fwd = target or sum(fwd[i] for i in sel) / len(sel)
    c = mean_fwd / (sum(1.0 / k[i] for i in sel) / len(sel))
    return [c / k[i] if i in sel else None for i in ALL]


def print_both(fwd, back, goal, errs, mode, sel=ALL):
    """Each wheel's rpm in both directions + how many % reverse differs from forward + per-wheel forward targets"""
    print()
    n = len(sel)
    for name, vals in (("forward", fwd), ("reverse", back)):
        v = [vals[i] for i in sel]
        mean = sum(v) / n
        spread = (max(v) - min(v)) / mean * 100.0 if mean > 1e-6 else 0.0
        print(f"{name:<9}" + "  ".join(f"{WHEELS[i]} {vals[i]:6.1f}" for i in sel)
              + (f"  | max spread across {n} wheels {spread:.1f}%" if n > 1 else ""))
    gap = {i: (back[i] - fwd[i]) / fwd[i] * 100.0 if fwd[i] > 1e-6 else 0.0 for i in sel}
    print("rev diff " + "  ".join(f"{WHEELS[i]} {gap[i]:+5.1f}%" for i in sel) + "  (vs forward)")
    print_warnings([fwd[i] for i in sel] + [back[i] for i in sel], errs, mode)
    if goal is None:
        return
    width = max(gap.values()) - min(gap.values())
    mean_gap = sum(gap.values()) / n
    if n == 1:
        pass
    elif width <= SAME_PCT:
        print(f"  → all wheels are about equally {'slower' if mean_gap < 0 else 'faster'} in reverse than forward — drives straight both ways "
              f"(reverse and forward just run at different speeds, that's fine) · just tune the {n} wheels equal going forward")
    else:
        odd = WHEELS[max(sel, key=lambda i: abs(gap[i] - mean_gap))]
        print(f"  → {odd} ({TH[odd]}) differs from the others in reverse — set this wheel's forward speed apart from the others to compensate; "
              f"then each direction's {n} wheels will differ by about {width / 2:.1f}% (the best one knob can do)")
    print("fwd target " + "  ".join(f"{WHEELS[i]} {goal[i]:5.1f}" for i in sel))


def print_rpm(t, rpm, target, errs, mode, sel=ALL):
    """target: one rpm for all wheels / 0 = compare with the mean of the chosen wheels / list = per-wheel targets
    rpm = all 4 wheels; only the chosen ones (sel) are shown"""
    per_wheel = isinstance(target, (list, tuple))
    vals = [rpm[i] for i in sel]
    compare = per_wheel or target or len(sel) > 1  # one wheel, no target = nothing to compare with
    ref_all = target or sum(vals) / len(vals)
    cells = []
    for i in sel:
        v = rpm[i]
        if not compare:
            cells.append(f"{WHEELS[i]} {v:6.1f}")
            continue
        ref = target[i] if per_wheel else ref_all
        pct = (v - ref) / ref * 100.0 if abs(ref) > 1e-6 else 0.0
        hint = "✓" if abs(pct) <= OK_PCT else ("lower" if pct > 0 else "raise")
        cells.append(f"{WHEELS[i]} {v:6.1f}" + (f"→{ref:.1f}" if per_wheel else "") + f" ({pct:+5.1f}% {hint})")
    if per_wheel:
        tail = "per-wheel target (compensating reverse)"
    elif not compare:
        tail = f"rpm only — add a target rpm to compare, e.g. arm wheel-tune {WHEELS[sel[0]]} 60"
    else:
        spread = (max(vals) - min(vals)) / ref_all * 100.0 if abs(ref_all) > 1e-6 else 0.0
        label = "target" if target else ("mean" if len(sel) == 4 else f"mean of {wheel_names(sel)}")
        tail = f"{label} {ref_all:.1f} rpm, max spread {spread:.1f}%"
    head = f"[{t:4.0f}s] " if t is not None else ""
    print(f"{head}{'  '.join(cells)}  | {tail}")
    print_warnings(vals, errs, mode)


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
    c = sub.add_parser("check", help="spin one wheel at a time, find encoder_map / encoder_signs")
    t = sub.add_parser("tune", help="spin all 4 wheels, show each wheel's rpm")
    for p in (c, t):
        p.add_argument("--wheels", default="", help="only these wheels: left / right / front / rear / FL,FR,RL,RR "
                                                    "(default all 4) — the others stay stopped, for a base tilted onto one side")
    t.add_argument("--back", action="store_true", help="backward")
    t.add_argument("--both", action="store_true", help="measure forward+back once, then tune forward to per-wheel targets (--seconds = measure only, seconds per direction)")
    t.add_argument("--target", type=float, default=0.0, help="target rpm (0 = compare with the mean)")
    t.add_argument("--seconds", type=float, default=0.0, help="how many seconds to spin (0 = until Ctrl+C)")
    t.add_argument("--window", type=float, default=1.0, help="measure rpm over the last this many seconds")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    sel = parse_wheels(args.wheels)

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
            run_check(node, sel)
        elif args.both:
            run_both(node, args.target, args.seconds, args.window, sel)
        else:
            run_tune(node, args.back, args.target, args.seconds, args.window, sel)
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
