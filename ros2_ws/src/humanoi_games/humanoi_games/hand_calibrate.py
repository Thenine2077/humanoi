#!/usr/bin/env python3
"""hand_calibrate — calibrate the AmazingHand by eye, one finger at a time: fully open, fully closed, tilt, then save for the game to use

  arm hand-calibrate                 (on the Pi — close the game first: only one program at a time can open the hand port)
  arm hand-calibrate --reset         start again from the demo values (the old values file is renamed to .bak-<time>, not deleted)

Each finger (the other fingers stay open so they don't get in the way — starts with the whole hand open):
  1. Starts in the fully open pose:  + / -  open more / less      l / r  tilt the finger until it stands straight, not leaning sideways
  2. Press c for the fully closed pose:  + / -  close more / less — stop where the fingertip just touches the palm
                        a servo whining without stopping = closed too far, press - until it's quiet
  3. Press n for the next finger (saves right away)          o = back to the fully open pose
A number can follow, e.g. +5, l3 · p = previous finger · q = save and quit · x or Ctrl+C = quit without saving
The game (amazinghand_node) reads this file at startup — after calibrating, restart the game
The direction of l / r depends on how the hand was assembled; try it and see which way the finger goes
"""
import argparse
import datetime
import json
import os
import sys

from humanoi_games import hand_poses
from humanoi_games.amazinghand_node import Hand, arm_baud, calib_file, load_calib, resolve_hand, shared_board

NAMES_TH = {"index": "index finger", "middle": "middle finger", "ring": "ring finger", "thumb": "thumb"}
VIEW_TH = {"o": "fully open", "c": "fully closed"}
HELP = ("fully open (o) / fully closed (c) pose: + / - adjust · l / r tilt · a number can follow, e.g. +5 l3 · "
        "n next finger (saves) · p previous finger · q save and quit · x quit without saving")


def deg(v):
    """Degrees without rounding: +12 or -53.5 (values converted from old files can end in .5 — rounded, pressing +5 would seem to move 4 sometimes, 6 other times)"""
    text = f"{v:+.1f}"
    return text[:-2] if text.endswith(".0") else text


def parse(cmd):
    """Command -> (kind, degrees), or None if it can't be read"""
    if cmd in ("o", "c", "n", "p", "q", "x"):
        return cmd, 0
    if cmd[:1] in ("l", "r", "+", "-") and (cmd[1:] == "" or cmd[1:].isdigit()):
        return cmd[0], int(cmd[1:] or 1)
    return None


def problem(c, ids, hand):
    """Why this finger's values can't be used (None = OK) — checked against the limits read from the real servos (hand.limits)"""
    if c["close"] <= c["open"]:
        return "fully closed must be more than fully open"
    for bend, pose in ((c["open"], "fully open"), (c["close"], "fully closed")):
        for sid, deg in zip(ids, hand_poses.finger_servos(c, bend)):
            if not hand.within(sid, deg):
                lo, hi = hand.limits[sid]
                return f"{pose} pose: servo ID{sid} must go to {deg:+.0f}° but this servo can only turn {lo:+.0f}..{hi:+.0f}°"
    return None


def adjust(c, view, kind, n, ids, hand):
    """Change finger values c per the command — returns the reason text if not changed (None = changed)"""
    new = dict(c)
    if kind in ("l", "r"):
        new["tilt"] += n if kind == "l" else -n
    elif view == "c":  # + = close more
        new["close"] += n if kind == "+" else -n
    else:              # + = open more (bend less)
        new["open"] -= n if kind == "+" else -n
    why = problem(new, ids, hand)
    if why and not problem(c, ids, hand):  # old values OK, new values not = don't change
        return "not changed — " + why
    c.update(new)  # old values already out of range (e.g. loaded from file): allow the move so they can be brought back in
    return ("still out of range — " + why) if why else None


def pose_degrees(calib, finger, view):
    """Degrees of the 8 servos: the finger being set is in the `view` pose, the other fingers fully open (closed fingers block each other — start with the whole hand open)"""
    out = []
    for i, f in enumerate(hand_poses.FINGERS):
        c = calib[f]
        bend = c["close"] if (i == finger and view == "c") else c["open"]
        out += list(hand_poses.finger_servos(c, bend))
    return out


def save(path, calib):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data = {"version": 2,
            "fingers": {f: {k: round(v, 1) for k, v in c.items()} for f, c in calib.items()},
            "updated": datetime.datetime.now().isoformat(timespec="seconds"),
            "note": "per finger: open = bend when fully open, close = bend when fully closed, tilt = tilt (servo degrees) — hand_calibrate"}
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(data, fh, ensure_ascii=False, indent=2)
    os.replace(tmp, path)


def copy(calib):
    return {f: dict(c) for f, c in calib.items()}


def main():
    ap = argparse.ArgumentParser(description="Calibrate the AmazingHand one finger at a time: fully open, fully closed, tilt")
    ap.add_argument("--arm", default="left", choices=("left", "right"), help="hand on which arm (hand_boards.yaml)")
    ap.add_argument("--port", default="auto")
    ap.add_argument("--baud", type=int, default=1_000_000, help="try this first, then search")
    ap.add_argument("--file", default=None, help="default = the file of the hand kit on that arm")  # one file per hand kit
    ap.add_argument("--speed", type=float, default=3.0)
    ap.add_argument("--reset", action="store_true", help="back up the old values file and start again from the demo values")
    args = ap.parse_args()
    try:
        spec, side = resolve_hand(args.arm, args.port)
    except Exception as exc:
        sys.exit(f"✗ {exc}")
    args.file = args.file or calib_file(side)

    if args.reset and os.path.exists(args.file):
        backup = f"{args.file}.bak-{datetime.datetime.now():%Y%m%d-%H%M%S}"
        os.replace(args.file, backup)
        print(f"Reset — old values backed up to {backup} (quit with x = the game uses the demo values)")
    loaded = load_calib(args.file)
    calib = copy(loaded or hand_poses.demo_calib())
    saved = copy(calib)
    print(f"File: {args.file} ({'saved values' if loaded else 'none yet — starting from the demo values'})")
    cfg_baud = arm_baud(args.arm) if args.port == "auto" else None  # board shared by both hands = this hand's own baud only
    hand = Hand(spec, cfg_baud or args.baud, list(range(1, 9)), 4.8, 7.4,
                fixed_baud=cfg_baud is not None and shared_board(args.arm))
    try:
        port = hand.connect()  # checks power + all 8 servos present before enabling torque
    except Exception as exc:
        sys.exit(f"✗ {exc}")
    print(f"Hand ready: {'left' if args.arm == 'left' else 'right'} arm, {'left' if side == 'left' else 'right'} hand kit "
          f"({port} @ {hand.found_baud}) · file {args.file}")
    print(f"Limits read from the servos (degrees): {hand.limits_text()}")
    for w in hand.limit_warnings:
        print(f"  ! {w} — using the factory limit ±144°")
    print(HELP)

    finger, view = 0, "o"

    def show():
        hand.move(pose_degrees(calib, finger, view), args.speed)

    try:
        show()
        while True:
            f = hand_poses.FINGERS[finger]
            c = calib[f]
            ida, idb = 2 * finger + 1, 2 * finger + 2
            sa, sb = hand_poses.finger_servos(c, c["open"] if view == "o" else c["close"])
            cmd = input(f"[{NAMES_TH[f]} · {VIEW_TH[view]} pose] open {deg(c['open'])} · closed {deg(c['close'])} · "
                        f"tilt {deg(c['tilt'])} · servo ID{ida} {deg(sa)} ID{idb} {deg(sb)} > ")
            parsed = parse(cmd.strip().lower())
            if parsed is None:
                print(HELP)
                continue
            kind, n = parsed
            if kind == "x":
                break
            if kind in ("n", "p", "q"):
                save(args.file, calib)
                saved = copy(calib)
                print(f"  saved ({NAMES_TH[f]} open {deg(c['open'])} closed {deg(c['close'])} tilt {deg(c['tilt'])})")
                if kind == "q":
                    break
                finger = (finger + (1 if kind == "n" else -1)) % len(hand_poses.FINGERS)
                view = "o"
            elif kind in VIEW_TH:
                view = kind
            else:
                reason = adjust(c, view, kind, n, (2 * finger + 1, 2 * finger + 2), hand)
                if reason:
                    print("  " + reason)
                    if reason.startswith("not changed"):
                        continue
            show()
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        hand.relax()
    print("Saved — restart the game (arm rps ...) to use the new values" if saved != copy(loaded or hand_poses.demo_calib())
          else "Nothing changed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
