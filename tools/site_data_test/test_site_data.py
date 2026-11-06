#!/usr/bin/env python3
"""Tests for scripts/site_data.py (what sync_to_pi.sh / pull_site_data.sh may do with each site-data file)

  python3 tools/site_data_test/test_site_data.py      (PC or Pi, needs git + PyYAML)
"""
import hashlib
import os
import subprocess
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "scripts"))
import site_data  # noqa: E402

PROG = "ros2_ws/src/ar_program/config/programs.yaml"
ROUTES = "ros2_ws/src/humanoi_mission/config/routes.yaml"
CALIB = "ros2_ws/src/humanoi_games/config/middle_pos.json"
SIDE = "ros2_ws/src/humanoi_games/config/hand_side"


def write(path, text):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)


def git(repo, *args):
    subprocess.run(["git", "-c", "core.autocrlf=false", "-C", repo, *args], check=True, capture_output=True)


def make_world(tmp):
    hum, ar4, pi = (os.path.join(tmp, d) for d in ("Humanoi", "ar4", "pi"))
    ar4_src = os.path.join(ar4, "ar4_ws", "src")
    files = {
        PROG: "poses:\n  hello: [1, 2, 3]  # comment\n",
        ROUTES: "routes: {}\n",
        CALIB: '{"version": 2, "fingers": {"index": {"open": -73.5}}, "note": "thai"}\n',
        SIDE: "left\n",
    }
    for path, text in files.items():
        _, pc_file = site_data.pc_location(path, hum, ar4_src)
        write(pc_file, text)
        write(os.path.join(pi, path), text)
    for repo in (hum, ar4):
        git(repo, "init", "-q")
        git(repo, "add", "-A")
        git(repo, "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-qm", "init")
    return hum, ar4_src, pi


def plan(mode, hum, ar4_src, pi, force=False):
    paths = [PROG, ROUTES, CALIB, SIDE]
    return {p: a for a, p, _ in site_data.plan(mode, paths, hum, ar4_src, pi, force)}


def record(pi, *paths):
    lines = []
    for p in paths:
        with open(os.path.join(pi, p), "rb") as fh:
            lines.append(f"{hashlib.md5(fh.read()).hexdigest()}  {p}")
    write(os.path.join(pi, ".site_data_synced"), "\n".join(lines) + "\n")


def check(name, got, want):
    ok = got == want
    print(("PASS " if ok else "FAIL ") + name + ("" if ok else f"\n   got  {got}\n   want {want}"))
    return ok


def main():
    results = []
    with tempfile.TemporaryDirectory() as tmp:
        hum, ar4_src, pi = make_world(tmp)
        results.append(check("all identical", plan("push", hum, ar4_src, pi),
                             {PROG: "same", ROUTES: "same", CALIB: "same", SIDE: "same"}))

        # comment-only / note-only changes on the PC go out; pull keeps the PC's comments
        _, prog_pc = site_data.pc_location(PROG, hum, ar4_src)
        write(prog_pc, "poses:\n  hello: [1, 2, 3]  # English comment\n")
        write(os.path.join(hum, CALIB), '{"version": 2, "fingers": {"index": {"open": -73.5}}, "note": "english"}\n')
        results.append(check("comment-only diff: push", plan("push", hum, ar4_src, pi)[PROG], "push"))
        results.append(check("note-only json diff: push", plan("push", hum, ar4_src, pi)[CALIB], "push"))
        results.append(check("comment-only diff: pull keeps PC", plan("pull", hum, ar4_src, pi)[PROG], "same"))

        # pose taught on the Pi, no record of the last sync -> keep
        write(os.path.join(pi, ROUTES), "routes: {A_to_B: [turn 90]}\n")
        results.append(check("changed on Pi, no record: keep", plan("push", hum, ar4_src, pi)[ROUTES], "keep"))
        results.append(check("--push-data overrides", plan("push", hum, ar4_src, pi, force=True)[ROUTES], "push"))
        results.append(check("pull brings it back", plan("pull", hum, ar4_src, pi)[ROUTES], "pull"))

        # record says the Pi still has what the last sync sent -> the PC's newer version may go
        write(os.path.join(hum, ROUTES), "routes: {A_to_B: [turn 45]}\n")
        record(pi, ROUTES)
        results.append(check("Pi unchanged since last sync: push", plan("push", hum, ar4_src, pi)[ROUTES], "push"))
        write(os.path.join(pi, ROUTES), "routes: {A_to_B: [turn 30]}\n")  # ...then re-taught on the Pi
        results.append(check("Pi changed after last sync: keep", plan("push", hum, ar4_src, pi)[ROUTES], "keep"))

        # PC has uncommitted edits -> pull leaves them alone unless --force
        results.append(check("uncommitted PC edits: pull keeps", plan("pull", hum, ar4_src, pi)[ROUTES], "keep"))
        results.append(check("pull --force", plan("pull", hum, ar4_src, pi, force=True)[ROUTES], "pull"))

        # missing on one side
        os.remove(os.path.join(pi, SIDE))
        results.append(check("missing on Pi: push new", plan("push", hum, ar4_src, pi)[SIDE], "push"))
        results.append(check("missing on Pi: pull skip", plan("pull", hum, ar4_src, pi)[SIDE], "skip"))
    print(f"{sum(results)}/{len(results)} passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
