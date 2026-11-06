#!/usr/bin/env python3
"""Site data helper for sync_to_pi.sh / pull_site_data.sh: decides per file what may happen to it.

Site data = files written or tuned on the robot (list: scripts/site_data.txt). The Pi is not a git clone, so a
plain copy from the PC would silently overwrite poses / calibration taught on the Pi. This script compares the
PC copy, the Pi copy and the md5 the last sync left on the Pi (~/Humanoi/.site_data_synced).

  python3 scripts/site_data.py push --humanoi DIR --ar4-src DIR --pi DIR [--force] < scripts/site_data.txt
  python3 scripts/site_data.py pull --humanoi DIR --ar4-src DIR --pi DIR [--force] < scripts/site_data.txt

  --pi DIR = a local folder holding the Pi's copies (same relative paths) + .site_data_synced
  Prints one line per file:  <action> TAB <path> TAB <note>

  push:  same  identical            push  PC copy may replace the Pi copy
         keep  changed on the Pi since the last sync -> leave it (pull it back first) · skip  nothing on the PC
  pull:  same  identical            pull  Pi copy may replace the PC copy
         keep  PC copy has uncommitted edits -> leave it (commit or discard them first) · skip  nothing on the Pi
  --force: push / pull anyway (the caller backs up what gets replaced)
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys

try:
    import yaml
except ImportError:  # data comparison falls back to bytes only
    yaml = None

AR4_PREFIX = "ros2_ws/src/ar_"


def pc_location(path, humanoi, ar4_src):
    """PC file for a path relative to ~/Humanoi on the Pi -> (repo dir, file)"""
    if path.startswith(AR4_PREFIX):
        rel = path[len("ros2_ws/src/"):]
        return os.path.dirname(os.path.dirname(ar4_src)), os.path.join(ar4_src, rel)
    return humanoi, os.path.join(humanoi, path)


def read(path):
    try:
        with open(path, "rb") as fh:
            return fh.read()
    except FileNotFoundError:
        return None


def md5(data):
    return hashlib.md5(data).hexdigest()


def same_bytes(a, b):
    return a == b or a.replace(b"\r\n", b"\n") == b.replace(b"\r\n", b"\n")


def same_data(path, a, b):
    """True when two versions hold the same data and differ only in comments / layout (YAML, JSON, plain text)"""
    try:
        if path.endswith((".yaml", ".yml")) and yaml is not None:
            return yaml.safe_load(a) == yaml.safe_load(b)
        if path.endswith(".json"):  # top-level "note" is a human comment (hand_calibrate writes one)
            strip = lambda d: {k: v for k, v in d.items() if k != "note"} if isinstance(d, dict) else d
            return strip(json.loads(a)) == strip(json.loads(b))
        if os.path.splitext(path)[1] == "":
            return a.strip() == b.strip()
    except Exception:
        return False
    return False


def baseline(pi_dir):
    """md5 of each file as the last sync left it on the Pi"""
    out = {}
    data = read(os.path.join(pi_dir, ".site_data_synced"))
    for line in (data or b"").decode("utf-8", "replace").splitlines():
        parts = line.split(None, 1)
        if len(parts) == 2:
            out[parts[1].strip()] = parts[0]
    return out


def uncommitted(repo, file):
    """PC file differs from the repo's HEAD (or isn't tracked)"""
    rel = os.path.relpath(file, repo).replace(os.sep, "/")
    tracked = subprocess.run(["git", "-C", repo, "ls-files", "--error-unmatch", rel],
                             capture_output=True).returncode == 0
    if not tracked:
        return True
    return subprocess.run(["git", "-C", repo, "diff", "--quiet", "HEAD", "--", rel]).returncode != 0


def plan(mode, paths, humanoi, ar4_src, pi_dir, force):
    base = baseline(pi_dir)
    for path in paths:
        repo, pc_file = pc_location(path, humanoi, ar4_src)
        pc, pi = read(pc_file), read(os.path.join(pi_dir, path))
        src, dst = (pc, pi) if mode == "push" else (pi, pc)
        if src is None:
            yield "skip", path, f"not on the {'PC' if mode == 'push' else 'Pi'}"
        elif dst is None:
            yield mode, path, "new"
        elif same_bytes(pc, pi):
            yield "same", path, ""
        elif same_data(path, pc, pi):  # push: refresh the comments on the Pi · pull: keep the PC's comments
            yield ("push" if mode == "push" else "same"), path, "only comments / layout differ"
        elif mode == "push":
            if base.get(path) == md5(pi):
                yield "push", path, "unchanged on the Pi since the last sync"
            elif force:
                yield "push", path, "changed on the Pi — overwriting (--push-data), Pi copy backed up"
            else:
                yield "keep", path, ("changed on the Pi since the last sync" if path in base
                                     else "differs, and no record of the last sync")
        else:
            if not uncommitted(repo, pc_file):
                yield "pull", path, "PC copy = last commit"
            elif force:
                yield "pull", path, "PC copy has uncommitted edits — overwriting (--force), saved as .pc-local"
            else:
                yield "keep", path, "PC copy has uncommitted edits"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["push", "pull"])
    ap.add_argument("--humanoi", required=True)
    ap.add_argument("--ar4-src", required=True)
    ap.add_argument("--pi", required=True)
    ap.add_argument("--force", action="store_true")
    a = ap.parse_args()
    paths = [ln.strip() for ln in sys.stdin.read().splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    for action, path, note in plan(a.mode, paths, a.humanoi, a.ar4_src, a.pi, a.force):
        print(f"{action}\t{path}\t{note}")


if __name__ == "__main__":
    main()
