#!/usr/bin/env python3
"""Tests for humanoi_base/demo_playlist.py (rc_arm_trigger's SWB playlist) — no ROS needed

  python3 tools/demo_test/test_demo_playlist.py
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                                "ros2_ws", "src", "humanoi_base"))
from humanoi_base.demo_playlist import Playlist, parse_items, program_ok, rps_ok  # noqa: E402

results = []


def check(name, got, want):
    ok = got == want
    print(("PASS " if ok else "FAIL ") + name + ("" if ok else f"   got {got!r} want {want!r}"))
    results.append(ok)


check("parse spaces + commas", parse_items("hello, wave  rps"), ["hello", "wave", "rps"])
check("parse number", parse_items(1), ["1"])
check("empty list -> program 1", Playlist([]).items, ["1"])

check("done ok", program_ok("hello:ok", "hello"), True)
check("done error", program_ok("hello:error:no pose", "hello"), False)
check("done stopped", program_ok("hello:stopped", "hello"), False)
check("done busy", program_ok("hello:rejected:busy", "hello"), False)
check("other program's result", program_ok("hello2:ok", "hello"), None)
check("rps win", rps_ok("rock:scissors:robot_win"), True)
check("rps no hand seen", rps_ok("rock:none:no_player"), True)
check("rps stopped", rps_ok("None:none:stopped"), False)
check("rps error", rps_ok("None:none:error:no arm: x"), False)

p = Playlist(["hello", "rps", "wave"], busy_timeout=100)
check("first flip plays item 1", p.start(0), "hello")
check("flip while busy is ignored", p.start(5), None)
p.finished(True)
check("after OK -> item 2", p.start(10), "rps")
p.finished(False)
check("after failure -> same item again", p.start(20), "rps")
p.stopped()
check("after SWD stop -> same item again", p.start(30), "rps")
p.finished(True)
check("item 3", p.start(40), "wave")
p.finished(True)
check("wraps to item 1", p.current(), "hello")
p.start(50)
check("lost result: busy until timeout", p.start(149), None)
check("lost result: free after timeout", p.start(151), "hello")
check("describe marks the next item", Playlist(["a", "b"]).describe(), "[a] → b")

print(f"{sum(results)}/{len(results)} passed")
sys.exit(0 if all(results) else 1)
