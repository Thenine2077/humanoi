#!/usr/bin/env python3
"""Tests for the greet show logic — no ROS:  python3 tools/demo_test/test_show_modes.py

  humanoi_base/show_modes.py     RC switches -> greet / rps / stopped + actions
  humanoi_vision/greet_logic.py  when to greet, which program
  humanoi_games/rps_logic.py     fresh_hold: a raised hand starts a round only after it was lowered
"""
import os
import random
import sys
import unittest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "ros2_ws", "src")
for pkg in ("humanoi_base", "humanoi_vision", "humanoi_games"):
    sys.path.insert(0, os.path.join(ROOT, pkg))

from humanoi_base.show_modes import GREET, RPS, STOPPED, ShowModes  # noqa: E402
from humanoi_games import rps_logic  # noqa: E402
from humanoi_vision.greet_logic import FaceGate, pick_program  # noqa: E402


def modes(acts):
    return [a[1] for a in acts if isinstance(a, tuple)]


class ShowModesTest(unittest.TestCase):
    def test_starts_stopped_until_swd_up(self):
        m = ShowModes()
        self.assertEqual(m.mode, STOPPED)
        self.assertEqual(m.update(None, "D"), [])
        self.assertEqual(modes(m.update("U", "U")), [GREET])

    def test_swb_flick_starts_and_ends_rps(self):
        m = ShowModes()
        m.update("U", "U")
        acts = m.update("D", "U")
        self.assertEqual(acts, ["stop_arm", "rps_start", ("mode", RPS)])
        self.assertEqual(m.update("D", "U"), [])          # held down: nothing more
        self.assertEqual(m.update("U", "U"), ["rps_end", ("mode", GREET)])

    def test_swb_down_at_start_needs_up_first(self):
        m = ShowModes()
        self.assertEqual(modes(m.update("D", "U")), [GREET])  # remote on with SWB already down: no game
        self.assertEqual(m.mode, GREET)
        m.update("U", "U")
        self.assertEqual(modes(m.update("D", "U")), [RPS])

    def test_swd_down_stops_everything_and_holds(self):
        m = ShowModes()
        m.update("U", "U")
        m.update("D", "U")                                 # rps
        acts = m.update("D", "D")
        self.assertEqual(acts, ["stop_arm", "rps_stop", "rps_end", ("mode", STOPPED)])
        self.assertEqual(m.update("U", "D"), [])           # SWB while SWD down: nothing
        self.assertEqual(m.update("D", "D"), [])
        self.assertEqual(modes(m.update("D", "U")), [GREET])  # SWD up -> greet, SWB is down but no flick seen
        self.assertEqual(m.mode, GREET)

    def test_stop_from_greet_has_no_rps_end(self):
        m = ShowModes()
        m.update("U", "U")
        self.assertEqual(m.update("U", "D"), ["stop_arm", "rps_stop", ("mode", STOPPED)])

    def test_remote_lost(self):
        m = ShowModes()
        m.update("U", "U")
        m.update("D", "U")
        self.assertEqual(modes(m.update(None, None, lost=True)), [STOPPED])
        self.assertEqual(modes(m.update("D", "U")), [GREET])   # back, SWB down: must see up first
        self.assertEqual(m.update("D", "U"), [])
        m.update("U", "U")
        self.assertEqual(modes(m.update("D", "U")), [RPS])

    def test_middle_position_keeps_previous(self):
        m = ShowModes()
        m.update("U", "U")
        self.assertEqual(m.update(None, "U"), [])           # 3-position middle
        self.assertEqual(modes(m.update("D", "U")), [RPS])  # top -> middle -> bottom = one flick


class GreetLogicTest(unittest.TestCase):
    def run_frames(self, gate, t0, secs, faces, fps=6):
        fired = []
        for i in range(int(secs * fps)):
            t = t0 + i / fps
            if gate.update(t, faces):
                fired.append(t)
        return fired

    def test_fires_after_hold_in_range(self):
        g = FaceGate(min_dist=0.4, max_dist=2.0, hold=1.0, cooldown=20)
        fired = self.run_frames(g, 0.0, 2.0, [1.2])
        self.assertTrue(fired)
        self.assertGreaterEqual(fired[0], 0.8)

    def test_far_or_unmeasured_faces_dont_fire(self):
        g = FaceGate()
        self.assertFalse(self.run_frames(g, 0.0, 3.0, [3.5]))
        self.assertFalse(self.run_frames(g, 10.0, 3.0, [None]))
        self.assertFalse(self.run_frames(g, 20.0, 3.0, []))

    def test_glance_doesnt_fire(self):
        g = FaceGate(hold=1.0)
        fired = []
        for i in range(30):
            t = i / 6
            fired.append(g.update(t, [1.0] if i % 3 == 0 else []))  # face in 1 of 3 frames
        self.assertFalse(any(fired))

    def test_busy_then_cooldown(self):
        g = FaceGate(hold=1.0, cooldown=20)
        t = self.run_frames(g, 0.0, 2.0, [1.0])[0]
        g.busy(t)
        self.assertFalse(self.run_frames(g, t, 30.0, [1.0]))         # program running
        g.finished(t + 30)
        self.assertFalse(self.run_frames(g, t + 30, 19.0, [1.0]))    # cooldown
        self.assertTrue(self.run_frames(g, t + 50, 3.0, [1.0]))

    def test_pick_program(self):
        rng = random.Random(1)
        self.assertEqual(pick_program(["a"], "a", rng), "a")
        for _ in range(50):
            self.assertEqual(pick_program(["a", "b"], "a", rng), "b")
        self.assertIn(pick_program(["a", "b", "c"], None, rng), ("a", "b", "c"))
        self.assertIsNone(pick_program([], None, rng))


class FreshHoldTest(unittest.TestCase):
    def frames(self, spans, fps=12):
        out, t = [], 0.0
        for gesture, secs in spans:
            for _ in range(int(secs * fps)):
                out.append((round(t, 4), gesture))
                t += 1 / fps
        return out, t

    def test_lowered_then_raised(self):
        s, t = self.frames([("none", 1.0), ("paper", 1.0)])
        self.assertTrue(rps_logic.fresh_hold(s, 0.0, t, 0.8, "paper"))

    def test_hand_still_up_from_last_round(self):
        s, t = self.frames([("paper", 3.0)])
        self.assertFalse(rps_logic.fresh_hold(s, 0.5, t, 0.8, "paper"))

    def test_too_short(self):
        s, t = self.frames([("none", 1.0), ("paper", 0.4)])
        self.assertFalse(rps_logic.fresh_hold(s, 0.0, t, 0.8, "paper"))

    def test_lowered_before_since_doesnt_count(self):
        s, t = self.frames([("none", 1.0), ("paper", 2.0)])
        self.assertFalse(rps_logic.fresh_hold(s, 1.5, t, 0.8, "paper"))


if __name__ == "__main__":
    unittest.main(verbosity=2)
