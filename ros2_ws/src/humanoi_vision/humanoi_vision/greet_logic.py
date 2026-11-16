"""When to greet + which program — pure logic, no ROS (tested by tools/demo_test/test_greet_logic.py)

A "facing face" is a frontal face (the detector only finds faces looking at the camera) whose distance from the depth
image is within [min_dist, max_dist]. The greeter fires when facing faces were seen in most frames of the last
`hold` seconds, and not again until `cooldown` seconds after the program it started has finished.
"""
import random


class FaceGate:
    def __init__(self, min_dist=0.4, max_dist=2.0, hold=1.0, cooldown=20.0, min_frames=4, min_share=0.7):
        self.min_dist, self.max_dist = min_dist, max_dist
        self.hold, self.cooldown = hold, cooldown
        self.min_frames, self.min_share = min_frames, min_share
        self.frames = []          # [(time, facing?)]
        self.quiet_until = 0.0    # no greeting before this time (cooldown)

    def facing(self, faces):
        """faces = [distance in m or None] -> True if any face is in range (None = depth not measurable: not counted)"""
        return any(d is not None and self.min_dist <= d <= self.max_dist for d in faces)

    def update(self, t, faces):
        """One processed frame -> True when it's time to greet"""
        self.frames.append((t, self.facing(faces)))
        self.frames = [f for f in self.frames if f[0] >= t - self.hold]
        if t < self.quiet_until:
            return False
        if len(self.frames) < self.min_frames or self.frames[0][0] > t - self.hold * 0.8:
            return False  # not enough history yet (just started / frames were dropped)
        return sum(1 for _, f in self.frames if f) / len(self.frames) >= self.min_share

    def busy(self, t, max_busy=120.0):
        """A program started — don't fire while it runs (finished() ends this early)"""
        self.quiet_until = t + max_busy
        self.frames.clear()

    def finished(self, t):
        """The program ended — greet again only after the cooldown"""
        self.quiet_until = t + self.cooldown
        self.frames.clear()


def pick_program(items, last=None, rng=random):
    """Random program from the list, not the same one twice in a row when there's a choice"""
    choices = [p for p in items if p != last] or list(items)
    return rng.choice(choices) if choices else None
