"""Show modes from the RC remote switches — pure logic, no ROS (tested by tools/demo_test/test_show_modes.py)

Used by rc_arm_trigger with swb_action:=rps_session (arm up greet):

  greet    the greeter plays a program when someone faces the robot (humanoi_vision/greeter)
  rps      rock-paper-scissors session: the arm waits at its ready pose, a raised hand starts each round
  stopped  nothing moves by itself

  SWD down (held)          -> stopped: stop the arm and the game; while SWD stays down nothing starts
  SWD up                   -> greet
  SWB up -> down (SWD up)  -> rps: stop the greeting program, start the rps session
  SWB down -> up           -> greet: end the rps session
  remote off / lost        -> stopped; it comes back to greet only when SWD is seen up again

Positions: 'U' | 'D' | None (unknown: middle of a 3-position switch or one misread — keeps the previous position).
Both '-' (remote lost) is passed in as lost=True.
SWB must be seen up once (after start, after the remote drops out) before a flip down starts a session, so a remote
switched on with SWB already down doesn't start the game.
"""
GREET, RPS, STOPPED = "greet", "rps", "stopped"


class ShowModes:
    def __init__(self):
        self.mode = STOPPED   # until SWD is seen up
        self.b = None
        self.b_ready = False  # SWB seen up since the start / since the remote came back

    def update(self, b, d, lost=False):
        """Take the latest switch positions; return the actions to carry out, in order:
        'stop_arm' (/arm/stop), 'rps_start' / 'rps_end' (/rps/session), 'rps_stop' (/rps/stop), ('mode', <mode>)"""
        acts = []
        if lost:
            self.b, self.b_ready = None, False
            return self._to(STOPPED, acts)
        if d == "D":
            return self._to(STOPPED, acts)
        if b == "U":
            self.b_ready = True
        if d == "U" and self.mode == STOPPED:
            self._to(GREET, acts)
        if self.mode != STOPPED and b is not None and b != self.b:
            if b == "D" and self.b == "U" and self.b_ready and self.mode == GREET:
                self._to(RPS, acts)
            elif b == "U" and self.mode == RPS:
                self._to(GREET, acts)
        if b is not None:
            self.b = b
        return acts

    def _to(self, mode, acts):
        if mode == self.mode:
            return acts
        old, self.mode = self.mode, mode
        if mode == RPS:
            acts += ["stop_arm", "rps_start"]
        elif mode == STOPPED:
            acts += ["stop_arm", "rps_stop"] + (["rps_end"] if old == RPS else [])
        elif mode == GREET and old == RPS:
            acts += ["rps_end"]
        acts.append(("mode", mode))
        return acts
