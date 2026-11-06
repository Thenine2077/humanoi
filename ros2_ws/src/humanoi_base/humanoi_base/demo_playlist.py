"""Demo playlist for rc_arm_trigger — pure logic, no ROS (tested by tools/demo_test/test_demo_playlist.py)

Each SWB flip plays the next item. An item is an arm program name (/arm/run) or "rps" (one rock-paper-scissors
round, /rps/play). The list only moves on when an item finishes OK, so after a stop (SWD) or an error the next
flip replays the same item. While an item runs, further flips are ignored (no queueing up moves by accident).
"""
RPS = "rps"


def parse_items(text):
    """'hello wave, rps' -> ['hello', 'wave', 'rps'] (spaces or commas)"""
    return [t for t in str(text).replace(",", " ").split() if t]


def program_ok(done, item):
    """/arm/done text for this item -> True ok / False failed / None (another program's result)"""
    if not done.startswith(f"{item}:"):
        return None
    return done[len(item) + 1:] == "ok"


def rps_ok(result):
    """/rps/result 'robot:player:result' -> True when the round finished (any winner, or no hand seen)"""
    outcome = result.split(":", 2)[-1]
    return not (outcome == "stopped" or outcome.startswith("error"))


class Playlist:
    def __init__(self, items, busy_timeout=300.0):
        self.items = list(items) or ["1"]
        self.idx = 0
        self.running = None      # item being played
        self.started = 0.0
        self.busy_timeout = busy_timeout  # no result for this long = assume it was lost, allow the next flip

    def current(self):
        return self.items[self.idx]

    def busy(self, now):
        return self.running is not None and now - self.started < self.busy_timeout

    def start(self, now):
        """SWB flipped: the item to play now, or None while the previous one still runs"""
        if self.busy(now):
            return None
        self.running, self.started = self.current(), now
        return self.running

    def finished(self, ok):
        """Result of the running item arrived: OK -> move to the next item"""
        if self.running is None:
            return
        self.running = None
        if ok:
            self.idx = (self.idx + 1) % len(self.items)

    def stopped(self):
        """SWD: forget the running item, stay on it (next flip plays it again)"""
        self.running = None

    def describe(self):
        return " → ".join(f"[{it}]" if i == self.idx else it for i, it in enumerate(self.items))
