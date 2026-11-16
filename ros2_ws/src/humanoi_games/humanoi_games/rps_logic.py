"""Rock-paper-scissors rules + player gesture voting + arm pump plan (the 3-beat chant) — no ROS, can be tested on its own"""
import math
import random
from collections import Counter

CHOICES = ("rock", "paper", "scissors")
THAI = {"rock": "rock", "paper": "paper", "scissors": "scissors", None: "no hand seen"}
_BEATS = {"rock": "scissors", "scissors": "paper", "paper": "rock"}  # the gesture on the left beats the one on the right


def judge(robot, player):
    """Result from the player's point of view: player_win | robot_win | draw"""
    if robot == player:
        return "draw"
    return "player_win" if _BEATS[player] == robot else "robot_win"


def robot_pick(rng=random):
    return rng.choice(CHOICES)


def vote(samples, t_from, t_to, min_votes=4, min_share=0.6):
    """Player's gesture over many frames: the most frequent gesture in [t_from, t_to] — None if too few hands were seen or the gesture wasn't steady

    samples = [(time, gesture)]; gestures other than rock/paper/scissors (none = no hand/other gesture) are not counted
    voting over many frames is needed because a hand changing gesture (fist → open) is misread for a few frames
    """
    seen = [g for t, g in samples if t_from <= t <= t_to and g in CHOICES]
    if len(seen) < min_votes:
        return None
    best, n = Counter(seen).most_common(1)[0]
    return best if n / len(seen) >= min_share else None


def held(samples, t_from, t_to, gesture, min_frames=5, min_share=0.8):
    """Did the player hold `gesture` for the whole of [t_from, t_to]? (raised index finger = play again)

    Must see at least min_frames frames, with that gesture ≥ min_share — a hand being lowered/changing gesture
    that passes through pointing for only a few frames doesn't count
    """
    seen = [g for t, g in samples if t_from <= t <= t_to]
    return len(seen) >= min_frames and seen.count(gesture) / len(seen) >= min_share


def fresh_hold(samples, since, now, hold, gesture, min_frames=5, min_share=0.8):
    """Did the player raise `gesture` *after* `since` and hold it for `hold` seconds? (raised hand = start a round)

    Needs a frame without that gesture after `since` and before the hold began: a hand still up from the last round
    (e.g. it showed paper) doesn't start the next one by itself — the player has to lower it and raise it again
    """
    if not any(since <= t < now - hold and g != gesture for t, g in samples):
        return False
    return held(samples, now - hold, now, gesture, min_frames, min_share)


def pump_plan(ready, joint, amplitude, count, speed, accel, trapezoid):
    """Arm plan for the 3-beat chant: from the ready pose, raise joint `joint` by amplitude (rad) and back down, count times

    trapezoid = ar_program.programs.trapezoid (accelerate → cruise → brake, within the accel the firmware can follow)
    returns (points, beats): points = [(t, position, velocity)] joined into one trajectory,
    beats = time the arm comes back down to the ready pose each time (the last one = the "shoot" beat where the gesture is shown)
    """
    up = list(ready)
    up[joint] += amplitude
    points, beats, t0 = [], [], 0.0
    for _ in range(count):
        for start, target in ((ready, up), (up, ready)):
            for t, pos, vel in trapezoid(start, target, speed, accel):
                points.append((t0 + t, pos, vel))
            t0 = points[-1][0]
        beats.append(t0)
    return points, beats


def stroke_time(amplitude, speed, accel):
    """Time for one up or down stroke (seconds) — used to tell the user how long one round takes"""
    d = abs(amplitude)
    if d >= speed * speed / accel:
        return 2 * speed / accel + (d - speed * speed / accel) / speed
    return 2 * math.sqrt(d / accel)
