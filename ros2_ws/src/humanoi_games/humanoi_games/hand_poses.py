"""AmazingHand gestures (8× SCS0009: index 1-2, middle 3-4, ring 5-6, thumb 7-8) for the game

Each finger has 2 servos (a, b): turning opposite ways = bend/straighten, turning the same way = tilt/spread
  a = bend + tilt + spread        b = -bend + tilt + spread        (servo degrees, same convention as AmazingHand_Demo.py)
Per-finger calibration (arm hand-calibrate): open = bend when fully open, close = bend when fully closed, tilt = tilt that makes the finger straight
In the GESTURES table each finger is (bend tag, extra spread):
  "C" = fully closed   "O" = fully open   "L" = loosely closed (halfway between fully open and fully closed)   extra spread = degrees of tilt added to the straight finger (V gesture)
The total must not exceed ±140° (factory limit ±144° — amazinghand_node clamps it)
Left hand (Side = 2): extra spread is reversed (like the demo's mirror (a, b) -> (-b, -a)); calibration values are not reversed
"""
FINGERS = ("index", "middle", "ring", "thumb")
DEMO_MIDDLE = [3.0, 0.0, -5.0, -8.0, -2.0, 5.0, -12.0, 0.0]  # MiddlePos of the sample hand in AmazingHand_Demo.py
DEMO_OPEN, DEMO_CLOSE = -35.0, 90.0                            # the demo's OpenHand / CloseHand (relative to MiddlePos)
LOOSE_AT = 0.5  # "L" = fully open + 0.5 × (fully closed − fully open)

GESTURES = {
    "rock": {f: ("C", 0) for f in FINGERS},                                      # rock = fully closed
    "fist": {f: ("C", 0) for f in FINGERS},
    "windup": {f: ("L", 0) for f in FINGERS},                                    # during the wind-up (chant beats)
    "paper": {f: ("O", 0) for f in FINGERS},                                     # paper = fully open
    "scissors": {"index": ("O", 25), "middle": ("O", -25), "ring": ("C", 0), "thumb": ("C", 0)},  # V = Victory()
    "like": {"index": ("C", 0), "middle": ("C", 0), "ring": ("C", 0), "thumb": ("O", 0)},       # thumbs up
    "point": {"index": ("O", 0), "middle": ("C", 0), "ring": ("C", 0), "thumb": ("C", 0)},      # pointing
    "rockon": {"index": ("O", 15), "middle": ("C", 0), "ring": ("O", -15), "thumb": ("C", 0)},  # horns (ring = outer finger)
    "two": {"index": ("O", 0), "middle": ("O", 0), "ring": ("C", 0), "thumb": ("C", 0)},        # 2 fingers, straight (counting)
    "three": {"index": ("O", 0), "middle": ("O", 0), "ring": ("O", 0), "thumb": ("C", 0)},      # 3 fingers (counting)
    # sub-poses of the animated gestures
    "snip": {"index": ("O", -15), "middle": ("O", 15), "ring": ("C", 0), "thumb": ("C", 0)},    # V closing (Scissors())
    "wag_a": {"index": ("O", 35), "middle": ("C", 0), "ring": ("C", 0), "thumb": ("C", 0)},     # finger wag (Nonono())
    "wag_b": {"index": ("O", -35), "middle": ("C", 0), "ring": ("C", 0), "thumb": ("C", 0)},
    # finger wave (ripple): open hand with one finger half bent
    **{f"dip_{d}": {f: ("L" if f == d else "O", 0) for f in FINGERS} for d in FINGERS},
}

# animated gesture = [(gesture, seconds to wait before the next one)], holds the last one
# a step of 0.2 s is shorter than a full bend (~0.3 s at SPEED 7) — the finger turns back part way, which is what makes it look alive
# times here + the final pose settling must fit in ar_program programs.HAND_GESTURES (Humanoi-ar4-arm repo) — edit both together
ANIMATIONS = {
    "victory": [("scissors", 0.35)] + [("snip", 0.2), ("scissors", 0.2)] * 3,  # 2 fingers up, then snipping like scissors
    "nonono": [("point", 0.3)] + [("wag_a", 0.2), ("wag_b", 0.2)] * 3 + [("point", 0.0)],  # finger wag "no, no"
    # count 1-2-3-4 from a fist (the hand has 4 fingers: thumb last)
    "count": [("rock", 0.35), ("point", 0.45), ("two", 0.45), ("three", 0.45), ("paper", 0.0)],
    # finger wave: open hand, each finger dips in turn index → thumb and back
    "ripple": [("paper", 0.25)] + [(f"dip_{f}", 0.2) for f in ("index", "middle", "ring", "thumb", "ring", "middle", "index")]
              + [("paper", 0.0)],
    # "come here": index up, then curls in and out 3 times
    "beckon": [("point", 0.35)] + [("rock", 0.3), ("point", 0.3)] * 3,
}


def names():
    return sorted(set(GESTURES) | set(ANIMATIONS))


def demo_calib():
    """Calibration that reproduces Pollen's demo poses exactly (used before the hand is calibrated)"""
    out = {}
    for i, f in enumerate(FINGERS):
        ma, mb = DEMO_MIDDLE[2 * i], DEMO_MIDDLE[2 * i + 1]
        bend0, tilt0 = (ma - mb) / 2, (ma + mb) / 2
        out[f] = {"open": bend0 + DEMO_OPEN, "close": bend0 + DEMO_CLOSE, "tilt": tilt0}
    return out


def bend_of(tag, c):
    """Tag C / O / L -> finger bend in degrees (c = that finger's calibration)"""
    return {"C": c["close"], "O": c["open"], "L": c["open"] + LOOSE_AT * (c["close"] - c["open"])}[tag]


def convert_pose(degrees, calib_from, side_from, calib_to, side_to):
    """A taught pose (8 servo degrees) on one hand kit -> the same pose on another hand kit

    Servo degrees can't be copied directly: each kit's calibration differs and the left hand spreads the other way — convert to finger shape first
    (how far bent within the open-closed range + extra spread from the straight finger), then build new degrees with the target kit's calibration
    """
    out = []
    for i, f in enumerate(FINGERS):
        a, b = degrees[2 * i], degrees[2 * i + 1]
        cf, ct = calib_from[f], calib_to[f]
        frac = ((a - b) / 2 - cf["open"]) / (cf["close"] - cf["open"])
        spread = ((a + b) / 2 - cf["tilt"]) * (-1 if side_from == "left" else 1)
        bend = ct["open"] + frac * (ct["close"] - ct["open"])
        out += [max(-140.0, min(140.0, v)) for v in finger_servos(ct, bend, spread, side_to)]
    return out


def finger_servos(c, bend, spread=0.0, side="right"):
    """(a, b) of one finger from the bend angle + calibrated tilt + extra spread"""
    tilt = c["tilt"] + (spread if side != "left" else -spread)
    return bend + tilt, -bend + tilt


def servo_degrees(gesture, calib=None, side="right"):
    """Target degrees of the 8 servos in ID order (index a, b, middle a, b, ring a, b, thumb a, b)

    calib = {finger: {open, close, tilt}} from the calibration file (missing / a finger missing = demo values)
    """
    base = demo_calib()
    out = []
    for f in FINGERS:
        c = (calib or {}).get(f) or base[f]
        tag, spread = GESTURES[gesture][f]
        out += list(finger_servos(c, bend_of(tag, c), spread, side))
    return out
