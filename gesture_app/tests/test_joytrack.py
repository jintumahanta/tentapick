"""JoyTracker (palm as a joystick) on synthetic hands, 640 x 480 like the app's camera"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from joytrack import JoyTracker, palm_centre, stick, DEAD, FULL, ARM_TIME, PAUSE_TIME  # noqa: E402

W, H = 640, 480


def hand(cx, cy, size=0.09, curl=0.0):
    """21 landmarks of an upright hand whose palm centre is at (cx, cy) (image fractions); size = hand length
    as a fraction of the image width"""
    def pt(dx, dy):
        return (cx + dx * size, cy - dy * size * W / H, 0.0)
    lm = [pt(0, -0.45)]
    lm += [pt(-0.35, -0.1), pt(-0.55, 0.15), pt(-0.7, 0.35), pt(-0.8, 0.55)]
    for fx in (-0.25, 0.0, 0.22, 0.42):
        ext = 1.0 - 1.6 * curl
        lm += [pt(fx, 0.55), pt(fx, 0.55 + 0.4 * ext), pt(fx, 0.55 + 0.65 * ext), pt(fx, 0.55 + 0.85 * ext)]
    px, py = palm_centre(lm, 1, 1)                    # shift so that the palm centre is exactly at (cx, cy)
    return [(x - px + cx, y - py + cy, z) for x, y, z in lm]


def run(tr, frames, t0=0.0, dt=1 / 30):
    out, t = None, t0
    for lm in frames:
        out = tr.update(lm, W, H, t)
        t += dt
    return out, t


def armed(size=0.09):
    tr = JoyTracker()
    out, t = run(tr, [hand(0.5, 0.5, size)] * int(ARM_TIME * 30 + 3))
    assert out["state"] == "active"
    return tr, t


def test_stick_curve():
    assert stick(0.5 * DEAD, DEAD, FULL) == 0.0
    assert stick(FULL, DEAD, FULL) == 1.0 and stick(-2 * FULL, DEAD, FULL) == -1.0
    mid = stick((DEAD + FULL) / 2, DEAD, FULL)
    assert 0.2 < mid < 0.5                       # gentle near the dot, faster further out


def test_palm_centre_does_not_move_when_the_hand_closes():
    a = palm_centre(hand(0.4, 0.6, curl=0.0), W, H)
    b = palm_centre(hand(0.4, 0.6, curl=1.0), W, H)
    assert math.dist(a, b) < 1e-6


def test_needs_the_dot_to_start():
    tr = JoyTracker()
    out, _ = run(tr, [hand(0.8, 0.5)] * 40)       # far right, never on the dot
    assert out["state"] == "none" and out["v"] == [0.0, 0.0, 0.0]
    out, _ = run(tr, [hand(0.5, 0.5)] * 5)
    assert out["state"] == "arming" and 0 < out["progress"] < 1


def test_directions_and_speed():
    tr, t = armed()
    out, t = run(tr, [hand(0.5 + 0.25 * H / W, 0.5)] * 30, t)       # right, 0.25 image heights
    assert 0.4 < out["v"][0] < 0.7 and abs(out["v"][1]) < 1e-6
    out, t = run(tr, [hand(0.5, 0.5 - 0.12)] * 30, t)               # a bit up: slow (fine control)
    assert 0 < out["v"][1] < 0.15 and abs(out["v"][0]) < 1e-6
    out, t = run(tr, [hand(0.5 - 0.4 * H / W, 0.5 + 0.4)] * 40, t)  # far left and down: both at full speed
    assert out["v"][0] < -0.97 and out["v"][1] < -0.97


def test_towards_the_screen_folds_by_default_and_r_swaps():
    tr, t = armed(0.09)
    out, t = run(tr, [hand(0.5, 0.5, 0.135)] * 30, t)               # hand 50 % bigger: closer to the screen
    assert out["v"][2] < -0.5                                         # folds in
    out, t = run(tr, [hand(0.5, 0.5, 0.095)] * 30, t)               # back near the start size: nothing
    assert out["v"][2] == 0.0
    tr.flip_reach()
    out, t = run(tr, [hand(0.5, 0.5, 0.135)] * 30, t)
    assert out["v"][2] > 0.5


def test_closing_the_hand_does_not_move_the_arm():
    tr, t = armed()
    out, t = run(tr, [hand(0.5, 0.5, curl=1.0)] * 20, t)
    assert out["v"] == [0.0, 0.0, 0.0] and out["closure"] > 0.8


def test_hand_lost_waits_holds_the_fingers_and_carries_on():
    tr, t = armed()
    out, t = run(tr, [hand(0.75, 0.5, curl=1.0)] * 20, t)            # driving right with a fist
    assert out["v"][0] > 0 and out["closure"] > 0.8
    out, t = run(tr, [None] * 30, t)                                  # lost for 1 s
    assert out["state"] == "lost" and out["v"] == [0.0, 0.0, 0.0] and out["closure"] > 0.8   # fingers hold
    out, t = run(tr, [hand(0.75, 0.5, curl=1.0)] * 1, t)              # seen once: still waits
    assert out["state"] == "lost"
    out, t = run(tr, [hand(0.75, 0.5, curl=1.0)] * 15, t)             # seen again: carries on, no dot needed
    assert out["state"] == "active" and out["v"][0] > 0


def test_hand_away_long_needs_the_dot_again():
    tr, t = armed()
    out, t = run(tr, [None] * int(PAUSE_TIME * 30 + 5), t)
    out, t = run(tr, [hand(0.75, 0.5)] * 10, t)
    assert out["state"] == "none" and out["v"] == [0.0, 0.0, 0.0]
