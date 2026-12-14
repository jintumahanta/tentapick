"""ArmTracker on synthetic hands and arms (image 960 x 540, mirrored as in the app)"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from armtrack import ArmTracker, OneEuro, hand_closure, hand_roll, match_arm  # noqa: E402

W, H = 960, 540


def hand_at(x, y, size=0.06, curl=0.0, angle=0.0):
    """21 landmarks of a hand with its wrist at (x, y), fingers up (angle 0) and curled by `curl`"""
    ca, sa = math.cos(angle), math.sin(angle)

    def pt(dx, dy):                        # dx right, dy up, in hand lengths, turned by angle (clockwise)
        rx, ry = dx * ca + dy * sa, -dx * sa + dy * ca
        return (x + rx * size, y - ry * size * W / H, 0.0)
    lm = [pt(0, 0)]
    lm += [pt(-0.35, 0.35), pt(-0.55, 0.6), pt(-0.7, 0.8), pt(-0.8, 1.0)]              # thumb
    for fx in (-0.25, 0.0, 0.22, 0.42):                                                 # index .. little
        ext = 1.0 - 1.6 * curl              # a fist brings the fingertips back towards the palm
        lm += [pt(fx, 1.0), pt(fx, 1.0 + 0.4 * ext), pt(fx, 1.0 + 0.65 * ext), pt(fx, 1.0 + 0.85 * ext)]
    return lm


def pose_with_wrist(x, y, depth=0.0):
    """33 pose points: shoulders at (0.4, 0.45) and (0.6, 0.45), the 'left' arm's wrist at (x, y)"""
    p = [(0.5, 0.5, 0.0, 0.1)] * 33
    world = [(0.0, 0.0, 0.0)] * 33
    p[11], p[12] = (0.6, 0.45, 0.0, 0.99), (0.4, 0.45, 0.0, 0.99)
    p[13], p[15] = ((0.6 + x) / 2, (0.45 + y) / 2, 0.0, 0.9), (x, y, 0.0, 0.9)
    p[14], p[16] = (0.35, 0.7, 0.0, 0.9), (0.3, 0.9, 0.0, 0.9)
    world[11], world[15] = (0.18, -0.45, 0.0), (0.2, -0.3, depth)
    return p, world


def test_closure_open_and_fist():
    assert hand_closure(hand_at(0.5, 0.5, curl=0.0), W, H) < 0.15
    assert hand_closure(hand_at(0.5, 0.5, curl=1.0), W, H) > 0.85


def test_roll_sign():
    assert abs(hand_roll(hand_at(0.5, 0.5), W, H)) < 0.05
    assert abs(hand_roll(hand_at(0.5, 0.5, angle=0.5), W, H) - 0.5) < 0.05     # turned clockwise


def test_arm_match():
    pose, _ = pose_with_wrist(0.72, 0.5)
    assert match_arm(hand_at(0.72, 0.5), pose, W, H)[0] == "left"
    assert match_arm(hand_at(0.05, 0.1), pose, W, H)[0] is None


def test_directions_with_pose():
    tr = ArmTracker()
    pose, world = pose_with_wrist(0.72, 0.5, depth=-0.10)
    a = tr.update(hand_at(0.72, 0.5), pose, world, W, H, 0.0)
    assert a["tracked"] and a["source"] == "pose" and a["side"] == "left"
    # far apart in time, so the filter has settled
    pose2, world2 = pose_with_wrist(0.80, 0.40, depth=-0.25)
    for k in range(1, 40):
        b = tr.update(hand_at(0.80, 0.40, size=0.07), pose2, world2, W, H, 0.04 * k)
    d = [b["pos"][i] - a["pos"][i] for i in range(3)]
    assert d[0] > 0.05          # moved right on the (mirrored) screen = your right
    assert d[1] > 0.05          # moved up
    assert d[2] > 0.05          # wrist came closer to the camera, hand looks bigger


def test_hand_only_fallback():
    tr = ArmTracker()
    a = tr.update(hand_at(0.5, 0.5), None, None, W, H, 0.0)
    assert a["tracked"] and a["source"] == "hand"
    assert not tr.update(None, None, None, W, H, 0.1)["tracked"]


def test_one_euro_steady_and_follows():
    f = OneEuro(1.0, 6.0)
    import random
    random.seed(1)
    out = [f(0.3 + random.gauss(0, 0.01), 0.04 * k) for k in range(100)]
    assert max(out[50:]) - min(out[50:]) < 0.02                    # jitter of +-1 cm mostly removed
    f2 = OneEuro(1.0, 6.0)
    ys = [f2(0.5 * min(1.0, 0.04 * k), 0.04 * k) for k in range(60)]  # a 0.5 m move in 1 s
    assert ys[-1] > 0.49 and ys[30] > 0.4                          # little lag
