"""synthetic hands: each finger is a chain of 3 segments from its knuckle; curled = folded down"""
import math
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from gestures import features, classify, GestureFilter, pinch_to_closure  # noqa: E402


def hand(ext, thumb_out=True, pinch=False, cx=0.5, cy=0.75, s=0.1):
    lm = [None] * 21
    lm[0] = (cx, cy, 0)
    knuckles = {"index": (-0.35, -1.0), "middle": (-0.1, -1.05), "ring": (0.15, -1.0), "pinky": (0.38, -0.9)}
    base = {"index": 5, "middle": 9, "ring": 13, "pinky": 17}
    for name, (kx, ky) in knuckles.items():
        b = base[name]
        x, y = cx + kx * s, cy + ky * s
        lm[b] = (x, y, 0)
        ang = -math.pi / 2                        # pointing up
        segs = (0.45, 0.3, 0.25)
        for i, L in enumerate(segs):
            if not ext[name]:
                ang += math.radians(75)           # curl
            x, y = x + L * s * math.cos(ang), y + L * s * math.sin(ang)
            lm[b + 1 + i] = (x, y, 0)
    # thumb
    tb = (cx - 0.35 * s, cy - 0.35 * s)
    lm[1] = (tb[0], tb[1], 0)
    if pinch:
        tip = lm[8]
        pts = [(tb[0] + (tip[0] - tb[0]) * k / 3, tb[1] + (tip[1] - tb[1]) * k / 3, 0) for k in (1, 2, 3)]
    elif thumb_out:
        pts = [(tb[0] - 0.3 * s * k, tb[1] - 0.15 * s * k, 0) for k in (1, 2, 3)]
    else:
        pts = [(tb[0] + 0.12 * s * k, tb[1] - 0.12 * s * k, 0) for k in (1, 2, 3)]
    lm[2], lm[3], lm[4] = pts
    return lm


ALL = dict(index=True, middle=True, ring=True, pinky=True)
NONE = dict(index=False, middle=False, ring=False, pinky=False)


def test_gestures():
    assert classify(features(hand(ALL))) == "open"
    assert classify(features(hand(NONE, thumb_out=False))) == "fist"
    assert classify(features(hand(dict(NONE, index=True), thumb_out=False))) == "point"
    assert classify(features(hand(dict(NONE, index=True, middle=True), thumb_out=False))) == "vsign"
    assert classify(features(hand(NONE, thumb_out=True))) == "thumbs_up"
    assert classify(features(hand(dict(ALL, index=True), pinch=True))) == "pinch"


def test_filter_and_pinch():
    f = GestureFilter(stable=3)
    seq = ["open", "open", "fist", "open", "open", "open", "open"]
    out = [f.update(g, i * 0.05) for i, g in enumerate(seq)]
    assert out[-1] == "open" and out[1] == "none"
    assert pinch_to_closure(1.0) == 0.0 and pinch_to_closure(0.1) > 0.99
