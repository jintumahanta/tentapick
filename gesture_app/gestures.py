"""
Hand-gesture recogniser on MediaPipe's 21 hand landmarks (no MediaPipe import here, so it can be
tested on its own). Landmarks: list of 21 (x, y, z) in image-normalised coordinates
(x right, y down, as MediaPipe gives them).

Gestures (held for a few frames before they count):
  open      all five fingers out             live follow: the robot hand follows yours
  pinch     thumb tip on index tip           close the robot hand (how far = how tight you pinch)
  fist      all fingers curled               clutch: robot holds still while you move your hand back
  point     index out, the rest curled       point mode cursor (index fingertip)
  vsign     index + middle out               switch mode (hold 1 s)
  thumbs_up thumb out, the rest curled       suction on / off (hold 1 s)
"""
import math

WRIST, THUMB_TIP, INDEX_MCP, INDEX_TIP, MIDDLE_MCP = 0, 4, 5, 8, 9
FINGERS = {"index": (5, 6, 7, 8), "middle": (9, 10, 11, 12), "ring": (13, 14, 15, 16), "pinky": (17, 18, 19, 20)}


def _d(a, b):
    return math.dist(a[:2], b[:2])


def _angle(a, b, c):
    """bend angle at b (0 = straight)"""
    v1 = (b[0] - a[0], b[1] - a[1])
    v2 = (c[0] - b[0], c[1] - b[1])
    n1, n2 = math.hypot(*v1), math.hypot(*v2)
    if n1 < 1e-9 or n2 < 1e-9:
        return 0.0
    cosang = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
    return math.degrees(math.acos(cosang))


def features(lm):
    palm = max(_d(lm[WRIST], lm[MIDDLE_MCP]), 1e-6)
    ext = {}
    for name, (mcp, pip, dip, tip) in FINGERS.items():
        bend = _angle(lm[mcp], lm[pip], lm[dip]) + _angle(lm[pip], lm[dip], lm[tip])
        far = _d(lm[tip], lm[WRIST]) > 1.15 * _d(lm[pip], lm[WRIST])
        ext[name] = bend < 70 and far
    ext["thumb"] = _d(lm[THUMB_TIP], lm[INDEX_MCP]) > 0.55 * palm and _d(lm[THUMB_TIP], lm[17]) > 0.9 * palm
    pinch = _d(lm[THUMB_TIP], lm[INDEX_TIP]) / palm
    cx = sum(lm[i][0] for i in (0, 5, 9, 13, 17)) / 5
    cy = sum(lm[i][1] for i in (0, 5, 9, 13, 17)) / 5
    roll = math.atan2(lm[MIDDLE_MCP][0] - lm[WRIST][0], -(lm[MIDDLE_MCP][1] - lm[WRIST][1]))
    reach = _d(lm[INDEX_TIP], lm[WRIST]) / palm          # index tip far from the wrist (not a fist)
    return dict(ext=ext, pinch=pinch, palm=palm, center=(cx, cy), roll=roll, index_tip=tuple(lm[INDEX_TIP][:2]),
                reach=reach)


def classify(f):
    e = f["ext"]
    n4 = sum(e[k] for k in ("index", "middle", "ring", "pinky"))
    if f["pinch"] < 0.35 and f["reach"] > 1.0:
        return "pinch"
    if n4 == 4 and e["thumb"]:
        return "open"
    if e["index"] and e["middle"] and not e["ring"] and not e["pinky"]:
        return "vsign"
    if e["index"] and n4 == 1:
        return "point"
    if n4 == 0 and e["thumb"]:
        return "thumbs_up"
    if n4 == 0:
        return "fist"
    if n4 >= 3:
        return "open"
    return "none"


class GestureFilter:
    """debounce: a gesture counts after `stable` frames; `held` tells how long it has been held"""

    def __init__(self, stable=4):
        self.stable = stable
        self.raw, self.count = "none", 0
        self.current, self.since = "none", 0.0

    def update(self, g, t):
        if g == self.raw:
            self.count += 1
        else:
            self.raw, self.count = g, 1
        if self.count >= self.stable and g != self.current:
            self.current, self.since = g, t
        return self.current

    def held(self, t):
        return t - self.since


def pinch_to_closure(pinch):
    """thumb-index distance (in palm lengths) -> robot hand closure: wide = open, touching = closed"""
    return max(0.0, min(1.0, (0.9 - pinch) / 0.7))
