"""
Joystick tracking for follow mode: your palm is the stick (no MediaPipe import here, so it can be
tested on its own).

Only the hand is tracked (MediaPipe's 21 hand landmarks), not the arm. The palm centre is the mean of
the wrist and the four knuckles, so closing your hand does not move it.

  palm right / left of the centre dot   ->  the arm turns right / left
  palm above / below the centre dot     ->  the gripper goes up / down
  hand towards / away from the screen   ->  the arm folds in / reaches out (key R swaps this)

The further from the dot, the faster (nothing inside the small dead zone, full speed at the outer
ring), and the corners combine two movements. Towards the screen has no fixed zero, so it is measured
from where your hand was when you started: the hand looks bigger as it comes closer, and only a change
of more than about 10 % in its size counts.

To start, hold your palm on the dot for half a second (the ring fills). If the camera loses your hand
(a fist, fast moves, the edge of the picture) the robot just waits, fingers as they were; when your hand
is seen again, within PAUSE_TIME, it carries on from where your hand is. Away longer than that, start
at the dot again (this also resets the zero for towards and away, so you can sit differently).

update() returns a dict:
  state     "none" (no hand), "arming" (palm on the dot, ring filling), "active" (driving),
            "lost" (hand not seen for a moment: robot waits, fingers hold)
  v         [turn, up, reach] in -1..1 (turn > 0 = right, up > 0 = up, reach > 0 = further out)
  closure   0 = open hand ... 1 = fist (One Euro filtered)
  palm      palm centre in pixels, offset  [right, up] from the dot in units of the image height,
  depth     log(hand size / size at the start): > 0 = closer to the screen
  progress  0..1 while arming
"""
import math

from armtrack import OneEuro, hand_closure, _px, _dist

PALM = (0, 5, 9, 13, 17)          # wrist and the four knuckles: they stay put when the hand closes
DEAD = 0.06                       # dead zone around the dot (each direction), in image heights
FULL = 0.32                       # full speed this far from the dot
DEPTH_DEAD = 0.12                 # log size ratio: about +-12 % hand size (6 cm at 50 cm) does nothing
DEPTH_FULL = 0.45                 # full speed at about +-55 % hand size
CURVE = 2.0                       # speed = (fraction of the way from dead zone to full) ** CURVE: fine near the dot
ARM_TIME = 0.5                    # s with the palm on the dot to start
PAUSE_TIME = 4.0                  # s the hand may be out of sight and the drive carries on when it is back
RESUME_FRAMES = 3                 # frames the hand must be seen again before the robot moves (no flukes)
SMOOTH = 0.06                     # s: the speeds are low-passed, so landmark jitter does not shake the arm
LOST_TIME = PAUSE_TIME            # (older name)


def stick(d, dead, full, curve=CURVE):
    """one axis: offset -> speed in -1..1 with a dead zone and a gentle start"""
    a = abs(d)
    if a <= dead:
        return 0.0
    s = min(1.0, (a - dead) / (full - dead)) ** curve
    return math.copysign(s, d)


def palm_centre(hand, W, H):
    xs = [hand[i][0] * W for i in PALM]
    ys = [hand[i][1] * H for i in PALM]
    return sum(xs) / len(xs), sum(ys) / len(ys)


def palm_size(hand, W, H):
    """wrist to middle knuckle in pixels, in 3D (MediaPipe's z is in the same scale as x): it hardly
    changes as the hand turns or closes, only with its distance from the camera"""
    return max(_dist(_px(hand[0], W, H), _px(hand[9], W, H)), 1.0)


class JoyTracker:
    def __init__(self, reach_towards_screen=False):
        # reach_towards_screen False: hand towards the screen = arm folds in (the default you asked for)
        self.reach_sign = 1.0 if reach_towards_screen else -1.0
        self.f_x, self.f_y = OneEuro(1.8, 4.0), OneEuro(1.8, 4.0)
        self.f_size = OneEuro(0.6, 0.3)
        self.f_close = OneEuro(2.0, 0.0)
        self.state = "none"
        self.size_ref = None
        self.t_arm = None
        self.t_seen = None
        self.t_prev = None
        self.seen_again = 0
        self.closure = 0.0
        self.v = [0.0, 0.0, 0.0]
        self.sizes = []

    def flip_reach(self):
        self.reach_sign = -self.reach_sign
        return self.reach_sign > 0

    def _reset_filters(self):
        for f in (self.f_x, self.f_y, self.f_size, self.f_close):
            f.reset()

    def _smooth(self, target, t):
        dt = 0.0 if self.t_prev is None else max(0.0, min(t - self.t_prev, 0.2))
        self.t_prev = t
        k = 1.0 - math.exp(-dt / SMOOTH) if dt > 0 else 1.0
        self.v = [v + k * (g - v) for v, g in zip(self.v, target)]
        return [round(v, 4) if abs(v) > 1e-3 else 0.0 for v in self.v]

    def update(self, hand, W, H, t):
        out = dict(state=self.state, v=[0.0, 0.0, 0.0], closure=self.closure, palm=None, offset=(0.0, 0.0),
                   depth=0.0, progress=0.0)
        if not hand:
            self.seen_again = 0
            if self.state in ("active", "lost") and self.t_seen is not None and t - self.t_seen < PAUSE_TIME:
                self.state = "lost"                                  # robot waits, fingers hold, zero kept
            else:
                self.state, self.size_ref, self.t_arm = "none", None, None
                self._reset_filters()
            self.v = [0.0, 0.0, 0.0]
            self.t_prev = t
            out["state"] = self.state
            return out
        if self.state == "lost":
            self.seen_again += 1
            if self.seen_again < RESUME_FRAMES:                      # seen once: wait for a second look
                out["state"] = "lost"
                return out
            self._reset_filters()                                    # start the filters where the hand is now
        self.t_seen = t
        cx, cy = palm_centre(hand, W, H)
        cx, cy = self.f_x(cx, t), self.f_y(cy, t)
        size = self.f_size(palm_size(hand, W, H), t)
        dx, dy = (cx - W / 2) / H, -(cy - H / 2) / H
        self.closure = self.f_close(hand_closure(hand, W, H), t)
        out.update(palm=(int(cx), int(cy)), offset=(dx, dy), closure=self.closure)
        on_dot = abs(dx) <= DEAD and abs(dy) <= DEAD
        if self.state == "lost":
            self.state = "active"                                    # back: carry on from here
        if self.state in ("none", "arming"):
            if not on_dot:
                self.state, self.t_arm, self.sizes = "none", None, []
            else:
                if self.state == "none":
                    self.state, self.t_arm, self.sizes = "arming", t, []
                self.sizes.append(size)
                out["progress"] = min(1.0, (t - self.t_arm) / ARM_TIME)
                if t - self.t_arm >= ARM_TIME:
                    self.sizes.sort()
                    self.size_ref = self.sizes[len(self.sizes) // 2]   # median while you held it on the dot
                    self.state = "active"
        target = [0.0, 0.0, 0.0]
        if self.state == "active":
            depth = math.log(size / self.size_ref)
            out["depth"] = depth
            target = [stick(dx, DEAD, FULL), stick(dy, DEAD, FULL), self.reach_sign * stick(depth, DEPTH_DEAD, DEPTH_FULL)]
        out["v"] = self._smooth(target, t)
        out["state"] = self.state
        return out
