"""
Arm tracking for follow mode (no MediaPipe import here, so it can be tested on its own).

MediaPipe gives two sets of points for every camera frame:
  hand  21 landmarks (x, y in 0..1 of the image, z depth in the same scale as x)
  pose  33 body landmarks (x, y, z, visibility), plus the same points in metres ("world", origin
        between the hips, smaller z = closer to the camera)
The app mirrors the camera image (a selfie view), so the hand you move to your right moves right on
the screen.

ArmTracker turns them into what the robot needs, 25 times a second:
  pos      where your wrist is, in metres, relative to your shoulder: [right, up, towards the camera]
           (right/up from the image, scaled by your shoulder width; towards the camera from the pose
           model's depth). The arm used is the one the tracked hand belongs to.
  roll     how far your hand is turned (rad)
  closure  0 = open hand ... 1 = fist
  source   "pose" (whole arm seen) or "hand" (only the hand: scaled by its size, depth from its size)
Every value goes through a One Euro filter: steady when you hold still, little lag when you move.
"""
import math

SHOULDER_WIDTH = 0.36            # m, a typical adult's (only the scale of your movements depends on it)
PALM_LENGTH = 0.085              # m, wrist to the middle finger's knuckle
POSE_ARMS = {"left": (11, 13, 15), "right": (12, 14, 16)}       # shoulder, elbow, wrist (MediaPipe pose)
FINGERS = ((5, 8), (9, 12), (13, 16), (17, 20))                 # knuckle, tip (index .. little finger)
R_OPEN, R_FIST = 1.85, 1.05      # fingertip-to-wrist / knuckle-to-wrist: open hand, fist


class OneEuro:
    """One Euro filter (Casiez et al., CHI 2012): the cut-off frequency rises with the speed"""

    def __init__(self, min_cutoff=1.0, beta=0.0, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x, self.dx, self.t = None, 0.0, None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.x is None or t <= self.t:
            self.x, self.dx, self.t = x, 0.0, t
            return x
        dt = t - self.t
        dx = (x - self.x) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        self.dx = a_d * dx + (1 - a_d) * self.dx
        a = self._alpha(self.min_cutoff + self.beta * abs(self.dx), dt)
        self.x, self.t = a * x + (1 - a) * self.x, t
        return self.x

    def reset(self):
        self.x, self.t = None, None


def _px(p, W, H):
    return (p[0] * W, p[1] * H, (p[2] if len(p) > 2 else 0.0) * W)


def _dist(a, b):
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def hand_closure(hand, W, H):
    """0 = open hand, 1 = fist: how far the fingertips have come back towards the wrist (in 3D, so it
    does not depend much on how the hand is turned)"""
    P = [_px(p, W, H) for p in hand]
    vals = []
    for k, tip in FINGERS:
        base = _dist(P[k], P[0])
        if base < 1e-6:
            continue
        r = _dist(P[tip], P[0]) / base
        vals.append(min(1.0, max(0.0, (R_OPEN - r) / (R_OPEN - R_FIST))))
    return sum(vals) / len(vals) if vals else 0.0


def hand_roll(hand, W, H):
    """turn of the hand in the image: 0 = fingers up, positive = turned clockwise (as you see it)"""
    w, m = _px(hand[0], W, H), _px(hand[9], W, H)
    return math.atan2(m[0] - w[0], -(m[1] - w[1]))


def match_arm(hand, pose, W, H):
    """which pose arm the hand belongs to: (side, shoulder width in px) or (None, 0)"""
    if not pose:
        return None, 0.0
    sw = _dist(_px(pose[11], W, H)[:2], _px(pose[12], W, H)[:2])
    if sw < 20:
        return None, 0.0
    hw = _px(hand[0], W, H)[:2]
    best, best_d = None, 0.9 * sw
    for side, (s, e, w) in POSE_ARMS.items():
        vis = pose[w][3] if len(pose[w]) > 3 else 1.0
        d = _dist(_px(pose[w], W, H)[:2], hw)
        if vis > 0.3 and d < best_d:
            best, best_d = side, d
    return best, sw


class ArmTracker:
    def __init__(self):
        self.f_pos = [OneEuro(1.0, 6.0) for _ in range(3)]
        self.f_roll = OneEuro(1.0, 1.0)
        self.f_close = OneEuro(2.0, 0.0)
        self.source = None
        self.side = None

    def reset(self):
        for f in self.f_pos + [self.f_roll, self.f_close]:
            f.reset()

    def update(self, hand, pose, pose_world, W, H, t):
        """hand: 21 (x, y, z) or None; pose: 33 (x, y, z, visibility) or None; pose_world: 33 (x, y, z)
        in metres or None. Returns a dict (tracked, pos, roll, closure, source, side, arm_px)."""
        if not hand:
            self.reset()
            return dict(tracked=False)
        side, sw = match_arm(hand, pose, W, H)
        hw = _px(hand[0], W, H)
        palm = max(_dist(_px(hand[0], W, H), _px(hand[9], W, H)), 1.0)     # 3D: hardly changes as the hand turns
        palm_depth = 0.45 * math.log(palm / 100.0)          # the hand looks bigger as it comes closer
        if side is not None:
            s, e, w = POSE_ARMS[side]
            sp = _px(pose[s], W, H)
            k = SHOULDER_WIDTH / sw
            right, up = (hw[0] - sp[0]) * k, -(hw[1] - sp[1]) * k
            # towards the camera: the pose model's depth of the wrist (in metres, but noisy for an arm
            # pointing at the camera) averaged with the hand's apparent size
            fwd = 0.5 * palm_depth + (0.5 * -(pose_world[w][2] - pose_world[s][2]) if pose_world else 0.5 * palm_depth)
            source = "pose"
            arm_px = [tuple(int(v) for v in _px(pose[i], W, H)[:2]) for i in (s, e)] + [tuple(int(v) for v in hw[:2])]
        else:
            k = PALM_LENGTH / palm
            right, up = (hw[0] - W / 2) * k, -(hw[1] - H / 2) * k
            fwd = palm_depth
            source = "hand"
            arm_px = []
        if source != self.source:
            self.reset()
            self.source = source
        self.side = side
        pos = [f(v, t) for f, v in zip(self.f_pos, (right, up, fwd))]
        return dict(tracked=True, pos=pos, roll=self.f_roll(hand_roll(hand, W, H), t),
                    closure=self.f_close(hand_closure(hand, W, H), t), source=source, side=side, arm_px=arm_px)
