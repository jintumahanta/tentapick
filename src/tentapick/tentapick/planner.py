"""
Motion planning in joint space.

plan(q0, q1):  straight line if it is free, otherwise RRT-Connect, then shortcutting.
cartesian(q0, path of tool poses): straight-line tool moves (approach / retreat) through the IK,
                                    staying on the same IK branch.
timing(path):  trapezoidal timing with the joint speed limits (scaled), for a JointTrajectory.
"""
import collections
import functools
import math
import numpy as np

W = np.array([1.5, 1.5, 1.2, 0.8, 0.8, 0.5])          # joint weights for distances


@functools.lru_cache(maxsize=512)
def _halving_order(n):
    """the fractions k/n, k = 1..n, end first and then by repeated halving"""
    if n <= 0:
        return ()
    out, todo = [n], collections.deque([(0, n)])
    while todo:
        lo, hi = todo.popleft()
        if hi - lo >= 2:
            m = (lo + hi) // 2
            out.append(m)
            todo.append((lo, m))
            todo.append((m, hi))
    return tuple(k / n for k in out)


class PlanStopped(Exception):
    """raised inside a planning run when should_stop() says the user pressed stop"""


class Planner:
    def __init__(self, robot, collision, seed=0):
        self.robot = robot
        self.cm = collision
        self.rng = np.random.default_rng(seed)
        self.res = math.radians(2.0)                    # edge check resolution

    # ---------------------------------------------------------------- checks
    def free(self, q, ctx):
        return not self.cm.in_collision(q, **ctx)

    def edge_free(self, a, b, ctx):
        """every point of the straight joint-space edge a -> b is free (checked every self.res). The
        points are checked end first, then by halving (middle, quarters, ...): a blocked edge is
        usually found blocked after a few checks instead of after walking up to the obstacle."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = int(np.ceil(np.max(np.abs(b - a)) / self.res))
        for t in _halving_order(n):
            if not self.free(a + t * (b - a), ctx):
                return False
        return True

    # ---------------------------------------------------------------- RRT-Connect
    def plan(self, q0, q1, ctx=None, max_iter=4000, step=math.radians(12)):
        ctx = ctx or {}
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        if not self.free(q1, ctx):
            return None
        if not self.free(q0, ctx):                      # stuck against something: back out first
            esc = self.escape(q0, ctx)
            if esc is None:
                return None
            rest = self.plan(esc[-1], q1, ctx, max_iter, step)
            return None if rest is None else esc + rest[1:]
        if self.edge_free(q0, q1, ctx):
            return [q0, q1]
        lo, hi = self.robot.lo, self.robot.hi
        Ta, Tb = [q0], [q1]
        Pa, Pb = [-1], [-1]

        def nearest(T, q):
            D = np.sum(W * np.abs(np.array(T) - q), axis=1)
            return int(np.argmin(D))

        def extend(T, P, q):
            i = nearest(T, q)
            d = q - T[i]
            n = np.max(np.abs(d))
            new = q if n <= step else T[i] + d * (step / n)
            if self.edge_free(T[i], new, ctx):
                T.append(new)
                P.append(i)
                return len(T) - 1, np.allclose(new, q)
            return None, False

        for it in range(max_iter):
            if it % 20 == 0 and getattr(self, "should_stop", None) and self.should_stop():
                raise PlanStopped()                      # stop pressed: do not finish a plan nobody wants
            qr = self.rng.uniform(lo, hi) if self.rng.random() > 0.1 else (Tb[0] if len(Ta) else q1)
            ia, _ = extend(Ta, Pa, qr)
            if ia is not None:
                target = Ta[ia]
                while True:                              # connect the other tree greedily
                    ib, reached = extend(Tb, Pb, target)
                    if ib is None:
                        break
                    if reached:
                        pa = self._trace(Ta, Pa, ia)
                        pb = self._trace(Tb, Pb, ib)
                        path = pa + pb[::-1]
                        if not np.allclose(path[0], q0):
                            path = path[::-1]
                        return self.shortcut(path, ctx)
            Ta, Tb, Pa, Pb = Tb, Ta, Pb, Pa
        return None

    def escape(self, q0, ctx):
        """the start touches something (e.g. after a missed grasp): move the tool straight back along its
        axis, then straight up, without checking, until the arm is free"""
        T = self.robot.fk(q0, "cup_tcp")
        p0, Rm = T[:3, 3], T[:3, :3]
        path, q = [np.asarray(q0, float)], np.asarray(q0, float)
        for d in np.arange(0.01, 0.16, 0.01):
            p = p0 - Rm[:, 0] * min(d, 0.08) + np.array([0, 0, max(0.0, d - 0.08)])
            qn = self.robot.ik(p, Rm, "cup_tcp", q_ref=q)
            if qn is None or np.max(np.abs(qn - q)) > math.radians(15):
                return None
            path.append(qn)
            q = qn
            if self.free(q, ctx):
                return path
        return None

    @staticmethod
    def _trace(T, P, i):
        out = []
        while i != -1:
            out.append(T[i])
            i = P[i]
        return out[::-1]

    def shortcut(self, path, ctx, tries=60):
        path = [np.asarray(p) for p in path]
        for _ in range(tries):
            if len(path) < 3:
                break
            i, j = sorted(self.rng.choice(len(path), 2, replace=False))
            if j - i < 2:
                continue
            if self.edge_free(path[i], path[j], ctx):
                path = path[:i + 1] + path[j:]
        return path

    # ---------------------------------------------------------------- straight tool moves
    def cartesian(self, q0, poses, tool="cup_tcp", ctx=None, max_jump=math.radians(15)):
        """poses: list of (p, R). Returns joint path or None. Uses the IK solution closest to the
        previous step, so the arm stays on one branch; refuses jumps (wrist flips)."""
        ctx = ctx or {}
        path, q = [np.asarray(q0, float)], np.asarray(q0, float)
        for p, Rm in poses:
            qn = self.robot.ik(p, Rm, tool, q_ref=q)
            if qn is None or np.max(np.abs(qn - q)) > max_jump or not self.free(qn, ctx):
                return None
            path.append(qn)
            q = qn
        return path

    @staticmethod
    def line(p0, p1, R, step=0.01):
        n = max(1, int(np.ceil(np.linalg.norm(np.asarray(p1) - np.asarray(p0)) / step)))
        return [(np.asarray(p0) + (np.asarray(p1) - np.asarray(p0)) * k / n, R) for k in range(1, n + 1)]

    # ---------------------------------------------------------------- timing
    def smooth(self, path, speed=0.6, ramp=0.4, ctx=None, max_step=math.radians(3.0)):
        """a smooth trajectory along a joint-space path: (points, times, velocities).
        The path is split so that no joint moves more than max_step between points; along it the speed
        ramps up from rest and down to rest in about `ramp` seconds, slows down where the path turns,
        and never takes a joint past `speed` x its limit. Every point gets a velocity, so the controller
        interpolates with cubic splines and the speed changes smoothly instead of jumping at each point.
        With ctx, the spline between the points is checked for collisions; if it is not free, the
        velocities are dropped (straight segments, as planned and checked)."""
        path = [np.asarray(q, float) for q in path]
        if len(path) < 2:
            return path, [0.0] * len(path), [np.zeros(6) for _ in path]
        vlim = self.robot.vmax * speed
        pts = [path[0]]
        for a, b in zip(path[:-1], path[1:]):
            n = max(1, int(np.ceil(np.max(np.abs(b - a)) / max_step)))
            pts += [a + (b - a) * k / n for k in range(1, n + 1)]
        P = np.array(pts)
        ds = np.max(np.abs(np.diff(P, axis=0)) / vlim, axis=1)        # time per step at full speed
        keep = np.concatenate([[True], ds > 1e-9])                    # drop repeated points
        P, ds = P[keep], ds[ds > 1e-9]
        if len(P) < 2:
            return [P[0]], [0.0], [np.zeros(6)]
        s = np.concatenate([[0.0], np.cumsum(ds)])
        # speed cap: 1 on straight stretches, lower where the path turns (turn angle between steps)
        cap = np.ones(len(P))
        cap[0] = cap[-1] = 0.0
        d = np.diff(P, axis=0) / vlim
        for i in range(1, len(P) - 1):
            u, w = d[i - 1], d[i]
            c = float(u @ w / (np.linalg.norm(u) * np.linalg.norm(w) + 1e-12))
            cap[i] = max(0.2, min(1.0, 0.5 * (1.0 + c) ** 2))       # 1 straight, 0.5 at 45 deg, 0.2 sharp
        acc = 1.0 / ramp                                              # full speed reached in `ramp` s
        sig = cap.copy()
        for i in range(1, len(P)):                                    # accelerate no faster than acc ...
            sig[i] = min(sig[i], math.sqrt(sig[i - 1] ** 2 + 2 * acc * ds[i - 1]))
        for i in range(len(P) - 2, -1, -1):                           # ... and brake no harder
            sig[i] = min(sig[i], math.sqrt(sig[i + 1] ** 2 + 2 * acc * ds[i]))
        t = np.concatenate([[0.0], np.cumsum(2 * ds / np.maximum(sig[:-1] + sig[1:], 1e-9))])
        tang = np.zeros_like(P)                                       # dq/ds, central differences
        tang[1:-1] = (P[2:] - P[:-2]) / (s[2:] - s[:-2])[:, None]
        V = tang * sig[:, None]
        if ctx is not None:
            for i in range(len(P) - 1):                               # the spline half-way between points
                h = t[i + 1] - t[i]
                mid = 0.5 * (P[i] + P[i + 1]) + 0.125 * h * (V[i] - V[i + 1])
                if not self.free(mid, ctx):
                    V = np.zeros_like(P)
                    break
        return list(P), [float(x) for x in t], list(V)

    def timing(self, path, speed=0.6, accel_time=0.3):
        """times (s) for each waypoint: each segment takes the time its slowest joint needs at
        `speed` x the joint limit, plus a ramp at the start and end of the whole move"""
        vmax = self.robot.vmax * speed
        t = [0.0]
        for a, b in zip(path[:-1], path[1:]):
            dt = float(np.max(np.abs(np.asarray(b) - np.asarray(a)) / vmax))
            t.append(t[-1] + max(dt, 0.02))
        if len(t) > 1:
            t = [ti + accel_time * min(1.0, i) for i, ti in enumerate(t)]
            t[-1] += accel_time
        return t
