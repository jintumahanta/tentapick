"""
Smallest gap between the five fingers for given finger joint angles, from the finger meshes (the
collision meshes of f1_1 .. f5_3, sampled every 1.5 mm). Used by the tests and by follow_check.py.

  python3 finger_gap.py            prints the gap along the closing schedule
"""
import os
import re
import struct
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "tentapick"))
_CACHE = {}


def _load_stl(path):
    b = open(path, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]), count=n)
    return a["v"].reshape(-1, 3, 3).astype(float)


def _sample(tris, step=0.0015, rng=np.random.default_rng(0)):
    pts = [tris.reshape(-1, 3)]
    for a, b, c in tris:
        k = int(0.5 * np.linalg.norm(np.cross(b - a, c - a)) / step ** 2) + 1
        if k > 1:
            r = rng.random((k, 2))
            m = r.sum(1) > 1
            r[m] = 1 - r[m]
            pts.append(a + r[:, :1] * (b - a) + r[:, 1:] * (c - a))
    return np.vstack(pts)


def finger_points(robot):
    if "pts" not in _CACHE:
        share = robot.share
        urdf = open(os.path.join(share, "urdf", "tentapick.urdf.xacro")).read()
        pts = {}
        for f in range(1, 6):
            for s in range(1, 4):
                name = "f%d_%d" % (f, s)
                blk = re.search(r'<link name="%s">(.*?)</link>' % name, urdf, re.S).group(1)
                files = set(re.findall(r'filename="package://tentapick_description/(meshes/[^"]+)"', blk))
                pts[name] = (f, np.vstack([_sample(_load_stl(os.path.join(share, fn))) for fn in files]))
        _CACHE["pts"] = pts
    return _CACHE["pts"]


def min_gap_mm(robot, q_fingers):
    """smallest distance (mm) between two different fingers, any pose of the arm (the hand is rigid)"""
    T = robot.fk_all(np.zeros(6), np.asarray(q_fingers, float))
    per = {}
    for name, (f, P) in finger_points(robot).items():
        M = T[name]
        per.setdefault(f, []).append(P @ M[:3, :3].T + M[:3, 3])
    per = {f: np.vstack(v) for f, v in per.items()}
    best = np.inf
    for f in range(1, 6):
        tree = cKDTree(per[f])
        for g in range(f + 1, 6):
            best = min(best, float(tree.query(per[g], k=1)[0].min()))
    return 1000.0 * best


if __name__ == "__main__":
    from tentapick.kinematics import Robot
    from tentapick.hand import closure_to_fingers, finger_angles_deg
    R = Robot()
    for c in np.arange(0.0, 1.001, 0.1):
        print("closure %.1f  angles %s deg  smallest gap %.1f mm" % (c, np.round(finger_angles_deg(c), 0), min_gap_mm(R, closure_to_fingers(c))))
