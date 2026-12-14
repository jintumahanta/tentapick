"""
The same trials as trial_runner, without ROS or Gazebo: a kinematic fake robot, ray-cast depth images,
the real perception, planner and pick-and-place code. Good for checking a change in seconds.

  ros2 run tentapick offline_trials -- --trials 10 --objects 4
  python3 -m tentapick.offline_trials --trials 10           (from the package folder, no ROS needed)
"""
import argparse
import json
import time
import numpy as np

from .kinematics import Robot
from .scene import Scene
from .collision import CollisionModel
from .planner import Planner
from .tasks import Sorter
from .fakesim import FakeIO, score
from .objects import random_objects


def run(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=5)
    ap.add_argument("--objects", type=int, default=4)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args(argv)
    R, S = Robot(), Scene()
    cm = CollisionModel(R, S)
    rows, times = [], []
    for t in range(a.trials):
        rng = np.random.default_rng(a.seed + t)
        objs = random_objects(S, rng, a.objects)
        io = FakeIO(R, S, objs, log=print if a.verbose else (lambda s: None))
        so = Sorter(R, S, cm, Planner(R, cm, seed=a.seed + t), io)
        so.home()
        t0 = time.time()
        rep = so.sort_all()
        times.append(time.time() - t0)
        res = score(S, io.objects)
        for r, o in zip(res, objs):
            seen = [m for m in rep["moves"] if np.linalg.norm(np.array(m["at"][:2]) - o["pos"][:2]) < 0.05]
            r["called"] = seen[0]["shape"] if seen else "not seen"
        rows += res
        print("trial %d: %d/%d on the right shelf (%.0f s of computing)" % (t, sum(r["ok"] for r in res), len(res), times[-1]))
    summ = dict(objects=len(rows), placement_success=float(np.mean([r["ok"] for r in rows])),
                classification_accuracy=float(np.mean([r["called"] == r["shape"] for r in rows])),
                by_shape={sh: float(np.mean([r["ok"] for r in rows if r["shape"] == sh])) for sh in sorted({r["shape"] for r in rows})})
    print(json.dumps(summ, indent=2))
    return summ


def main(argv=None):
    """console entry point: exit code 0 when every object ended on the right shelf"""
    return 0 if run(argv)["placement_success"] == 1.0 else 1


if __name__ == "__main__":
    main()
