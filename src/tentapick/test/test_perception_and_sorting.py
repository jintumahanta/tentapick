"""Offline end-to-end checks (no ROS): shape recognition from synthetic depth images, and one full
sorting run with the fake robot."""
import os
import sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from tentapick.kinematics import Robot  # noqa: E402
from tentapick.scene import Scene  # noqa: E402
from tentapick.collision import CollisionModel  # noqa: E402
from tentapick.planner import Planner  # noqa: E402
from tentapick.tasks import Sorter  # noqa: E402
from tentapick.fakesim import FakeIO, score  # noqa: E402
from tentapick.objects import random_objects  # noqa: E402

R, S = Robot(), Scene()
CM = CollisionModel(R, S)


def test_shapes_recognised():
    right = total = 0
    for seed in range(3):
        objs = random_objects(S, np.random.default_rng(seed), 4)
        io = FakeIO(R, S, objs, log=lambda t: None)
        dets = Sorter(R, S, CM, Planner(R, CM), io).scan("pick")
        for o in objs:
            near = [d for d in dets if np.linalg.norm(d["center"][:2] - o["pos"][:2]) < 0.03]
            total += 1
            right += bool(near) and near[0]["shape"] == o["shape"]
    assert right >= total - 1


def test_one_sorting_run():
    objs = random_objects(S, np.random.default_rng(42), 4)
    io = FakeIO(R, S, objs, log=lambda t: None)
    so = Sorter(R, S, CM, Planner(R, CM, seed=1), io)
    so.home()
    so.sort_all()
    assert sum(r["ok"] for r in score(S, io.objects)) >= 3
