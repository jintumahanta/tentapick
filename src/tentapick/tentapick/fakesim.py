"""
Offline stand-in for Gazebo: a kinematic robot, objects that stay where they are put, a ray-cast
depth camera and the same grasp-lock rule as brain_node. Lets the whole pick-and-place loop
(perception -> planning -> picking -> placing -> scoring) run without ROS, for tests.
"""
import numpy as np
from .depthsim import intrinsics, render_depth
from .hand import closure_to_fingers
from .grasplock import grasp_candidate, GRIP_LOCK


class FakeIO:
    def __init__(self, robot, scene, objects, log=print):
        self.R, self.S = robot, scene
        self.objects = [dict(o) for o in objects]
        self.q = np.zeros(6)
        self.c = 0.0
        self.suck = False
        self.attached = None              # (index, object pose in link_6 frame)
        self._log = log
        cam = robot.P["camera"]
        self.W, self.H = cam["width"], cam["height"]
        self.K = intrinsics(self.W, self.H, cam["hfov_rad"])
        self.moves = 0

    def joints(self):
        return self.q.copy()

    def execute(self, path, times, vels=None):
        self.q = np.asarray(path[-1], float).copy()
        self.moves += 1
        self._carry()
        return True

    def _carry(self):
        if self.attached is None:
            return
        i, Trel = self.attached
        T6 = self.R.fk_all(self.q)["link_6"]
        To = T6 @ Trel
        self.objects[i]["pos"] = To[:3, 3]

    def hand(self, closure, wait=True):
        self.c = closure
        self._update_lock()

    def suction(self, on):
        self.suck = on
        self._update_lock()

    def _update_lock(self):
        if self.attached is None:
            i = grasp_candidate(self.R, self.q, self.c, self.suck, self.objects)
            if i is not None and (self.suck or self.c >= GRIP_LOCK):
                T6 = self.R.fk_all(self.q)["link_6"]
                To = np.eye(4)
                To[:3, 3] = self.objects[i]["pos"]
                self.attached = (i, np.linalg.inv(T6) @ To)
                self._log("[sim] grasp lock on %s" % self.objects[i]["name"])
        elif not self.suck and self.c < GRIP_LOCK:
            i, _ = self.attached
            o = self.objects[i]
            p = o["pos"]
            z0 = self.S.support_height(p[:2])
            o["pos"] = np.array([p[0], p[1], z0 + o["size"][2] / 2])     # it drops and settles
            self.attached = None
            self._log("[sim] released %s at %s (%s)" % (o["name"], np.round(o["pos"], 3), self.S.where(o["pos"])))

    def holding(self):
        return self.attached is not None

    def capture(self):
        T = self.R.fk_all(self.q, closure_to_fingers(self.c))
        from .collision import CollisionModel
        if not hasattr(self, "_cm"):
            self._cm = CollisionModel(self.R, None, margin=0.0)
        hand = ["link_6"] + ["f%d_%d" % (k, j) for k in range(1, 6) for j in range(1, 4)]
        boxes = self._cm.world_boxes(self.q, self.c, links=hand)
        objs = [o for k, o in enumerate(self.objects) if self.attached is None or k != self.attached[0]]
        if self.attached is not None:                  # the held object is seen too
            objs.append(self.objects[self.attached[0]])
        d = render_depth(T["camera_optical_frame"], self.K, self.W, self.H, self.S, objs, boxes)
        return d, self.K, T["camera_optical_frame"]

    def log(self, t):
        self._log(t)

    def stop_requested(self):
        return False


def score(scene, objects):
    """where every object ended up vs where its true shape should go"""
    rows = []
    for o in objects:
        where = scene.where(o["pos"])
        want = scene.rules[o["shape"]]
        rows.append(dict(name=o["name"], shape=o["shape"], want=want, got=where, ok=where == want))
    return rows
