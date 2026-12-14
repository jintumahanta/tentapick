"""
trial_runner: repeated, scored sorting trials in the Gazebo lab (the simulation must be running).

  ros2 run tentapick trial_runner --ros-args -p trials:=5 -p objects:=4 -p seed:=1

Each trial:
  1. the arm goes home and the brain forgets the last trial
  2. the lab is prepared (LabClient): old objects removed, N random objects spawned in the pick area at
     explicit poses, their grasp locks released, every object checked to be where it was put. A trial
     whose setup fails is reported and not scored: it says nothing about the robot.
  3. the brain is told which objects exist (ground truth, used only by the simulated grasp lock) and runs
     auto mode: scan, pick, place, repeat
  4. every object's final position comes from Gazebo and is scored: is it on the shelf for its true shape?
     The brain's report says what it took each object for (classification).

Results: ~/tentapick_trials/<date-time>/results.csv (one row per object) and summary.json.
"""
import csv
import json
import os
import time
from datetime import datetime

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String

from .lab import LabClient
from .objects import random_objects
from .scene import Scene
from .worldgen import MAX_OBJECTS


class Trials(Node):
    def __init__(self):
        super().__init__("tentapick_trials")
        self.declare_parameter("trials", 5)
        self.declare_parameter("objects", 4)
        self.declare_parameter("seed", 1)
        self.declare_parameter("timeout", 3600.0)          # s (wall) per trial, a safety net only
        self.S = Scene()
        self.lab = LabClient(self, self.S.world_name)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_cmd = self.create_publisher(String, "/tentapick/cmd", 10)
        self.pub_objs = self.create_publisher(String, "/tentapick/objects", latched)
        self.status, self.report = {}, None
        self.create_subscription(String, "/tentapick/status", lambda m: setattr(self, "status", json.loads(m.data)), 10)
        self.create_subscription(String, "/tentapick/report", lambda m: setattr(self, "report", json.loads(m.data)), latched)

    # ------------------------------------------------------------------ helpers
    def wait(self, secs, cond=lambda: False):
        return self.lab.spin(secs, cond)

    def cmd(self, **c):
        self.pub_cmd.publish(String(data=json.dumps(c)))

    def wait_idle(self, timeout):
        self.wait(1.0)
        return self.wait(timeout, lambda: self.status.get("state") == "idle")

    def tell_brain(self, objs):
        self.pub_objs.publish(String(data=json.dumps([dict(name=o["name"], shape=o["shape"], size=[float(v) for v in o["size"]],
                                                           pos=[float(v) for v in o["pos"]]) for o in objs])))

    def preflight(self):
        """one simulation, the brain and the lab services must be there"""
        log = self.get_logger()
        self.wait(2.0)                                           # let ROS discovery fill the graph
        names = [nm for nm, ns in self.get_node_names_and_namespaces()]
        dup = [k for k in ("controller_manager", "tentapick_brain", "ros_gz_bridge") if names.count(k) > 1]
        if dup:
            log.error("more than one %s running (left over from an earlier run?): run 'ros2 run tentapick check_sim'"
                      % ", ".join(dup))
            return False
        log.info("waiting for tentapick_brain ...")
        if not self.wait(60, lambda: bool(self.status)):
            log.error("no /tentapick/status: is the simulation running (ros2 launch tentapick sim.launch.py)?")
            return False
        if not self.lab.services_ready(30):
            log.error("Gazebo's create / remove services for world '%s' cannot be reached: run "
                      "'ros2 run tentapick check_sim'" % self.S.world_name)
            return False
        log.info("objects are spawned via %s" % self.lab.backend_text())
        return True

    # ------------------------------------------------------------------ the trials
    def run(self):
        n_trials = self.get_parameter("trials").value
        n_obj = min(self.get_parameter("objects").value, MAX_OBJECTS)
        rng = np.random.default_rng(self.get_parameter("seed").value)
        out_dir = os.path.expanduser("~/tentapick_trials/%s" % datetime.now().strftime("%Y%m%d-%H%M%S"))
        os.makedirs(out_dir, exist_ok=True)
        log = self.get_logger()
        if not self.preflight():
            return
        rows = []
        for trial in range(n_trials):
            self.cmd(cmd="home")
            self.wait_idle(120)
            self.cmd(cmd="reset")
            objs = random_objects(self.S, rng, n_obj)
            problems = self.lab.prepare(objs)
            if problems:
                log.error("trial %d: SETUP PROBLEM, not scored: %s" % (trial, "; ".join(problems)))
                rows += [dict(trial=trial, object=o["name"], shape=o["shape"], called="", class_ok=False, want="", ended_on="",
                              placed_ok=False, attempts=0, trial_seconds=0.0, finished=False, setup_ok=False,
                              setup_note="; ".join(problems)) for o in objs]
                self.write(out_dir, rows)
                continue
            log.info("trial %d: %d objects in place (%s)%s" % (trial, len(objs), ", ".join("%s %s" % (o["name"], o["shape"]) for o in objs),
                                                                "; only %d of %d fit in the pick area with this layout" % (len(objs), n_obj)
                                                                if len(objs) < n_obj else ""))
            start = {o["name"]: self.lab.poses[o["name"]].copy() for o in objs}
            self.tell_brain(objs)
            self.report = None
            t0 = time.time()
            self.cmd(cmd="auto")
            finished = self.wait_idle(self.get_parameter("timeout").value)
            secs = time.time() - t0
            self.wait(2.0, lambda: self.report is not None)
            self.wait(1.0)                                       # latest poses
            moves = (self.report or {}).get("moves", [])
            for o in objs:
                p_end = self.lab.poses.get(o["name"], start[o["name"]])
                got, want = self.S.where(p_end), self.S.rules[o["shape"]]
                seen = [m for m in moves if np.linalg.norm(np.array(m["at"][:2]) - start[o["name"]][:2]) < 0.05]
                called = seen[0]["shape"] if seen else "not seen"
                rows.append(dict(trial=trial, object=o["name"], shape=o["shape"], called=called, class_ok=called == o["shape"],
                                 want=want, ended_on=got, placed_ok=got == want, attempts=len(seen),
                                 trial_seconds=round(secs, 1), finished=finished, setup_ok=True, setup_note=""))
            ok = sum(r["placed_ok"] for r in rows if r["trial"] == trial)
            log.info("trial %d: %d/%d objects on the right shelf, %.0f s" % (trial, ok, len(objs), secs))
            self.write(out_dir, rows)
        self.cmd(cmd="home")
        self.write(out_dir, rows, final=True)

    def write(self, out_dir, rows, final=False):
        if not rows:
            return
        with open(os.path.join(out_dir, "results.csv"), "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)
        valid = [r for r in rows if r["setup_ok"]]
        summ = dict(objects=len(valid),
                    classification_accuracy=float(np.mean([r["class_ok"] for r in valid])) if valid else None,
                    placement_success=float(np.mean([r["placed_ok"] for r in valid])) if valid else None,
                    mean_trial_seconds=float(np.mean([r["trial_seconds"] for r in valid])) if valid else None,
                    trials_with_setup_problems=len({r["trial"] for r in rows if not r["setup_ok"]}), by_shape={})
        for sh in sorted({r["shape"] for r in valid}):
            rs = [r for r in valid if r["shape"] == sh]
            summ["by_shape"][sh] = dict(n=len(rs), classified=float(np.mean([r["class_ok"] for r in rs])),
                                        placed=float(np.mean([r["placed_ok"] for r in rs])))
        json.dump(summ, open(os.path.join(out_dir, "summary.json"), "w"), indent=2)
        if final:
            self.get_logger().info("RESULTS in %s\n%s" % (out_dir, json.dumps(summ, indent=2)))


def main():
    rclpy.init()
    n = Trials()
    try:
        n.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
