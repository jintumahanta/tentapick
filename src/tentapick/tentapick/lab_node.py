"""
lab_node (simulation only, started by sim.launch.py): puts objects in the pick area on request, so the
robot can be used by hand (gesture app, commands) and not only by the trial runner.

  request  /tentapick/lab_cmd     std_msgs/String, JSON: {"cmd": "new", "objects": 4}  (optional "seed")
                                                         {"cmd": "clear"}
  answer   /tentapick/lab_status  std_msgs/String, JSON (latched): {"state": "busy" | "ready" | "error",
                                  "message": "...", "objects": ["obj_0 ball", ...], "seq": n}

Like the trial runner, it publishes the objects' true sizes and places on /tentapick/objects, which the
brain needs for the simulated grasp lock (never for seeing them: that is the camera's job).
Launch argument objects:=N puts N objects there as soon as the simulation is up (default 0).
It uses the same LabClient as the trial runner and check_sim.
"""
import json
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .lab import LabClient
from .objects import random_objects
from .scene import Scene
from .worldgen import MAX_OBJECTS


class Lab(Node):
    def __init__(self):
        super().__init__("tentapick_lab")
        self.declare_parameter("objects", 0)
        self.declare_parameter("seed", -1)
        self.S = Scene()
        self.lab = LabClient(self, self.S.world_name)
        seed = self.get_parameter("seed").value
        self.rng = np.random.default_rng(None if seed < 0 else seed)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_objs = self.create_publisher(String, "/tentapick/objects", latched)
        self.pub_status = self.create_publisher(String, "/tentapick/lab_status", latched)
        self.requests, self.seq = [], 0
        self.create_subscription(String, "/tentapick/lab_cmd", self.on_cmd, 10)
        self.brain = {}                          # the brain's newest status (start-up: objects only once it is home)
        self.create_subscription(String, "/tentapick/status", lambda m: self.brain.update(json.loads(m.data)), 10)

    def on_cmd(self, m):
        try:
            self.requests.append(json.loads(m.data))
        except ValueError:
            self.get_logger().warn("lab_cmd is not JSON: %r" % m.data)

    def status(self, state, message, objs=()):
        self.seq += 1
        self.pub_status.publish(String(data=json.dumps(dict(state=state, message=message, seq=self.seq,
                                                             objects=["%s %s" % (o["name"], o["shape"]) for o in objs]))))
        (self.get_logger().warn if state == "error" else self.get_logger().info)(message)

    def tell_brain(self, objs):
        self.pub_objs.publish(String(data=json.dumps([dict(name=o["name"], shape=o["shape"], size=[float(v) for v in o["size"]],
                                                           pos=[float(v) for v in o["pos"]]) for o in objs])))

    def do_request(self, r):
        cmd = r.get("cmd")
        if cmd == "new":
            n = max(1, min(int(r.get("objects", 4)), MAX_OBJECTS - 1))        # obj_7 is check_sim's test box
            rng = np.random.default_rng(int(r["seed"])) if "seed" in r else self.rng
            objs = random_objects(self.S, rng, n)
            self.status("busy", "placing %d objects" % len(objs), objs)
            problems = self.lab.prepare(objs)
            self.tell_brain(objs)
            if problems:
                self.status("error", "objects placed with problems: " + "; ".join(problems), objs)
            else:
                self.status("ready", "%d objects in the pick area: %s" % (len(objs), ", ".join(o["shape"] for o in objs)), objs)
        elif cmd == "clear":
            self.status("busy", "clearing the lab")
            left = self.lab.clear()
            self.tell_brain([])
            self.status("error" if left else "ready", "could not remove " + ", ".join(left) if left else "lab cleared")
        else:
            self.status("error", "unknown lab command %r (use new or clear)" % cmd)

    def run(self):
        if not self.lab.services_ready(120):
            self.status("error", "Gazebo's create / remove services cannot be reached: objects cannot be placed")
            return
        n0 = int(self.get_parameter("objects").value)
        self.status("ready", "lab ready (objects via %s)" % self.lab.backend_text())
        if n0 > 0:
            # the arm swings from its start pose to home first: objects put out before that get knocked away
            t0 = time.time()
            while rclpy.ok() and time.time() - t0 < 180.0 and not (self.brain.get("state") == "idle" and
                                                                     "at home" in self.brain.get("message", "")):
                rclpy.spin_once(self, timeout_sec=0.1)
            self.requests.append(dict(cmd="new", objects=n0))
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.requests:
                r = self.requests.pop(0)
                try:
                    self.do_request(r)
                except Exception as e:                 # keep the node alive and say what went wrong
                    self.status("error", "lab command %r failed: %s" % (r, e))


def main():
    rclpy.init()
    node = Lab()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
