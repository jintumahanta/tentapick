"""
LabClient: everything the trial runner and the self-test do to the Gazebo lab.
The ros_gz bridge (config/bridge.yaml, made by worldgen.py) turns these into Gazebo services/topics:

  spawn an object     /world/<w>/create          ros_gz_interfaces/srv/SpawnEntity  (pose always given)
  delete an object    /world/<w>/remove          ros_gz_interfaces/srv/DeleteEntity
  its world pose      /tentapick/obj_k/pose      geometry_msgs/msg/PoseStamped  (PosePublisher in its SDF)
  its grasp lock      /tentapick/obj_k/attach, /detach (std_msgs/msg/Empty); Gazebo answers "attached" /
                      "detached" on /tentapick/obj_k/state (std_msgs/msg/String)

Two ways to reach the create / remove services, chosen by services_ready():
  "ros"  the bridged ROS services above (ros_gz_bridge 1.0.17 or newer reads services from bridge.yaml)
  "gz"   the gz command line ('gz service', same Gazebo partition as sim.launch.py), for older bridges.
         The request is the same: name, SDF and the pose. TENTAPICK_LAB_BACKEND=ros|gz forces one.
Everything else (poses, grasp locks) goes through the bridged topics either way.

Why the spawn pose is always sent: Gazebo puts a spawned model at the pose in the request whenever the
request has one, and ignores the <pose> in its SDF. ros_gz_sim's 'create' tool always sends one (0 0 0
unless -x -y -z are given), which put every object inside the robot base.

Why objects must be released after spawning: each object carries a DetachableJoint (the simulated grasp
lock, objects.py). Gazebo's DetachableJoint attaches as soon as the model appears, so a new object is
locked to the hand until it is detached.

Why spawn and remove wait for the object's pose messages: Gazebo answers a create / remove request as
soon as it has queued it, and carries it out later. A new object with the name of one that is still
being removed is refused ("already exists"). So an object counts as gone when its pose messages stop,
and as spawned when they start.

The client is used from single-threaded nodes that spin with rclpy.spin_once, so its calls spin the node
themselves while they wait.
"""
import json
import math
import os
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty, String

try:
    from ros_gz_interfaces.msg import Entity
    from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
except ImportError:                 # ros_gz older than 1.0.11 has no such services: the gz command line is used
    Entity = DeleteEntity = SpawnEntity = None

from .objects import object_sdf
from .worldgen import MAX_OBJECTS

SPAWN_LIFT = 0.002          # objects appear this far above their support and settle onto it
QUIET = 1.0                 # s without pose messages: the object is gone (poses come at 20 Hz sim time)
BACKEND_ENV = "TENTAPICK_LAB_BACKEND"


def obj_name(k):
    return "obj_%d" % k


def gz_env():
    """the environment of sim.launch.py's Gazebo: same partition, loopback only"""
    env = dict(os.environ)
    env.setdefault("GZ_PARTITION", "tentapick")
    env.setdefault("GZ_IP", "127.0.0.1")
    return env


def gz_cli(args, timeout):
    """run the gz command line; its output, or None if it could not be run"""
    try:
        return subprocess.run(["gz"] + list(args), capture_output=True, text=True, timeout=timeout, env=gz_env()).stdout
    except (OSError, subprocess.SubprocessError):
        return None


class LabClient:
    def __init__(self, node, world):
        self.node, self.world = node, world
        self.backend = None                 # "ros" or "gz", chosen by services_ready()
        self.spawn_cli = node.create_client(SpawnEntity, self._svc("create")) if SpawnEntity else None
        self.remove_cli = node.create_client(DeleteEntity, self._svc("remove")) if DeleteEntity else None
        self.poses = {}                     # name -> np.array([x, y, z]), latest from Gazebo
        self.pose_t = {}                    # name -> wall time of the latest pose message
        self.state = {}                     # name -> (time received, "attached" | "detached")
        self.pub_attach, self.pub_detach = {}, {}
        for k in range(MAX_OBJECTS):
            n = obj_name(k)
            node.create_subscription(PoseStamped, "/tentapick/%s/pose" % n, lambda m, n=n: self._on_pose(n, m), 10)
            node.create_subscription(String, "/tentapick/%s/state" % n,
                                     lambda m, n=n: self.state.__setitem__(n, (time.time(), m.data)), 10)
            self.pub_attach[n] = node.create_publisher(Empty, "/tentapick/%s/attach" % n, 10)
            self.pub_detach[n] = node.create_publisher(Empty, "/tentapick/%s/detach" % n, 10)

    # ------------------------------------------------------------------ plumbing
    def _svc(self, what):
        return "/world/%s/%s" % (self.world, what)

    def _on_pose(self, name, m):
        p = m.pose.position
        self.poses[name] = np.array([p.x, p.y, p.z])
        self.pose_t[name] = time.time()

    def _alive(self, name, since=None):
        """pose messages arrive for this object (since a given time, or within the last QUIET s)"""
        t = self.pose_t.get(name, 0.0)
        return t > since if since is not None else time.time() - t < QUIET

    def spin(self, secs, cond=lambda: False):
        """spin the node for up to secs; True as soon as cond() holds"""
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if cond():
                return True
        return cond()

    def _call(self, cli, req, timeout):
        fut = cli.call_async(req)
        if not self.spin(timeout, fut.done):
            return None
        return fut.result()

    def services_ready(self, timeout=20.0):
        """find a way to create and remove objects: the bridged ROS services, else the gz command line.
        Sets self.backend; False if neither answers."""
        want = os.environ.get(BACKEND_ENV, "").strip().lower()
        if want != "gz" and self.spawn_cli is not None:
            t0 = time.time()
            limit = timeout if want == "ros" else min(timeout, 8.0)
            while time.time() - t0 < limit:
                if self.spawn_cli.service_is_ready() and self.remove_cli.service_is_ready():
                    self.backend = "ros"
                    return True
                self.spin(0.25)
        if want == "ros":
            return False
        t0 = time.time()
        while time.time() - t0 < timeout:
            out = gz_cli(["service", "-l"], 20)
            if out is None:
                return False                                     # no gz command line
            if self._svc("create") in out.split() and self._svc("remove") in out.split():
                self.backend = "gz"
                return True
            self.spin(1.0)
        return False

    def backend_text(self):
        return {"ros": "ROS services through the bridge", "gz": "gz command line"}.get(self.backend, "none")

    def _create(self, o, timeout):
        """ask Gazebo to create object o at its pose: True accepted, False refused, None no answer"""
        x, y, z = float(o["pos"][0]), float(o["pos"][1]), float(o["pos"][2]) + SPAWN_LIFT
        qz, qw = math.sin(float(o["yaw"]) / 2), math.cos(float(o["yaw"]) / 2)
        if self.backend == "gz" or self.spawn_cli is None:
            req = ('name: "%s" allow_renaming: false relative_to: "world" sdf: %s '
                   'pose { position { x: %.6f y: %.6f z: %.6f } orientation { x: 0 y: 0 z: %.9f w: %.9f } }'
                   % (o["name"], json.dumps(object_sdf(o)), x, y, z, qz, qw))
            out = gz_cli(["service", "-s", self._svc("create"), "--reqtype", "gz.msgs.EntityFactory", "--reptype",
                          "gz.msgs.Boolean", "--timeout", str(int(timeout * 1000)), "--req", req], timeout + 10)
            return None if out is None or "data:" not in out else "data: true" in out
        req = SpawnEntity.Request()
        ef = req.entity_factory
        ef.name = o["name"]
        ef.allow_renaming = False
        ef.sdf = object_sdf(o)
        ef.relative_to = "world"
        ef.pose.position.x, ef.pose.position.y, ef.pose.position.z = x, y, z
        ef.pose.orientation.z, ef.pose.orientation.w = qz, qw
        res = self._call(self.spawn_cli, req, timeout)
        return None if res is None else bool(res.success)

    def _delete(self, name):
        """ask Gazebo to remove a model (one that does not exist is fine)"""
        if self.backend == "gz" or self.remove_cli is None:
            gz_cli(["service", "-s", self._svc("remove"), "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
                    "--timeout", "5000", "--req", 'name: "%s" type: MODEL' % name], 15)
            return
        req = DeleteEntity.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        self._call(self.remove_cli, req, 5.0)

    # ------------------------------------------------------------------ objects
    def spawn(self, o, timeout=20.0):
        """spawn one object at its pose (o: name, shape, size, pos, yaw, mass, color). Returns (ok, text)."""
        n = o["name"]
        if self._alive(n):                               # an object of that name is still there
            self.remove_all([n])
        why = ""
        for attempt in range(3):
            self.state.pop(n, None)
            t_req = time.time()
            ok = self._create(o, timeout)
            if ok is None:
                why = "no answer from %s (%s) within %.0f s" % (self._svc("create"), self.backend_text(), timeout)
                continue
            if not ok:
                why = "Gazebo refused to create %s" % n
                continue
            # accepted; it exists once its pose messages start
            if self.spin(8.0, lambda: self._alive(n, since=t_req)):
                return True, ""
            why = "%s accepted but never appeared (an old object of that name was still there?)" % n
            self.remove_all([n], force=True)
        return False, why

    def remove_all(self, names, timeout=10.0, force=False):
        """remove those of these objects that exist (their pose messages arrive; force: all of them) and
        wait until they are really gone. Returns the names still there after the timeout."""
        names = [n for n in names if force or self._alive(n)]
        if not names:
            return []
        for n in names:
            self._delete(n)
        t0 = time.time()
        self.spin(timeout, lambda: time.time() - t0 > QUIET and not any(self._alive(n) for n in names))
        left = [n for n in names if self._alive(n)]
        for n in names:
            if n not in left:
                self.poses.pop(n, None)
                self.state.pop(n, None)
        return left

    def remove(self, name):
        return not self.remove_all([name])

    def clear(self):
        """remove every lab object (obj_0 .. obj_7) and wait until they are gone"""
        self.spin(0.3)                                   # the latest pose messages: which objects exist
        return self.remove_all([obj_name(k) for k in range(MAX_OBJECTS)])

    def release(self, names, timeout=4.0):
        """free the grasp locks of new objects and wait until Gazebo itself confirms "detached".
        Returns the names it could not confirm."""
        def confirmed(n, since):
            t, st = self.state.get(n, (0.0, ""))
            return st == "detached" and t >= since
        t0 = time.time()
        pending = list(names)
        while pending and time.time() - t0 < timeout:
            for n in pending:
                self.pub_detach[n].publish(Empty())
            self.spin(0.4, lambda: all(confirmed(n, t0) for n in pending))
            pending = [n for n in pending if not confirmed(n, t0)]
        # a "detached" answer is missed if it came before the bridge had connected: attach and detach
        # again (the arm is standing still, nothing moves), which always produces a fresh answer
        for _ in range(3):
            if not pending:
                break
            t1 = time.time()
            for n in pending:
                self.pub_attach[n].publish(Empty())
            self.spin(0.6)
            for n in pending:
                self.pub_detach[n].publish(Empty())
            self.spin(1.0, lambda: all(confirmed(n, t1) for n in pending))
            pending = [n for n in pending if not confirmed(n, t1)]
        return pending

    def misplaced(self, objs, tol=0.03, wait=1.5):
        """objects that are not where they were spawned (or have no pose): list of text lines"""
        self.spin(wait)
        self.spin(5.0, lambda: all(o["name"] in self.poses for o in objs))
        bad = []
        for o in objs:
            p = self.poses.get(o["name"])
            if p is None:
                bad.append("%s: no pose from Gazebo" % o["name"])
            elif np.linalg.norm(p - o["pos"]) > tol:
                bad.append("%s at (%.3f, %.3f, %.3f) instead of (%.3f, %.3f, %.3f)" % ((o["name"],) + tuple(p) + tuple(o["pos"])))
        return bad

    def prepare(self, objs):
        """a fresh lab: remove old objects, spawn these, free their grasp locks, check they are in place.
        Returns a list of problems (empty = ready)."""
        problems = ["%s from the last trial could not be removed" % n for n in self.clear()]
        for o in objs:
            ok, why = self.spawn(o)
            if not ok:
                problems.append("%s not spawned: %s" % (o["name"], why))
        spawned = [o for o in objs if not any(p.startswith(o["name"] + " ") for p in problems)]
        problems += ["%s: grasp lock release not confirmed by Gazebo" % n for n in self.release([o["name"] for o in spawned])]
        problems += self.misplaced(spawned)
        return problems
