"""GzIO: the brain's IO interface (what FakeIO and the ROS brain node provide) implemented directly on a
running REAL Gazebo through gz-transport, without ROS. run_sort.py uses it to run the real Sorter
(perception, planning, grasping, placing) in real Gazebo physics and rendering.

Joints: one JointPositionController per joint in velocity mode (what gz_ros2_control's position
interface does), setpoints streamed along the planned path in SIM time.
"""
import time, threading
import numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.model_pb2 import Model
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.double_pb2 import Double
from gz.msgs10.clock_pb2 import Clock

from tentapick.grasplock import grasp_candidate, GRIP_LOCK
from tentapick.hand import closure_to_fingers

W = "pick_lab"


class GzIO:
    def __init__(self, robot, scene, names, log=print):
        self.R, self.S, self._log = robot, scene, log
        self.node = Node()
        self.lock = threading.Lock()
        self.js, self.sim_t, self.depth, self.K = None, 0.0, None, None
        self.poses, self.state = {}, {}
        self.names = list(names)
        self.c, self.suck, self.held = 0.0, False, None
        self.sizes, self.shapes = {}, {}
        self.joint_names = robot.arm_joints + robot.finger_joints
        self.pub = {j: self.node.advertise("/direct/cmd/%s" % j, Double) for j in self.joint_names}
        self.node.subscribe(Model, "/world/%s/model/tentapick/joint_state" % W, self._on_js)
        self.node.subscribe(Clock, "/world/%s/clock" % W, self._on_clock)
        self.node.subscribe(Image, "wrist_camera/depth_image", self._on_depth)
        self.node.subscribe(CameraInfo, "wrist_camera/camera_info", self._on_info)
        self.att = {}
        for n in self.names:
            self.node.subscribe(Pose, "/tentapick/%s/pose" % n, lambda m, n=n: self._on_pose(n, m))
            self.node.subscribe(StringMsg, "/tentapick/%s/state" % n, lambda m, n=n: self.state.__setitem__(n, (time.time(), m.data)))
            self.att[n] = (self.node.advertise("/tentapick/%s/attach" % n, Empty), self.node.advertise("/tentapick/%s/detach" % n, Empty))
        self.q_cmd = None
        self.moves = 0
        time.sleep(1.0)

    # ------------------------------------------------------------ callbacks
    def _on_js(self, m):
        d = {j.name: j.axis1.position for j in m.joint}
        with self.lock:
            self.js = d

    def _on_clock(self, m):
        self.sim_t = m.sim.sec + 1e-9 * m.sim.nsec

    def _on_depth(self, m):
        d = np.frombuffer(m.data, np.float32).reshape(m.height, m.width).copy()
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nsec
        self.depth = (t, d)

    def _on_info(self, m):
        k = list(m.intrinsics.k)
        if len(k) == 9:
            self.K = np.array(k).reshape(3, 3)

    def _on_pose(self, n, m):
        self.poses[n] = np.array([m.position.x, m.position.y, m.position.z])

    # ------------------------------------------------------------ helpers
    def wait_ready(self, timeout=30):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.js is not None and self.sim_t > 0:
                return True
            time.sleep(0.1)
        raise RuntimeError("no joint states / clock from Gazebo")

    def q_all(self):
        with self.lock:
            d = dict(self.js)
        return np.array([d[j] for j in self.joint_names])

    def send(self, q_arm, q_fingers):
        for j, v in zip(self.joint_names, list(q_arm) + list(q_fingers)):
            self.pub[j].publish(Double(data=float(v)))

    def sleep_sim(self, secs):
        t0 = self.sim_t
        w0 = time.time()
        while self.sim_t - t0 < secs and time.time() - w0 < 60:
            time.sleep(0.01)

    # ------------------------------------------------------------ IO interface
    def joints(self):
        return self.q_all()[:6]

    def execute(self, path, times, vels=None):
        path = np.asarray(path, float)
        times = np.asarray(times, float)
        qf = closure_to_fingers(self.c)
        t0 = self.sim_t
        while True:
            t = self.sim_t - t0
            if t >= times[-1]:
                break
            i = int(np.searchsorted(times, t, side="right"))
            i = min(max(i, 1), len(times) - 1)
            a = (t - times[i - 1]) / max(times[i] - times[i - 1], 1e-9)
            q = path[i - 1] + np.clip(a, 0, 1) * (path[i] - path[i - 1])
            self.send(q, qf)
            time.sleep(0.004)
        self.q_cmd = path[-1]
        self.send(path[-1], qf)
        # settle: within 0.01 rad of the goal
        w0 = time.time()
        while time.time() - w0 < 20:
            if np.max(np.abs(self.joints() - path[-1])) < 0.01:
                break
            self.send(path[-1], qf)
            time.sleep(0.02)
        err = np.max(np.abs(self.joints() - path[-1]))
        self.moves += 1
        if err > 0.03:
            self._log("[gz] WARNING: arm %.3f rad from the goal after the move" % err)
        return True

    def hand(self, closure, wait=True):
        self.c = closure
        q_arm = self.q_cmd if self.q_cmd is not None else self.joints()
        self.send(q_arm, closure_to_fingers(closure))
        if wait:
            self.sleep_sim(0.8)
        self._update_lock()

    def suction(self, on):
        self.suck = on
        self._update_lock()

    def _lock(self, n, attach):
        pa, pd = self.att[n]
        want = "attached" if attach else "detached"
        t0 = time.time()
        while time.time() - t0 < 2.0:
            (pa if attach else pd).publish(Empty())
            time.sleep(0.2)
            t, st = self.state.get(n, (0, ""))
            if st == want and t >= t0:
                return True
        self._log("[gz] WARNING: %s not confirmed for %s" % (want, n))
        return False

    def objects(self):
        return [dict(name=n, pos=self.poses[n].copy(), size=self.sizes[n], shape=self.shapes[n]) for n in self.names if n in self.poses]

    def _update_lock(self):
        if self.held is None:
            if not (self.suck or self.c >= GRIP_LOCK):
                return
            objs = self.objects()
            i = grasp_candidate(self.R, self.joints(), self.c, self.suck, objs)
            if i is not None:
                self.held = objs[i]["name"]
                self._lock(self.held, True)
                self._log("[gz] grasp lock on %s" % self.held)
        elif not self.suck and self.c < GRIP_LOCK:
            self._lock(self.held, False)
            self._log("[gz] released %s" % self.held)
            self.held = None

    def holding(self):
        return self.held is not None

    def capture(self):
        self.sleep_sim(0.3)
        t_req = self.sim_t
        w0 = time.time()
        while time.time() - w0 < 20:
            if self.depth is not None and self.depth[0] >= t_req:
                break
            time.sleep(0.02)
        d = self.depth[1]
        q = self.q_all()
        T = self.R.fk_all(q[:6], q[6:])["camera_optical_frame"]
        return d, self.K, T

    def log(self, t):
        self._log(t)

    def stop_requested(self):
        return False
