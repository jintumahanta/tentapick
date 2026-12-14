"""
brain_node: the robot side of TentaPick in ROS 2 / Gazebo.

  * drives the arm and the hand through the two joint_trajectory_controllers
  * reads the wrist depth camera, finds and classifies objects (tentapick.perception)
  * plans collision-free moves (tentapick.planner) and runs the pick-and-place logic (tentapick.tasks)
  * serves the Windows gesture app over TCP (port 5055): live follow and point-and-command
  * in simulation, applies the grasp lock (tentapick.grasplock) through Gazebo detachable joints

Commands (JSON on /tentapick/cmd, or from the gesture app):
  {"cmd": "home"} {"cmd": "scan"} {"cmd": "auto"} {"cmd": "stop"} {"cmd": "mode", "mode": "follow|point|idle"}
  {"cmd": "pick_place", "object": 2, "target": "C"} {"cmd": "suction_toggle"} {"cmd": "reset"}
  {"cmd": "new_objects", "objects": 4}   (simulation: the arm moves home, lab_node puts new objects out)
Status (JSON on /tentapick/status): {"state": "idle|busy", "job": ..., "message": ...}
"""
import json
import math
import queue
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState, Image, CameraInfo
from std_msgs.msg import Bool, String, Empty
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .kinematics import Robot
from .scene import Scene
from .collision import CollisionModel
from .planner import Planner, PlanStopped
from .tasks import Sorter, TRAVEL_CLOSURE, GRIP_CLOSURE
from .hand import closure_to_fingers, TOUCH_CLOSURE
from .collision import held_spheres
from .grasplock import grasp_candidate, GRIP_LOCK
from .link_server import LinkServer, scene_message
from .worldgen import MAX_OBJECTS
from .depthsim import intrinsics


def dur(t):
    s = int(t)
    return Duration(sec=s, nanosec=int((t - s) * 1e9))


class Stopped(Exception):
    pass


class RosIO:
    """the I/O interface tasks.Sorter needs, on top of ROS"""

    def __init__(self, node):
        self.n = node

    def joints(self):
        return self.n.q_arm.copy()

    def execute(self, path, times, vels=None):
        return self.n.send_traj(self.n.arm_ac, self.n.R.arm_joints, path, times, vels=vels)

    def hand(self, closure, wait=True):
        self.n.closure = closure
        q0 = self.n.q_fingers.copy()
        q1 = closure_to_fingers(closure)
        ok = self.n.send_traj(self.n.hand_ac, self.n.R.finger_joints, [q0, q1], [0.0, 0.8], wait=wait)
        self.n.update_lock()
        return ok

    def suction(self, on):
        self.n.suction = on
        self.n.update_lock()

    def holding(self):
        time.sleep(0.3)
        return self.n.held_name is not None if self.n.sim else self.n.suction

    def capture(self):
        return self.n.capture()

    def log(self, text):
        self.n.say(text)

    def stop_requested(self):
        return self.n.stop_flag.is_set()


class Brain(Node):
    def __init__(self):
        super().__init__("tentapick_brain")
        self.declare_parameter("sim", True)
        self.declare_parameter("link_port", 5055)
        self.sim = self.get_parameter("sim").value
        self.R = Robot()
        self.S = Scene()
        self.cm = CollisionModel(self.R, self.S)
        self.pl = Planner(self.R, self.cm)
        self.io = RosIO(self)
        self.stop_flag = threading.Event()
        self.pl.should_stop = self.stop_flag.is_set           # planning stops within ~0.1 s of a stop
        self.sorter = Sorter(self.R, self.S, self.cm, self.pl, self.io)
        self.q_arm = np.zeros(6)
        self.q_fingers = np.zeros(15)
        self.closure, self.suction = TRAVEL_CLOSURE, False
        self.held_name = None
        self.objects = {}                    # name -> dict(shape, size, pos)   (sim ground truth)
        self.depth = None
        self.K = None
        self.jobs = queue.Queue()
        self.mode, self.state, self.job, self.message = "idle", "idle", "", "starting"
        self.hand_msg, self.hand_t = None, 0.0
        self.joy_msg, self.joy_t = None, 0.0           # follow mode: your palm as a joystick, from the gesture app
        self.lock_busy = False
        cb = ReentrantCallbackGroup()
        self.arm_ac = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory", callback_group=cb)
        # follow mode streams targets straight to the controllers (each replaces the last, smoothly)
        self.pub_arm_stream = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.pub_hand_stream = self.create_publisher(JointTrajectory, "/hand_controller/joint_trajectory", 10)
        self.hand_ac = ActionClient(self, FollowJointTrajectory, "/hand_controller/follow_joint_trajectory", callback_group=cb)
        self.create_subscription(JointState, "/joint_states", self.on_js, 10, callback_group=cb)
        self.create_subscription(Image, "/wrist_camera/depth_image", self.on_depth, 2, callback_group=cb)
        self.create_subscription(CameraInfo, "/wrist_camera/camera_info", self.on_info, 2, callback_group=cb)
        self.create_subscription(String, "/tentapick/cmd", lambda m: self.command(json.loads(m.data)), 10, callback_group=cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/tentapick/objects", self.on_objects, latched, callback_group=cb)
        for k in range(MAX_OBJECTS):              # each object's world pose (PosePublisher in its SDF)
            self.create_subscription(PoseStamped, "/tentapick/obj_%d/pose" % k,
                                     lambda m, n="obj_%d" % k: self.on_pose(n, m), 10, callback_group=cb)
        self.pub_trigger = self.create_publisher(Bool, "/wrist_camera/trigger", 10)    # the camera renders on request
        self.pub_status = self.create_publisher(String, "/tentapick/status", 10)
        self.pub_report = self.create_publisher(String, "/tentapick/report", latched)
        self.pub_det = self.create_publisher(String, "/tentapick/detections", latched)
        self.attach_pub = {k: self.create_publisher(Empty, "/tentapick/obj_%d/attach" % k, 10) for k in range(MAX_OBJECTS)}
        self.detach_pub = {k: self.create_publisher(Empty, "/tentapick/obj_%d/detach" % k, 10) for k in range(MAX_OBJECTS)}
        self.lab_status = {}                 # the last answer of lab_node (simulation)
        self.create_subscription(String, "/tentapick/lab_status", lambda m: setattr(self, "lab_status", json.loads(m.data)),
                                 latched, callback_group=cb)
        self.pub_lab = self.create_publisher(String, "/tentapick/lab_cmd", 10)
        self.lock_state = {}                 # obj name -> (time received, "attached" | "detached"), from Gazebo
        for k in range(MAX_OBJECTS):
            self.create_subscription(String, "/tentapick/obj_%d/state" % k,
                                     lambda m, n="obj_%d" % k: self.lock_state.__setitem__(n, (time.time(), m.data)),
                                     10, callback_group=cb)
        cam = self.R.P["camera"]
        self.K_model = intrinsics(cam["width"], cam["height"], cam["hfov_rad"])     # what the URDF camera should report
        self.K_warned = False
        self.link = LinkServer(self.get_parameter("link_port").value, self.on_link, lambda t: self.get_logger().info(t))
        self.create_timer(0.5, self.tick, callback_group=cb)
        threading.Thread(target=self.worker, daemon=True).start()
        self.jobs.put(("home", {}))
        self.say("ready: waiting for controllers")

    # ------------------------------------------------------------------ inputs
    def on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if all(j in idx for j in self.R.arm_joints):
            self.q_arm = np.array([m.position[idx[j]] for j in self.R.arm_joints])
        if all(j in idx for j in self.R.finger_joints):
            self.q_fingers = np.array([m.position[idx[j]] for j in self.R.finger_joints])

    def on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3)

    def on_depth(self, m):
        if m.encoding not in ("32FC1", "32fc1"):
            return
        d = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.step // 4)[:, :m.width]
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        self.depth = (t, d.copy())

    def on_objects(self, m):
        self.objects, self.held_name = {}, None             # a new trial
        for o in json.loads(m.data):
            self.objects[o["name"]] = dict(name=o["name"], shape=o["shape"], size=np.array(o["size"]), pos=np.array(o["pos"]))

    def on_pose(self, name, m):
        if name in self.objects:
            p = m.pose.position
            self.objects[name]["pos"] = np.array([p.x, p.y, p.z])

    def on_link(self, msg):
        if msg.get("type") == "joy":
            self.joy_msg, self.joy_t = msg, time.time()
        elif msg.get("type") == "hand":
            self.hand_msg, self.hand_t = msg, time.time()
        elif msg.get("type") == "cmd":
            self.command(msg)

    # ------------------------------------------------------------------ commands and status
    def command(self, c):
        cmd = c.get("cmd")
        if cmd == "stop":
            self.stop_now()
            self.mode = "idle"
            self.say("stopped")
        elif cmd == "mode":
            new = c.get("mode", "idle")
            if self.job and not (new == "follow" and self.job == "follow"):
                self.stop_now()                          # any mode change stops what runs now (no S needed first)
            self.mode = new
            if new == "follow":
                if self.job != "follow":
                    self.jobs.put(("follow", {}))
            elif new == "point":
                if self.sorter.detections:               # objects already known (auto, an earlier scan): no extra look
                    self.say("point mode: point at an object, then at a shelf")
                else:
                    self.jobs.put(("scan", {}))
            elif new == "idle":
                self.say("idle")
        elif cmd == "suction_toggle":
            self.io.suction(not self.suction)
            self.say("suction %s" % ("on" if self.suction else "off"))
        elif cmd == "pick_place":
            if self.mode == "auto" and self.job == "auto":   # auto still sorting: override it for this object
                self.sorter.override[int(c["object"])] = c["target"]
                self.say("object %s will go to %s" % (c["object"], c["target"]))
            else:
                self.jobs.put(("pick_place", c))
                waiting = self.jobs.qsize() - 1 + (1 if self.job else 0)
                self.say("got it: object %s -> shelf %s%s" % (c["object"], c["target"],
                                                               "" if not waiting else " (after %d more)" % waiting))
        elif cmd == "reset":
            self.sorter.reset()
            self.held_name = None
        elif cmd == "new_objects":
            self.stop_flag.set()                         # whatever runs now stops; the worker clears the flag
            while not self.jobs.empty():
                self.jobs.get_nowait()
            self.jobs.put(("new_objects", c))
        elif cmd in ("home", "scan", "auto"):
            if cmd == "auto":
                if self.job:
                    self.stop_now()
                self.mode = "auto"
            self.jobs.put((cmd, c))

    def stop_now(self):
        """stop the running job (its move is cancelled at once, planning within ~0.1 s) and drop the queue;
        the worker clears the flag when it takes the next job"""
        self.stop_flag.set()
        while not self.jobs.empty():
            try:
                self.jobs.get_nowait()
            except queue.Empty:
                break

    def say(self, text):
        self.message = text
        self.get_logger().info(text)
        self.publish_status()

    def publish_status(self):
        self.pub_status.publish(String(data=json.dumps(dict(state=self.state, job=self.job, mode=self.mode,
                                                             message=self.message, holding=self.held_name))))

    def tick(self):
        self.publish_status()
        dets = self.sorter.detections
        if self.mode == "follow" and self.sim and not dets:       # the map in follow mode: where the objects are
            dets = [dict(id=int(n.split("_")[1]), shape=o["shape"], center=o["pos"], size=o["size"], yaw=0.0)
                    for n, o in list(self.objects.items()) if n != self.held_name]
        self.link.broadcast(scene_message(self.S, dets, self.message, self.mode))

    # ------------------------------------------------------------------ motion
    def send_traj(self, client, names, path, times, wait=True, vels=None):
        if self.stop_flag.is_set():
            raise Stopped()
        if not client.wait_for_server(timeout_sec=10.0):
            self.say("controller not available")
            return False
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = list(names)
        pts = list(zip(path, times, vels if vels is not None else [None] * len(path)))
        if len(pts) > 1 and times[0] <= 0.0:
            pts = pts[1:]                                       # the first waypoint is where we are now
        for q, t, v in pts:
            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in q]
            if v is not None:                                   # with velocities: cubic splines, smooth speed
                p.velocities = [float(x) for x in v]
            p.time_from_start = dur(max(float(t), 0.05))
            g.trajectory.points.append(p)
        ev, box = threading.Event(), {}

        def done(fut):
            box["handle"] = fut.result()
            if not box["handle"].accepted:
                ev.set()
                return
            rf = box["handle"].get_result_async()
            rf.add_done_callback(lambda r: (box.__setitem__("result", r.result()), ev.set()))
        client.send_goal_async(g).add_done_callback(done)
        if not wait:
            return True
        # the limit is in SIMULATION time: Gazebo often runs slower than real time (0.3-0.5 on a laptop),
        # and a wall-clock limit would give up on a move that is still running
        limit = times[-1] + 10.0
        t_sim0, t_wall0 = self.sim_now(), time.time()
        while not ev.wait(0.05):
            if self.stop_flag.is_set():
                if "handle" in box:
                    box["handle"].cancel_goal_async()
                raise Stopped()
            if self.sim_now() - t_sim0 > limit or time.time() - t_wall0 > 600.0:
                if "handle" in box:
                    box["handle"].cancel_goal_async()          # never leave a move running behind our back
                self.say("trajectory timed out")
                return False
        res = box.get("result")
        return res is not None and res.result.error_code in (0, -5)      # SUCCESSFUL or GOAL_TOLERANCE_VIOLATED

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ camera
    def capture(self):
        """a depth image taken after the arm has stopped, with its intrinsics and camera pose. The wrist
        camera renders only when triggered (URDF), so: let the arm settle for 0.25 s (simulation time),
        trigger, and take the first image from after that moment. The trigger is repeated every second in
        case one is lost; a Gazebo without trigger support renders at 5 Hz and this works the same."""
        t0 = time.time()
        t_settle = self.sim_now() + 0.25
        while self.sim_now() < t_settle and time.time() - t0 < 10.0:
            if self.stop_flag.is_set():
                raise Stopped()
            time.sleep(0.02)
        t_req = self.sim_now()
        fresh, t_trig = False, 0.0
        while time.time() - t0 < 20.0:                  # the simulation can run much slower than real time
            if time.time() - t_trig > 1.0:
                self.pub_trigger.publish(Bool(data=True))
                t_trig = time.time()
            if self.depth is not None and self.depth[0] >= t_req:
                fresh = True
                break
            if self.stop_flag.is_set():
                raise Stopped()
            time.sleep(0.02)
        if self.depth is None:
            raise RuntimeError("no depth image on /wrist_camera/depth_image (is the camera bridged and rendering?)")
        if not fresh:
            self.get_logger().warn("no new depth image after the move (newest is %.1f s old in sim time): the camera is "
                                   "not rendering, or the simulation is very slow" % (t_req - self.depth[0]))
        T = self.R.fk_all(self.q_arm)["camera_optical_frame"]
        d = self.depth[1]
        valid = float(np.mean(np.isfinite(d) & (d > 0)))
        self.get_logger().info("depth image %dx%d: %.0f %% of the pixels valid" % (d.shape[1], d.shape[0], 100 * valid))
        return d, self.camera_K(d.shape), T

    def camera_K(self, shape):
        """camera_info intrinsics if they are sane, else the ones the URDF camera must have"""
        h, w = shape
        K = self.K
        ok = K is not None and K[0, 0] > 1 and K[1, 1] > 1 and 0 < K[0, 2] < w and 0 < K[1, 2] < h
        if ok and np.allclose(K, self.K_model, rtol=0.05, atol=2.0):
            return K
        if not self.K_warned:
            self.K_warned = True
            self.get_logger().warn("camera_info intrinsics %s do not match the URDF camera (fx %.1f, %dx%d): using the URDF "
                                   "values" % ("missing" if K is None else np.round(K[:2, :3], 1).tolist(),
                                               self.K_model[0, 0], self.K_model[0, 2] * 2, self.K_model[1, 2] * 2))
        Km = self.K_model.copy()
        if (w, h) != (int(round(Km[0, 2] * 2)), int(round(Km[1, 2] * 2))):        # a different image size: rescale
            Km[0, :] *= w / (Km[0, 2] * 2)
            Km[1, :] *= h / (Km[1, 2] * 2)
        return Km

    # ------------------------------------------------------------------ grasp lock (simulation)
    def lock_command(self, name, attach):
        """attach / detach an object's grasp-lock joint and wait (up to 1.5 s) until Gazebo confirms it"""
        k = int(name.split("_")[1])
        pub, want = (self.attach_pub[k], "attached") if attach else (self.detach_pub[k], "detached")
        t0 = time.time()
        while time.time() - t0 < 1.5:
            pub.publish(Empty())
            time.sleep(0.25)
            t, st = self.lock_state.get(name, (0.0, ""))
            if st == want and t >= t0:
                return True
        self.get_logger().warn("Gazebo did not confirm '%s' for %s (no reply on /tentapick/%s/state)" % (want, name, name))
        return False

    def update_lock(self):
        if not self.sim:
            return
        if self.held_name is None:
            if not (self.suction or self.closure >= GRIP_LOCK):
                return
            objs = [o for o in self.objects.values()]
            i = grasp_candidate(self.R, self.q_arm, self.closure, self.suction, objs)
            if i is not None:
                name = objs[i]["name"]
                self.lock_command(name, True)
                self.held_name = name
                self.get_logger().info("grasp lock on %s" % name)
        elif not self.suction and self.closure < GRIP_LOCK:
            self.lock_command(self.held_name, False)
            self.get_logger().info("released %s" % self.held_name)
            self.held_name = None

    # ------------------------------------------------------------------ jobs
    def worker(self):
        while rclpy.ok():
            kind, args = self.jobs.get()
            self.stop_flag.clear()
            self.state, self.job = "busy", kind
            self.publish_status()
            try:
                if kind == "home":
                    self.sorter.home()
                    self.say("at home")
                elif kind == "scan":
                    d = self.sorter.scan("pick")
                    self.pub_det.publish(String(data=json.dumps([self._det_json(x) for x in d])))
                    self.sorter.home()
                elif kind == "auto":
                    rep = self.sorter.sort_all()
                    self.pub_report.publish(String(data=json.dumps(rep, default=float)))
                    self.say("auto sorting finished: %d moves" % len(rep["moves"]))
                elif kind == "pick_place":
                    if not self.sorter.detections:
                        self.sorter.scan("pick")
                    ok = self.sorter.pick_place(int(args["object"]), args["target"])
                    self.say("object %s -> %s: %s" % (args["object"], args["target"], "done" if ok else "failed"))
                elif kind == "new_objects":
                    self.new_objects(int(args.get("objects", 4)))
                elif kind == "follow":
                    self.follow_loop()
            except (Stopped, PlanStopped):
                self.say("stopped")
            except Exception as e:                       # keep the node alive, report the problem
                self.say("error in %s: %s" % (kind, e))
                self.get_logger().error(repr(e))
            if kind == "auto" and self.mode == "auto":
                self.mode = "idle"
            self.state, self.job = "idle", ""
            self.publish_status()

    def new_objects(self, n):
        """simulation: arm out of the way, then lab_node clears the pick area and puts n new objects there"""
        self.say("new objects: moving out of the way")
        self.sorter.home()
        seq0 = self.lab_status.get("seq", -1)
        self.pub_lab.publish(String(data=json.dumps(dict(cmd="new", objects=n))))
        t0 = time.time()
        while time.time() - t0 < 120.0:
            st = self.lab_status
            if st.get("seq", -1) > seq0 and st.get("state") in ("ready", "error"):
                break
            if self.stop_flag.is_set():
                raise Stopped()
            time.sleep(0.1)
        else:
            self.say("no answer from lab_node (it runs only in the simulation: ros2 launch tentapick sim.launch.py)")
            return
        self.sorter.reset()
        self.held_name = None
        self.say(self.lab_status.get("message", "new objects"))
        if self.mode == "point":                         # the map in the gesture app needs the new objects
            d = self.sorter.scan("pick")
            self.pub_det.publish(String(data=json.dumps([self._det_json(x) for x in d])))
            self.sorter.home()
        elif self.mode == "follow":
            self.jobs.put(("follow", {}))

    @staticmethod
    def _det_json(d):
        return dict(id=int(d["id"]), shape=d["shape"], center=[float(v) for v in d["center"]],
                    size=[float(v) for v in d["size"]], yaw=float(d["yaw"]))

    # ------------------------------------------------------------------ follow mode (joystick)
    JOY_TURN = 0.85                    # rad/s base turn at full stick (x speed key 1 / 2 / 3 / 4: 0.5 / 1 / 1.5 / 2)
    JOY_UP = 0.16                      # m/s up / down at full stick
    JOY_REACH = 0.16                   # m/s out / in at full stick
    JOY_RAMP = 0.18                    # s from standstill to full speed (and back): short, but no jerk
    LOOKAHEAD = 0.07                   # s: each streamed target is this far ahead, with its velocity
    GRAB_AT, OPEN_AT = 0.75, 0.55      # your hand's closure that holds / lets go (the gap stops flicker)
    HAND_OPEN_BELOW = 0.10             # your hand's closure counted as fully open

    def stream(self, pub, names, q, qd, dt):
        """one target for a controller, dt s ahead, moving at qd there. Sent many times a second, each
        replacing the last: the controller's spline then runs at a steady speed instead of braking
        towards every target (needs allow_nonzero_velocity_at_trajectory_end in controllers.yaml)"""
        m = JointTrajectory()
        m.joint_names = list(names)
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in q]
        p.velocities = [float(v) for v in qd]
        p.time_from_start = dur(dt)
        m.points.append(p)
        pub.publish(m)

    def tool_state(self):
        """gripper position and turn from the arm's joints now"""
        T = self.R.fk(self.q_arm, "cup_tcp")
        p = T[:3, 3].copy()
        M = self.sorter.tool_R(p[:2], 0.0, 0.0).T @ T[:3, :3]
        return p, float(np.clip(math.atan2(M[2, 1], M[1, 1]), -1.8, 1.8)), self.q_arm.copy()

    def hand_closure_for(self, u, gripping):
        """your hand's closure u -> the robot's tendon closure. The fingers follow yours straight away;
        they meet (fully closed in free air) when yours are 3/4 closed, and then count as gripping"""
        if gripping:
            return GRIP_CLOSURE
        return TOUCH_CLOSURE * float(np.clip((u - self.HAND_OPEN_BELOW) / (self.GRAB_AT - self.HAND_OPEN_BELOW), 0.0, 1.0))

    def _lock_async(self):
        """the grasp lock asks Gazebo and waits for its answer: done beside the follow loop, not in it"""
        if self.lock_busy:
            return
        self.lock_busy = True

        def run():
            try:
                was = self.held_name
                self.update_lock()
                if self.held_name and self.held_name != was:
                    o = self.objects[self.held_name]
                    Tg = self.R.fk(self.q_arm, "grasp_tcp")
                    off = float((o["pos"] - Tg[:3, 3]) @ Tg[:3, 0])
                    G, r = held_spheres(o["size"], off)
                    # spheres inside the object (not covering its corners): it was standing on the table or a
                    # shelf when it was taken, and covering spheres would stick into that and block every move
                    self.sorter.held = dict(det=dict(id=-1, shape=o["shape"], size=o["size"], center=o["pos"], yaw=0.0),
                                            kind="suction" if self.suction else "fingers", compress=0.0,
                                            spheres=(G, max(0.58 * r, 0.004)))
                elif self.held_name is None:
                    self.sorter.held = None
            finally:
                self.lock_busy = False
        threading.Thread(target=run, daemon=True).start()

    def joy_feedback(self, blocked, p):
        """what the app shows: why the gripper stopped, what it holds, a hint for the object below"""
        names = {(0, 1): "turning right", (0, -1): "turning left", (1, 1): "up", (1, -1): "down",
                 (2, 1): "reaching out", (2, -1): "folding in"}                 # axes as in the app's v: turn, up, reach
        msg = dict(type="joy_state", gripper=[round(float(p[0]), 3), round(float(p[1]), 3)],
                   blocked=", ".join(names[(i, s)] for i, s in blocked), holding=None, over=None, hint="",
                   climbing=bool(getattr(self.sorter, "joy_climbing", False)))
        shelf = next((sh.name for sh in self.S.shelves if sh.contains_xy(p[:2], 0.0)), None)
        if self.held_name:
            msg["holding"] = self.objects.get(self.held_name, {}).get("shape", "object")
            msg["over"] = shelf
        elif self.sim and self.objects:
            Tg = self.R.fk(self.q_arm, "grasp_tcp")
            g, ax = Tg[:3, 3], Tg[:3, 0]
            best = None
            for o in self.objects.values():
                dv = np.asarray(o["pos"]) - g
                along = float(dv @ ax)
                lat = float(np.linalg.norm(dv - along * ax))
                if lat < 0.07 and (best is None or lat < best[0]):
                    best = (lat, along, o)
            if best is not None:
                lat, along, o = best
                if o["shape"] == "small" and not self.suction:
                    msg["hint"] = "small part below: press U (suction), then go down onto it"
                elif lat > 0.035:                                # the grasp lock's own limit (grasplock.py)
                    msg["hint"] = "%s %d cm to the side" % (o["shape"], round(100 * lat))
                elif along > 0.09:
                    msg["hint"] = "%s below: go down %d cm" % (o["shape"], max(1, round(100 * (along - 0.05))))
                elif along >= -0.03:
                    msg["hint"] = "close your hand: the %s is between the fingers" % o["shape"]
            elif shelf:
                msg["hint"] = "over shelf %s" % shelf
        self.link.broadcast(msg)

    def follow_loop(self):
        """joystick follow: the gesture app sends your palm's offset from the centre dot as speeds
        (turn, up, reach out / fold in) and your hand's closure, 30 times a second. Every 20 ms the
        gripper target moves at that speed (ramped, inside the reachable space, colliding with nothing)
        and is streamed to the arm controller with its velocity; the fingers copy yours at once. An object
        between the closed fingers (or under the suction cup) is held, and let go when you open your
        hand: over a shelf it lands on the shelf."""
        self.say("follow mode: moving above the pick area")
        self.sorter.follow_ready()
        self.say("follow mode: hold your palm on the dot to start")
        p_cmd, _, q_cmd = self.tool_state()
        v = np.zeros(3)                                        # stick, after the ramp (-1..1 per axis)
        qd = np.zeros(6)
        c_sent, qf_prev, t_hand, hand_rest = None, self.q_fingers.copy(), 0.0, True
        gripping = self.held_name is not None
        t_prev = self.sim_now()
        t_fb, t_lock, t_opened, t_closed, moving, blocked = 0.0, 0.0, 0.0, 0.0, False, []
        while self.mode == "follow" and not self.stop_flag.is_set():
            time.sleep(0.02)
            now = self.sim_now()
            dt = now - t_prev
            if dt <= 0.0:
                continue                                       # simulation paused or slower than this loop
            dt, t_prev = min(dt, 0.1), now
            m, age = self.joy_msg, time.time() - self.joy_t
            seen = m is not None and age < 0.3 and m.get("state") in ("active", "arming", "lost")
            stick = np.clip(np.asarray(m.get("v", (0, 0, 0)), float), -1, 1) * float(m.get("speed", 1.0)) \
                if seen and m.get("state") == "active" else np.zeros(3)
            v += np.clip(stick - v, -dt / self.JOY_RAMP, dt / self.JOY_RAMP)
            # ---- the arm
            if np.any(np.abs(v) > 1e-3):
                rates = v * np.array([self.JOY_TURN, self.JOY_UP, self.JOY_REACH])
                p_new, q_new, blocked_ax = self.sorter.joy_step(p_cmd, q_cmd, rates, dt)
                for i in blocked_ax:
                    v[i] = 0.0                                 # no speed builds up against a limit
                blocked = [(i, 1 if stick[i] > 0 else -1) for i in blocked_ax if abs(stick[i]) > 1e-3]
                qd = 0.5 * qd + 0.5 * (q_new - q_cmd) / dt
                p_cmd, q_cmd = p_new, q_new
                self.stream(self.pub_arm_stream, self.R.arm_joints, q_cmd, qd, self.LOOKAHEAD)
                moving = True
            elif moving:                                       # stopped: hold exactly here, at rest
                qd[:] = 0.0
                self.stream(self.pub_arm_stream, self.R.arm_joints, q_cmd, qd, self.LOOKAHEAD)
                moving, blocked = False, [b for b in blocked if abs(stick[b[0]]) > 1e-3]
            # ---- the fingers (and holding / letting go)
            if seen and m.get("state") != "lost":            # hand lost for a moment: fingers stay as they are
                u = float(m.get("closure", 0.0))
                if not gripping and u >= self.GRAB_AT:
                    gripping, t_closed = True, time.time()
                elif gripping and u <= self.OPEN_AT:
                    gripping, t_opened = False, time.time()
                c = self.hand_closure_for(u, gripping)
                if c_sent is None or abs(c - c_sent) > 0.01:
                    qf = closure_to_fingers(c)
                    dth = min(max(time.time() - t_hand, 0.02), 0.2)
                    qfd = np.clip((qf - qf_prev) / dth, -3.0, 3.0) * 0.5 if c_sent is not None else 0.0 * qf
                    self.stream(self.pub_hand_stream, self.R.finger_joints, qf, qfd, self.LOOKAHEAD)
                    qf_prev, c_sent, t_hand, hand_rest = qf, c, time.time(), False
                    self.closure = self.sorter.closure = c
                elif not hand_rest and time.time() - t_hand > 0.15:
                    self.stream(self.pub_hand_stream, self.R.finger_joints, qf_prev, 0.0 * qf_prev, self.LOOKAHEAD)
                    hand_rest = True                           # your hand stopped changing: fingers at rest there
                want_hold = gripping or self.suction
                # letting go: the fingers open first and the object is freed 0.3 s later (as in auto mode); freed
                # inside closing fingers, the contacts would throw it
                if not want_hold and self.held_name is not None and time.time() - t_opened < 0.3:
                    want_hold = True
                # a grip takes hold only as the hand closes (not when an object later slides into a closed hand)
                if want_hold and self.held_name is None and not self.suction and time.time() - t_closed > 1.0:
                    want_hold = False
                if want_hold != (self.held_name is not None) and time.time() - t_lock > 0.15:
                    t_lock = time.time()                       # holding: nothing between the fingers yet? try again soon
                    self._lock_async()
            # ---- tell the app
            if time.time() - t_fb > 0.1:
                t_fb = time.time()
                self.joy_feedback(blocked, p_cmd)
        self.stream(self.pub_arm_stream, self.R.arm_joints, q_cmd, np.zeros(6), self.LOOKAHEAD)
        self.say("follow mode off")


def main():
    rclpy.init()
    node = Brain()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                    # a real error; after Ctrl+C the executor can trip over the shutdown
            raise
    node.link.close()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
