"""Minimal stand-in for rclpy and the message types brain_node uses (offline testing only)."""
import sys, types, threading, time
import numpy as np

BUS = {}            # topic -> list of callbacks
LATCH = {}          # topic -> last msg (for transient local)
CLOCK0 = time.time()


def mod(name):
    m = types.ModuleType(name)
    sys.modules[name] = m
    return m


class Msg:
    def __init__(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)


def make_msgs():
    bi = mod("builtin_interfaces"); bim = mod("builtin_interfaces.msg")
    class Duration(Msg):
        def __init__(self, sec=0, nanosec=0): self.sec, self.nanosec = sec, nanosec
    class Time(Msg):
        def __init__(self, sec=0, nanosec=0): self.sec, self.nanosec = sec, nanosec
    bim.Duration, bim.Time = Duration, Time
    tm = mod("trajectory_msgs"); tmm = mod("trajectory_msgs.msg")
    class JointTrajectoryPoint(Msg):
        def __init__(self): self.positions, self.time_from_start = [], Duration()
    class JointTrajectory(Msg):
        def __init__(self): self.joint_names, self.points = [], []
    tmm.JointTrajectoryPoint, tmm.JointTrajectory = JointTrajectoryPoint, JointTrajectory
    cm = mod("control_msgs"); cma = mod("control_msgs.action")
    class FollowJointTrajectory:
        class Goal:
            def __init__(self): self.trajectory = JointTrajectory()
        class Result:
            SUCCESSFUL = 0
            def __init__(self): self.error_code = 0
    cma.FollowJointTrajectory = FollowJointTrajectory
    sm = mod("sensor_msgs"); smm = mod("sensor_msgs.msg")
    class Header(Msg):
        def __init__(self): self.stamp, self.frame_id = Time(), ""
    class JointState(Msg):
        def __init__(self, name=(), position=()): self.name, self.position = list(name), list(position)
    class Image(Msg):
        def __init__(self): self.header = Header(); self.height = self.width = self.step = 0; self.encoding = ""; self.data = b""
    class CameraInfo(Msg):
        def __init__(self): self.k = [0.0] * 9
    smm.JointState, smm.Image, smm.CameraInfo = JointState, Image, CameraInfo
    st = mod("std_msgs"); stm = mod("std_msgs.msg")
    class String(Msg):
        def __init__(self, data=""): self.data = data
    class Empty(Msg):
        pass
    class Bool(Msg):
        def __init__(self, data=False): self.data = data
    stm.String, stm.Empty, stm.Bool = String, Empty, Bool
    gm = mod("geometry_msgs"); gmm = mod("geometry_msgs.msg")
    class PoseStamped(Msg):
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.header = Header(); self.pose = Msg(position=Msg(x=x, y=y, z=z), orientation=Msg(x=0.0, y=0.0, z=0.0, w=1.0))
    gmm.PoseStamped = PoseStamped


def publish(topic, msg):
    LATCH[topic] = msg
    for cb in list(BUS.get(topic, [])):
        cb(msg)


def make_rclpy():
    r = mod("rclpy")
    state = {"ok": True}
    r.init = lambda *a, **k: None
    r.ok = lambda: state["ok"]
    r.try_shutdown = lambda: state.update(ok=False)
    r.spin_once = lambda node, timeout_sec=0.0: time.sleep(timeout_sec)
    n = mod("rclpy.node")

    class Param:
        def __init__(self, v): self.value = v

    class Logger:
        def __init__(self, name): self.name = name
        def info(self, t): print("[%s] %s" % (self.name, t))
        warn = error = info

    class Clock:
        def now(self):
            return Msg(nanoseconds=int((time.time() - CLOCK0) * 1e9))

    class Publisher:
        def __init__(self, topic): self.topic = topic
        def publish(self, msg): publish(self.topic, msg)

    class Node:
        def __init__(self, name):
            self._name, self._params = name, {}
        def declare_parameter(self, k, v): self._params.setdefault(k, v)
        def get_parameter(self, k): return Param(self._params[k])
        def create_subscription(self, typ, topic, cb, qos, callback_group=None):
            BUS.setdefault(topic, []).append(cb)
            if topic in LATCH and getattr(qos, "durability", None) == "TL":
                cb(LATCH[topic])
        def create_publisher(self, typ, topic, qos): return Publisher(topic)
        def create_timer(self, period, cb, callback_group=None):
            def loop():
                while state["ok"]:
                    time.sleep(period)
                    try: cb()
                    except Exception as e: print("timer error", e)
            threading.Thread(target=loop, daemon=True).start()
        def get_logger(self): return Logger(self._name)
        def get_clock(self): return Clock()
    n.Node = Node

    a = mod("rclpy.action")

    class Future:
        def __init__(self): self._cbs, self._res, self._done = [], None, False
        def set_result(self, r):
            self._res, self._done = r, True
            for cb in self._cbs: cb(self)
        def result(self): return self._res
        def add_done_callback(self, cb):
            if self._done: cb(self)
            else: self._cbs.append(cb)

    class ActionClient:
        HANDLERS = {}
        def __init__(self, node, typ, name, callback_group=None): self.name = name
        def wait_for_server(self, timeout_sec=0): return True
        def send_goal_async(self, goal):
            fut = Future()
            def run():
                res = ActionClient.HANDLERS[self.name](goal)
                handle = Msg(accepted=True)
                rf = Future()
                handle.get_result_async = lambda: rf
                handle.cancel_goal_async = lambda: None
                fut.set_result(handle)
                rf.set_result(Msg(result=res))
            threading.Thread(target=run, daemon=True).start()
            return fut
    a.ActionClient = ActionClient
    cg = mod("rclpy.callback_groups"); cg.ReentrantCallbackGroup = lambda: None
    ex = mod("rclpy.executors")

    class MTE:
        def __init__(self, num_threads=1): pass
        def add_node(self, n): pass
        def spin(self):
            while state["ok"]: time.sleep(0.1)
    ex.MultiThreadedExecutor = MTE

    class ExternalShutdownException(Exception):
        pass
    ex.ExternalShutdownException = ExternalShutdownException
    q = mod("rclpy.qos")

    class QoSProfile:
        def __init__(self, depth=1, durability=None, reliability=None): self.durability = durability
    q.QoSProfile = QoSProfile
    q.DurabilityPolicy = Msg(TRANSIENT_LOCAL="TL")
    q.ReliabilityPolicy = Msg(RELIABLE="R")
    return r, ActionClient


make_msgs()
rclpy, ActionClient = make_rclpy()
