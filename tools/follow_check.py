"""
Follow-mode check in Gazebo with a scripted user: sends the gesture app's joystick messages over the
same TCP link (port 5055) and measures what the robot does.

  ros2 launch tentapick sim.launch.py gui:=false        (first terminal, wait for the objects)
  python3 ~/tentapick_ws/tools/follow_check.py           (second terminal, workspace sourced)

Checks: every direction of the stick moves the gripper that way; a steady stick gives a steady joint
speed (no stop-and-go); the fingers follow the hand's closure at once, closing and opening; the closed
fingers do not overlap; then a full grab: steer over an object, go down, close the hand, lift, carry it
to its shelf, open the hand, and the object lies on that shelf.
"""
import json
import math
import os
import socket
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped

from tentapick.kinematics import Robot
from tentapick.scene import Scene
from tentapick.hand import closure_to_fingers


class Watch(Node):
    def __init__(self):
        super().__init__("follow_check")
        self.js = []                 # (sim t, arm q, arm qd, finger q)
        self.status, self.lab = {}, {}
        self.objects, self.poses = {}, {}
        self.R = Robot()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(JointState, "/joint_states", self.on_js, 50)
        self.create_subscription(String, "/tentapick/status", lambda m: self.status.update(json.loads(m.data)), 10)
        self.create_subscription(String, "/tentapick/lab_status", lambda m: self.lab.update(json.loads(m.data)), latched)
        self.create_subscription(String, "/tentapick/objects", self.on_objects, latched)
        for k in range(8):
            self.create_subscription(PoseStamped, "/tentapick/obj_%d/pose" % k,
                                     lambda m, n="obj_%d" % k: self.poses.__setitem__(n, np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])), 10)

    def on_objects(self, m):
        self.objects = {o["name"]: o for o in json.loads(m.data)}

    def on_js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(j in idx for j in self.R.arm_joints + self.R.finger_joints):
            return
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        q = np.array([m.position[idx[j]] for j in self.R.arm_joints])
        qd = np.array([m.velocity[idx[j]] for j in self.R.arm_joints]) if m.velocity else np.zeros(6)
        qf = np.array([m.position[idx[j]] for j in self.R.finger_joints])
        self.js.append((t, q, qd, qf))
        if len(self.js) > 20000:
            del self.js[:5000]

    def cup(self):
        return self.R.fk(self.js[-1][1], "cup_tcp")[:3, 3]

    def sim_t(self):
        return self.js[-1][0] if self.js else 0.0


class App:
    """the gesture app's side of the link"""

    def __init__(self, port=5055):
        self.c = socket.create_connection(("127.0.0.1", port))
        self.c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.joy, self.scene = {}, {}
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        buf = b""
        while True:
            d = self.c.recv(65536)
            if not d:
                return
            buf += d
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                m = json.loads(line)
                if m.get("type") == "joy_state":
                    self.joy = dict(m, t=time.time())
                elif m.get("type") == "scene":
                    self.scene = m

    def send(self, msg):
        self.c.sendall((json.dumps(msg) + "\n").encode())

    def joy_msg(self, v, closure=0.0, state="active"):
        self.send({"type": "joy", "state": state, "v": [float(x) for x in v], "closure": float(closure), "speed": 1.0})


def main():
    rclpy.init()
    w = Watch()
    threading.Thread(target=rclpy.spin, args=(w,), daemon=True).start()
    S = Scene()
    results = []

    def check(name, ok, info=""):
        results.append(bool(ok))
        print("%-44s %s   %s" % (name, "OK" if ok else "FAILED", info), flush=True)

    def wait(cond, secs, what):
        t0 = time.time()
        while time.time() - t0 < secs:
            if cond():
                return True
            time.sleep(0.1)
        print("   (timed out waiting for %s)" % what, flush=True)
        return False

    wait(lambda: len(w.js) > 10 and "at home" in w.status.get("message", "") or w.status.get("mode") == "follow", 240, "the robot at home")
    wait(lambda: w.lab.get("state") in ("ready", "error") and len(w.objects) > 0, 120, "objects in the pick area")
    print("objects:", ", ".join("%s %s" % (n, o["shape"]) for n, o in sorted(w.objects.items())), "|", w.lab.get("message"), flush=True)
    app = App()
    app.send({"type": "cmd", "cmd": "mode", "mode": "follow"})
    wait(lambda: "palm on the dot" in w.status.get("message", ""), 120, "follow mode ready")

    def drive(v, secs, closure=0.0, state="active"):
        """secs of SIMULATION time (Gazebo may run slower than real time)"""
        t0 = w.sim_t()
        while w.sim_t() - t0 < secs:
            app.joy_msg(v, closure, state)
            time.sleep(1 / 30)

    def cyl():
        p = w.cup()
        return np.array([math.degrees(math.atan2(p[1], p[0])), math.hypot(p[0], p[1]), p[2]])

    drive([0, 0, 0], 0.5)
    # ---------------------------------------------------------------- directions
    for name, v, ax, sign, need in (("palm right -> turns right", [0.6, 0, 0], 0, -1, 5.0), ("palm left -> turns left", [-0.6, 0, 0], 0, 1, 5.0),
                                    ("palm up -> up", [0, 0.6, 0], 2, 1, 0.03), ("palm down -> down", [0, -0.6, 0], 2, -1, 0.03),
                                    ("hand away from the screen -> reaches out", [0, 0, 0.6], 1, 1, 0.03),
                                    ("hand towards the screen -> folds in", [0, 0, -0.6], 1, -1, 0.03)):
        a0 = cyl()
        drive(v, 1.0)
        drive([0, 0, 0], 0.6)
        d = cyl() - a0
        other = max(abs(d[i]) * (0.01 if i == 0 else 1.0) for i in range(3) if i != ax)
        check(name, sign * d[ax] > need and other < 0.015, "change (deg, m, m) = %s" % np.round(d, 3))

    # ---------------------------------------------------------------- smoothness: a steady stick for 3 s
    n0 = len(w.js)
    t0 = w.sim_t()
    drive([0.5, 0, 0], 3.0)
    t1 = w.sim_t()
    drive([0, 0, 0], 0.8)
    seg = [(t, q[0]) for t, q, qd, qf in w.js[n0:] if t0 + 0.8 <= t <= t1 - 0.05]
    tq = np.array(seg)
    tt = 0.5 * (tq[1:, 0] + tq[:-1, 0]) if len(tq) > 2 else np.zeros(0)
    vel = np.abs(np.diff(tq[:, 1]) / np.maximum(np.diff(tq[:, 0]), 1e-4)) if len(tq) > 2 else np.zeros(0)
    med = float(np.median(vel)) if len(vel) else 0.0
    dips = int(np.sum(vel < 0.5 * med)) if len(vel) else -1
    acc = np.abs(np.diff(vel) / np.maximum(np.diff(tt), 1e-3)) if len(vel) > 2 else np.array([99.0])
    check("steady stick -> steady speed (no stop-and-go)", len(vel) > 30 and dips == 0 and float(np.min(vel)) > 0.7 * med,
          "base joint speed %.3f rad/s, min %.3f, samples below half %d of %d, p99 accel %.2f rad/s2"
          % (med, float(np.min(vel)) if len(vel) else 0, dips, len(vel), float(np.percentile(acc, 99))))
    stats = dict(median=med, min=float(np.min(vel)) if len(vel) else 0, dips=dips, n=len(vel), p99acc=float(np.percentile(acc, 99)))

    # ---------------------------------------------------------------- fingers
    def tip():
        return float(np.mean(w.js[-1][3][2::3]))
    t_c = time.time()
    tip_closed_target = closure_to_fingers(0.6)[2]
    drive([0, 0, 0], 0.05, closure=1.0)
    ok = wait(lambda: (app.joy_msg([0, 0, 0], 1.0), tip() > 0.9 * tip_closed_target)[1], 10, "fingers closed")
    close_s = time.time() - t_c
    drive([0, 0, 0], 0.4, closure=1.0)
    qf_closed = w.js[-1][3].copy()
    t_o = time.time()
    ok2 = wait(lambda: (app.joy_msg([0, 0, 0], 0.0), tip() < 0.1 * tip_closed_target)[1], 10, "fingers open")
    open_s = time.time() - t_o
    check("fingers close with the hand", ok and close_s < 1.0, "%.2f s (wall clock)" % close_s)
    check("fingers open straight after", ok2 and open_s < 1.0, "%.2f s (wall clock)" % open_s)
    try:
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from finger_gap import min_gap_mm
        g = min_gap_mm(w.R, qf_closed)
        check("closed fingers do not overlap", g > 2.0, "smallest gap between fingers %.1f mm (Gazebo joint angles)" % g)
    except ImportError:
        pass

    # ---------------------------------------------------------------- grab, carry, put on its shelf
    graspable = [n for n, o in w.objects.items() if o["shape"] in ("can", "ball", "box") and n in w.poses
                 and S.in_pick_area(w.poses[n][:2])]
    if not graspable:
        check("an object to grab", False, "none in the pick area")
    else:
        cup = w.cup()
        name = min(graspable, key=lambda n: np.linalg.norm(w.poses[n][:2] - cup[:2]))
        o = w.objects[name]
        shelf = S.rules[o["shape"]]
        print("   grabbing %s (%s), for shelf %s" % (name, o["shape"], shelf), flush=True)

        def steer_xy(goal, z_goal, closure, tol=0.012, secs=60):
            """like a person watching Gazebo: turn and reach (and keep the height) until over the goal"""
            t0 = time.time()
            while time.time() - t0 < secs:
                p = w.cup()
                th, r = math.atan2(p[1], p[0]), math.hypot(p[0], p[1])
                thg, rg = math.atan2(goal[1], goal[0]), math.hypot(goal[0], goal[1])
                dth = (thg - th + math.pi) % (2 * math.pi) - math.pi
                e_lat = abs(dth) * r + abs(rg - r)
                if e_lat < tol and (z_goal is None or abs(p[2] - z_goal) < 0.01):
                    app.joy_msg([0, 0, 0], closure)
                    return True
                v = [float(np.clip(-dth * 6.0, -0.7, 0.7)), 0.0 if z_goal is None else float(np.clip((z_goal - p[2]) * 12, -0.6, 0.6)),
                     float(np.clip((rg - r) * 12, -0.6, 0.6))]
                app.joy_msg(v, closure)
                time.sleep(1 / 30)
            return False

        z_travel = 0.22
        ok = steer_xy(w.poses[name], z_travel, 0.0)
        drive([0, 0, 0], 0.4)
        # go down until the app's hint says the object is between the fingers
        t0, hint_ok = time.time(), False
        while time.time() - t0 < 40:
            h = app.joy.get("hint", "")
            if "close your hand" in h:
                hint_ok = True
                break
            if "down" in app.joy.get("blocked", ""):
                break
            p, g = w.cup(), w.poses[name]                  # keep aiming at it on the way down (it may get pushed)
            th, r = math.atan2(p[1], p[0]), math.hypot(p[0], p[1])
            dth = (math.atan2(g[1], g[0]) - th + math.pi) % (2 * math.pi) - math.pi
            steer_v = [float(np.clip(-dth * 6.0, -0.5, 0.5)), -0.35, float(np.clip((math.hypot(g[0], g[1]) - r) * 12, -0.5, 0.5))]
            app.joy_msg(steer_v, 0.0)
            time.sleep(1 / 30)
        drive([0, 0, 0], 0.3)
        check("steered over the %s, hint says close" % o["shape"], ok and hint_ok, "hint %r, cup at %s, object at %s"
              % (app.joy.get("hint"), np.round(w.cup(), 3), np.round(w.poses[name], 3)))
        drive([0, 0, 0], 1.0, closure=1.0)
        wait(lambda: (app.joy_msg([0, 0, 0], 1.0), app.joy.get("holding"))[1], 6, "holding")
        check("closed hand holds it", app.joy.get("holding") == o["shape"], "joy_state holding=%r" % app.joy.get("holding"))
        z_obj0 = w.poses[name][2]
        drive([0, 0.6, 0], 1.2, closure=1.0)
        check("lifts with the hand", w.poses[name][2] > z_obj0 + 0.05, "object height %.3f -> %.3f m" % (z_obj0, w.poses[name][2]))
        # the camera loses the fist for a second: the app says "lost" (its last closure, or none): keep holding
        drive([0, 0, 0], 1.0, closure=0.0, state="lost")
        drive([0, 0, 0], 0.3, closure=1.0)
        check("hand lost for 1 s: still holding", app.joy.get("holding") == o["shape"], "holding=%r" % app.joy.get("holding"))
        sh = S.by_name[shelf]
        ok = steer_xy(np.r_[sh.center, 0], max(sh.top + 0.20, 0.22), 1.0, tol=0.03, secs=90)
        drive([0, 0, 0], 0.5, closure=1.0)
        # over the shelf is enough (its centre may be out of reach, e.g. behind the robot)
        check("carried over shelf %s" % shelf, app.joy.get("over") == shelf, "over=%r (centre reached: %s)" % (app.joy.get("over"), ok))
        # lower to a few cm above the tray, then open the hand
        t0 = time.time()
        while time.time() - t0 < 30 and w.cup()[2] > sh.top + o["size"][2] + 0.10 and "down" not in app.joy.get("blocked", ""):
            app.joy_msg([0, -0.4, 0], 1.0)
            time.sleep(1 / 30)
        drive([0, 0, 0], 0.4, closure=1.0)
        drive([0, 0, 0], 1.0, closure=0.0)
        drive([0, 0.5, 0], 1.0, closure=0.0)
        drive([0, 0, 0], 2.0, closure=0.0)
        where = S.where(w.poses[name])
        check("opened over %s -> it lies on %s" % (shelf, shelf), where == shelf and app.joy.get("holding") is None,
              "object at %s (%s)" % (np.round(w.poses[name], 3), where))
    # ---------------------------------------------------------------- turning into a shelf low down: it goes up and over
    steer_xy(np.array([0.42, 0.0, 0]), 0.12, 0.0, tol=0.03, secs=60) if graspable else None
    a0, climbed = cyl(), False
    t0 = w.sim_t()
    while w.sim_t() - t0 < 7.0:
        app.joy_msg([-0.7, 0, 0], 0.0)                 # turn left, towards shelf A and C, at 12 cm
        climbed = climbed or bool(app.joy.get("climbing"))
        time.sleep(1 / 30)
    drive([0, 0, 0], 0.5)
    d = cyl() - a0
    check("turning into a shelf: goes up over it", d[0] > 60 and climbed, "turned %.0f deg, height %.2f -> %.2f m" % (d[0], a0[2], cyl()[2]))
    app.send({"type": "cmd", "cmd": "mode", "mode": "idle"})
    time.sleep(1.0)
    print("FOLLOW CHECK: %d/%d passed" % (sum(results), len(results)), flush=True)
    print("SMOOTHNESS", json.dumps(stats), flush=True)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
