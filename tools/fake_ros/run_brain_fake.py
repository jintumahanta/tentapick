"""Runs brain_node (the real ROS glue code) on a fake rclpy + fake world, without ROS or Gazebo:
auto sorting through the controller actions and grasp-lock topics, then the gesture TCP link and follow mode.
  python3 run_brain_fake.py [seed]"""
import sys, json, time, threading, socket
import os
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fakeros
from fakeros import publish, BUS, ActionClient, Msg
sys.path.insert(0, os.path.join(HERE, "..", "..", "src", "tentapick"))
import numpy as np
from tentapick.kinematics import Robot
from tentapick.scene import Scene
from tentapick.objects import random_objects
from tentapick.depthsim import intrinsics, render_depth
from tentapick.collision import CollisionModel
from tentapick.hand import closure_to_fingers
from sensor_msgs.msg import JointState, Image, CameraInfo
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped

R, S = Robot(), Scene()
cm0 = CollisionModel(R, None, margin=0.0)
W = dict(q=np.zeros(6), qf=np.zeros(15), att=None)
objs = random_objects(S, np.random.default_rng(int(sys.argv[1]) if len(sys.argv) > 1 else 3), 4)
lock = threading.Lock()

def js():
    publish("/joint_states", JointState(R.arm_joints + R.finger_joints, list(W["q"]) + list(W["qf"])))

def carry():
    if W["att"] is not None:
        i, Trel = W["att"]
        objs[i]["pos"] = (R.fk_all(W["q"])["link_6"] @ Trel)[:3, 3]

def arm(goal):
    p = goal.trajectory.points[-1]
    with lock:
        W["q"] = np.array(p.positions); carry()
    js(); time.sleep(0.01)
    return Msg(error_code=0)

def hand(goal):
    with lock:
        W["qf"] = np.array(goal.trajectory.points[-1].positions)
    js(); time.sleep(0.01)
    return Msg(error_code=0)
ActionClient.HANDLERS["/arm_controller/follow_joint_trajectory"] = arm
ActionClient.HANDLERS["/hand_controller/follow_joint_trajectory"] = hand

# follow mode streams to the controllers' topics: the fake robot is where the newest target is
def arm_stream(m):
    with lock:
        W["q"] = np.array(m.points[-1].positions); carry()
    js()
def hand_stream(m):
    with lock:
        W["qf"] = np.array(m.points[-1].positions)
    js()
BUS.setdefault("/arm_controller/joint_trajectory", []).append(arm_stream)
BUS.setdefault("/hand_controller/joint_trajectory", []).append(hand_stream)

# like Gazebo's DetachableJoint: attach / detach only when the state changes, and answer on .../state
def mk_att(k):
    def f(m):
        if W["att"] is not None:
            return
        T6 = R.fk_all(W["q"])["link_6"]; To = np.eye(4); To[:3, 3] = objs[k]["pos"]
        W["att"] = (k, np.linalg.inv(T6) @ To); print("   [world] attached obj_%d" % k)
        publish("/tentapick/obj_%d/state" % k, String("attached"))
    return f
def mk_det(k):
    def f(m):
        if W["att"] is not None and W["att"][0] == k:
            p = objs[k]["pos"]; objs[k]["pos"] = np.array([p[0], p[1], S.support_height(p[:2]) + objs[k]["size"][2] / 2])
            W["att"] = None; print("   [world] detached obj_%d -> %s" % (k, S.where(objs[k]["pos"])))
            publish("/tentapick/obj_%d/state" % k, String("detached"))
    return f
for k in range(len(objs)):
    BUS.setdefault("/tentapick/obj_%d/attach" % k, []).append(mk_att(k))
    BUS.setdefault("/tentapick/obj_%d/detach" % k, []).append(mk_det(k))

K = intrinsics(640, 400, R.P["camera"]["hfov_rad"])
def camera():
    info = CameraInfo(); info.k = list(K.ravel())
    while True:
        publish("/wrist_camera/camera_info", info)
        t = time.time() - fakeros.CLOCK0          # stamp = when the picture is taken
        with lock:
            q, c = W["q"].copy(), 0.6
            T = R.fk_all(q, W["qf"])["camera_optical_frame"]
            hand = ["link_6"] + ["f%d_%d" % (a, b) for a in range(1, 6) for b in range(1, 4)]
            # finger closure from the finger joint positions
            boxes = []
            Tall = R.fk_all(q, W["qf"])
            for link in hand:
                A = Tall[link]
                for kind, xyz, rpy, dims in R.collision[link]:
                    from tentapick.kinematics import rpy_matrix
                    h = np.asarray(dims) / 2 if kind == "box" else np.array([dims[0], dims[0], dims[1] / 2])
                    boxes.append((A[:3, :3] @ xyz + A[:3, 3], h, A[:3, :3] @ rpy_matrix(*rpy)))
            ob = [dict(o) for o in objs]
        d = render_depth(T, K, 640, 400, S, ob, boxes)
        d[np.isnan(d)] = np.inf
        m = Image(); m.height, m.width, m.step, m.encoding = 400, 640, 640 * 4, "32FC1"; m.data = d.astype(np.float32).tobytes()
        m.header.stamp.sec, m.header.stamp.nanosec = int(t), int((t % 1) * 1e9)
        publish("/wrist_camera/depth_image", m)
        for o in objs:      # like the PosePublisher in each object's SDF: one topic per object
            publish("/tentapick/%s/pose" % o["name"], PoseStamped(*[float(v) for v in o["pos"]]))
        time.sleep(0.1)
threading.Thread(target=camera, daemon=True).start()
js()
publish("/tentapick/objects", String(json.dumps([dict(name=o["name"], shape=o["shape"], size=[float(v) for v in o["size"]], pos=[float(v) for v in o["pos"]]) for o in objs])))

from tentapick.brain_node import Brain
b = Brain()
status = {}
BUS.setdefault("/tentapick/status", []).append(lambda m: status.update(json.loads(m.data)))
def wait_idle(t=600):
    time.sleep(1.0); t0 = time.time()
    while time.time() - t0 < t:
        if status.get("state") == "idle": return True
        time.sleep(0.2)
    return False
wait_idle()
print("=== AUTO")
publish("/tentapick/cmd", String(json.dumps({"cmd": "auto"})))
wait_idle()
for o in objs: print(o["name"], o["shape"], "->", S.where(o["pos"]), "want", S.rules[o["shape"]])
print("=== TCP client: scene + joystick follow")
c = socket.create_connection(("127.0.0.1", 5055)); c.settimeout(3)
data = c.recv(65536).split(b"\n")[0]; sc = json.loads(data); print("scene keys", list(sc.keys()), "shelves", len(sc["shelves"]))
joy = {}
def reader():
    buf = b""
    while True:
        try:
            d = c.recv(65536)
        except OSError:
            continue
        if not d:
            return
        buf += d
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            m = json.loads(line)
            if m.get("type") == "joy_state":
                joy.update(m)
threading.Thread(target=reader, daemon=True).start()
c.sendall((json.dumps({"type": "cmd", "cmd": "mode", "mode": "follow"}) + "\n").encode())
t0 = time.time()
while "palm on the dot" not in status.get("message", "") and time.time() - t0 < 60:
    time.sleep(0.1)
print("brain says:", status.get("message"))
def drive(v, secs, closure=0.0, state="active"):
    t1 = time.time()
    while time.time() - t1 < secs:
        c.sendall((json.dumps({"type": "joy", "state": state, "v": v, "closure": closure, "speed": 1.0}) + "\n").encode())
        time.sleep(1 / 30)
def cyl():
    p = R.fk(W["q"])[:3, 3]
    return np.array([np.degrees(np.arctan2(p[1], p[0])), np.hypot(p[0], p[1]), p[2]])
checks = []
def check(name, ok, info):
    checks.append(ok); print("%-34s %s   %s" % (name, "OK" if ok else "FAILED", info))
drive([0, 0, 0], 0.3)
for name, v, axis, sign in (("palm right -> turns right", [0.6, 0, 0], 0, -1), ("palm left -> turns left", [-0.6, 0, 0], 0, 1),
                            ("palm up -> goes up", [0, 0.6, 0], 2, 1), ("palm down -> goes down", [0, -0.6, 0], 2, -1),
                            ("reach out", [0, 0, 0.6], 1, 1), ("fold in", [0, 0, -0.6], 1, -1)):
    a0 = cyl(); drive(v, 1.0); drive([0, 0, 0], 0.4); d = cyl() - a0
    others = [abs(d[i]) * (1 if i else 0.01) for i in range(3) if i != axis]
    check(name, sign * d[axis] > (2.0 if axis == 0 else 0.02) and max(others) < 0.01, "change (deg, m, m) %s" % np.round(d, 3))
a0 = cyl(); drive([0, 0, 0], 1.0, state="none"); check("no hand -> holds still", np.allclose(cyl(), a0, atol=1e-4), "")
drive([0, -1, 0], 4.0)                                    # read while still pushing down
check("down until it can't, says so", "down" in joy.get("blocked", ""), "blocked: %r, cup height %.3f" % (joy.get("blocked"), cyl()[2]))
drive([0, 0, 0], 0.5, closure=1.0); qf_closed = W["qf"].copy()
drive([0, 0, 0], 0.3, closure=0.0); qf_open = W["qf"].copy()
check("fingers close and open at once", np.max(qf_closed) > 1.0 and np.max(qf_open) < 0.05,
      "closed max %.2f rad, open max %.2f rad" % (np.max(qf_closed), np.max(qf_open)))
c.sendall((json.dumps({"type": "cmd", "cmd": "mode", "mode": "idle"}) + "\n").encode())
time.sleep(1.0)
print("status", status.get("message"))
print("FOLLOW CHECKS: %d/%d" % (sum(checks), len(checks)))
