"""
check_sim: a one-minute self-test of the Gazebo lab. Start the simulation, wait until it prints
"at home", then in a second terminal:

  ros2 run tentapick check_sim

It checks the chain in order and stops at the first broken link, saying what to do about it:
  0. exactly one simulation is running
  1. simulation clock, real-time factor
  2. joint states (controllers)
  3. wrist depth camera: images arrive and contain valid depth
  4. the brain is running
  5. a test box can be spawned in the pick area (Gazebo's create service, through the bridge or gz)
  6. Gazebo confirms that its grasp-lock joint is released
  7. the box is where it was put
  8. the robot's own scan finds it, in the right place, as a box
It uses the same LabClient as the trial runner, so a pass here means the trials' setup works.
"""
import json
import os
import subprocess
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, String

from .depthsim import intrinsics
from .kinematics import Robot
from .lab import LabClient, obj_name
from .scene import Scene
from .worldgen import MAX_OBJECTS

RESTART = ("Stop the simulation (Ctrl+C), run  pkill -9 -f 'gz sim'  and start it again with "
           "ros2 launch tentapick sim.launch.py")
RENDER_FIX = ("Gazebo's renderer gives no depth images in this setup. Update WSL ('wsl --update' in Windows "
              "PowerShell, then 'wsl --shutdown'), or start the simulation with software rendering: "
              "'export LIBGL_ALWAYS_SOFTWARE=1' before 'ros2 launch tentapick sim.launch.py' (slower, but works).")


def gazebo_servers(world):
    """how many Gazebo servers offer this world (gz command line, same partition as sim.launch.py)"""
    env = dict(os.environ)
    env.setdefault("GZ_PARTITION", "tentapick")
    env.setdefault("GZ_IP", "127.0.0.1")
    try:
        out = subprocess.run(["gz", "service", "-i", "-s", "/world/%s/create" % world], capture_output=True,
                             text=True, timeout=10, env=env).stdout
    except Exception:
        return None                                   # no gz command line: skip this part of check 0
    return sum(1 for line in out.splitlines() if line.strip().startswith("tcp://"))


class Check(Node):
    def __init__(self):
        super().__init__("tentapick_check")
        self.S, self.R = Scene(), Robot()
        self.lab = LabClient(self, self.S.world_name)
        self.name = obj_name(MAX_OBJECTS - 1)
        c = self.S.pick_center
        self.box = dict(name=self.name, shape="box", pos=np.array([c[0], c[1], 0.025]), size=np.array([0.060, 0.050, 0.050]),
                        yaw=0.3, mass=0.10, color=(0.90, 0.10, 0.10))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.clock, self.js, self.depth, self.info, self.status = [], None, None, None, {}
        self.dets, self.messages = None, []
        self.create_subscription(Clock, "/clock", lambda m: self.clock.append((time.time(), m.clock.sec + 1e-9 * m.clock.nanosec)),
                                 qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", lambda m: setattr(self, "js", m), 10)
        self.create_subscription(Image, "/wrist_camera/depth_image", lambda m: setattr(self, "depth", m), 2)
        self.create_subscription(CameraInfo, "/wrist_camera/camera_info", lambda m: setattr(self, "info", m), 2)
        self.create_subscription(String, "/tentapick/status", self.on_status, 10)
        self.create_subscription(String, "/tentapick/detections", lambda m: setattr(self, "dets", (time.time(), json.loads(m.data))),
                                 latched)
        self.pub_trigger = self.create_publisher(Bool, "/wrist_camera/trigger", 10)
        self.pub_cmd = self.create_publisher(String, "/tentapick/cmd", 10)
        self.pub_objs = self.create_publisher(String, "/tentapick/objects", latched)

    def on_status(self, m):
        self.status = json.loads(m.data)
        msg = self.status.get("message", "")
        if not self.messages or self.messages[-1] != msg:
            self.messages.append(msg)

    def wait(self, secs, cond=lambda: False):
        return self.lab.spin(secs, cond)

    def cmd(self, **c):
        self.pub_cmd.publish(String(data=json.dumps(c)))

    @staticmethod
    def say(n, ok, text, fix=None):
        print("%s %d. %s" % ("PASS" if ok else "FAIL", n, text), flush=True)
        if not ok and fix:
            print("       -> " + fix, flush=True)
        return ok

    # ------------------------------------------------------------------ the checks
    def run(self):
        print("TentaPick simulation self-test\n", flush=True)
        checks = [self.c_single, self.c_clock, self.c_joints, self.c_camera, self.c_brain, self.c_spawn,
                  self.c_release, self.c_in_place, self.c_scan]
        ok = True
        for n, c in enumerate(checks):
            if not c(n):
                ok = False
                break
        if ok:
            self.lab.remove(self.name)
            self.pub_objs.publish(String(data="[]"))
            self.cmd(cmd="reset")
            self.wait(0.5)
            print("\nALL CHECKS PASSED: run the trials (ros2 run tentapick trial_runner ...)", flush=True)
        else:
            if self.name in self.lab.poses:
                print("\nThe red test box (%s) stays in the world so you can look at it; the next check_sim or "
                      "trial_runner removes it." % self.name, flush=True)
            print("\nStopped at the first problem above.", flush=True)
        return ok

    def c_single(self, n):
        # let ROS discovery fill the graph: at least 2 s, up to 15 s while the controller manager is not seen
        t0, names = time.time(), []
        while time.time() - t0 < 15.0:
            self.wait(0.5)
            names = [nm for nm, ns in self.get_node_names_and_namespaces()]
            if time.time() - t0 >= 2.0 and "controller_manager" in names:
                break
        dup = ["%d x %s" % (names.count(k), k) for k in ("controller_manager", "tentapick_brain", "ros_gz_bridge")
               if names.count(k) > 1]
        servers = gazebo_servers(self.S.world_name)
        if dup or (servers is not None and servers > 1):
            what = dup + (["%d Gazebo servers" % servers] if servers and servers > 1 else [])
            return self.say(n, False, "more than one simulation is running: " + ", ".join(what), RESTART)
        if "controller_manager" not in names:
            return self.say(n, False, "no simulation running (no controller_manager node)",
                            "Start it first: ros2 launch tentapick sim.launch.py, and wait until it says 'at home'.")
        return self.say(n, True, "exactly one simulation running")

    def c_clock(self, n):
        if not self.wait(10.0, lambda: len(self.clock) > 0):
            return self.say(n, False, "no /clock from Gazebo", "The ros_gz bridge is not running: " + RESTART)
        self.wait(3.0)
        (w0, s0), (w1, s1) = self.clock[0], self.clock[-1]
        if s1 <= s0:
            return self.say(n, False, "the simulation clock is not moving", "Press play in Gazebo (the launch file starts it running).")
        rtf = (s1 - s0) / max(w1 - w0, 1e-6)
        return self.say(n, True, "simulation clock running, real-time factor %.2f%s" % (rtf, " (slow: trials take longer)" if rtf < 0.3 else ""))

    def c_joints(self, n):
        ok = self.wait(5.0, lambda: self.js is not None and "joint_1" in self.js.name)
        return self.say(n, ok, "joint states arrive" if ok else "no joint states for the arm",
                        "The controllers are not running: 'ros2 control list_controllers' must show three active.")

    def c_camera(self, n):
        # the camera renders when triggered (as the brain does for each picture): ask for one every second
        t0, got = time.time(), False
        while time.time() - t0 < 15.0 and not got:
            self.pub_trigger.publish(Bool(data=True))
            got = self.wait(1.0, lambda: self.depth is not None)
        if not got:
            return self.say(n, False, "no images on /wrist_camera/depth_image", RENDER_FIX)
        m = self.depth
        if m.encoding.lower() != "32fc1":
            return self.say(n, False, "depth image encoding is %s, expected 32FC1" % m.encoding)
        d = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.step // 4)[:, :m.width]
        valid = np.isfinite(d) & (d > 0)
        if valid.mean() < 0.01:
            return self.say(n, False, "depth images arrive but are empty (%.1f %% valid pixels)" % (100 * valid.mean()), RENDER_FIX)
        cam = self.R.P["camera"]
        Km = intrinsics(cam["width"], cam["height"], cam["hfov_rad"])
        note = ""
        if self.wait(5.0, lambda: self.info is not None) and not np.allclose(np.array(self.info.k).reshape(3, 3), Km, rtol=0.05, atol=2.0):
            note = "; camera_info differs from the URDF camera (the brain uses the URDF values)"
        return self.say(n, True, "depth camera: %dx%d, %.0f %% valid pixels%s" % (m.width, m.height, 100 * valid.mean(), note))

    def c_brain(self, n):
        if not self.wait(15.0, lambda: bool(self.status)):
            return self.say(n, False, "the brain is not running (no /tentapick/status)",
                            "sim.launch.py starts it after the controllers; look for errors from [brain] in that terminal.")
        if self.status.get("state") != "idle":
            print("       (the brain is busy: '%s', waiting)" % self.status.get("message"), flush=True)
            self.wait(180.0, lambda: self.status.get("state") == "idle")
        return self.say(n, self.status.get("state") == "idle", "brain running and idle", "The brain stayed busy for 3 minutes: " + RESTART)

    def c_spawn(self, n):
        if not self.lab.services_ready(20):
            return self.say(n, False, "Gazebo's create / remove services for world '%s' cannot be reached (neither as ROS "
                            "services through the bridge nor with the gz command line)" % self.S.world_name,
                            "Rebuild (colcon build), source install/setup.bash in both terminals, then " + RESTART)
        if self.lab.clear():                             # the pick area must be empty for this test
            return self.say(n, False, "objects from before could not be removed", RESTART)
        ok, why = self.lab.spawn(self.box)
        return self.say(n, ok, "red test box spawned in the pick area (via %s)" % self.lab.backend_text() if ok else
                        "could not spawn the test box: " + why, RESTART)

    def c_release(self, n):
        pending = self.lab.release([self.name])
        return self.say(n, not pending, "Gazebo confirmed the grasp-lock release" if not pending else
                        "no 'detached' answer from the test box's grasp lock", "Messages between ROS and Gazebo are lost: " + RESTART)

    def c_in_place(self, n):
        bad = self.lab.misplaced([self.box], tol=0.02, wait=2.0)
        p = self.lab.poses.get(self.name)
        if bad:
            return self.say(n, False, "; ".join(bad), "The box did not stay where it was spawned.")
        return self.say(n, True, "test box at (%.3f, %.3f, %.3f), where it was put" % tuple(p))

    def c_scan(self, n):
        self.pub_objs.publish(String(data=json.dumps([dict(name=self.name, shape="box", size=self.box["size"].tolist(),
                                                           pos=self.box["pos"].tolist())])))
        self.messages = []
        t0 = time.time()
        self.cmd(cmd="reset")
        self.wait(0.3)
        self.cmd(cmd="scan")
        self.wait(5.0, lambda: self.status.get("state") == "busy")
        done = self.wait(300.0, lambda: self.status.get("state") == "idle" and self.dets is not None and self.dets[0] > t0)
        lines = [m for m in self.messages if m.startswith("scan") or m.startswith("error")]
        for m in lines:
            print("       brain: " + m, flush=True)
        if not done:
            return self.say(n, False, "the scan did not finish within 5 minutes", "Watch the brain's output in the simulation terminal.")
        dets = self.dets[1]
        if not dets:
            return self.say(n, False, "the scan found nothing",
                            "The numbers in the brain's scan line show where the points are lost (the first 0).")
        c = np.array([d["center"] for d in dets])
        i = int(np.argmin(np.linalg.norm(c[:, :2] - self.box["pos"][:2], axis=1)))
        err = float(np.linalg.norm(c[i, :2] - self.box["pos"][:2]))
        return self.say(n, err < 0.03 and dets[i]["shape"] == "box",
                        "scan found %d object(s); nearest: %s, %.0f mm from the test box" % (len(dets), dets[i]["shape"], 1000 * err),
                        "The camera pose used by the brain does not match the Gazebo camera.")


def main():
    rclpy.init()
    node = Check()
    ok = False
    try:
        ok = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    main()
