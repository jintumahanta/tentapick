"""
cmd: tell the robot what to do from a terminal, and watch it do it.

  ros2 run tentapick cmd new 4         4 new random objects in the pick area (simulation)
  ros2 run tentapick cmd auto          sort everything by shape
  ros2 run tentapick cmd scan          look at the pick area and list what is there
  ros2 run tentapick cmd pick 2 C      object 2 (as numbered by the last scan) to shelf C
  ros2 run tentapick cmd home | stop | clear

It prints what the robot says until it is idle again (Ctrl+C stops waiting, not the robot; 'cmd stop'
stops the robot). The same commands come from the gesture app.
"""
import json
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

USAGE = __doc__.strip().split("\n\n")[1]


def parse(argv):
    if not argv:
        return None
    c, rest = argv[0].lower(), argv[1:]
    if c in ("new", "new_objects"):
        return dict(cmd="new_objects", objects=int(rest[0]) if rest else 4)
    if c in ("auto", "scan", "home", "stop", "reset"):
        return dict(cmd=c)
    if c == "pick" and len(rest) == 2:
        return dict(cmd="pick_place", object=int(rest[0]), target=rest[1].upper())
    if c == "clear":
        return dict(lab="clear")
    return None


class Cmd(Node):
    def __init__(self):
        super().__init__("tentapick_cmd")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.status, self.lab, self.dets = {}, {}, None
        self.create_subscription(String, "/tentapick/status", lambda m: setattr(self, "status", json.loads(m.data)), 10)
        self.create_subscription(String, "/tentapick/lab_status", lambda m: setattr(self, "lab", json.loads(m.data)), latched)
        self.create_subscription(String, "/tentapick/detections", lambda m: setattr(self, "dets", (time.time(), json.loads(m.data))),
                                 latched)
        self.pub = self.create_publisher(String, "/tentapick/cmd", 10)
        self.pub_lab = self.create_publisher(String, "/tentapick/lab_cmd", 10)

    def spin_for(self, secs, cond=lambda: False):
        t0 = time.time()
        while time.time() - t0 < secs:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
        return cond()

    def run(self, c):
        if not self.spin_for(10.0, lambda: bool(self.status)):
            print("no answer from the brain (/tentapick/status): is the simulation running?")
            return 1
        pub = self.pub_lab if "lab" in c else self.pub
        # a message published before the receiver has found this new node is lost: wait until it has
        if not self.spin_for(10.0, lambda: pub.get_subscription_count() > 0):
            print("nobody listens on %s: is the simulation running?" % pub.topic_name)
            return 1
        self.spin_for(0.3)
        if "lab" in c:
            seq0 = self.lab.get("seq", -1)
            self.pub_lab.publish(String(data=json.dumps(dict(cmd=c["lab"]))))
            ok = self.spin_for(60.0, lambda: self.lab.get("seq", -1) > seq0 and self.lab.get("state") != "busy")
            print(self.lab.get("message") if ok else "no answer from lab_node (simulation only)")
            return 0 if ok and self.lab.get("state") == "ready" else 1
        t0 = time.time()
        last = self.status.get("message")                 # only what the robot says from now on is printed
        self.pub.publish(String(data=json.dumps(c)))
        if c["cmd"] in ("stop", "reset"):
            self.spin_for(1.0)
            print("%s sent" % c["cmd"])
            return 0
        if not self.spin_for(5.0, lambda: self.status.get("state") == "busy" or self.status.get("message") != last):
            print("the brain did not start on it (still: %s)" % last)
            return 1
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.1)
                msg = self.status.get("message")
                if msg != last:
                    print("[%5.0f s] %s" % (time.time() - t0, msg), flush=True)
                    last = msg
                if self.status.get("state") == "idle" and time.time() - t0 > 3.0:
                    break
        except (KeyboardInterrupt, ExternalShutdownException):
            print("(stopped waiting; the robot carries on. 'ros2 run tentapick cmd stop' stops it)")
            return 0
        if c["cmd"] == "scan" and self.dets and self.dets[0] >= t0:
            for d in self.dets[1]:
                print("  object %d: %s at (%.2f, %.2f)" % (d["id"], d["shape"], d["center"][0], d["center"][1]))
        return 0


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    argv = rclpy.utilities.remove_ros_args(["x"] + argv)[1:]
    c = parse(argv)
    if c is None:
        print(USAGE)
        raise SystemExit(2)
    rclpy.init()
    node = Cmd()
    try:
        code = node.run(c)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
