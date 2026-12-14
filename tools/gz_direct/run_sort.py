"""
TentaPick in REAL Gazebo without ROS: the lab world, the robot (Gazebo's own joint controllers in place
of ros2_control), random objects, and the real Sorter in auto mode. Prints where every object ended up
and saves an overview picture before and after.

  sudo apt install python3-gz-transport13 python3-gz-msgs10        (once)
  cd ~/tentapick_ws && /usr/bin/python3 tools/gz_direct/run_sort.py --seed 1 --objects 4

Use it to tell a Gazebo problem from a ROS one: if this sorts the objects but the ROS simulation does
not, the problem is in the ROS side (bridge, controllers, brain node). It runs in its own gz-transport
partition, so it does not disturb (and is not disturbed by) a running ROS simulation.
"""
import argparse
import os
import signal
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, "..", "..", "src"))
sys.path.insert(0, os.path.join(SRC, "tentapick"))
sys.path.insert(0, HERE)
os.environ.update(GZ_PARTITION="tentapick_direct", GZ_IP="127.0.0.1",
                  GZ_SIM_RESOURCE_PATH=SRC + os.pathsep + os.environ.get("GZ_SIM_RESOURCE_PATH", ""))

from tentapick.objects import object_sdf, random_objects       # noqa: E402
from tentapick.scene import Scene                              # noqa: E402
from tentapick.kinematics import Robot                         # noqa: E402
from tentapick.collision import CollisionModel                 # noqa: E402
from tentapick.planner import Planner                          # noqa: E402
from tentapick.tasks import Sorter                             # noqa: E402
from tentapick.fakesim import score                            # noqa: E402

OVERVIEW = '''
  <model name="overview_cam"><static>true</static><pose>1.25 0.95 0.95 0 0.52 -2.45</pose>
    <link name="l"><sensor name="overview" type="camera"><topic>overview</topic><update_rate>2</update_rate>
      <camera><horizontal_fov>1.05</horizontal_fov><image><width>960</width><height>720</height></image>
      <clip><near>0.05</near><far>10</far></clip></camera></sensor></link></model>
</world>'''


def gz(args, timeout=40):
    p = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
    return (p.stdout + p.stderr).strip()


def create(path, name):
    return gz(["gz", "service", "-s", "/world/pick_lab/create", "--reqtype", "gz.msgs.EntityFactory",
               "--reptype", "gz.msgs.Boolean", "--timeout", "20000", "--req", 'sdf_filename: "%s" name: "%s"' % (path, name)])


def save_overview(node_img, fn):
    try:
        from PIL import Image
    except ImportError:
        print("(no pictures: sudo apt install python3-pil)")
        return
    t0 = time.time()
    m = node_img.get(newer_than=t0, timeout=30)
    if m is None:
        print("no overview image")
        return
    Image.fromarray(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)).save(fn)
    print("saved", fn)


class Latest:
    def __init__(self, node, topic, cls):
        self.v = None
        node.subscribe(cls, topic, lambda m: setattr(self, "v", (time.time(), m)))

    def get(self, newer_than=0.0, timeout=10.0):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.v and self.v[0] > newer_than:
                return self.v[1]
            time.sleep(0.05)
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--objects", type=int, default=4)
    ap.add_argument("--out", default=os.path.expanduser("~/tentapick_direct"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if not os.path.exists(os.path.join(HERE, "robot_direct.sdf")):
        import make_robot
        make_robot.main()
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image as GzImage
    from gzio import GzIO

    world = os.path.join(a.out, "world_direct.sdf")
    open(world, "w").write(open(os.path.join(SRC, "tentapick", "worlds", "pick_lab.sdf")).read().replace("</world>", OVERVIEW, 1))
    log_f = open(os.path.join(a.out, "gazebo.log"), "w")
    server = subprocess.Popen(["gz", "sim", "-s", "-r", "-v", "2", world], stdout=log_f, stderr=subprocess.STDOUT,
                              preexec_fn=os.setsid)
    T0 = time.time()

    def log(s):
        print("%6.1f  %s" % (time.time() - T0, s), flush=True)
    try:
        for _ in range(120):
            time.sleep(0.5)
            if "/world/pick_lab/create" in gz(["gz", "service", "-l"], 10):
                break
        else:
            raise RuntimeError("Gazebo did not start; see %s" % log_f.name)
        R, S = Robot(), Scene()
        cm = CollisionModel(R, S)
        log("robot: " + create(os.path.join(HERE, "robot_direct.sdf"), "tentapick"))
        objs = random_objects(S, np.random.default_rng(a.seed), a.objects)
        io = GzIO(R, S, [o["name"] for o in objs], log=log)
        io.sizes = {o["name"]: o["size"] for o in objs}
        io.shapes = {o["name"]: o["shape"] for o in objs}
        io.wait_ready()
        so = Sorter(R, S, cm, Planner(R, cm, seed=a.seed), io)
        so.home()
        for o in objs:
            p = os.path.join(a.out, "%s.sdf" % o["name"])
            open(p, "w").write(object_sdf(o))
            log("spawn %s (%s) at %s: %s" % (o["name"], o["shape"], np.round(o["pos"], 3), create(p, o["name"])))
        time.sleep(1.0)
        for o in objs:
            io._lock(o["name"], False)              # objects appear grasp-locked to the hand: free them
        time.sleep(1.0)
        node = Node()
        ov = Latest(node, "overview", GzImage)
        save_overview(ov, os.path.join(a.out, "before_seed%d.png" % a.seed))
        so.sort_all()
        time.sleep(2.0)
        final = [dict(name=o["name"], shape=o["shape"], pos=io.poses[o["name"]]) for o in objs]
        rows = score(S, final)
        for r in rows:
            log("%s %-5s should go to %s, is on %s: %s" % (r["name"], r["shape"], r["want"], r["got"], "OK" if r["ok"] else "WRONG"))
        log("RESULT: %d/%d on the right shelf" % (sum(r["ok"] for r in rows), len(rows)))
        save_overview(ov, os.path.join(a.out, "after_seed%d.png" % a.seed))
    finally:
        try:
            os.killpg(server.pid, signal.SIGKILL)
        except Exception:
            pass


if __name__ == "__main__":
    main()
