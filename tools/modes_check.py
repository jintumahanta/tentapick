"""
Mode switching in Gazebo, as the gesture app does it: auto sorting runs, you press P (no S first), then
choose an object and a shelf at once. Measures how long the arm takes to stop, whether the request is
taken the first time, how long until the arm moves for it, and whether the object ends on that shelf.
Also: S during auto stops the arm quickly.

  ros2 launch tentapick sim.launch.py gui:=false        (first terminal, wait for the objects)
  python3 ~/tentapick_ws/tools/modes_check.py            (second terminal, workspace sourced)
"""
import os
import sys
import threading
import time

import numpy as np
import rclpy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from follow_check import Watch, App      # noqa: E402
from tentapick.scene import Scene        # noqa: E402


def main():
    rclpy.init()
    w = Watch()
    threading.Thread(target=rclpy.spin, args=(w,), daemon=True).start()
    S = Scene()
    results = []

    def check(name, ok, info=""):
        results.append(bool(ok))
        print("%-46s %s   %s" % (name, "OK" if ok else "FAILED", info), flush=True)

    def wait(cond, secs):
        t0 = time.time()
        while time.time() - t0 < secs:
            if cond():
                return time.time() - t0
            time.sleep(0.05)
        return None

    def speed():
        """largest arm joint speed over the last 0.2 s of simulation time"""
        if len(w.js) < 3:
            return 0.0
        t_end = w.js[-1][0]
        seg = [(t, q) for t, q, qd, qf in w.js[-60:] if t > t_end - 0.2]
        if len(seg) < 2:
            return 0.0
        return float(np.max(np.abs(seg[-1][1] - seg[0][1])) / max(seg[-1][0] - seg[0][0], 1e-3))

    def busy_job():
        return w.status.get("job", "")

    wait(lambda: "at home" in w.status.get("message", ""), 240)
    wait(lambda: len(w.objects) > 0 and w.lab.get("state") == "ready", 120)
    app = App()
    for rnd, delay in enumerate((12.0, 30.0)):
        if rnd:
            app.send({"type": "cmd", "cmd": "new_objects", "objects": 4})
            wait(lambda: "objects in the pick area" in w.status.get("message", ""), 180)
            wait(lambda: busy_job() == "", 120)
        app.send({"type": "cmd", "cmd": "auto"})
        wait(lambda: busy_job() == "auto", 20)
        time.sleep(delay)                                   # somewhere in the middle of sorting

        app.send({"type": "cmd", "cmd": "mode", "mode": "point"})
        t_stop = wait(lambda: busy_job() != "auto", 30)
        t_still = wait(lambda: speed() < 0.03, 30)
        check("round %d: P during auto stops auto" % rnd, t_stop is not None and t_stop < 3.0,
              "auto job ended after %s s, arm still after %s s (wall clock)" % (None if t_stop is None else round(t_stop, 2),
                                                                                None if t_still is None else round(t_still, 2)))
        wait(lambda: busy_job() == "", 60)                  # a scan only if nothing was known yet
        objs = [n for n, o in w.objects.items() if n in w.poses and S.in_pick_area(w.poses[n][:2]) and o["shape"] != "small"]
        time.sleep(1.0)
        known = app.scene.get("objects", [])                 # what the app's map shows: what you would point at
        target = None
        for n in objs:                                       # a map object that matches a real object still in the area
            p = w.poses[n]
            d = min(known, key=lambda d: np.hypot(d["x"] - p[0], d["y"] - p[1]), default=None)
            if d is not None and np.hypot(d["x"] - p[0], d["y"] - p[1]) < 0.04:
                target = (n, d["id"])
                break
        if target is None:
            check("round %d: an object to point at" % rnd, False, "none known in the pick area")
            continue
        name, det_id = target
        shelf = S.rules[w.objects[name]["shape"]]

        q0 = w.js[-1][1].copy()
        app.send({"type": "cmd", "cmd": "pick_place", "object": det_id, "target": shelf})
        t_ack = wait(lambda: "got it" in w.status.get("message", "") or busy_job() == "pick_place", 5)
        t_move = wait(lambda: np.max(np.abs(w.js[-1][1] - q0)) > 0.02, 30)
        t_done = wait(lambda: busy_job() == "" and "->" in w.status.get("message", ""), 300)
        time.sleep(1.0)
        where = S.where(w.poses[name])
        check("round %d: point request taken the first time" % rnd, t_ack is not None, "acknowledged after %s s" % (None if t_ack is None else round(t_ack, 2)))
        check("round %d: %s -> %s, on the shelf" % (rnd, w.objects[name]["shape"], shelf), where == shelf,
              "arm moving after %s s, done after %s s, object on %s" % (None if t_move is None else round(t_move, 1),
                                                                       None if t_done is None else round(t_done, 1), where))
    # S during auto
    app.send({"type": "cmd", "cmd": "new_objects", "objects": 4})
    wait(lambda: "objects in the pick area" in w.status.get("message", ""), 180)
    wait(lambda: busy_job() == "", 120)
    app.send({"type": "cmd", "cmd": "auto"})
    wait(lambda: busy_job() == "auto", 20)
    time.sleep(20.0)
    app.send({"type": "cmd", "cmd": "stop"})
    t_stop = wait(lambda: busy_job() == "", 30)
    t_still = wait(lambda: speed() < 0.03, 30)
    check("S during auto stops at once", t_stop is not None and t_stop < 3.0,
          "job ended after %s s, arm still after %s s" % (None if t_stop is None else round(t_stop, 2),
                                                          None if t_still is None else round(t_still, 2)))
    print("MODES CHECK: %d/%d passed" % (sum(results), len(results)), flush=True)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
