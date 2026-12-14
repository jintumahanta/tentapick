"""
Pick-and-place logic, independent of ROS: the same code runs against Gazebo (through brain_node's
RosIO) and against the offline FakeIO in fakesim.py.

The robot I/O object must provide:
  joints() -> q (6,) | execute(path, times, vels=None) -> bool | hand(closure, wait=True) | suction(on)
  holding() -> bool | capture() -> (depth, K, T_cam) | log(text) | stop_requested() -> bool
"""
import itertools
import math
import time
import numpy as np
from .kinematics import Rz, Ry, look_rotation
from .collision import object_box, held_spheres
from .hand import PRE_CURL
from . import perception

TRAVEL_CLOSURE = 0.6          # hand curled while moving around empty (compact, camera less blocked)
GRIP_CLOSURE = 0.85
RELEASE_CLOSURE = 0.0         # fully open before lifting off: partly curled fingertips sit under a ball and scoop it up
FINGER_COMPRESS = 0.022       # how far the cup is pushed in for a finger grasp (cup gives 30 mm)
SUCTION_COMPRESS = 0.004


class Sorter:
    def __init__(self, robot, scene, cm, planner, io):
        self.R, self.S, self.cm, self.pl, self.io = robot, scene, cm, planner, io
        self.closure = TRAVEL_CLOSURE
        self.occupied = {s.name: [] for s in scene.shelves}
        self.placed = []                   # obstacle boxes of the objects already put on shelves
        self.detections = []
        self.held = None
        self.override = {}                 # object id -> shelf (point & command)
        self.report = []

    # ================================================================ helpers
    def ctx(self, closure=None, held=None, ignore_ids=(), table=True, extra=()):
        boxes = [object_box("obj%d" % d["id"], d["center"], d["size"] + 0.01, d["yaw"])
                 for d in self.detections if d["id"] not in ignore_ids]
        boxes += self.placed                   # never sweep an object off a shelf on the way to the next one
        return dict(closure=self.closure if closure is None else closure, held=held, extra_boxes=boxes + list(extra), table=table)

    def zone_box(self, zone):
        """keep-out box over a zone whose objects are not known yet (the tallest object is 11 cm)"""
        if zone == "pick":
            c, h = self.S.pick_center, self.S.pick_size / 2 + 0.03
            return object_box("zone_pick", (c[0], c[1], 0.075), (2 * h[0], 2 * h[1], 0.15))
        sh = self.S.by_name[zone]
        return ("zone_" + zone, np.array([sh.center[0], sh.center[1], sh.top + 0.075]),
                np.array([sh.size[0] / 2, sh.size[1] / 2, 0.075]),
                np.array([[sh.u[0], sh.v[0], 0], [sh.u[1], sh.v[1], 0], [0, 0, 1.0]]))

    def go(self, q_goal, ctx, speed=0.6):
        q0 = self.io.joints()
        path = self.pl.plan(q0, q_goal, ctx)
        if path is None:
            self.io.log("no collision-free path")
            return False
        return self.io.execute(*self.pl.smooth(path, speed, ramp=0.5, ctx=ctx))

    def straight(self, poses, ctx, tool="cup_tcp", speed=0.25):
        path = self.pl.cartesian(self.io.joints(), poses, tool, ctx)
        if path is None:
            return False
        return self.io.execute(*self.pl.smooth(path, speed, ramp=0.3, ctx=ctx))

    def approach_config(self, p_pre, p_goal, Rt, ctx_pre, ctx_down):
        """an IK solution at p_pre that is free and from which the straight move to p_goal works;
        every IK branch is tried, nearest to the current joints first"""
        q_now = self.io.joints()
        sols = self.R.ik(p_pre, Rt, "cup_tcp", all_solutions=True)
        sols.sort(key=lambda q: float(np.sum(np.abs(q - q_now))))
        for q in sols:
            if self.cm.in_collision(q, **ctx_pre):
                continue
            if self.pl.cartesian(q, self.pl.line(p_pre, p_goal, Rt), "cup_tcp", ctx_down) is not None:
                return q
        return None

    def set_hand(self, c, wait=True):
        self.io.hand(c, wait)
        self.closure = c

    @staticmethod
    def tool_R(xy, tilt_deg=0.0, yaw=0.0):
        """tool axis pointing down, leaning `tilt` outward (away from the base); yaw turns the hand"""
        az = math.atan2(xy[1], xy[0])
        t = math.radians(tilt_deg)
        axis = np.array([math.sin(t) * math.cos(az), math.sin(t) * math.sin(az), -math.cos(t)])
        R0 = look_rotation(axis, up_hint=(math.cos(az), math.sin(az), 0.0))
        return R0 @ np.array([[1, 0, 0], [0, math.cos(yaw), -math.sin(yaw)], [0, math.sin(yaw), math.cos(yaw)]])

    # ================================================================ looking
    def _camera_poses(self, target, dist, shifts=(0.0, 0.08, 0.16, 0.24), rolls=range(0, 360, 45)):
        """candidate camera poses around a target: elevation, side, distance, aim point (past the
        target: the hand hides the lower part of the image) and roll"""
        az0 = math.atan2(target[1], target[0])
        for el in (88, 75, 62, 50):
            for daz in (0, 30, -30, 60, -60, 100, -100, 140, -140, 180):
                for d in dist:
                    for shift in shifts:
                        az = az0 + math.radians(daz) + math.pi
                        e = math.radians(el)
                        back = np.array([math.cos(e) * math.cos(az), math.cos(e) * math.sin(az), math.sin(e)])
                        aim = target - shift * np.array([math.cos(az), math.sin(az), 0.0])
                        cpos = target + d * back
                        zc = aim - cpos
                        zc /= np.linalg.norm(zc)
                        x = np.cross(zc, np.array([0, 0, 1.0]))
                        x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else np.array([1.0, 0, 0])
                        y = np.cross(zc, x)
                        R0 = np.column_stack([x, y, zc])
                        for roll in rolls:
                            a = math.radians(roll)
                            Rc = R0 @ np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
                            yield cpos, Rc

    def _camera_geometry(self):
        if not hasattr(self, "_cam_geo"):
            T0 = self.R.fk_all(np.zeros(6))
            cam_L5 = np.linalg.inv(np.linalg.inv(T0["link_5"]) @ T0["camera_optical_frame"])
            cam = self.R.P["camera"]
            tx = math.tan(cam["hfov_rad"] / 2) * 0.95
            self._cam_geo = (cam_L5, tx, tx * cam["height"] / cam["width"],
                             ["link_6"] + ["f%d_%d" % (k, j) for k in range(1, 6) for j in range(1, 4)])
        return self._cam_geo

    def _view_q(self, cpos, Rc, q_ref):
        """arm joints that put the camera at (cpos, Rc), or None"""
        cam_L5 = self._camera_geometry()[0]
        Tc = np.eye(4)
        Tc[:3, :3], Tc[:3, 3] = Rc, cpos
        T5 = Tc @ cam_L5
        return self.R.ik(T5[:3, 3] + T5[:3, 0] * self.R.tool_d["cup_tcp"], T5[:3, :3], "cup_tcp", q_ref=q_ref)

    def _in_view(self, cpos, Rc, roi_pts):
        """zone points inside the field of view of a camera at (cpos, Rc) (no occlusion)"""
        _, tx, ty, _ = self._camera_geometry()
        Lc = (roi_pts - cpos) @ Rc
        zz = Lc[:, 2]
        return (zz > 0.12) & (zz < 0.85) & (np.abs(Lc[:, 0]) < tx * zz) & (np.abs(Lc[:, 1]) < ty * zz)

    def _view_visibility(self, q, cpos, roi_pts, min_frac=0.3):
        """which zone points the camera sees from q (in its field of view, not hidden by the hand);
        None if the camera is not where it should be or sees less than min_frac of the zone"""
        from .depthsim import _hit_box
        _, tx, ty, hand = self._camera_geometry()
        Tq = self.R.fk_all(q)["camera_optical_frame"]
        if np.linalg.norm(Tq[:3, 3] - cpos) > 0.01:
            return None
        Lc = (roi_pts - Tq[:3, 3]) @ Tq[:3, :3]
        zz = Lc[:, 2]
        vis = (zz > 0.12) & (zz < 0.85) & (np.abs(Lc[:, 0]) < tx * zz) & (np.abs(Lc[:, 1]) < ty * zz)
        if vis.sum() < min_frac * len(roi_pts):
            return None
        dirs = roi_pts - Tq[:3, 3]
        dist_p = np.linalg.norm(dirs, axis=1)
        dirs = dirs / dist_p[:, None]
        hit = np.full(len(dirs), np.inf)
        for c, h, R_ in self.cm.world_boxes(q, TRAVEL_CLOSURE, links=hand):
            _hit_box(Tq[:3, 3], dirs, c, h + 0.01, R_, hit)
        return vis & (hit > dist_p - 0.01)

    def camera_view_configs(self, target, roi_pts, max_views=4, dist=(0.30, 0.38, 0.46), keep_out=()):
        """arm configurations whose wrist camera sees the zone: candidate camera poses around the
        target, each scored by how many zone points it sees without the hand in the way; views are
        picked greedily until 95 % of the zone is covered.
        One view (looking closer at an object): candidates are tried nearest-first and the first one
        that sees 95 % of the object wins.
        Several views (scanning a zone): what each candidate sees does not depend on the objects, so it
        is worked out once per zone and kept; each scan then only checks the candidates for collisions."""
        target = np.asarray(target, float)
        roi_pts = np.asarray(roi_pts, float)
        q_now = self.io.joints()
        ctx = self.ctx(closure=TRAVEL_CLOSURE, extra=keep_out)
        n_roi = len(roi_pts)
        if max_views == 1:
            # poses that could see enough of the object (field of view only, no arm needed), then their arm
            # joints, nearest first; the first one that sees 95 % of the object (hand not in the way) wins
            cands = []
            for cpos, Rc in self._camera_poses(target, dist):
                if self._in_view(cpos, Rc, roi_pts).sum() < 0.3 * n_roi:
                    continue
                q = self._view_q(cpos, Rc, q_now)
                if q is not None:
                    cands.append((float(np.sum(np.abs(q - q_now))), q, cpos))
            cands.sort(key=lambda c: c[0])
            best = None
            for cost, q, cpos in cands:
                if self.cm.in_collision(q, **ctx):
                    continue
                vis = self._view_visibility(q, cpos, roi_pts)
                if vis is None:
                    continue
                if best is None or vis.sum() > best[0].sum():
                    best = (vis, q)
                if vis.sum() >= 0.95 * n_roi:
                    break
            self.last_coverage = float(best[0].mean()) if best is not None else 0.0
            return [best[1]] if best is not None else []
        key = (tuple(np.round(target, 4)), np.round(roi_pts, 4).tobytes(), tuple(dist))
        cache = self.__dict__.setdefault("_view_cache", {})
        if key not in cache:
            static = dict(closure=TRAVEL_CLOSURE)            # the shelves and the table never move
            found = []
            for cpos, Rc in self._camera_poses(target, dist):
                if self._in_view(cpos, Rc, roi_pts).sum() < 0.3 * n_roi:
                    continue
                q = self._view_q(cpos, Rc, q_now)
                if q is None or self.cm.in_collision(q, **static):
                    continue
                vis = self._view_visibility(q, cpos, roi_pts)
                if vis is not None:
                    found.append((vis, q))
            cache[key] = found
        cands = [(vis, float(np.sum(np.abs(q - q_now))), q) for vis, q in cache[key] if not self.cm.in_collision(q, **ctx)]
        self._cands = cands
        chosen, covered = [], np.zeros(len(roi_pts), bool)
        for _ in range(max_views):
            if not cands:
                break
            best = max(cands, key=lambda c: ((c[0] & ~covered).sum(), -c[1]))
            gain = (best[0] & ~covered).sum()
            if gain < 0.05 * len(roi_pts) and chosen:
                break
            chosen.append(best[2])
            covered |= best[0]
            if covered.mean() > 0.95:
                break
        self.last_coverage = float(covered.mean()) if len(roi_pts) else 0.0
        return chosen

    def scan(self, zone="pick"):
        """look at a zone from two sides and detect objects there"""
        if zone == "pick":
            c, hs = self.S.pick_center, self.S.pick_size / 2 + 0.04
            target = np.array([c[0], c[1], 0.02])
            shelves = self.S.shelves

            def roi(xy):
                # the pick area, but never a shelf (shelf A's corner reaches into the margin: an object put
                # there would be picked again)
                keep = np.all(np.abs(xy - c) <= hs, axis=1)
                for sh in shelves:
                    d = xy - sh.center
                    keep &= ~((np.abs(d @ sh.u) <= sh.size[0] / 2 + 0.02) & (np.abs(d @ sh.v) <= sh.size[1] / 2 + 0.02))
                return keep
            g = np.stack(np.meshgrid(np.linspace(-hs[0], hs[0], 7), np.linspace(-hs[1], hs[1], 9)), -1).reshape(-1, 2) + c
            roi_pts = np.column_stack([g, np.full(len(g), 0.03)])
        else:
            sh = self.S.by_name[zone]
            target = np.array([sh.center[0], sh.center[1], sh.top + 0.02])
            roi = lambda xy: (np.abs((xy - sh.center) @ sh.u) <= sh.size[0] / 2) & (np.abs((xy - sh.center) @ sh.v) <= sh.size[1] / 2)
            g = [sh.center + a * sh.u + b * sh.v for a in np.linspace(-0.09, 0.09, 4) for b in np.linspace(-0.13, 0.13, 5)]
            roi_pts = np.array([[p[0], p[1], sh.top + 0.03] for p in g])
        self.set_hand(TRAVEL_CLOSURE)
        frames, robots = [], []
        keep = [self.zone_box(zone)]
        for q in self.camera_view_configs(target, roi_pts, keep_out=keep):
            if not self.go(q, self.ctx(extra=keep), speed=0.7):
                continue
            frames.append(self.io.capture())
            robots.append(self.cm.world_boxes(self.io.joints(), self.closure))
        if not frames:
            self.io.log("scan: no camera view reachable for zone %s" % zone)
            return []
        st = {}
        dets = perception.detect(frames, self.S, robots, roi=roi, stats=st)
        self.io.log("scan %s (%d views, %.0f %% of the zone seen): %s   [depth points %d, off the robot %d, in the zone %d, "
                    "above the table %d, clusters %d]" % (
                        zone, len(frames), 100 * self.last_coverage,
                        ", ".join("%d:%s" % (d["id"], d["shape"]) for d in dets) or "nothing",
                        st["points"], st["not_robot"], st["in_zone"], st["above_support"], st["clusters"]))
        if zone == "pick":
            self.detections = dets
        return dets

    def look_closer(self, det):
        """before grasping: one close view of just this object, then classify it again.
        Returns (detection, seen): seen is True if the object was found again near where it was, False if
        it was not there, None if no close view could be reached (then the detection is kept as it was)"""
        c = np.asarray(det["center"], float)
        ang = np.linspace(0, 2 * np.pi, 12, endpoint=False)
        roi_pts = np.array([[c[0] + r * math.cos(a), c[1] + r * math.sin(a), c[2] + det["size"][2] / 2 - 0.005]
                            for r in (0.0, 0.025, 0.045) for a in (ang if r else [0.0])])
        keep = [object_box("near", (c[0], c[1], 0.075), (0.30, 0.30, 0.15))]
        qs = self.camera_view_configs(c, roi_pts, max_views=1, dist=(0.26, 0.32, 0.38), keep_out=keep)
        if not qs or not self.go(qs[0], self.ctx(extra=keep), speed=0.7):
            return det, None
        frame = self.io.capture()
        boxes = self.cm.world_boxes(self.io.joints(), self.closure)
        roi = lambda xy: np.linalg.norm(xy - c[:2], axis=1) < 0.09
        near = [d for d in perception.detect([frame], self.S, [boxes], roi=roi)
                if np.linalg.norm(d["center"][:2] - c[:2]) < 0.04]
        if not near:
            return det, False
        new = min(near, key=lambda d: np.linalg.norm(d["center"][:2] - c[:2]))
        if new["shape"] != det["shape"]:
            self.io.log("looked closer at object %d: %s -> %s" % (det["id"], det["shape"], new["shape"]))
        new["id"] = det["id"]
        return new, True

    # ================================================================ picking
    def grasp_type(self, det):
        return "fingers" if det["shape"] in self.S.grasp["finger_shapes"] else "suction"

    def pick(self, det):
        appr = self.S.grasp["approach_height"]
        kind0 = self.grasp_type(det)
        h = det["size"][2]
        top = np.array([det["center"][0], det["center"][1], det["center"][2] + h / 2])
        # fingers wide open (they must go round the object), the hand turned so its fingers miss the
        # neighbours; if there is no room to open them, the cup alone with the fingers curled in
        options = [(kind0, 0.0, y) for y in (0, 36, 18, -18, 54)] + [("suction", 0.6, 0)]
        for kind, open_c, yaw_deg in options:
            compress = FINGER_COMPRESS if kind == "fingers" else SUCTION_COMPRESS
            Rt = self.tool_R(top[:2], 0.0, math.radians(yaw_deg))
            axis = Rt[:, 0]
            p_grasp = top + compress * axis
            p_pre = top - appr * axis
            ctx_pre = self.ctx(closure=open_c)
            # the descent: fingers may brush the table at the very end, the target itself is ignored
            ctx_down = self.ctx(closure=open_c, ignore_ids=(det["id"],), table=False)
            q_pre = self.approach_config(p_pre, p_grasp, Rt, ctx_pre, ctx_down)
            if q_pre is None:
                continue
            if not self.go(q_pre, self.ctx(closure=TRAVEL_CLOSURE)):
                continue
            self.set_hand(open_c)
            if not self.straight(self.pl.line(p_pre, p_grasp, Rt), ctx_down):
                self.io.log("pick: descent failed")
                return False
            self.io.suction(True)
            if kind == "fingers":
                self.set_hand(GRIP_CLOSURE)
            time.sleep(0.0)
            ok = self.io.holding()
            hs = held_spheres(det["size"], self.R.tool_d["cup_tcp"] - self.R.tool_d["grasp_tcp"] + h / 2 - compress)
            self.held = dict(det=det, kind=kind, compress=compress, spheres=hs) if ok else None
            # lift straight up even after a miss (so the next move starts clear)
            up_ctx = self.ctx(held=hs if ok else None, ignore_ids=(det["id"],), table=False)
            self.straight(self.pl.line(p_grasp, p_pre, Rt), up_ctx)
            if not ok:
                self.io.suction(False)
                self.set_hand(TRAVEL_CLOSURE)
                self.io.log("pick: object %d not held" % det["id"])
                return False
            self.detections = [d for d in self.detections if d["id"] != det["id"]]
            if kind == "suction" and self.closure < TRAVEL_CLOSURE:
                self.set_hand(TRAVEL_CLOSURE)      # compact for the trip: a wide-open hand sweeps the shelves
            return True
        self.io.log("pick: no reachable grasp for object %d" % det["id"])
        return False

    # ================================================================ placing
    def place(self, shelf_name):
        if self.held is None:
            return False
        sh = self.S.by_name[shelf_name]
        det = self.held["det"]
        h = det["size"][2]
        appr = self.S.grasp["approach_height"]
        free = [s for s in sh.slots if all(np.linalg.norm(s - o) > 0.09 for o in self.occupied[shelf_name])]
        # finger grasps may have to let go a little higher (fingertips below the object)
        for slot, tilt, lift in itertools.product(free, self.S.grasp["tilts"], (0.0, 0.015, 0.03, 0.045)):
            Rt = self.tool_R(slot, tilt)
            axis = Rt[:, 0]
            bottom = np.array([slot[0], slot[1], sh.top + self.S.grasp["place_clearance"] + lift])
            # object centre on the vertical above the slot; the tool point follows from the grasp
            p_cup = bottom + np.array([0, 0, h / 2]) - axis * (h / 2 - self.held["compress"])
            p_pre = p_cup - appr * axis + np.array([0, 0, 0.02])
            ctx = self.ctx(closure=self.closure, held=self.held["spheres"])
            q_pre = self.approach_config(p_pre, p_cup, Rt, ctx, ctx)
            if q_pre is None or not self.go(q_pre, ctx, speed=0.5):
                continue
            if not self.straight(self.pl.line(p_pre, p_cup, Rt), ctx):
                self.io.log("place: descent failed")
                return False
            self.io.suction(False)
            # open the hand whatever the grasp was: in real physics curled fingers keep a ball or a small box
            # caged even with the grasp lock released, and the hand would lift it off the shelf again
            held_c = self.closure
            self.set_hand(RELEASE_CLOSURE)
            # lift straight off. Opening only moves the fingertips up and outwards, so if the wide-open hand
            # model touches the shelf rim, the hand as it was while holding is checked instead
            up = self.pl.line(p_cup, p_pre, Rt)
            lifted = (self.straight(up, self.ctx(closure=RELEASE_CLOSURE, table=False)) or
                      self.straight(up, self.ctx(closure=held_c, table=False)))
            if lifted:
                self.set_hand(TRAVEL_CLOSURE)
            else:
                # never curl the fingers down at the object: they would grab it and drag it away
                self.io.log("place: could not lift straight off, hand left open")
            self.occupied[shelf_name].append(slot)
            fp = float(max(det["size"][0], det["size"][1])) + 0.02      # footprint: its yaw on the shelf is not tracked
            self.placed.append(object_box("placed%d" % len(self.placed), (slot[0], slot[1], sh.top + h / 2),
                                          (fp, fp, h + 0.01)))
            self.held = None
            return True
        self.io.log("place: shelf %s has no reachable free slot" % shelf_name)
        return False

    def reset(self):
        """forget shelves contents and detections (the trial runner cleared the lab)"""
        self.occupied = {s.name: [] for s in self.S.shelves}
        self.placed = []
        self.detections, self.held, self.override, self.report = [], None, {}, []

    # ================================================================ modes
    def target_for(self, det):
        return self.override.pop(det["id"], None) or self.S.rules.get(det["shape"], self.S.rules["unknown"])

    def home(self):
        q = self.R.tool_down((0.30, 0.0, 0.30), q_ref=np.zeros(6))
        self.set_hand(TRAVEL_CLOSURE)
        return self.go(q, self.ctx())

    def sort_all(self, max_objects=12):
        """auto mode: scan the pick area once, then take the objects one after another, each one straight
        from the shelf the last one went to: a close look at it (still there? what is it?), pick, place.
        The whole area is scanned again only when something did not go as planned, and once at the end
        to make sure it is empty."""
        t0 = time.time()
        fails = {}
        self.report = []
        need_scan, just_scanned = True, False
        for _ in range(max_objects * 3):
            if self.io.stop_requested():
                break
            if need_scan:
                self.scan("pick")
                need_scan, just_scanned = False, True
            dets = [d for d in self.detections if fails.get(self._key(d), 0) < 2]
            if not dets:
                if just_scanned:
                    break                               # a fresh scan found nothing left to do
                need_scan = True                        # all done: one more look at the whole area
                continue
            just_scanned = False
            dets.sort(key=lambda d: (d["id"] not in self.override, np.linalg.norm(d["center"][:2])))
            key = self._key(dets[0])                   # remember the object by where the scan saw it
            det, seen = self.look_closer(dets[0])
            if seen is False:
                # not where the scan saw it (pushed while the arm worked next to it?): look at the whole area
                self.io.log("object %d is not where it was seen: scanning again" % det["id"])
                self.detections = [d for d in self.detections if d["id"] != det["id"]]
                fails[key] = fails.get(key, 0) + 1
                need_scan = True
                continue
            self.detections = [det if d["id"] == det["id"] else d for d in self.detections]
            target = self.target_for(det)
            rec = dict(id=det["id"], shape=det["shape"], at=np.round(det["center"], 3).tolist(), target=target)
            ok = self.pick(det)
            rec["picked"] = ok
            if ok:
                rec["placed"] = self.place(target)
                if not rec["placed"]:
                    self.drop_back()
            if not (ok and rec.get("placed")):
                fails[key] = fails.get(key, 0) + 1
                need_scan = True                        # something went wrong: the area may have changed
            else:
                fails = {}                              # the scene changed: give earlier misses another try
            self.report.append(rec)
            self.io.log("object %s -> %s: %s" % (det["shape"], target, "done" if rec.get("placed") else "failed"))
        self.home()
        return dict(seconds=round(time.time() - t0, 1), moves=self.report)

    def pick_place(self, object_id, shelf):
        if self.held is not None and self.held["det"]["id"] == object_id:
            pass                                         # still in the hand (stopped while carrying it): just place it
        else:
            if self.held is not None:                    # something else in the hand (a stop mid-carry): put it back first
                self.drop_back()
            det = next((d for d in self.detections if d["id"] == object_id), None)
            if det is None:
                self.io.log("unknown object %s (scan first)" % object_id)
                return False
            if not self.pick(det):
                return False
        if not self.place(shelf):
            self.drop_back()
            return False
        self.home()
        return True

    def drop_back(self):
        """could not place: put the object back down in the pick area"""
        if self.held is None:
            return
        c = self.S.pick_center
        sh_name = None
        for dx, dy in ((0, 0), (0.06, 0.1), (-0.06, -0.1), (0.06, -0.1), (-0.06, 0.1)):
            p = np.array([c[0] + dx, c[1] + dy])
            if all(np.linalg.norm(p - d["center"][:2]) > 0.12 for d in self.detections):
                sh_name = p
                break
        h = self.held["det"]["size"][2]
        Rt = self.tool_R(sh_name if sh_name is not None else c)
        p_cup = np.array([*(sh_name if sh_name is not None else c), 0.012 + h - self.held["compress"]])
        q = self.R.ik(p_cup + np.array([0, 0, 0.06]), Rt, "cup_tcp", q_ref=self.io.joints())
        if q is not None and self.go(q, self.ctx(held=self.held["spheres"])):
            self.straight(self.pl.line(p_cup + np.array([0, 0, 0.06]), p_cup, Rt), self.ctx(held=self.held["spheres"], table=False))
        self.io.suction(False)
        self.set_hand(RELEASE_CLOSURE)
        self.held = None

    @staticmethod
    def _key(d):
        return (round(float(d["center"][0]), 2), round(float(d["center"][1]), 2))

    def follow_ready(self):
        """live follow starts here: tool pointing down, 24 cm above the near half of the pick area"""
        self.follow_min_radius(0.2)                      # worked out now, not in the middle of following
        p = np.array([self.S.pick_center[0] - 0.04, self.S.pick_center[1], 0.24])
        q = self.R.ik(p, self.tool_R(p[:2]), "cup_tcp", q_ref=np.zeros(6))
        ctx = self.ctx(held=(self.held or {}).get("spheres"))
        if q is None or self.cm.in_collision(q, **ctx):
            return False
        return self.go(q, ctx)

    def follow_seat(self):
        """after a grab or a put-down the tool may lean (the planner tilts it to reach): turn it straight
        down where it is, so that live follow (which steers a tool pointing down) takes over without a jump"""
        q_now = self.io.joints()
        T = self.R.fk(q_now, "cup_tcp")
        p = T[:3, 3]
        M = self.tool_R(p[:2]).T @ T[:3, :3]
        yaw = float(np.clip(math.atan2(M[2, 1], M[1, 1]), -1.8, 1.8))
        ctx = self.ctx(held=(self.held or {}).get("spheres"))
        for dz in (0.0, -0.03, 0.03, -0.06, -0.10):
            q = self.follow_target(p + np.array([0.0, 0.0, dz]), yaw, q_now)
            if q is None or self.cm.in_collision(q, **ctx):
                continue
            return True if np.max(np.abs(q - q_now)) < 0.01 else self.go(q, ctx)
        return self.follow_ready()

    FOLLOW_BOX = (np.array([-0.55, -0.55, 0.03]), np.array([0.62, 0.55, 0.40]))   # where the gripper may go (all shelves)
    FOLLOW_SPEED = 0.30                                                              # m/s, at most

    def follow_min_radius(self, z):
        """how close to the robot's own column the gripper may come at height z (tool down; open hand,
        closed hand or holding an 8 cm object, whichever needs most room), worked out once"""
        if getattr(self, "_rmin", None) is None:
            hs = held_spheres(np.array([0.08, 0.08, 0.08]), self.R.tool_d["cup_tcp"] - self.R.tool_d["grasp_tcp"] + 0.02)
            zs, rs = np.arange(0.0, 0.451, 0.025), []
            for z_ in zs:
                need = 0.0
                for closure, held in ((0.0, None), (0.7, None), (0.9, hs)):
                    for r in np.arange(0.10, 0.45, 0.01):
                        p = np.array([r, 0.0, z_])
                        q = self.R.ik(p, self.tool_R(p[:2]), "cup_tcp", q_ref=np.zeros(6))
                        if q is not None and not self.cm.in_collision(q, closure=closure, held=held, table=False):
                            need = max(need, r)
                            break
                    else:
                        need = None                      # nothing reachable at this height
                        break
                rs.append(need)
            ok = [i for i, r in enumerate(rs) if r is not None]
            rs = [rs[i] if rs[i] is not None else rs[min(ok, key=lambda j: abs(j - i))] for i in range(len(rs))]
            self._rmin = (zs, np.array(rs) + 0.025)
        return float(np.interp(z, *self._rmin))

    def follow_step(self, p_cmd, q_cmd, target, yaw, dt):
        """one live-follow tick: from the gripper position commanded last (p_cmd, joints q_cmd) towards
        target, at most FOLLOW_SPEED, inside FOLLOW_BOX and outside the robot's own column. If that is out
        of reach or in collision, slide along the limit (only across, or only up / down) or stay.
        Returns (p, q), or None to stay"""
        lo, hi = self.FOLLOW_BOX
        target = np.clip(np.asarray(target, float), lo, hi)
        step, lim = target - p_cmd, self.FOLLOW_SPEED * max(dt, 0.02)
        if np.linalg.norm(step) > lim:
            target = p_cmd + step * lim / np.linalg.norm(step)
        for cand in (target, np.r_[target[:2], p_cmd[2]], np.r_[p_cmd[:2], target[2]]):
            r, r_min = np.linalg.norm(cand[:2]), self.follow_min_radius(cand[2])
            if r < r_min:                                # round the column, not into it
                u = cand[:2] / r if r > 1e-6 else p_cmd[:2] / max(np.linalg.norm(p_cmd[:2]), 1e-6)
                cand = np.r_[u * r_min, cand[2]]
            q = self.follow_target(cand, yaw, q_cmd)
            if q is not None and np.max(np.abs(q - q_cmd)) <= 0.35:
                return cand, q
        return None

    def follow_target(self, p, yaw, q_ref, table=True):
        """live follow: joint target for a tool-down pose at p (None if out of reach or colliding)"""
        Rt = self.tool_R(p[:2], 0.0, yaw)
        q = self.R.ik(p, Rt, "cup_tcp", q_ref=q_ref)
        if q is None or self.cm.in_collision(q, closure=self.closure, held=(self.held or {}).get("spheres"), table=table):
            return None
        return q

    # ================================================================ joystick follow (rate control)
    JOY_Z = (0.03, 0.42)              # height range of the cup tip (m); the collision check stops it earlier at the table
    JOY_R_MAX = 0.64                  # out of reach past this anyway (tool pointing down)
    JOY_TURN_LIMIT = math.radians(165)
    JOY_MAX_JOINT_STEP = 0.25         # rad per tick: a larger jump means the IK changed branch, not a move

    def joy_step(self, p_cmd, q_cmd, rates, dt):
        """one joystick tick. rates = (turn rad/s, positive = to the robot's right; up m/s; reach m/s,
        positive = further out). The gripper stays pointing down and moves in cylinder coordinates round
        the base. If the whole move is out of reach or in collision, the axes that can still move do
        (sliding along the limit). Returns (p, q, blocked) with blocked = indices of the axes that could
        not move in the direction asked, numbered like rates (0 turn, 1 up, 2 reach)."""
        th0, r0, z0 = math.atan2(p_cmd[1], p_cmd[0]), math.hypot(p_cmd[0], p_cmd[1]), float(p_cmd[2])
        d = np.array([-rates[0] * dt, rates[2] * dt, rates[1] * dt])     # dtheta (right = clockwise), dr, dz
        want = [i for i in range(3) if abs(d[i]) > 1e-9]
        if not want:
            return p_cmd, q_cmd, []

        # just took an object that stands on the table (or put the hand down on it): everything touches the
        # table now, so moves that go up or stay level are allowed, or it could never get away
        on_table = self.cm.in_collision(q_cmd, closure=self.closure, held=(self.held or {}).get("spheres"), table=True) and \
            not self.cm.in_collision(q_cmd, closure=self.closure, held=(self.held or {}).get("spheres"), table=False)

        def place(mask, climb=0.0):
            th, r, z = th0 + d[0] * mask[0], r0 + d[1] * mask[1], z0 + d[2] * mask[2] + climb
            hit = set()
            zc = float(np.clip(z, *self.JOY_Z))
            if zc != z and not climb:
                hit.add(2)
            rmin = self.follow_min_radius(zc)
            rc = float(np.clip(r, rmin, self.JOY_R_MAX))
            if rc != r and not (r < rmin and r >= r0):    # moving out of the column is always allowed
                hit.add(1)
            thc = float(np.clip(th, -self.JOY_TURN_LIMIT, self.JOY_TURN_LIMIT))
            if thc != th:
                hit.add(0)
            p = np.array([rc * math.cos(thc), rc * math.sin(thc), zc])
            q_ik = self.R.ik(p, self.tool_R(p[:2], 0.0, 0.0), "cup_tcp", q_ref=q_cmd)
            if q_ik is None or np.max(np.abs(q_ik - q_cmd)) > self.JOY_MAX_JOINT_STEP:
                return None, None, hit, "reach"
            q = self.follow_target(p, 0.0, q_cmd)
            if q is None and on_table and zc >= z0 - 1e-9:
                q = self.follow_target(p, 0.0, q_cmd, table=False)     # touching the table already: up or level is fine
            if q is None:
                return None, None, hit, "collision"
            return p, q, hit, ""

        # all axes asked for, then every pair, then every single axis
        masks = [tuple(1 if i in want else 0 for i in range(3))]
        if len(want) > 1:
            masks += [tuple(1 if (i in want and i != j) else 0 for i in range(3)) for j in want]
        if len(want) > 2:
            masks += [tuple(1 if i == j else 0 for i in range(3)) for j in want]
        back = (0, 2, 1)                                   # (turn, reach, height) here -> (turn, up, reach) in rates
        self.joy_climbing = False
        for mask in masks:
            p, q, hit, why = place(mask)
            # turning or folding / reaching into a shelf: go up over it at the same speed instead of
            # stopping (not at the edge of reach, and not while you push down)
            side = abs(d[0] * mask[0]) * r0 + abs(d[1] * mask[1])
            if p is None and why == "collision" and side > 1e-9 and not (mask[2] and d[2] < 0):
                climb = max(side, 0.0005)
                p, q, hit, why = place(mask, climb)            # up and over, at 45 degrees
                if p is None:
                    p, q, hit, why = place((0, 0, 0), climb)   # against a wall: straight up until the way is free
                    hit = set()
                self.joy_climbing = p is not None
            if p is not None:
                blocked = set(i for i in want if not mask[i]) | (hit & set(want))
                return p, q, sorted(back[i] for i in blocked)
        return p_cmd, q_cmd, sorted(back[i] for i in want)
