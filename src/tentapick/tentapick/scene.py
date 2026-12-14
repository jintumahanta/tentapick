"""Test-lab layout (shelves, pick area, slots, sorting rules) from config/scene.yaml."""
import math
import os
import numpy as np
import yaml


def default_scene_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("tentapick"), "config", "scene.yaml")
    except Exception:
        return os.path.join(os.path.dirname(__file__), "..", "config", "scene.yaml")


class Shelf:
    def __init__(self, d, board, rim=0.0):
        self.name, self.label = d["name"], d.get("label", d["name"])
        self.az = math.radians(d["azimuth"])
        self.radius, self.top = d["radius"], d["top"]
        self.size = np.array(d["size"], float)             # radial, tangential
        self.board = board
        self.rim = rim
        self.center = np.array([self.radius * math.cos(self.az), self.radius * math.sin(self.az)])
        self.u = np.array([math.cos(self.az), math.sin(self.az)])      # radial (away from the arm)
        self.v = np.array([-math.sin(self.az), math.cos(self.az)])     # tangential
        sa, sb = self.size[0] / 2 - 0.07, self.size[1] / 2 - 0.09
        self.slots = [self.center + a * self.u + b * self.v for a in (-sa, sa) for b in (-sb, sb)]
        self.slots.sort(key=lambda p: np.linalg.norm(p))                # nearest first

    def contains_xy(self, xy, margin=0.0):
        d = np.asarray(xy, float)[:2] - self.center
        return abs(d @ self.u) <= self.size[0] / 2 + margin and abs(d @ self.v) <= self.size[1] / 2 + margin

    def obbs(self):
        """obstacle boxes (centre, half extents, axes as columns): the shelf block up to its top, plus the
        four 10 mm walls of the tray rim"""
        R = np.array([[self.u[0], self.v[0], 0], [self.u[1], self.v[1], 0], [0, 0, 1.0]])
        out = [(np.array([self.center[0], self.center[1], self.top / 2]),
                np.array([self.size[0] / 2, self.size[1] / 2, self.top / 2]), R)]
        if self.rim > 0:
            t, zc = 0.005, self.top + self.rim / 2
            for a, b, hx, hy in ((1, 0, t, self.size[1] / 2), (-1, 0, t, self.size[1] / 2),
                                 (0, 1, self.size[0] / 2, t), (0, -1, self.size[0] / 2, t)):
                c2 = self.center + a * (self.size[0] / 2 - t) * self.u + b * (self.size[1] / 2 - t) * self.v
                out.append((np.array([c2[0], c2[1], zc]), np.array([hx, hy, self.rim / 2]), R))
        return out


class Scene:
    def __init__(self, path=None):
        path = path or default_scene_path()
        self.cfg = yaml.safe_load(open(path))
        c = self.cfg
        self.world_name = c["world_name"]
        self.board = c["board_thickness"]
        self.rim = c.get("rim_height", 0.0)
        self.shelves = [Shelf(d, self.board, self.rim) for d in c["shelves"]]
        self.by_name = {s.name: s for s in self.shelves}
        pa = c["pick_area"]
        self.pick_center = np.array(pa["center"], float)
        self.pick_size = np.array(pa["size"], float)
        self.min_spacing = pa["min_spacing"]
        self.rules = c["sort_rules"]
        self.objects = c["objects"]
        self.grasp = c["grasp"]

    def support_height(self, xy):
        """height of the surface under a point: a shelf top or the table (0)"""
        for s in self.shelves:
            if s.contains_xy(xy):
                return s.top
        return 0.0

    def where(self, xyz, tol=0.03):
        """name of the shelf an object rests on ('table' / None if in the air)"""
        for s in self.shelves:
            if s.contains_xy(xyz[:2], 0.01):
                return s.name if xyz[2] > s.top - 0.01 and xyz[2] < s.top + 0.2 else None
        return "table" if xyz[2] < 0.2 else None

    def in_pick_area(self, xy, margin=0.0):
        d = np.abs(np.asarray(xy[:2]) - self.pick_center)
        return bool(np.all(d <= self.pick_size / 2 + margin))

    def obstacles(self):
        return [(s.name,) + o for s in self.shelves for o in s.obbs()]
