"""
Fast, conservative collision checks for planning.

Robot: every URDF collision shape is covered by a chain of spheres along its longest axis (radius =
half-diagonal of the cross-section, so the spheres always contain the shape). Obstacles: oriented
boxes (shelves, objects) and the table top (z = 0). Self-collision: hand + wrist against base,
turret and upper arm.
"""
import numpy as np
from .hand import closure_to_fingers

STATIC = {"base_link", "link_1"}                       # allowed to touch the table
HAND_SIDE = {"link_5", "link_6", "held"} | {"f%d_%d" % (k, j) for k in range(1, 6) for j in range(1, 4)}
BODY_SIDE = {"base_link", "link_1", "link_2"}


def _rot(rpy):
    from .kinematics import rpy_matrix
    return rpy_matrix(*rpy)


def spheres_for(kind, xyz, rpy, dims, margin):
    """sphere centres (in the link frame) and radius covering one collision shape"""
    R = _rot(rpy)
    if kind == "box":
        h = np.asarray(dims, float) / 2
    else:                                                # cylinder along local z
        h = np.array([dims[0], dims[0], dims[1] / 2])
    i = int(np.argmax(h))
    others = [k for k in range(3) if k != i]
    r = float(np.sqrt(h[others[0]] ** 2 + h[others[1]] ** 2))
    n = max(1, int(np.ceil(2 * h[i] / max(r, 1e-3))))
    t = np.linspace(-h[i] + h[i] / n, h[i] - h[i] / n, n) if n > 1 else np.zeros(1)
    C = np.zeros((n, 3))
    C[:, i] = t
    r_eff = float(np.sqrt(r * r + (h[i] / n) ** 2))       # also covers the corners between two spheres
    return C @ R.T + xyz, r_eff + margin


class CollisionModel:
    def __init__(self, robot, scene=None, margin=0.008):
        self.robot = robot
        self.margin = margin
        self.sph = {}                     # link -> (centres (n,3), radii (n,))
        for link, prims in robot.collision.items():
            Cs, rs = [], []
            for kind, xyz, rpy, dims in prims:
                C, r = spheres_for(kind, xyz, rpy, dims, margin)
                Cs.append(C)
                rs.append(np.full(len(C), r))
            self.sph[link] = (np.vstack(Cs), np.concatenate(rs))
        self.obstacles = []               # (name, centre, half extents, R)
        if scene is not None:
            for o in scene.obstacles():
                self.obstacles.append(o)
        self._prepare_fast()

    # ---------------------------------------------------------------- fast path (same answers, vectorised)
    def _prepare_fast(self):
        """constant data for in_collision: every robot sphere in a fixed order (base_link, link_1 ..
        link_5, then the hand = link_6 and the fingers, whose spheres are kept in the link_6 frame per
        hand closure), the flags each check needs, and the scene's boxes stacked into arrays"""
        R = self.robot
        T0 = R.fk_all(np.zeros(6))
        self._arm_links = [l for l in ("link_1", "link_2", "link_3", "link_4", "link_5") if l in self.sph]
        self._hand_links = [l for l in self.sph if l not in ("base_link",) and l not in self._arm_links]
        assert "link_6" in self._hand_links
        Cb, rb = self.sph.get("base_link", (np.zeros((0, 3)), np.zeros(0)))
        self._base_C = Cb @ T0["base_link"][:3, :3].T + T0["base_link"][:3, 3]
        groups = [("base_link", rb)] + [(l, self.sph[l][1]) for l in self._arm_links] + \
                 [(l, self.sph[l][1]) for l in self._hand_links]
        self._r = np.concatenate([r for _, r in groups])
        names = np.concatenate([[l] * len(r) for l, r in groups])
        self._nonstatic = np.array([n not in STATIC for n in names])
        self._hand_side = np.array([n in HAND_SIDE for n in names])
        self._body_side = np.array([n in BODY_SIDE for n in names])
        self._F_grasp = np.linalg.inv(T0["link_6"]) @ T0["grasp_tcp"]
        self._hand_cache = {}
        self._scene = self._stack(self.obstacles)

    @staticmethod
    def _stack(boxes):
        boxes = list(boxes)
        if not boxes:
            return None
        return (np.array([b[0] for b in boxes]), np.array([b[1] for b in boxes], float),
                np.array([b[2] for b in boxes], float), np.array([b[3] for b in boxes], float))

    def _hand_local(self, closure):
        key = round(float(closure), 6)
        C = self._hand_cache.get(key)
        if C is None:
            T = self.robot.fk_all(np.zeros(6), closure_to_fingers(closure))
            inv6 = np.linalg.inv(T["link_6"])
            parts = []
            for l in self._hand_links:
                A = inv6 @ T[l]
                parts.append(self.sph[l][0] @ A[:3, :3].T + A[:3, 3])
            C = np.vstack(parts)
            if len(self._hand_cache) > 256:
                self._hand_cache.clear()
            self._hand_cache[key] = C
        return C

    @staticmethod
    def _boxes_hit(C, r, stacked, ignore):
        if stacked is None:
            return False
        names, c, h, R = stacked
        if ignore:
            keep = ~np.isin(names, list(ignore))
            if not keep.any():
                return False
            c, h, R = c[keep], h[keep], R[keep]
        L = np.matmul(C[None, :, :] - c[:, None, :], R)          # every sphere centre in every box frame
        d = L - np.clip(L, -h[:, None, :], h[:, None, :])
        return bool(np.any(np.einsum("bsk,bsk->bs", d, d) < (r * r)[None, :]))

    # ---------------------------------------------------------------- spheres in the world
    def world_spheres(self, q, closure=0.0, held=None):
        """held: (centres in grasp_tcp frame (n,3), radius) of a carried object"""
        T = self.robot.fk_all(q, closure_to_fingers(closure))
        out = {}
        for link, (C, r) in self.sph.items():
            A = T[link]
            out[link] = (C @ A[:3, :3].T + A[:3, 3], r)
        if held is not None:
            A = T["grasp_tcp"]
            Ch, rh = held
            out["held"] = (np.asarray(Ch) @ A[:3, :3].T + A[:3, 3], np.full(len(Ch), rh + self.margin))
        return out

    def world_boxes(self, q, closure=0.0, links=None):
        """every robot collision shape as an oriented box (c, half extents, R) in base_link
        (cylinders become their bounding boxes); for the camera self-filter and occlusion"""
        T = self.robot.fk_all(q, closure_to_fingers(closure))
        out = []
        for link, prims in self.robot.collision.items():
            if links is not None and link not in links:
                continue
            A = T[link]
            for kind, xyz, rpy, dims in prims:
                Rl = _rot(rpy)
                h = np.asarray(dims, float) / 2 if kind == "box" else np.array([dims[0], dims[0], dims[1] / 2])
                out.append((A[:3, :3] @ xyz + A[:3, 3], h, A[:3, :3] @ Rl))
        return out

    @staticmethod
    def sphere_box_hit(C, r, c, h, R):
        L = (C - c) @ R                                   # into the box frame
        d = L - np.clip(L, -h, h)
        return np.any(np.einsum("ij,ij->i", d, d) < r * r)

    def in_collision(self, q, closure=0.0, held=None, extra_boxes=(), ignore=(), table=True, why=False):
        if why:
            return self.explain_collision(q, closure, held, extra_boxes, ignore, table)
        T = self.robot.fk_arm(q)
        parts = [self._base_C]
        for l in self._arm_links:
            A = T[l]
            parts.append(self.sph[l][0] @ A[:3, :3].T + A[:3, 3])
        A6 = T["link_6"]
        parts.append(self._hand_local(closure) @ A6[:3, :3].T + A6[:3, 3])
        r, nonstatic, hand, body = self._r, self._nonstatic, self._hand_side, self._body_side
        if held is not None:
            Ag = A6 @ self._F_grasp
            Ch = np.asarray(held[0], float)
            parts.append(Ch @ Ag[:3, :3].T + Ag[:3, 3])
            n = len(Ch)
            r = np.concatenate([r, np.full(n, held[1] + self.margin)])
            nonstatic = np.concatenate([nonstatic, np.ones(n, bool)])
            hand = np.concatenate([hand, np.ones(n, bool)])
            body = np.concatenate([body, np.zeros(n, bool)])
        C = np.vstack(parts)
        if table and np.any(C[nonstatic, 2] - r[nonstatic] < 0.0):
            return True
        if self._boxes_hit(C, r, self._scene, ignore):
            return True
        if extra_boxes and self._boxes_hit(C, r, self._stack(extra_boxes), ignore):
            return True
        CA, rA, CB, rB = C[hand], r[hand], C[body], r[body]
        D = np.linalg.norm(CA[:, None, :] - CB[None, :, :], axis=2)
        return bool(np.any(D < rA[:, None] + rB[None, :]))

    def explain_collision(self, q, closure=0.0, held=None, extra_boxes=(), ignore=(), table=True):
        """the slow, link-by-link check that also says what touches what: (obstacle, link) or False"""
        why = True
        W = self.world_spheres(q, closure, held)
        boxes = [o for o in self.obstacles if o[0] not in ignore] + [b for b in extra_boxes if b[0] not in ignore]
        for link, (C, r) in W.items():
            if table and link not in STATIC and np.any(C[:, 2] - r < 0.0):
                return ("table", link) if why else True
            for name, c, h, R in boxes:
                if self.sphere_box_hit(C, r, c, h, R):
                    return (name, link) if why else True
        A = [W[l] for l in W if l in HAND_SIDE]
        B = [W[l] for l in W if l in BODY_SIDE]
        if A and B:
            CA = np.vstack([a[0] for a in A])
            rA = np.concatenate([a[1] for a in A])
            CB = np.vstack([b[0] for b in B])
            rB = np.concatenate([b[1] for b in B])
            D = np.linalg.norm(CA[:, None, :] - CB[None, :, :], axis=2)
            if np.any(D < rA[:, None] + rB[None, :]):
                return ("self", "hand-body") if why else True
        return False


def object_box(name, center, size, yaw=0.0):
    """obstacle box for a detected object (centre at its middle)"""
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return (name, np.asarray(center, float), np.asarray(size, float) / 2, R)


def held_spheres(size, grasp_offset, spacing=0.015):
    """spheres filling a carried object, in the grasp_tcp frame (tool axis = x, the object's height
    runs along it). Cell spacing s, radius s*sqrt(3)/2: they cover the box and stick out < 0.37 s."""
    sx, sy, h = size
    n = [max(1, int(np.ceil(v / spacing))) for v in (h, sx, sy)]
    ax = [np.linspace(-v / 2 + v / (2 * k), v / 2 - v / (2 * k), k) for v, k in zip((h, sx, sy), n)]
    G = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)
    G[:, 0] += grasp_offset
    cell = max(h / n[0], sx / n[1], sy / n[2])
    return G, float(cell * np.sqrt(3) / 2)
