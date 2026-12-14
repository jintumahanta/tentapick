"""
TentaPick kinematics: forward kinematics read from the URDF, closed-form inverse kinematics.

Frames (all link frames are parallel to base_link in the zero pose):
  J1 about z, J2 about y, J3 about y, J4 about x, J5 about y, J6 about x.
  Zero pose: upper arm straight up, forearm and tool pointing along +x.
  Tool rotation  R = Rz(q1) Ry(q2 + q3) Rx(q4) Ry(q5) Rx(q6);  the tool axis is R[:, 0].
Angles are in radians in this module.
"""
import math
import os
import xml.etree.ElementTree as ET
import numpy as np
import yaml


def find_description():
    """share dir of tentapick_description (installed) or the source tree (offline tests)"""
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory("tentapick_description")
    except Exception:
        return os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "tentapick_description"))


_I3 = np.eye(3)


def rot_axis(axis, th):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def Rx(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rz(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_matrix(r, p, y):
    return Rz(y) @ Ry(p) @ Rx(r)


class Robot:
    TOOLS = ("tool0", "cup_tcp", "grasp_tcp")

    def __init__(self, share=None):
        share = share or find_description()
        self.share = share
        P = yaml.safe_load(open(os.path.join(share, "config", "robot_params.yaml")))
        self.P = P
        self.arm_joints = list(P["joints"])
        self.finger_joints = list(P["finger_joints"])
        self.lim = {k: (math.radians(v[0]), math.radians(v[1])) for k, v in P["limits_deg"].items()}
        self.lo = np.array([self.lim[j][0] for j in self.arm_joints])
        self.hi = np.array([self.lim[j][1] for j in self.arm_joints])
        self.vmax = np.radians(P["speeds_deg_s"])
        self.z2, self.a2, self.d4 = P["z_j2"], P["a2"], P["d4"]
        self._parse_urdf(os.path.join(share, "urdf", "tentapick.urdf.xacro"))
        # tool offsets along the tool axis, from the wrist centre
        self.tool_d = {}
        for t in self.TOOLS:
            o = self.fixed[t][1]
            self.tool_d[t] = float(o[0] + self.joint_origin_x("joint_6"))

    # ---------------------------------------------------------------- URDF
    def _parse_urdf(self, path):
        root = ET.parse(path).getroot()
        self.joints = []            # movable joints in file order (parents first)
        self.fixed = {}             # child -> (parent, xyz, rpy)
        self.collision = {}         # link -> list of (kind, xyz, rpy, dims)
        for lk in root.findall("link"):
            cols = []
            for c in lk.findall("collision"):
                o = c.find("origin")
                xyz = np.array([float(v) for v in o.get("xyz").split()]) if o is not None else np.zeros(3)
                rpy = np.array([float(v) for v in o.get("rpy").split()]) if o is not None else np.zeros(3)
                g = c.find("geometry")
                if g.find("box") is not None:
                    cols.append(("box", xyz, rpy, np.array([float(v) for v in g.find("box").get("size").split()])))
                elif g.find("cylinder") is not None:
                    cy = g.find("cylinder")
                    cols.append(("cylinder", xyz, rpy, np.array([float(cy.get("radius")), float(cy.get("length"))])))
            if cols:
                self.collision[lk.get("name")] = cols
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = np.array([float(v) for v in o.get("xyz").split()])
            rpy = np.array([float(v) for v in o.get("rpy").split()])
            par, ch = j.find("parent").get("link"), j.find("child").get("link")
            if j.get("type") == "fixed":
                self.fixed[ch] = (par, xyz, rpy)
            else:
                ax = np.array([float(v) for v in j.find("axis").get("xyz").split()])
                self.joints.append(dict(name=j.get("name"), parent=par, child=ch, xyz=xyz, rpy=rpy, axis=ax))
        self.jidx = {j["name"]: i for i, j in enumerate(self.joints)}
        self._prepare_fk()

    def _prepare_fk(self):
        """constant parts of the forward kinematics, computed once: each joint's origin transform and the
        cross-product matrices of its axis (Rodrigues), and the fixed frames in parent-first order"""
        self._jt = []
        for j in self.joints:
            O = np.eye(4)
            O[:3, :3] = rpy_matrix(*j["rpy"])
            O[:3, 3] = j["xyz"]
            a = np.asarray(j["axis"], float)
            a = a / np.linalg.norm(a)
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            self._jt.append((j["name"], j["parent"], j["child"], O, K, K @ K))
        self._arm_jt = [t for t in self._jt if t[0] in self.arm_joints]
        known = {"world", "base_link"} | {j["child"] for j in self.joints}
        self._fixed_order, pending = [], dict(self.fixed)
        while pending:
            ready = [ch for ch, (par, _, _) in pending.items() if par in known and ch not in known]
            if not ready:
                break
            for ch in ready:
                par, xyz, rpy = pending.pop(ch)
                F = np.eye(4)
                F[:3, :3] = rpy_matrix(*rpy)
                F[:3, 3] = xyz
                self._fixed_order.append((ch, par, F))
                known.add(ch)

    def joint_origin_x(self, name):
        return self.joints[self.jidx[name]]["xyz"][0]

    # ---------------------------------------------------------------- forward kinematics
    @staticmethod
    def _joint_tf(O, K, K2, th):
        A = O.copy()
        A[:3, :3] = O[:3, :3] @ (_I3 + math.sin(th) * K + (1.0 - math.cos(th)) * K2)
        return A

    def fk_all(self, q_arm, q_fingers=None):
        """4x4 transforms of every link (and fixed frame) in base_link.
        q_arm: 6 angles; q_fingers: 15 angles (or None = open)"""
        q = dict(zip(self.arm_joints, q_arm))
        if q_fingers is not None:
            q.update(zip(self.finger_joints, q_fingers))
        T = {"world": np.eye(4), "base_link": np.eye(4)}
        for name, par, ch, O, K, K2 in self._jt:
            T[ch] = T[par] @ self._joint_tf(O, K, K2, float(q.get(name, 0.0)))
        for ch, par, F in self._fixed_order:
            T[ch] = T[par] @ F
        return T

    def fk_arm(self, q_arm):
        """transforms of base_link and link_1 .. link_6 only (what collision checks need)"""
        T = {"base_link": np.eye(4)}
        for (name, par, ch, O, K, K2), th in zip(self._arm_jt, q_arm):
            T[ch] = T[par] @ self._joint_tf(O, K, K2, float(th))
        return T

    def fk(self, q_arm, tool="cup_tcp"):
        return self.fk_all(q_arm)[tool]

    # ---------------------------------------------------------------- inverse kinematics
    def ik(self, p, R, tool="cup_tcp", q_ref=None, all_solutions=False):
        """Closed form. p: tool point (3,), R: tool rotation (3x3, tool axis = R[:,0]).
        Returns the in-limits solution closest to q_ref (or all of them)."""
        d = self.tool_d[tool]
        p, R = np.asarray(p, float), np.asarray(R, float)
        W = p - d * R[:, 0]
        sols = []
        base = math.atan2(W[1], W[0])
        rxy = math.hypot(W[0], W[1])
        for q1, r in ((base, rxy), (base + math.pi, -rxy)):
            q1 = (q1 + math.pi) % (2 * math.pi) - math.pi
            wx, wz = r, W[2] - self.z2
            D2 = wx * wx + wz * wz
            s3 = (self.a2 ** 2 + self.d4 ** 2 - D2) / (2 * self.a2 * self.d4)
            if abs(s3) > 1:
                continue
            for q3 in (math.asin(s3), math.pi - math.asin(s3)):
                a, b = self.a2 - self.d4 * math.sin(q3), self.d4 * math.cos(q3)
                q2 = math.atan2(a * wx - b * wz, a * wz + b * wx)
                R36 = (Rz(q1) @ Ry(q2 + q3)).T @ R
                c5 = max(-1.0, min(1.0, R36[0, 0]))
                for q5 in (math.acos(c5), -math.acos(c5)):
                    s5 = math.sin(q5)
                    if abs(s5) < 1e-6:
                        q4 = 0.0 if q_ref is None else q_ref[3]
                        q6 = math.atan2(R36[2, 1], R36[1, 1]) - q4
                    else:
                        q4 = math.atan2(R36[1, 0] / s5, -R36[2, 0] / s5)
                        q6 = math.atan2(R36[0, 1] / s5, R36[0, 2] / s5)
                    q = np.array([q1, q2, q3, q4, q5, q6])
                    q = (q + math.pi) % (2 * math.pi) - math.pi
                    # J4 / J6 may also be written +-2pi inside +-180 deg: fine as is
                    if np.all(q >= self.lo - 1e-6) and np.all(q <= self.hi + 1e-6):
                        sols.append(np.clip(q, self.lo, self.hi))
        if all_solutions:
            return sols
        if not sols:
            return None
        if q_ref is None:
            q_ref = np.zeros(6)
        w = np.array([2.0, 2.0, 1.5, 1.0, 1.0, 0.5])
        return min(sols, key=lambda q: float(np.sum(w * np.abs(q - np.asarray(q_ref)))))

    def tool_down(self, p, yaw=0.0, tool="cup_tcp", q_ref=None):
        """tool pointing straight down at p; yaw turns the hand about the vertical"""
        R = Rz(yaw) @ np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)   # x_tool = -z
        return self.ik(p, R, tool, q_ref)

    def in_limits(self, q):
        return bool(np.all(q >= self.lo - 1e-9) and np.all(q <= self.hi + 1e-9))


def look_rotation(axis, up_hint=(0, 0, 1)):
    """rotation whose x axis is `axis` (tool axis), z as close to up_hint as possible"""
    x = np.asarray(axis, float)
    x = x / np.linalg.norm(x)
    u = np.asarray(up_hint, float)
    if abs(x @ u) > 0.98:
        u = np.array([1.0, 0, 0]) if abs(x[0]) < 0.9 else np.array([0, 1.0, 0])
    y = np.cross(u, x)
    y /= np.linalg.norm(y)
    z = np.cross(x, y)
    return np.column_stack([x, y, z])
