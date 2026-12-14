"""Quick look at the URDF meshes (flat-shaded painter's algorithm). Offline check only.
python3 preview_urdf.py out.png [j1 j2 j3 j4 j5 j6 (deg)] [closure]"""
import math
import os
import struct
import sys
import numpy as np
from PIL import Image, ImageDraw
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "tentapick"))
from tentapick.kinematics import Robot, find_description  # noqa: E402
from tentapick.hand import closure_to_fingers  # noqa: E402
import xml.etree.ElementTree as ET  # noqa: E402


def read_stl(p):
    b = open(p, "rb").read()
    n = struct.unpack("<I", b[80:84])[0]
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return a["v"].astype(float)


def main():
    out = sys.argv[1]
    q = np.radians([float(v) for v in sys.argv[2:8]]) if len(sys.argv) >= 8 else np.zeros(6)
    c = float(sys.argv[8]) if len(sys.argv) > 8 else 0.0
    R = Robot()
    T = R.fk_all(q, closure_to_fingers(c))
    root = ET.parse(os.path.join(R.share, "urdf", "tentapick.urdf.xacro")).getroot()
    tris, cols = [], []
    for lk in root.findall("link"):
        for v in lk.findall("visual"):
            fn = v.find("geometry/mesh").get("filename").split("/")[-1]
            rgba = [float(x) for x in v.find("material/color").get("rgba").split()]
            V = read_stl(os.path.join(R.share, "meshes", fn))
            A = T[lk.get("name")]
            W = V @ A[:3, :3].T + A[:3, 3]
            tris.append(W)
            cols.append(np.tile(rgba[:3], (len(W), 1)))
    Tr, C = np.vstack(tris), np.vstack(cols)
    eye, tgt = np.array([1.5, -1.2, 0.95]), np.array([0.2, 0.0, 0.3])
    f = (tgt - eye) / np.linalg.norm(tgt - eye)
    r = np.cross(f, [0, 0, 1.0]); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    P = Tr - eye
    x, y, z = P @ r, P @ u, P @ f
    W, H, foc = 1200, 900, 1500
    sx, sy = W / 2 + foc * x / z, H / 2 - foc * y / z
    nrm = np.cross(Tr[:, 1] - Tr[:, 0], Tr[:, 2] - Tr[:, 0])
    nrm /= np.linalg.norm(nrm, axis=1, keepdims=True) + 1e-12
    L = np.array([0.4, -0.5, 0.75]); L /= np.linalg.norm(L)
    sh = 0.35 + 0.65 * np.abs(nrm @ L)
    order = np.argsort(-z.mean(1))
    im = Image.new("RGB", (W, H), (235, 238, 242))
    d = ImageDraw.Draw(im)
    for i in order:
        col = tuple(int(255 * min(1, c_ * sh[i])) for c_ in C[i])
        d.polygon([(sx[i, k], sy[i, k]) for k in range(3)], fill=col)
    im.save(out)


if __name__ == "__main__":
    main()
