"""
Tiny depth-camera simulator (ray casting with numpy) for offline tests of the perception and the
task logic: table, shelf boxes, objects (balls, upright cans, boxes with yaw) and robot spheres
as occluders. Same pinhole model as the Gazebo camera (square pixels, principal point in the
middle), image in the ROS optical frame (z forward, x right, y down).
"""
import math
import numpy as np


def intrinsics(width, height, hfov):
    fx = (width / 2) / math.tan(hfov / 2)
    return np.array([[fx, 0, width / 2], [0, fx, height / 2], [0, 0, 1.0]])


def _hit_box(o, d, c, h, R, best):
    O = (o - c) @ R
    D = d @ R
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-h - O) / D
        t2 = (h - O) / D
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    ok = (tmax >= tmin) & (tmax > 0)
    t = np.where(tmin > 0, tmin, tmax)
    upd = ok & (t < best)
    best[upd] = t[upd]


def _hit_sphere(o, d, c, r, best):
    oc = o - c
    b = d @ oc if oc.ndim == 1 else np.einsum("ij,ij->i", d, oc)
    cc = oc @ oc - r * r
    disc = b * b - cc
    ok = disc >= 0
    t = -b - np.sqrt(np.where(ok, disc, 0))
    upd = ok & (t > 0) & (t < best)
    best[upd] = t[upd]


def _hit_zcyl(o, d, c, r, z0, z1, best):
    ox, oy = o[0] - c[0], o[1] - c[1]
    a = d[:, 0] ** 2 + d[:, 1] ** 2
    b = 2 * (ox * d[:, 0] + oy * d[:, 1])
    cc = ox * ox + oy * oy - r * r
    disc = b * b - 4 * a * cc
    ok = (disc >= 0) & (a > 1e-12)
    t = (-b - np.sqrt(np.where(ok, disc, 0))) / np.where(a > 1e-12, 2 * a, 1)
    z = o[2] + t * d[:, 2]
    upd = ok & (t > 0) & (z >= z0) & (z <= z1) & (t < best)
    best[upd] = t[upd]
    # top cap
    with np.errstate(divide="ignore", invalid="ignore"):
        tc = (z1 - o[2]) / d[:, 2]
    px, py = ox + tc * d[:, 0], oy + tc * d[:, 1]
    upd = (tc > 0) & (px * px + py * py <= r * r) & (tc < best)
    best[upd] = tc[upd]


def render_depth(T_cam, K, width, height, scene=None, objects=(), robot_boxes=(), far=1.0, near=0.07):
    """T_cam: camera_optical_frame pose in base_link (4x4). objects: dicts with shape in
    {'ball','can','box','small'}, 'pos' (centre), 'size' (sx, sy, h), 'yaw'.
    Returns a float32 depth image (metres along the optical axis), NaN where nothing is hit."""
    u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    x = (u - K[0, 2]) / K[0, 0]
    y = (v - K[1, 2]) / K[1, 1]
    Dc = np.stack([x, y, np.ones_like(x)], -1).reshape(-1, 3)
    Dc /= np.linalg.norm(Dc, axis=1, keepdims=True)
    D = Dc @ T_cam[:3, :3].T
    o = T_cam[:3, 3]
    best = np.full(len(D), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        tt = -o[2] / D[:, 2]                         # table z = 0
    pt = o[None, :2] + tt[:, None] * D[:, :2]
    ok = (tt > 0) & (np.abs(pt[:, 0]) < 0.8) & (np.abs(pt[:, 1]) < 0.8)
    best[ok] = tt[ok]
    if scene is not None:
        for _, c, h, R in scene.obstacles():
            _hit_box(o, D, c, h, R, best)
    for ob in objects:
        p, s = np.asarray(ob["pos"], float), np.asarray(ob["size"], float)
        if ob["shape"] == "ball":
            _hit_sphere(o, D, p, s[0] / 2, best)
        elif ob["shape"] == "can":
            _hit_zcyl(o, D, p, s[0] / 2, p[2] - s[2] / 2, p[2] + s[2] / 2, best)
        else:
            cy, sy = math.cos(ob.get("yaw", 0.0)), math.sin(ob.get("yaw", 0.0))
            R = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]])
            _hit_box(o, D, p, s / 2, R, best)
    for c, h, R in robot_boxes:
        _hit_box(o, D, c, h, R, best)
    depth = best * Dc[:, 2]                          # distance along the optical axis
    depth[(best == np.inf) | (depth > far) | (depth < near)] = np.nan
    return depth.reshape(height, width).astype(np.float32)
