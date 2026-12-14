"""
Object detection and shape classification from the wrist depth camera (no training needed).

  depth image(s) -> points in base_link -> drop the robot, the table, shelf tops and rims
  -> 6 mm voxel grid -> connected clusters -> per cluster: support height, height, top outline
  (convex hull of the points seen from above), sphere fit -> shape class + size + pose.

Shapes: ball, can (upright cylinder), box, small (anything under 40 mm across), unknown.
The decision uses things a depth camera sees well from above:
  * ball:   the points fit a sphere (rms < 2.5 mm) as tall as it is wide, and the top is not flat
  * round or square outline (seen from above): circularity 4 pi A / P^2 (circle 1.0, square 0.785,
            a partly hidden box even less) and fill of the best-fit rectangle (circle 0.785, box 1.0)
"""
import math
import numpy as np
from scipy import ndimage
from scipy.spatial import ConvexHull

VOXEL = 0.006


def depth_to_points(depth, K, T_cam, stride=2):
    d = depth[::stride, ::stride]
    v, u = np.nonzero(np.isfinite(d) & (d > 0))
    z = d[v, u].astype(float)
    uu, vv = u * stride + 0.5 * stride, v * stride + 0.5 * stride
    x = (uu - K[0, 2]) / K[0, 0] * z
    y = (vv - K[1, 2]) / K[1, 1] * z
    P = np.column_stack([x, y, z])
    return P @ T_cam[:3, :3].T + T_cam[:3, 3]


def remove_robot(P, robot_boxes, pad=0.012):
    """drop points on the robot itself: robot_boxes = [(centre, half extents, R)]"""
    keep = np.ones(len(P), bool)
    for c, h, R in robot_boxes:
        L = np.abs((P - c) @ R)
        keep &= ~np.all(L <= h + pad, axis=1)
    return P[keep]


def remove_support(P, scene, above=0.006):
    keep = P[:, 2] > above                                      # table
    for s in scene.shelves:
        d = P[:, :2] - s.center
        a, b = np.abs(d @ s.u), np.abs(d @ s.v)
        inside = (a <= s.size[0] / 2 + 0.012) & (b <= s.size[1] / 2 + 0.012)
        keep &= ~(inside & (P[:, 2] < s.top + above))           # shelf block and its top
        if s.rim > 0:                                            # rim walls
            on_rim = ((a > s.size[0] / 2 - 0.016) | (b > s.size[1] / 2 - 0.016)) & inside & (P[:, 2] < s.top + s.rim + 0.008)
            keep &= ~on_rim
    return P[keep]


def clusters(P, min_points=30):
    if len(P) == 0:
        return []
    lo = P.min(0)
    idx = np.floor((P - lo) / VOXEL).astype(int)
    grid = np.zeros(idx.max(0) + 1, bool)
    grid[idx[:, 0], idx[:, 1], idx[:, 2]] = True
    lab, n = ndimage.label(grid, structure=np.ones((3, 3, 3)))
    L = lab[idx[:, 0], idx[:, 1], idx[:, 2]]
    out = [P[L == k] for k in range(1, n + 1)]
    out = merge_touching(out)
    return [c for c in out if len(c) >= min_points]


def merge_touching(cl, gap=0.012):
    """two views can leave one object in two pieces (the hand hides a strip in between): merge clusters
    whose points come within `gap` of each other seen from above"""
    from scipy.spatial import cKDTree
    cl = list(cl)
    changed = True
    while changed and len(cl) > 1:
        changed = False
        trees = [cKDTree(c[:, :2]) for c in cl]
        for i in range(len(cl)):
            for j in range(i + 1, len(cl)):
                d, _ = trees[i].query(cl[j][::4, :2], distance_upper_bound=gap)
                if np.any(np.isfinite(d)):
                    cl[i] = np.vstack([cl[i], cl[j]])
                    del cl[j]
                    changed = True
                    break
            if changed:
                break
    return cl


def fit_sphere(P):
    A = np.column_stack([2 * P, np.ones(len(P))])
    b = np.sum(P * P, axis=1)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    c = sol[:3]
    r = math.sqrt(max(sol[3] + c @ c, 1e-12))
    res = np.sqrt(np.mean((np.linalg.norm(P - c, axis=1) - r) ** 2))
    return c, r, res


def min_area_rect(H):
    """H: hull points (n,2). Returns (centre, (length, width), yaw)"""
    best = None
    for i in range(len(H)):
        e = H[(i + 1) % len(H)] - H[i]
        n = np.linalg.norm(e)
        if n < 1e-9:
            continue
        ex = e / n
        ey = np.array([-ex[1], ex[0]])
        a, b = H @ ex, H @ ey
        area = (a.max() - a.min()) * (b.max() - b.min())
        if best is None or area < best[0]:
            c = ex * (a.max() + a.min()) / 2 + ey * (b.max() + b.min()) / 2
            best = (area, c, (a.max() - a.min(), b.max() - b.min()), math.atan2(ex[1], ex[0]))
    return best[1], best[2], best[3]


def _hull(xy):
    try:
        h = ConvexHull(xy)
        return xy[h.vertices], h.volume, h.area
    except Exception:
        return None, 0.0, 0.0


MAX_OBJECT_HEIGHT = 0.16       # m; the tallest object family (cans) is 0.11 m


def describe(C, scene):
    """features + class of one cluster"""
    cxy = C[:, :2].mean(0)
    z0 = scene.support_height(cxy) if scene is not None else 0.0
    top = float(np.percentile(C[:, 2], 99))
    h = top - z0
    if h > MAX_OBJECT_HEIGHT:
        return None                          # not something standing on the table / a shelf (e.g. in the hand)
    Hx, A, Pm = _hull(C[:, :2])
    if Hx is None or A <= 0:
        return None
    U = C[C[:, 2] > top - 0.006]
    _, A_top, _ = _hull(U[:, :2]) if len(U) >= 3 else (None, 0.0, 0.0)
    flat = A_top / A
    rc, (L, Wd), yaw = min_area_rect(Hx)
    fill = A / max(L * Wd, 1e-9)
    circ = 4 * math.pi * A / max(Pm * Pm, 1e-12)
    sc, sr, sres = fit_sphere(C)
    span = max(L, Wd)
    f = dict(height=h, area=A, flat=flat, fill=fill, circ=circ, sphere_r=sr, sphere_res=sres, span=span)
    if span < 0.040 and h < 0.045:
        shape = "small"
    elif sres < 0.0025 and 0.75 < h / (2 * sr) < 1.25 and flat < 0.75:
        shape = "ball"                       # points lie on a sphere as tall as it is wide
    elif circ >= 0.86 and fill < 0.93:
        shape = "can"                        # round outline, flat top
    elif circ < 0.86:
        shape = "box"                        # straight edges / corners (also when partly hidden)
    else:
        shape = "unknown"
    if shape == "ball":
        center = np.array([sc[0], sc[1], z0 + sr])
        size = np.array([2 * sr, 2 * sr, 2 * sr])
        yaw = 0.0
    elif shape == "can":
        d = 2 * math.sqrt(A / math.pi)
        center = np.array([rc[0], rc[1], z0 + h / 2])
        size = np.array([d, d, h])
        yaw = 0.0
    else:
        center = np.array([rc[0], rc[1], z0 + h / 2])
        size = np.array([L, Wd, h])
    return dict(shape=shape, center=center, size=size, yaw=float(yaw), support_z=float(z0), features=f,
                n_points=len(C))


def detect(frames, scene, robot_boxes_list=(), roi=None, stats=None):
    """frames: list of (depth, K, T_cam). robot_boxes_list: robot boxes per frame (self-filter).
    roi: optional function (n,2) xy array -> bool mask, to keep only the points of interest.
    stats: optional dict, filled with how many points survive each step (for the log)."""
    st = stats if stats is not None else {}
    st.update(points=0, not_robot=0, in_zone=0, above_support=0, clusters=0)
    pts = []
    for i, (depth, K, T) in enumerate(frames):
        P = depth_to_points(depth, K, T)
        st["points"] += len(P)
        if i < len(robot_boxes_list):
            P = remove_robot(P, robot_boxes_list[i])
        st["not_robot"] += len(P)
        pts.append(P)
    P = np.vstack(pts) if pts else np.zeros((0, 3))
    P = P[(P[:, 2] < 0.6) & (np.linalg.norm(P[:, :2], axis=1) < 0.8)]
    if roi is not None and len(P):
        P = P[roi(P[:, :2])]                                     # roi: (n,2) -> bool mask
    st["in_zone"] = len(P)
    P = remove_support(P, scene)
    st["above_support"] = len(P)
    out = []
    cl = clusters(P)
    st["clusters"] = len(cl)
    for C in cl:
        d = describe(C, scene)
        if d is not None and d["features"]["height"] > 0.012:
            out.append(d)
    out.sort(key=lambda d: (round(d["center"][0], 2), d["center"][1]))
    for i, d in enumerate(out):
        d["id"] = i
    return out
