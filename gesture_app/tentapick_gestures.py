"""
TentaPick gesture control: run this on Windows (it needs the laptop webcam).

  python tentapick_gestures.py                 (connects to the robot side on 127.0.0.1:5055)
  python tentapick_gestures.py --host 172.x.x.x   (if WSL localhost forwarding is off)

A small window that stays on top, at the right edge of the screen, so Gazebo fits beside it.

Modes (keys; in idle and point mode a V-sign held for 1 s also goes to the next mode):
  F  follow  your palm is a joystick. Hold it on the dot in the middle for half a second to start.
             Palm right / left of the dot: the arm turns right / left. Above / below: the gripper
             goes up / down. The further from the dot, the faster; corners combine both. Hand towards
             the screen: the arm folds in; away from the screen: it reaches out (R swaps these).
             The robot's fingers copy yours, at once, both ways. Close your hand round an object
             to hold it, open it to let go (over a shelf, the object lands on it).
             Hand out of the picture = the robot waits. U = suction on/off. 1 / 2 / 3 / 4 = speed
             x0.5 / x1 / x1.5 / x2.
  P  point   point with your index finger: a cursor moves on the map. Hold it on an object for 1 s
             to choose it, then on a shelf for 1 s: the robot picks it and puts it there. Fist = cancel.
  A  auto    the robot sorts everything by shape on its own (your pointing still overrides)
  N  new objects: the arm moves out of the way and 4 new random objects appear (simulation)
  S / Space  stop     I  idle     M  map on/off (it shows under the picture)     + / -  window bigger / smaller     H  help on/off
  Q  quit
The panel under the picture shows the modes, what to do in the current one, and the keys.
"""
import argparse
import json
import math
import os
import socket
import threading
import time
import urllib.request

import cv2
import numpy as np
import mediapipe as mp
from mediapipe.tasks import python as mpt
from mediapipe.tasks.python import vision

from gestures import features, classify, GestureFilter
from joytrack import JoyTracker, DEAD, FULL, DEPTH_DEAD, DEPTH_FULL

MODEL_URL = "https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/latest/hand_landmarker.task"
HERE = os.path.dirname(os.path.abspath(__file__))
WINDOW = "TentaPick gestures"
CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12),
               (9, 13), (13, 14), (14, 15), (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]
DWELL = 1.0
SPEEDS = {ord("1"): 0.5, ord("2"): 1.0, ord("3"): 1.5, ord("4"): 2.0}
WHITE, BLACK, GREEN, ORANGE, RED, GREY = (255, 255, 255), (0, 0, 0), (60, 200, 60), (0, 160, 255), (60, 60, 230), (170, 170, 170)


# ------------------------------------------------------------------ link to the robot (TCP, JSON lines)
class Link:
    def __init__(self, host, port):
        self.addr = (host, port)
        self.sock = None
        self.scene = {}
        self.joy = {}
        self.lock = threading.Lock()
        self.connected = False
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                s = socket.create_connection(self.addr, timeout=3)
                s.settimeout(None)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)     # no batching of the small messages
                with self.lock:
                    self.sock, self.connected = s, True
                buf = b""
                while True:
                    data = s.recv(65536)
                    if not data:
                        break
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        try:
                            msg = json.loads(line)
                            if msg.get("type") == "scene":
                                self.scene = msg
                            elif msg.get("type") == "joy_state":
                                self.joy = dict(msg, t=time.time())
                        except ValueError:
                            pass
            except OSError:
                pass
            with self.lock:
                self.sock, self.connected = None, False
            time.sleep(1.0)

    def send(self, msg):
        with self.lock:
            if self.sock is None:
                return
            try:
                self.sock.sendall((json.dumps(msg) + "\n").encode())
            except OSError:
                self.sock, self.connected = None, False


# ------------------------------------------------------------------ top-view map
class Map:
    """robot at the bottom centre, 'forward' (x) pointing up the screen"""

    def __init__(self, w=620, h=540, scale=520):
        self.w, self.h, self.s = w, h, scale
        self.ox, self.oy = w // 2, int(h * 0.62)
        self.fitted = None

    def fit(self, scene):
        """scale and centre the map so that every shelf, the pick area and the robot are on it"""
        pts = [p for sh in scene.get("shelves", []) for p in sh["corners"]] + list(scene.get("pick_area") or [])
        if not pts or self.fitted == len(pts):
            return
        P = np.array(pts + [(0.12, 0.12), (-0.12, -0.12)], float)
        (x0, y0), (x1, y1) = P.min(0), P.max(0)
        m = 22
        self.s = min((self.w - 2 * m) / max(y1 - y0, 1e-3), (self.h - 2 * m) / max(x1 - x0, 1e-3))
        self.ox = int(self.w / 2 + self.s * (y0 + y1) / 2)
        self.oy = int(self.h / 2 + self.s * (x0 + x1) / 2)
        self.fitted = len(pts)

    def to_px(self, x, y):
        return int(self.ox - y * self.s), int(self.oy - x * self.s)

    def to_xy(self, u, v):
        return (self.oy - v) / self.s, (self.ox - u) / self.s

    def draw(self, scene, cursor=None, chosen=None, hover=None, progress=0.0, gripper=None):
        self.fit(scene)
        img = np.full((self.h, self.w, 3), 245, np.uint8)
        cv2.circle(img, self.to_px(0, 0), int(0.10 * self.s), (70, 70, 70), -1)
        for sh in scene.get("shelves", []):
            pts = np.array([self.to_px(*p) for p in sh["corners"]], np.int32)
            col = (120, 200, 255) if hover == ("shelf", sh["name"]) else (200, 200, 200)
            cv2.fillPoly(img, [pts], col)
            cv2.polylines(img, [pts], True, (90, 90, 90), 1)
            c = self.to_px(*sh["center"])
            cv2.putText(img, "%s %s" % (sh["name"], sh.get("holds", "")), (c[0] - 40, c[1] + 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (40, 40, 40), 1, cv2.LINE_AA)
        pa = scene.get("pick_area")
        if pa:
            pts = np.array([self.to_px(*p) for p in pa], np.int32)
            cv2.polylines(img, [pts], True, (60, 160, 60), 1)
        for o in scene.get("objects", []):
            u, v = self.to_px(o["x"], o["y"])
            col = {"ball": (40, 120, 240), "can": (200, 120, 40), "box": (60, 140, 200), "small": (150, 60, 160)}.get(o["shape"], (90, 90, 90))
            r = max(6, int(o.get("size", 0.06) * self.s / 2))
            if o["shape"] in ("ball", "can"):
                cv2.circle(img, (u, v), r, col, -1)
            else:
                cv2.rectangle(img, (u - r, v - r), (u + r, v + r), col, -1)
            if chosen == o["id"] or hover == ("object", o["id"]):
                cv2.circle(img, (u, v), r + 6, (0, 0, 255), 2)
            cv2.putText(img, "%d %s" % (o["id"], o["shape"]), (u + r + 3, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 1, cv2.LINE_AA)
        if gripper is not None:                                # follow mode: where the gripper is
            g = self.to_px(gripper[0], gripper[1])
            cv2.circle(img, g, 9, (0, 0, 255), 2)
            cv2.line(img, (g[0] - 13, g[1]), (g[0] + 13, g[1]), (0, 0, 255), 1)
            cv2.line(img, (g[0], g[1] - 13), (g[0], g[1] + 13), (0, 0, 255), 1)
        if cursor is not None:
            cv2.circle(img, cursor, 7, (0, 0, 255), 2)
            if progress > 0:
                cv2.ellipse(img, cursor, (14, 14), -90, 0, int(360 * min(progress, 1)), (0, 0, 255), 2)
        return img

    def pick(self, scene, u, v):
        x, y = self.to_xy(u, v)
        best = None
        for o in scene.get("objects", []):
            d = math.hypot(o["x"] - x, o["y"] - y)
            if d < 0.05 and (best is None or d < best[0]):
                best = (d, ("object", o["id"]))
        if best:
            return best[1]
        for sh in scene.get("shelves", []):
            c = np.array(sh["center"])
            u_ = np.array(sh["u"])
            v_ = np.array(sh["v"])
            d = np.array([x, y]) - c
            if abs(d @ u_) < sh["size"][0] / 2 and abs(d @ v_) < sh["size"][1] / 2:
                return ("shelf", sh["name"])
        return None


def ensure_model(path, url=MODEL_URL, what="hand"):
    if not os.path.exists(path):
        print("downloading the MediaPipe %s model ..." % what)
        urllib.request.urlretrieve(url, path + ".part")
        os.replace(path + ".part", path)
    return path


def screen_width():
    try:
        import ctypes
        return int(ctypes.windll.user32.GetSystemMetrics(0))
    except Exception:
        return 1920


def screen_height():
    try:
        import ctypes
        return int(ctypes.windll.user32.GetSystemMetrics(1))
    except Exception:
        return 1080


def map_below(img, m, room):
    """the map under the camera picture, as wide as the picture, or smaller (centred) when the screen
    has no room for its full height"""
    w = img.shape[1]
    h = int(m.shape[0] * w / m.shape[1])
    if h > room:
        h = max(200, room)
    mw = min(w, int(m.shape[1] * h / m.shape[0]))
    small = cv2.resize(m, (mw, h), interpolation=cv2.INTER_AREA)
    strip = np.full((h, w, 3), 245, np.uint8)
    x0 = (w - mw) // 2
    strip[:, x0:x0 + mw] = small
    return np.vstack([img, strip])


def text(img, s, org, scale=0.45, col=WHITE, thick=1):
    """text on a dark strip, readable on any camera picture"""
    (w, h), base = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, scale, thick)
    x, y = org
    x0, y0, x1, y1 = max(x - 2, 0), max(y - h - 3, 0), min(x + w + 2, img.shape[1]), min(y + base + 1, img.shape[0])
    if x1 > x0 and y1 > y0:
        img[y0:y1, x0:x1] = (img[y0:y1, x0:x1] * 0.35).astype(np.uint8)
    cv2.putText(img, s, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, thick, cv2.LINE_AA)


def draw_joystick(img, joy, robot, reach_out_towards_screen, speed):
    """the dot, the dead zone, the full-speed square, your palm, the towards/away bar, your fingers"""
    h, w = img.shape[:2]
    c = (w // 2, h // 2)
    dz, fz = int(DEAD * h), int(FULL * h)
    over = img.copy()
    cv2.rectangle(over, (c[0] - dz, c[1] - dz), (c[0] + dz, c[1] + dz), (90, 200, 90), -1)
    cv2.addWeighted(over, 0.25, img, 0.75, 0, img)
    cv2.rectangle(img, (c[0] - fz, c[1] - fz), (c[0] + fz, c[1] + fz), GREY, 1, cv2.LINE_AA)
    cv2.line(img, (c[0] - fz, c[1]), (c[0] + fz, c[1]), GREY, 1)
    cv2.line(img, (c[0], c[1] - fz), (c[0], c[1] + fz), GREY, 1)
    state = joy["state"]
    cv2.circle(img, c, 6, GREEN if state == "active" else ORANGE, -1, cv2.LINE_AA)
    if state == "arming":
        cv2.ellipse(img, c, (dz + 6, dz + 6), -90, 0, int(360 * joy["progress"]), ORANGE, 3, cv2.LINE_AA)
    if joy["palm"] is not None:
        p = joy["palm"]
        if state == "active":
            cv2.line(img, c, p, GREEN, 2, cv2.LINE_AA)
        cv2.circle(img, p, 9, GREEN if state == "active" else ORANGE, 2, cv2.LINE_AA)
    # towards / away bar (right edge): the middle band does nothing
    x0, y0, y1 = w - 22, int(h * 0.22), int(h * 0.78)
    ym = (y0 + y1) // 2
    k = (y1 - y0) / 2 / (DEPTH_FULL * 1.25)
    cv2.rectangle(img, (x0, y0), (x0 + 12, y1), (60, 60, 60), -1)
    cv2.rectangle(img, (x0, int(ym - DEPTH_DEAD * k)), (x0 + 12, int(ym + DEPTH_DEAD * k)), (90, 160, 90), -1)
    if state == "active":
        yd = int(np.clip(ym - joy["depth"] * k, y0, y1))
        cv2.rectangle(img, (x0 - 3, yd - 2), (x0 + 15, yd + 2), WHITE, -1)
    top, bottom = ("reach", "fold") if reach_out_towards_screen else ("fold", "reach")
    text(img, top, (x0 - 26, y0 - 6), 0.38)
    text(img, bottom, (x0 - 26, y1 + 14), 0.38)
    # your fingers -> robot fingers
    cl = joy["closure"]
    bx, by, bw = 10, h - 30, 120
    cv2.rectangle(img, (bx, by), (bx + bw, by + 10), (60, 60, 60), -1)
    cv2.rectangle(img, (bx, by), (bx + int(bw * cl), by + 10), ORANGE if cl >= 0.75 else GREEN, -1)
    text(img, "hand %d %%" % (100 * cl), (bx + bw + 6, by + 10), 0.4)
    # what the robot says
    lines = []
    if state == "none":
        lines.append(("put your palm on the dot", ORANGE))
    elif state == "lost":
        lines.append(("hand not seen: robot waits, fingers hold", ORANGE))
    elif state == "arming":
        lines.append(("hold still ...", ORANGE))
    if robot and time.time() - robot.get("t", 0) < 1.0:
        if robot.get("holding"):
            lines.append(("holding the %s%s" % (robot["holding"], "  - over shelf %s" % robot["over"] if robot.get("over") else ""), GREEN))
        elif robot.get("hint"):
            lines.append((robot["hint"], GREEN))
        if robot.get("climbing"):
            lines.append(("going up over the shelf", ORANGE))
        elif robot.get("blocked"):
            lines.append(("can't go further: " + robot["blocked"], RED))
    for i, (s, col) in enumerate(lines):
        text(img, s, (10, 20 + 20 * i), 0.5, col)


HELP = {
    "idle": ["Choose a mode with its key (or hold a V-sign for 1 s: next mode).",
             "F follow: drive the arm with your palm.  P point: choose object + shelf.",
             "A auto: the robot sorts everything by shape on its own."],
    "follow": ["Palm on the dot 0.5 s to start. Palm right/left: turn. Up/down: height.",
               "Hand towards the screen: fold in, away: reach out (R swaps them).",
               "Further from the dot = faster (keys 1-4). Close hand: grab, open: let go."],
    "point": ["Point with your index finger: the red cursor moves on the map.",
              "Hold it on an object 1 s, then on a shelf 1 s: the robot moves it there.",
              "Fist: cancel the choice. From auto, just press P (auto stops by itself)."],
    "auto": ["The robot sorts every object onto its shelf by shape.",
             "Pointing at an object and a shelf still overrides it.",
             "S or Space stops."],
}


def help_panel(width, mode, speed):
    """the modes (current one lit), what to do now, and the keys"""
    lh = 19
    img = np.full((lh * 6 + 8, width, 3), 32, np.uint8)
    x = 8
    for key, name in (("F", "follow"), ("P", "point"), ("A", "auto"), ("I", "idle")):
        label = " %s %s " % (key, name.upper())
        (w, h), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
        if name == mode:
            cv2.rectangle(img, (x - 2, 4), (x + w + 2, 4 + lh), (60, 160, 60), -1)
        cv2.putText(img, label, (x, 4 + lh - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1, cv2.LINE_AA)
        x += w + 10
    for i, line in enumerate(HELP.get(mode, HELP["idle"])):
        cv2.putText(img, line, (8, 4 + lh * (i + 2) - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (225, 225, 225), 1, cv2.LINE_AA)
    keys = "N new objects  U suction  1-4 speed (x%.1f)  M map  +/- size  H help  S stop  Q quit" % speed
    cv2.putText(img, keys, (8, 4 + lh * 5 + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (170, 200, 255), 1, cv2.LINE_AA)
    return img


def compose_window(status, img, m, mode, show_help, speed, screen_h):
    """status strip, camera picture, map (if any) under it, help panel. In point and auto mode the map
    matters most: the picture shrinks (not below 150 px) so the map gets the screen height"""
    disp_w, dh = img.shape[1], img.shape[0]
    help_h = 122 if show_help else 0
    out = img
    if m is not None:
        avail = screen_h - 10 - 50 - 35 - status.shape[0] - help_h      # top gap, taskbar, title bar
        map_full = int(m.shape[0] * disp_w / m.shape[1])
        cam_h = dh
        if mode in ("point", "auto"):
            cam_h = int(min(dh, max(120, avail - map_full)))
        if cam_h < dh:
            cw = int(disp_w * cam_h / dh)
            small = cv2.resize(img, (cw, cam_h), interpolation=cv2.INTER_AREA)
            img = np.full((cam_h, disp_w, 3), 30, np.uint8)
            img[:, (disp_w - cw) // 2:(disp_w - cw) // 2 + cw] = small
        out = map_below(img, m, max(260, avail - cam_h))
    out = np.vstack([status, out])
    if show_help:
        out = np.vstack([out, help_panel(out.shape[1], mode, speed)])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5055)
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=540, help="window width in pixels (+ / - keys change it)")
    ap.add_argument("--model", default=os.path.join(HERE, "hand_landmarker.task"))
    a = ap.parse_args()

    opts = vision.HandLandmarkerOptions(base_options=mpt.BaseOptions(model_asset_path=ensure_model(a.model)),
                                        running_mode=vision.RunningMode.VIDEO, num_hands=1,
                                        min_hand_detection_confidence=0.6, min_tracking_confidence=0.5)
    det = vision.HandLandmarker.create_from_options(opts)
    cap = cv2.VideoCapture(a.camera, cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    link = Link(a.host, a.port)
    filt = GestureFilter(stable=4)
    joy_t = JoyTracker()
    mp_map = Map()
    mode = "idle"
    chosen, hover, hover_t = None, None, 0.0
    last_send, t0, fps, t_frame = 0.0, time.time(), 0.0, time.time()
    cmd_latch = {}
    disp_w, show_map, speed, show_help = a.width, False, 1.0, True
    cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
    placed = None
    sent, sent_t = "", 0.0

    def set_mode(m):
        nonlocal mode, chosen
        mode, chosen = m, None
        link.send({"type": "cmd", "cmd": "mode", "mode": m})

    while True:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.05)
            continue
        frame = cv2.flip(frame, 1)                           # mirror: move right = right on the screen
        t = time.time()
        fps = 0.9 * fps + 0.1 / max(t - t_frame, 1e-3)
        t_frame = t
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        res = det.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), int((t - t0) * 1000))
        H, W = frame.shape[:2]
        g, f, lm = "none", None, None
        if res.hand_landmarks:
            lm = [(p.x, p.y, p.z) for p in res.hand_landmarks[0]]
            f = features(lm)
            g = filt.update(classify(f), t)
        else:
            g = filt.update("none", t)

        # ---- the picture, small
        dh = int(H * disp_w / W)
        img = cv2.resize(frame, (disp_w, dh), interpolation=cv2.INTER_AREA)
        sx = disp_w / W
        if lm is not None:
            for i, j in CONNECTIONS:
                cv2.line(img, (int(lm[i][0] * W * sx), int(lm[i][1] * H * sx)), (int(lm[j][0] * W * sx), int(lm[j][1] * H * sx)),
                         (0, 220, 0), 1, cv2.LINE_AA)

        joy = joy_t.update(lm, W, H, t) if mode == "follow" else None

        # mode switch by gesture: V-sign held 1 s (not while your palm drives the robot)
        held = filt.held(t)
        if g == "vsign" and held > 1.0 and not cmd_latch.get("v") and not (joy and joy["state"] == "active"):
            set_mode({"idle": "follow", "follow": "point", "point": "idle", "auto": "idle"}[mode])
            cmd_latch["v"] = True
        if g != "vsign":
            cmd_latch["v"] = False

        cursor, progress = None, 0.0
        if mode == "follow" and joy is not None:
            if t - last_send > 1 / 30.0:                     # 30 times a second
                link.send({"type": "joy", "state": joy["state"], "v": [round(v, 3) for v in joy["v"]],
                           "closure": round(joy["closure"], 3), "speed": speed})
                last_send = t
            if joy["palm"] is not None:
                joy["palm"] = (int(joy["palm"][0] * sx), int(joy["palm"][1] * sx))
            draw_joystick(img, joy, link.joy, joy_t.reach_sign > 0, speed)
        elif mode in ("point", "auto") and f is not None and g == "point":
            x, y = f["index_tip"]
            u = int(np.clip((x - 0.15) / 0.7, 0, 1) * mp_map.w)
            v = int(np.clip((y - 0.1) / 0.7, 0, 1) * mp_map.h)
            cursor = (u, v)
            h = mp_map.pick(link.scene, u, v)
            if h != hover:
                hover, hover_t = h, t
            progress = (t - hover_t) / DWELL if hover else 0.0
            if hover and progress >= 1.0:
                if hover[0] == "object":
                    chosen = hover[1]
                elif hover[0] == "shelf" and chosen is not None:
                    link.send({"type": "cmd", "cmd": "pick_place", "object": chosen, "target": hover[1]})
                    sent, sent_t = "sent: object %s -> shelf %s" % (chosen, hover[1]), t
                    chosen = None
                hover_t = t + 10                              # one selection per dwell
        elif g == "fist" and mode == "point":
            chosen, hover = None, None

        # ---- status strip above the picture: link, mode, what the robot says, what you just did
        scene = link.scene
        status = np.full((58, disp_w, 3), 30, np.uint8)
        text(status, "%s | %s | %2.0f fps" % ("connected" if link.connected else "NOT connected", mode.upper(), fps), (6, 15), 0.42,
             WHITE if link.connected else RED)
        text(status, scene.get("status", "-")[:int(disp_w / 6.5)], (6, 33), 0.4, (200, 230, 255))
        if not link.connected:
            text(status, "start the simulation in WSL: tentapick", (6, 51), 0.42, RED)
        elif chosen is not None and mode != "follow":
            text(status, "object %s chosen: now point at a shelf" % chosen, (6, 51), 0.42, ORANGE)
        elif sent and t - sent_t < 4.0:
            text(status, sent, (6, 51), 0.42, GREEN)
        m = None
        if show_map or mode in ("point", "auto"):
            gr = link.joy.get("gripper") if mode == "follow" and time.time() - link.joy.get("t", 0) < 1.0 else None
            m = mp_map.draw(scene, cursor, chosen, hover, progress, gr)
        out = compose_window(status, img, m, mode, show_help, speed, screen_height())
        cv2.imshow(WINDOW, out)
        if placed != out.shape[:2]:                          # top right of the screen, above other windows
            placed = out.shape[:2]
            cv2.moveWindow(WINDOW, max(0, screen_width() - out.shape[1] - 12), 10)
            try:
                cv2.setWindowProperty(WINDOW, cv2.WND_PROP_TOPMOST, 1)
            except Exception:
                pass
        k = cv2.waitKey(1) & 0xFF
        if ord("A") <= k <= ord("Z"):
            k += 32                                          # Caps Lock or Shift: same key
        if k in (ord("q"), 27):
            break
        if k == ord("f"):
            set_mode("follow")
        elif k == ord("p"):
            set_mode("point")
        elif k == ord("i"):
            set_mode("idle")
        elif k == ord("a"):
            mode = "auto"
            link.send({"type": "cmd", "cmd": "auto"})
        elif k in (ord("s"), ord(" ")):
            mode = "idle"
            link.send({"type": "cmd", "cmd": "stop"})
        elif k == ord("n"):
            chosen, hover = None, None
            link.send({"type": "cmd", "cmd": "new_objects", "objects": 4})
        elif k == ord("u"):
            link.send({"type": "cmd", "cmd": "suction_toggle"})
        elif k == ord("r"):
            joy_t.flip_reach()
        elif k == ord("m"):
            show_map = not show_map
        elif k == ord("h"):
            show_help = not show_help
        elif k in SPEEDS:
            speed = SPEEDS[k]
        elif k in (ord("+"), ord("=")):
            disp_w = min(960, disp_w + 60)
        elif k in (ord("-"), ord("_")):
            disp_w = max(300, disp_w - 60)
    cap.release()
    det.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
