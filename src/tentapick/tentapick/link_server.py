"""
TCP server for the Windows gesture app: newline-separated JSON in both directions.
  app -> robot: {"type": "hand", ...} at ~20 Hz, {"type": "cmd", "cmd": ...}
  robot -> app: {"type": "scene", "shelves": [...], "objects": [...], "status": "...", "mode": "..."}
WSL2 forwards Windows' localhost to servers listening here on 0.0.0.0, so the app can use 127.0.0.1.
"""
import json
import socket
import threading


class LinkServer:
    def __init__(self, port=5055, on_message=None, log=print):
        self.on_message = on_message or (lambda m: None)
        self.log = log
        self.clients = []
        self.lock = threading.Lock()
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("0.0.0.0", port))
        self.srv.listen(4)
        self.port = self.srv.getsockname()[1]
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                c, addr = self.srv.accept()
            except OSError:
                return
            self.log("gesture app connected from %s" % (addr,))
            with self.lock:
                self.clients.append(c)
            threading.Thread(target=self._read, args=(c,), daemon=True).start()

    def _read(self, c):
        buf = b""
        try:
            while True:
                data = c.recv(65536)
                if not data:
                    break
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    try:
                        self.on_message(json.loads(line))
                    except ValueError:
                        pass
        except OSError:
            pass
        with self.lock:
            if c in self.clients:
                self.clients.remove(c)
        self.log("gesture app disconnected")

    def broadcast(self, msg):
        data = (json.dumps(msg) + "\n").encode()
        with self.lock:
            for c in list(self.clients):
                try:
                    c.sendall(data)
                except OSError:
                    self.clients.remove(c)

    def close(self):
        self.srv.close()


def scene_message(scene, detections=(), status="", mode="idle"):
    """what the app's map needs"""
    shelves = []
    holds = {}
    for shape, name in scene.rules.items():
        if shape != "unknown":
            holds.setdefault(name, []).append(shape)
    for s in scene.shelves:
        hx, hy = s.size / 2
        corners = [(s.center + a * hx * s.u + b * hy * s.v).tolist() for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        shelves.append(dict(name=s.name, center=s.center.tolist(), u=s.u.tolist(), v=s.v.tolist(), size=s.size.tolist(),
                            corners=corners, top=s.top, holds="/".join(holds.get(s.name, []))))
    c, h = scene.pick_center, scene.pick_size / 2
    pick = [[c[0] + a * h[0], c[1] + b * h[1]] for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    objs = [dict(id=int(d["id"]), shape=d["shape"], x=float(d["center"][0]), y=float(d["center"][1]),
                 size=float(max(d["size"][:2]))) for d in detections]
    return dict(type="scene", shelves=shelves, pick_area=pick, objects=objs, status=status, mode=mode)
