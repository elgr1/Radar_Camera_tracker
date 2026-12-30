import itertools
import math
import os
import socket
import threading
import time
import urllib.request

import cv2
import numpy as np

# configs
CAM_IP = "auto"
CAM_DEFAULT_IP = "192.168.4.1" 
UDP_PORT = 5005        
UDP_HELLO_PORT = 5006    

FLIP_FRAME = False       
SWAP_RADARS = True      


CAM_HEIGHT_MM = 1200     # height of the lens
CAM_PITCH_DEG = 0.0      # positive degrees = down tilt

CAM_H_FOV_DEG = 80
CALIB_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_calib.npz")


R1_HEIGHT_MM = CAM_HEIGHT_MM - 15
R1_X_OFFSET_MM = 0
R1_Y_OFFSET_MM = 0
R1_X_SIGN = -1.0     

R2_HEIGHT_MM = CAM_HEIGHT_MM - 50
R2_X_OFFSET_MM = 0
R2_Y_OFFSET_MM = 0
R2_Z_DIRECTION = -1.0  


MATCH_THRESHOLD_MM = 400

RADAR_STALE_S = 0.3   


DISPLAY_WIDTH = 1024     
SHOW_MINIMAP = True   


radar_frames = {}        # "R1" -> {"targets": [...], "timestamp": t}
radar_counts = {"R1": 0, "R2": 0}
radar_peer = {"addr": None}
data_lock = threading.Lock()


def radar_role(firmware_id):
    """The ESP32 names the radar on GPIO 18/17 "R1" and the one on 16/15 "R2". In here R1 always
    means the HORIZONTAL radar and R2 the VERTICAL one, so with SWAP_RADARS the names trade places."""
    if SWAP_RADARS:
        return {"R1": "R2", "R2": "R1"}.get(firmware_id, firmware_id)
    return firmware_id


def parse_radar_datagram(text):
    """
    The ESP32 sends one datagram per radar frame:
        R1
        R1,<idx>,<x>,<y>,<speed_cm_s>,<resolution>
    Returns {radar_id: [targets]}; a radar with a header but no targets maps to [].
    """
    frames = {}
    for line in text.splitlines():
        parts = line.strip().split(",")
        if len(parts) == 1 and parts[0]:
            frames.setdefault(radar_role(parts[0]), [])
        elif len(parts) == 6:
            try:
                radar_id = radar_role(parts[0])
                idx, x, y, speed, res = (int(p) for p in parts[1:])
            except ValueError:
                continue
            frames.setdefault(radar_id, []).append(
                {"radar": radar_id, "target": idx, "x": x, "y": y, "speed": speed, "res": res}
            )
    return frames


def udp_radar_listener():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("", UDP_PORT))
        print(f"[UDP] Listening on port {UDP_PORT}...")
    except OSError as e:
        print(f"[UDP ERROR] Could not bind port {UDP_PORT}: {e}")
        return

    while True:
        try:
            data, addr = sock.recvfrom(2048)
        except OSError:
            continue
        frames = parse_radar_datagram(data.decode("utf-8", errors="ignore"))
        now = time.time()
        with data_lock:
            radar_peer["addr"] = addr[0]
            for radar_id, targets in frames.items():
                radar_frames[radar_id] = {"targets": targets, "timestamp": now}
                radar_counts[radar_id] = radar_counts.get(radar_id, 0) + 1



HELLO_TARGETS = ["255.255.255.255", "192.168.4.255"]


def send_hello(sock):
    for target in HELLO_TARGETS:
        try:
            sock.sendto(b"HELLO", (target, UDP_HELLO_PORT))
        except OSError:
            pass   # e.g. not on that network right now


def udp_hello_sender():
    """Broadcast HELLO every 2 s so the radar ESP32 learns our IP and switches to unicast."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    while True:
        send_hello(sock)
        time.sleep(2.0)


def find_camera_url(timeout=4.0):
    """Returns the camera's stream URL. With CAM_IP = "auto" we send HELLO and wait for the
    camera to answer "CAM"; if it doesn't, we use its fixed address on RadarCam."""
    if CAM_IP != "auto":
        return f"http://{CAM_IP}:81/stream"
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.settimeout(0.5)
    print("[CAM] Looking for the camera...")
    end = time.time() + timeout
    try:
        while time.time() < end:
            send_hello(sock)
            try:
                data, addr = sock.recvfrom(64)
            except (socket.timeout, OSError):
                continue
            if data.startswith(b"CAM"):
                print(f"[CAM] Found the camera at {addr[0]}")
                return f"http://{addr[0]}:81/stream"
    finally:
        sock.close()
    print(f"[CAM] No answer, trying {CAM_DEFAULT_IP} (the camera's own network)")
    return f"http://{CAM_DEFAULT_IP}:81/stream"


def get_active_targets():
    now = time.time()
    with data_lock:
        out = {}
        for radar_id, f in radar_frames.items():
            out[radar_id] = list(f["targets"]) if now - f["timestamp"] < RADAR_STALE_S else []
        return out


class MjpegStream:
    """
    Reads the ESP32's multipart MJPEG stream directly and decodes each JPEG.

    cv2.VideoCapture (FFmpeg) buffers frames, ignores CAP_PROP_BUFFERSIZE for
    network streams and takes 1-2 s to re-probe whenever it reconnects, which
    shows up as lag and stutter. Reading the bytes ourselves always gives the
    newest frame.
    """

    def __init__(self, url):
        self.url = url
        self.frame = None
        self.frame_id = 0
        self.fps = 0.0
        self.kbytes_per_frame = 0.0
        self.running = True
        self.cond = threading.Condition()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            try:
                with urllib.request.urlopen(self.url, timeout=5) as resp:
                    self._read_stream(resp)
            except Exception as e:
                if self.running:
                    print(f"[CAM] Stream interrupted ({e}), retrying...")
                    time.sleep(1.0)

    def _read_stream(self, resp):
        buf = bytearray()
        last_t = time.time()
        while self.running:
            chunk = resp.read1(65536)
            if not chunk:
                raise ConnectionError("stream ended")
            buf += chunk

            # Pull out every complete JPEG, keep only the newest.
            jpg = None
            while True:
                start = buf.find(b"\xff\xd8")
                if start < 0:
                    buf.clear()
                    break
                end = buf.find(b"\xff\xd9", start + 2)
                if end < 0:
                    del buf[:start]
                    break
                jpg = bytes(buf[start:end + 2])
                del buf[:end + 2]

            if jpg is None:
                continue
            frame = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                continue
            if FLIP_FRAME:
                frame = cv2.flip(frame, 1)

            now = time.time()
            dt = now - last_t
            last_t = now
            with self.cond:
                self.frame = frame
                self.frame_id += 1
                if dt > 0:
                    self.fps = 0.9 * self.fps + 0.1 * (1.0 / dt) if self.fps else 1.0 / dt
                self.kbytes_per_frame = 0.9 * self.kbytes_per_frame + 0.1 * (len(jpg) / 1024)
                self.cond.notify_all()

    def wait_frame(self, last_id, timeout=1.0):
        """Block until a frame newer than last_id arrives. Returns (frame_id, frame) or (last_id, None)."""
        with self.cond:
            self.cond.wait_for(lambda: self.frame_id != last_id or not self.running, timeout)
            if self.frame_id == last_id or self.frame is None:
                return last_id, None
            return self.frame_id, self.frame

    def stop(self):
        self.running = False
        with self.cond:
            self.cond.notify_all()



class Projector:
    def __init__(self):
        self.calib = None
        if os.path.exists(CALIB_FILE):
            d = np.load(CALIB_FILE)
            self.calib = {"K": d["K"], "dist": d["dist"], "size": tuple(int(v) for v in d["size"])}
            print(f"[CAM] calibration {CALIB_FILE}")
        else:
            print(f"[CAM] No calibration ({os.path.basename(CALIB_FILE)}), FOV={CAM_H_FOV_DEG}°")
        self._K_cache = {}
        p = math.radians(CAM_PITCH_DEG)
        # World (x right, y fwd, z up) -> OpenCV camera (X right, Y down, Z fwd), with pitch down.
        self.R = np.array(
            [[1, 0, 0],
             [0, math.sin(p), -math.cos(p)],
             [0, math.cos(p), math.sin(p)]],
            dtype=np.float64,
        )

    def _intrinsics(self, w, h):
        key = (w, h)
        if key not in self._K_cache:
            if self.calib:
                cw, ch = self.calib["size"]
                K = self.calib["K"].astype(np.float64).copy()
                K[0, :] *= w / cw
                K[1, :] *= h / ch
                dist = self.calib["dist"].astype(np.float64)
            else:
                f = (max(w, h) / 2.0) / math.tan(math.radians(CAM_H_FOV_DEG / 2.0))
                K = np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1]], dtype=np.float64)
                dist = np.zeros(5)
            self._K_cache[key] = (K, dist)
        return self._K_cache[key]

    def project(self, pts_world, w, h):
        """pts_world: (N,3) array in mm. Returns list of (u,v) or None per point."""
        pts = np.asarray(pts_world, dtype=np.float64).reshape(-1, 3).copy()
        pts[:, 2] -= CAM_HEIGHT_MM
        cam = pts @ self.R.T
        K, dist = self._intrinsics(w, h)

        # Points behind the camera or far outside the lens' view are unreliable
        # (the distortion polynomial blows up), so drop them.
        max_tan = math.tan(math.radians(min(CAM_H_FOV_DEG / 2.0 + 10, 85)))
        valid = (cam[:, 2] > 150) & (np.abs(cam[:, 0]) < max_tan * cam[:, 2]) & (np.abs(cam[:, 1]) < max_tan * cam[:, 2])

        out = [None] * len(cam)
        if valid.any():
            img, _ = cv2.projectPoints(cam[valid], np.zeros(3), np.zeros(3), K, dist)
            for i, (u, v) in zip(np.flatnonzero(valid), img.reshape(-1, 2)):
                if abs(u) < 10 * w and abs(v) < 10 * h:
                    out[i] = (int(round(u)), int(round(v)))
        return out

    def project_one(self, x, y, z, w, h):
        return self.project([[x, y, z]], w, h)[0]




def _bgr(hex_color):
    h = hex_color.lstrip("#")
    return int(h[4:6], 16), int(h[2:4], 16), int(h[0:2], 16)


PERSON_COLORS = [_bgr("#338ced"), _bgr("#e76624"), _bgr("#00a888")]   # blue, orange, aqua
STATUS_OK = _bgr("#0aac23")
STATUS_BAD = _bgr("#dc3c3d")
TEXT = (242, 242, 242)
TEXT_DIM = (170, 170, 170)
OUTLINE = (20, 20, 20)
FONT = cv2.FONT_HERSHEY_SIMPLEX
BODY_HALF_WIDTH_MM = 250
MINIMAP_RANGE_MM = 6000   


def _k(img):
    """Size factor: everything is designed for a 768 px tall window."""
    return img.shape[0] / 768.0


def _text_w(text, scale, thick):
    return cv2.getTextSize(text, FONT, scale, thick)[0][0]


def _put(img, text, x, y, scale, color, thick):
    cv2.putText(img, text, (int(x), int(y)), FONT, scale, color, thick, cv2.LINE_AA)


def _darken(img, x0, y0, x1, y1, alpha=0.6):
    """Translucent dark panel: keeps the video visible behind text."""
    h, w = img.shape[:2]
    x0, y0, x1, y1 = max(0, int(x0)), max(0, int(y0)), min(w, int(x1)), min(h, int(y1))
    if x1 > x0 and y1 > y0:
        roi = img[y0:y1, x0:x1]
        roi[:] = cv2.convertScaleAbs(roi, alpha=1.0 - alpha)


def status_bar_height(img):
    return round(34 * _k(img))


def draw_label(img, x, y, color, main, sub=None, top_limit=0, align="left"):
    """A small tag: coloured edge (who), white value, grey detail. (x, y) is its lower corner."""
    h, w = img.shape[:2]
    k = _k(img)
    s_main, s_sub = 0.56 * k, 0.45 * k
    t = max(1, round(k))
    pad, edge, gap, th = round(7 * k), max(3, round(4 * k)), round(8 * k), round(25 * k)
    w_main = _text_w(main, s_main, t + 1)
    w_sub = _text_w(sub, s_sub, t) if sub else 0
    tw = edge + pad + w_main + (gap + w_sub if sub else 0) + pad
    x0 = x - tw if align == "right" else x
    x0 = int(min(max(x0, 0), w - tw))
    y0 = int(min(max(y - th, top_limit + round(4 * k)), h - th))
    _darken(img, x0, y0, x0 + tw, y0 + th, 0.62)
    cv2.rectangle(img, (x0, y0), (x0 + edge - 1, y0 + th - 1), color, -1)
    base = y0 + th // 2 + round(6 * k)
    _put(img, main, x0 + edge + pad, base, s_main, TEXT, t + 1)
    if sub:
        _put(img, sub, x0 + edge + pad + w_main + gap, base, s_sub, TEXT_DIM, t)


def draw_brackets(img, x0, y0, x1, y1, color, thick, top_limit=0):
    """Corner brackets around a person: frames them without hiding them. A corner outside the
    picture (person close up) is left out rather than drawn as a stray line at the edge."""
    h, w = img.shape[:2]
    L = int(max(8, 0.22 * min(x1 - x0, y1 - y0)))
    corners = [(cx, cy, dx, dy) for cx, cy, dx, dy in
               ((x0, y0, 1, 1), (x1, y0, -1, 1), (x0, y1, 1, -1), (x1, y1, -1, -1))
               if 0 <= cx < w and top_limit <= cy < h]
    for col, t in ((OUTLINE, thick + 2), (color, thick)):   # dark edge so it shows on bright backgrounds
        for cx, cy, dx, dy in corners:
            cv2.line(img, (cx, cy), (cx + dx * L, cy), col, t, cv2.LINE_AA)
            cv2.line(img, (cx, cy), (cx, cy + dy * L), col, t, cv2.LINE_AA)


def draw_center_mark(img, u, v, color, k):
    """Crosshair on the person's centre (where the radars see them). Stays visible when the
    brackets are outside the picture because the person is close."""
    r = max(5, round(7 * k))
    gap, tick = round(4 * k), round(9 * k)
    t = max(2, round(2 * k))
    for col, th in ((OUTLINE, t + 2), (color, t)):
        cv2.circle(img, (u, v), r, col, th, cv2.LINE_AA)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a = (u + dx * (r + gap), v + dy * (r + gap))
            b = (u + dx * (r + gap + tick), v + dy * (r + gap + tick))
            cv2.line(img, a, b, col, th, cv2.LINE_AA)
    cv2.circle(img, (u, v), max(2, round(2 * k)), color, -1, cv2.LINE_AA)


def draw_edge_marker(img, p, color, top_limit):
    """Arrow at the picture's edge for a person the radar sees but the camera doesn't."""
    h, w = img.shape[:2]
    k = _k(img)
    side = 1 if p["x"] > 0 else -1          # the projection puts +x to the right
    cy = int(h * 0.5 + (p["slot"] - 2) * 44 * k)
    m, a = round(10 * k), round(14 * k)
    tip_x = w - m if side > 0 else m
    base_x = tip_x - side * a
    tri = np.array([(tip_x, cy), (base_x, cy - a), (base_x, cy + a)], np.int32)
    cv2.fillConvexPoly(img, tri, color, cv2.LINE_AA)
    cv2.polylines(img, [tri], True, OUTLINE, max(1, round(k)), cv2.LINE_AA)
    label_x = base_x - side * round(6 * k)
    draw_label(img, label_x, cy + round(12 * k), color, f"{p['dist'] / 1000:.1f} m", None, top_limit,
               align="right" if side > 0 else "left")


def draw_person(img, projector, p, top_limit):
    h, w = img.shape[:2]
    k = _k(img)
    color = PERSON_COLORS[(p["slot"] - 1) % len(PERSON_COLORS)]
    thick = max(2, round(2 * k))
    dist = f"{p['dist'] / 1000:.1f} m"
    x, y = p["x"], p["y"]

    if p["z_head"] is not None:

        zmid = p["z_head"] / 2
        pts = projector.project([(x, y, p["z_head"]), (x, y, 0),
                                 (x - BODY_HALF_WIDTH_MM, y, zmid), (x + BODY_HALF_WIDTH_MM, y, zmid),
                                 (x, y, p["z_center"])], w, h)
        center = pts[4]
        if center and 0 <= center[0] < w and 0 <= center[1] < h:

            off = round(20 * k)
            y0 = pts[0][1] if pts[0] else -off
            y1 = pts[1][1] if pts[1] else h + off
            x0 = pts[2][0] if pts[2] else -off
            x1 = pts[3][0] if pts[3] else w + off
            x0, x1 = sorted((x0, x1))
            draw_brackets(img, x0, y0, x1, y1, color, thick, top_limit)
            draw_center_mark(img, center[0], center[1], color, k)
            label_h = round(31 * k)
            if x0 >= 0 and y0 - label_h >= top_limit:
                draw_label(img, x0, y0 - round(6 * k), color, dist, f"{p['z_head'] / 1000:.1f} m tall", top_limit)
            else:
                # The box is bigger than the picture: put the label next to the crosshair instead.
                draw_label(img, center[0] + round(22 * k), center[1] - round(10 * k), color, dist,
                           f"{p['z_head'] / 1000:.1f} m tall", top_limit)
            return
    else:

        pts = projector.project([(x, y, R1_HEIGHT_MM), (x + 200, y, R1_HEIGHT_MM)], w, h)
        if all(pts):
            (u, v), (u2, _) = pts
            if 0 <= u < w and 0 <= v < h:
                r = int(np.clip(abs(u2 - u), 8 * k, 40 * k))
                cv2.circle(img, (u, v), r, OUTLINE, thick + 2, cv2.LINE_AA)
                cv2.circle(img, (u, v), r, color, thick, cv2.LINE_AA)
                cv2.circle(img, (u, v), max(2, round(3 * k)), color, -1, cv2.LINE_AA)
                draw_label(img, u - r, v - r - round(6 * k), color, dist, None, top_limit)
                return

    draw_edge_marker(img, p, color, top_limit)


def draw_status_bar(img, cam_fps, cam_kb, radar_hz, n_people):
    h, w = img.shape[:2]
    k = _k(img)
    bh = status_bar_height(img)
    _darken(img, 0, 0, w, bh, 0.68)
    s, t = 0.48 * k, max(1, round(k))
    y = bh // 2 + round(6 * k)
    x = round(14 * k)

    def item(label, value, ok=None):
        nonlocal x
        _put(img, label, x, y, s, TEXT_DIM, t)
        x += _text_w(label, s, t) + round(7 * k)
        if ok is not None:   # status dot, always next to its value in text
            cv2.circle(img, (x + round(4 * k), y - round(5 * k)), max(3, round(4 * k)),
                       STATUS_OK if ok else STATUS_BAD, -1, cv2.LINE_AA)
            x += round(14 * k)
        _put(img, value, x, y, s, TEXT, t)
        x += _text_w(value, s, t) + round(24 * k)

    item("CAMERA", f"{cam_fps:.0f} fps   {cam_kb:.0f} kB")
    for rid in ("R1", "R2"):
        hz = radar_hz.get(rid, 0.0)
        item(rid, f"{hz:.0f} Hz" if hz >= 1 else "no data", hz >= 3)
    right = f"{n_people} {'person' if n_people == 1 else 'people'}"
    _put(img, right, w - round(14 * k) - _text_w(right, s, t), y, s, TEXT, t)


def draw_minimap(img, projector, people):
    """Top-down view: the radar's 120° wedge, what the camera sees, and where everyone is."""
    h, w = img.shape[:2]
    k = _k(img)
    mw, mh, m = round(220 * k), round(150 * k), round(12 * k)
    x0, y0 = w - mw - m, h - mh - m
    _darken(img, x0, y0, x0 + mw, y0 + mh, 0.6)
    ox, oy = x0 + mw // 2, y0 + mh - round(12 * k)
    R = int(min(mh - round(34 * k), (mw / 2 - round(10 * k)) / math.sin(math.radians(60))))
    scale = R / MINIMAP_RANGE_MM
    grid, t = (95, 95, 95), 1

    for r_mm in (2000, 4000, 6000):
        rr = int(r_mm * scale)
        cv2.ellipse(img, (ox, oy), (rr, rr), 0, -150, -30, grid, t, cv2.LINE_AA)
    for a in (-60, 60):
        cv2.line(img, (ox, oy), (ox + int(R * math.sin(math.radians(a))), oy - int(R * math.cos(math.radians(a)))),
                 grid, t, cv2.LINE_AA)
    # The camera's view, from the lens' actual focal length
    K, _ = projector._intrinsics(w, h)
    half = math.atan((w / 2.0) / K[0, 0])
    for a in (-half, half):
        cv2.line(img, (ox, oy), (ox + int(R * math.sin(a)), oy - int(R * math.cos(a))), TEXT_DIM, t, cv2.LINE_AA)

    s = 0.4 * k
    _put(img, "TOP VIEW", x0 + round(8 * k), y0 + round(16 * k), s, TEXT_DIM, t)
    _put(img, "6 m", ox + round(4 * k), oy - R - round(4 * k), s, TEXT_DIM, t)
    cv2.circle(img, (ox, oy), max(2, round(3 * k)), TEXT, -1, cv2.LINE_AA)   # the device

    for p in people:
        px, py = ox + int(p["x"] * scale), oy - int(p["y"] * scale)
        if not (x0 <= px < x0 + mw and y0 <= py < y0 + mh):
            continue
        color = PERSON_COLORS[(p["slot"] - 1) % len(PERSON_COLORS)]
        r = max(4, round(5 * k))
        cv2.circle(img, (px, py), r + 1, OUTLINE, -1, cv2.LINE_AA)
        if p["z_head"] is not None:
            cv2.circle(img, (px, py), r, color, -1, cv2.LINE_AA)
        else:
            cv2.circle(img, (px, py), r - 1, color, 2, cv2.LINE_AA)



def r1_to_world(t):
    """R1 target -> world floor position (x, y)."""
    return (R1_X_SIGN * t["x"] + R1_X_OFFSET_MM, abs(t["y"]) + R1_Y_OFFSET_MM)


def match_targets(r1_targets, r2_targets):
    """
    Pair R1 and R2 targets. R2 is rotated, so a person's left/right offset is
    outside its scan plane: its y is the person's horizontal distance from R2
    (including any sideways offset), i.e. hypot(dx, dy) - NOT R1's forward y.
    We compare that against the distance from R2 to where R1 places the person,
    and pick the pairing with the lowest total error (at most 3x3, so brute force).
    Returns list of (i1, i2) index pairs.
    """
    if not r1_targets or not r2_targets:
        return []

    cost = np.empty((len(r1_targets), len(r2_targets)))
    for i, t1 in enumerate(r1_targets):
        wx, wy = r1_to_world(t1)
        dist_from_r2 = math.hypot(wx - R2_X_OFFSET_MM, wy - R2_Y_OFFSET_MM)
        for j, t2 in enumerate(r2_targets):
            cost[i, j] = abs(dist_from_r2 - abs(t2["y"]))

    best, best_cost = [], None
    n1, n2 = cost.shape
    if n1 <= n2:
        for perm in itertools.permutations(range(n2), n1):
            pairs = [(i, perm[i]) for i in range(n1) if cost[i, perm[i]] < MATCH_THRESHOLD_MM]
            c = sum(cost[i, j] for i, j in pairs) + MATCH_THRESHOLD_MM * (n1 - len(pairs))
            if best_cost is None or c < best_cost:
                best, best_cost = pairs, c
    else:
        for perm in itertools.permutations(range(n1), n2):
            pairs = [(perm[j], j) for j in range(n2) if cost[perm[j], j] < MATCH_THRESHOLD_MM]
            c = sum(cost[i, j] for i, j in pairs) + MATCH_THRESHOLD_MM * (n2 - len(pairs))
            if best_cost is None or c < best_cost:
                best, best_cost = pairs, c
    return best


def fuse_targets(targets):
    """One entry per person R1 sees. z_head is set when R2 saw them too, otherwise None."""
    r1_targets = targets.get("R1", [])
    r2_targets = targets.get("R2", [])
    pairs = dict(match_targets(r1_targets, r2_targets))
    people = []
    for i, t1 in enumerate(r1_targets):
        wx, wy = r1_to_world(t1)
        z_head = None
        if i in pairs:
            # R2's x is the height of the reflection relative to the sensor (usually the torso).
            z_torso = R2_HEIGHT_MM + r2_targets[pairs[i]]["x"] * R2_Z_DIRECTION
            # Add ~450 mm for neck and head, clamped to a plausible human height.
            z_head = max(800, min(2100, z_torso + 450))
        # The centre is where the radars actually see the person (the torso), kept inside the body.
        z_center = None if z_head is None else max(300.0, min(z_head - 250, z_torso))
        people.append({"slot": t1["target"], "x": wx, "y": wy, "z_head": z_head, "z_center": z_center,
                       "dist": math.hypot(wx, wy)})
    return people


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------
def main():
    threading.Thread(target=udp_radar_listener, daemon=True).start()
    threading.Thread(target=udp_hello_sender, daemon=True).start()

    url = find_camera_url()
    print(f"Connecting to video stream: {url} ...")
    cam = MjpegStream(url)
    projector = Projector()

    waited = 0.0
    last_id = 0
    frame = None
    while frame is None:
        last_id, frame = cam.wait_frame(last_id, timeout=1.0)
        if frame is None:
            waited += 1.0
            if waited % 5 == 0:
                print(f"[CAM] no image after {int(waited)} s")

    print("Running, Q to quit")
    last_radar_check = time.time()
    last_counts = {"R1": 0, "R2": 0}
    radar_hz = {"R1": 0.0, "R2": 0.0}

    while True:
        new_id, new_frame = cam.wait_frame(last_id, timeout=0.05)
        if new_frame is not None:
            last_id, frame = new_id, new_frame
            fh, fw = frame.shape[:2]
            out = cv2.resize(frame, (DISPLAY_WIDTH, round(fh * DISPLAY_WIDTH / fw)), interpolation=cv2.INTER_LINEAR)
            people = fuse_targets(get_active_targets())

            now = time.time()
            if now - last_radar_check >= 1.0:
                with data_lock:
                    for k in radar_hz:
                        radar_hz[k] = (radar_counts.get(k, 0) - last_counts[k]) / (now - last_radar_check)
                        last_counts[k] = radar_counts.get(k, 0)
                    peer = radar_peer["addr"]
                last_radar_check = now

            top = status_bar_height(out)
            for p in sorted(people, key=lambda q: -q["dist"]):   # nearest drawn last, on top
                draw_person(out, projector, p, top)
            if SHOW_MINIMAP:
                draw_minimap(out, projector, people)
            draw_status_bar(out, cam.fps, cam.kbytes_per_frame, radar_hz, len(people))
            cv2.imshow("RadarCam", out)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cam.stop()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
