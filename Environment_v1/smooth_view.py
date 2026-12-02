"""smooth_view.py - smooth live Camera view + point cloud view of a running simulation.

Started by smooth_viewer.m when you press Run (smoothViewer = true in sim_params.m).
It runs in its own process and draws on the CPU with OpenCV, so it neither waits for the
simulation nor competes with Unreal for the graphics card.

The simulation writes one file per LiDAR scan into a folder; this window animates between
them: the cameras glide with the car at a steady frame rate, and the cloud refreshes each
time a scan arrives (a point cloud only exists once per scan, as on the real sensor). If the
simulation is slower than real time, the picture plays at the simulation's speed.

    python smooth_view.py <folder>                   window, follows run after run
    python smooth_view.py <folder> --once            exit after one run
    python smooth_view.py <folder> --hidden --once --save <dir> --at 3 8    (tests)

Needs numpy, scipy and opencv-python; with pygame too the window updates faster.
Close the window (or press q) to quit.
"""

import argparse
import glob
import io
import os
import sys
import time
import traceback
import warnings

import cv2
import numpy as np
from scipy.io import loadmat

cv2.setNumThreads(2)             # leave the processor to the simulation
TITLE = "SUFST sim - camera view and point cloud"
CAM_W, TOP_W, HEIGHT = 960, 540, 720
FPS = 30.0
DELAY = 0.3                      # simulated seconds kept behind the newest scan

BG = (31, 26, 23)                # all colours are BGR
GRID = (58, 48, 43)
RING = (115, 97, 89)
GROUND = (158, 148, 140)
OBJECT = (38, 38, 255)
CLASS = [(255, 89, 26), (13, 217, 255), (0, 115, 255), (204, 204, 204)]  # blue, yellow, orange, ?
OK, MISS, FALSE, UNSEEN = (89, 242, 64), (38, 38, 255), (217, 51, 255), (140, 128, 128)
WHITE = (255, 255, 255)


def cone_template():
    """The same small cone as CameraViewer3D: faces (list of 4 x 3) and a colour code each."""
    rb, rt, h, ns = 0.105, 0.02, 0.325, 12
    th = np.linspace(0, 2 * np.pi, ns, endpoint=False)
    levels = []
    for hz in np.array([0, 0.40, 0.68, 1.0]) * h:
        r = rb + (rt - rb) * hz / h
        levels.append(np.column_stack([r * np.cos(th), r * np.sin(th), np.full(ns, hz)]))
    faces, code = [], []
    for i in range(3):
        for k in range(ns):
            n = (k + 1) % ns
            faces.append([levels[i][k], levels[i][n], levels[i + 1][n], levels[i + 1][k]])
            code.append(1 if i == 1 else 0)          # middle band is white
    p = 0.114
    faces.append([(-p, -p, 0), (p, -p, 0), (p, p, 0), (-p, p, 0)])
    code.append(2)                                   # base plate
    return np.array(faces, dtype=float), np.array(code)


CONE_FACES, CONE_CODE = cone_template()


# ---------------------------------------------------------------- reading the simulation
def read_mat(path):
    with open(path, "rb") as fh:                     # read at once: keep the file open briefly
        data = fh.read()
    return loadmat(io.BytesIO(data), squeeze_me=True, struct_as_record=False)


def arr(x, cols):
    return np.asarray(x, dtype=float).reshape(-1, cols)


def read_header(folder):
    try:
        h = read_mat(os.path.join(folder, "header.mat"))["H"]
        return {"id": float(h.runId), "cones": arr(h.cones, 2),
                "cls": np.atleast_1d(np.asarray(h.cls)).astype(int), "dist": arr(h.dist, 2)}
    except Exception:                                # not there yet, or half written
        return None


def to_world(xy, sensor):
    c, s = np.cos(sensor[2]), np.sin(sensor[2])
    return np.column_stack([sensor[0] + c * xy[:, 0] - s * xy[:, 1],
                            sensor[1] + s * xy[:, 0] + c * xy[:, 1]])


def world_scan(s):
    """One recorded scan in world coordinates, ground at z = 0."""
    sensor = np.asarray(s.sensor, dtype=float).ravel()
    zg = float(s.zg)
    pts = arr(s.pts, 3)
    is_obj = np.atleast_1d(np.asarray(s.isObj)).astype(bool)
    xyz = np.column_stack([to_world(pts[:, :2], sensor), pts[:, 2] - zg])
    gnd, obj = xyz[~is_obj], xyz[is_obj]
    dets, truth, fp = arr(s.dets, 4), arr(s.truth, 4), arr(s.fp, 2)
    det = to_world(dets[:, :2], sensor)
    cls = dets[:, 3].astype(int)
    cls[(cls < 0) | (cls > 2)] = 3
    owner = np.full(len(obj), 4)                     # 4 = on no detected cone
    if len(det) and len(obj):
        d2 = ((obj[:, None, :2] - det[None, :, :]) ** 2).sum(axis=2)
        j = d2.argmin(axis=1)
        near = d2[np.arange(len(obj)), j] < 0.35 ** 2
        owner[near] = cls[j[near]]
    stats = np.asarray(s.stats, dtype=float).ravel()
    return {"t": float(s.t), "sensor": sensor, "gnd": gnd, "obj": obj, "owner": owner,
            "det": det, "cls": cls, "truth": to_world(truth[:, :2], sensor),
            "state": truth[:, 3].astype(int), "fp": to_world(fp, sensor), "stats": stats}


# ---------------------------------------------------------------- drawing
class View:
    """A camera over the world. Perspective (chase camera) or flat from above."""

    def __init__(self, w, h):
        self.w, self.h = w, h

    def project(self, p):                            # world [n x 3] -> camera coords [n x 3]
        rel = p - self.pos
        return np.column_stack([rel @ self.right, rel @ self.up, rel @ self.fwd])

    def screen(self, c):                             # camera coords -> pixels
        if self.flat:
            k = self.scale
        else:
            k = self.focal / np.maximum(c[:, 2], 1e-6)
        return np.column_stack([self.w / 2 + k * c[:, 0], self.h / 2 - k * c[:, 1]])

    def dots(self, img, p, colour, size):
        if not len(p):
            return
        c = self.project(p)
        if not self.flat:
            c = c[c[:, 2] > 0.3]
        uv = self.screen(c)
        m = (uv[:, 0] >= 0) & (uv[:, 0] < self.w - size) & (uv[:, 1] >= 0) & (uv[:, 1] < self.h - size)
        u, v = uv[m, 0].astype(int), uv[m, 1].astype(int)
        for dx in range(size):
            for dy in range(size):
                img[v + dy, u + dx] = colour

    def lines(self, img, p, colour, width=1):
        """Many polylines at once: world points [lines x points x 3], cut at the near plane."""
        p = np.asarray(p, dtype=float)
        if not p.size:
            return
        c = self.project(p.reshape(-1, 3)).reshape(p.shape)
        a, b = c[:, :-1].reshape(-1, 3), c[:, 1:].reshape(-1, 3)
        if not self.flat:
            near = 0.3
            keep = (a[:, 2] >= near) | (b[:, 2] >= near)
            a, b = a[keep], b[keep]
            dz = b[:, 2] - a[:, 2]
            cut = a + (b - a) * ((near - a[:, 2]) / np.where(dz == 0, 1, dz))[:, None]
            a = np.where(a[:, 2:3] < near, cut, a)
            b = np.where(b[:, 2:3] < near, cut, b)
        uv = np.stack([self.screen(a), self.screen(b)], axis=1)
        uv = uv[((uv[:, :, 0].max(1) >= 0) & (uv[:, :, 0].min(1) < self.w) &
                 (uv[:, :, 1].max(1) >= 0) & (uv[:, :, 1].min(1) < self.h))]
        if len(uv):
            cv2.polylines(img, list(np.clip(uv, -4000, 4000).astype(np.int32)), False, colour, width,
                          cv2.LINE_8 if width == 1 else cv2.LINE_AA)

    def circles(self, img, xy, r, colour, width, n=24):
        if not len(xy):
            return
        a = np.linspace(0, 2 * np.pi, n)
        p = np.empty((len(xy), n, 3))
        p[:, :, 0] = xy[:, 0:1] + r * np.cos(a)
        p[:, :, 1] = xy[:, 1:2] + r * np.sin(a)
        p[:, :, 2] = 0.02
        self.lines(img, p, colour, width)

    def posts(self, img, xy, colour):
        p = np.zeros((len(xy), 2, 3))
        p[:, :, :2] = xy[:, None, :]
        p[:, 1, 2] = 0.7
        self.lines(img, p, colour, 3)

    def cones(self, img, det, cls):
        if not len(det):
            return
        faces = CONE_FACES[None] + np.column_stack([det, np.zeros(len(det))])[:, None, None, :]
        faces = faces.reshape(-1, 3)
        c = self.project(faces).reshape(-1, 4, 3)
        keep = (c[:, :, 2] > 0.5).all(axis=1)
        depth = c[:, :, 2].mean(axis=1)
        uv = self.screen(c.reshape(-1, 3)).reshape(-1, 4, 2)
        keep &= (uv[:, :, 0].max(1) >= 0) & (uv[:, :, 0].min(1) < self.w) & (np.abs(uv).max((1, 2)) < 4000)
        order = np.argsort(-depth)                   # far faces first
        order = order[keep[order]]
        nf = len(CONE_CODE)
        uv = np.where(keep[:, None, None], uv, 0).astype(np.int32)
        for i in order.tolist():
            code = CONE_CODE[i % nf]
            colour = WHITE if code == 1 else (31, 31, 31) if code == 2 else CLASS[cls[i // nf]]
            cv2.fillConvexPoly(img, uv[i], colour)


def camera_view(px, py, yaw, lidar_x):
    """Chase camera as in CameraViewer3D: 6 m behind the car point, 2 m up, 15 deg down."""
    v = View(CAM_W, HEIGHT)
    c, s, p = np.cos(yaw), np.sin(yaw), np.radians(15)
    back = 6 + lidar_x
    v.pos = np.array([px - back * c, py - back * s, 2.0])
    v.fwd = np.array([np.cos(p) * c, np.cos(p) * s, -np.sin(p)])
    v.right = np.array([s, -c, 0.0])
    v.up = np.cross(v.right, v.fwd)
    v.focal = (CAM_W / 2) / np.tan(np.radians(30))
    v.flat = False
    return v


def top_view(px, py, yaw):
    """From above, car pointing up the screen, more road ahead than behind."""
    v = View(TOP_W, HEIGHT)
    c, s = np.cos(yaw), np.sin(yaw)
    v.pos = np.array([px + 12 * c, py + 12 * s, 100.0])
    v.fwd = np.array([0.0, 0.0, -1.0])
    v.right = np.array([s, -c, 0.0])
    v.up = np.array([c, s, 0.0])
    v.scale = HEIGHT / 48.0
    v.flat = True
    return v


def draw_world(img, view, head, scan, px, py, big):
    xs = np.arange(5 * np.floor((px - 45) / 5), px + 46, 5)
    ys = np.arange(5 * np.floor((py - 45) / 5), py + 46, 5)
    grid = [[(x, py - 45, -0.01), (x, py + 45, -0.01)] for x in xs] + \
           [[(px - 45, y, -0.01), (px + 45, y, -0.01)] for y in ys]
    view.lines(img, grid, GRID)
    near = np.hypot(head["cones"][:, 0] - px, head["cones"][:, 1] - py) < 60
    for k in range(3):                               # every cone of the track, dim
        m = near & (head["cls"] == k)
        view.dots(img, np.column_stack([head["cones"][m], np.zeros(m.sum())]),
                  tuple(int(0.55 * v) for v in CLASS[k]), 4)
    view.dots(img, scan["gnd"], GROUND, 1)
    view.dots(img, scan["obj"][scan["owner"] == 4], OBJECT, big)
    for k in range(4):
        view.dots(img, scan["obj"][scan["owner"] == k], CLASS[k], big)
    truth, state = scan["truth"], scan["state"]
    view.circles(img, truth[state == 1], 0.30, OK, 2)
    view.circles(img, truth[state == 0], 0.35, MISS, 2)
    view.posts(img, truth[state == 0], MISS)
    view.circles(img, truth[(state != 0) & (state != 1)], 0.30, UNSEEN, 1, 12)
    view.posts(img, scan["fp"], FALSE)
    view.dots(img, np.column_stack([scan["fp"], np.full(len(scan["fp"]), 0.7)]), FALSE, 7)


def label(img, text, org, scale=0.55, colour=WHITE):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, colour, 1, cv2.LINE_AA)


def render(head, scan, number, t, px, py, yaw, speed):
    cam_img = np.full((HEIGHT, CAM_W, 3), BG, np.uint8)
    top_img = np.full((HEIGHT, TOP_W, 3), BG, np.uint8)
    cam = camera_view(px, py, yaw, scan["stats"][5])
    draw_world(cam_img, cam, head, scan, px, py, 3)
    cam.cones(cam_img, scan["det"], scan["cls"])
    top = top_view(px, py, yaw)
    draw_world(top_img, top, head, scan, px, py, 3)
    for k in range(4):
        top.circles(top_img, scan["det"][scan["cls"] == k], 0.55, CLASS[k], 2, 16)
    for r in (10, 20, 30):
        top.circles(top_img, np.array([[px, py]]), r, RING, 1, 90)
    c, s = np.cos(yaw), np.sin(yaw)
    car = np.array([[px + 0.9 * c, py + 0.9 * s, 0.5], [px - 0.5 * c + 0.5 * s, py - 0.5 * s - 0.5 * c, 0.5],
                    [px - 0.5 * c - 0.5 * s, py - 0.5 * s + 0.5 * c, 0.5]])
    cv2.fillConvexPoly(top_img, top.screen(top.project(car)).astype(np.int32), OK, cv2.LINE_AA)

    st = scan["stats"]
    recall = f"{100 * st[2] / st[1]:.0f} %" if st[1] > 0 else "-"
    lines = [f"scan {number}   ({t:.1f} s)", f"DETECTED {len(scan['det'])}",
             f"FOUND    {int(st[2])} of {int(st[1])}   recall {recall}",
             f"MISSED   {int(st[4])}   FALSE DETECTIONS {int(st[3])}"]
    for i, text in enumerate(lines):
        label(cam_img, text, (14, 28 + 24 * i))
    label(cam_img, "cone = detected | green ring = found | red ring + post = MISSED | magenta = false detection",
          (14, HEIGHT - 14), 0.45, (217, 200, 191))
    label(top_img, "POINT CLOUD from above - rings 10 / 20 / 30 m", (12, 28), 0.5)
    if speed is not None and speed < 0.9:
        label(top_img, f"playing at simulation speed: {speed:.2f} x real time", (12, HEIGHT - 14), 0.45,
              (217, 200, 191))
    return np.hstack([cam_img, np.full((HEIGHT, 3, 3), 0, np.uint8), top_img])


# ---------------------------------------------------------------- following a run
class Window:
    """The window on screen. pygame shows a frame in about 3 ms; OpenCV's own window (used
    when pygame is not installed) takes about 16 ms."""

    def __init__(self, w, h):
        try:
            os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                import pygame
            pygame.display.init()
            pygame.display.set_caption(TITLE)
            self.screen = pygame.display.set_mode((w, h), pygame.RESIZABLE)
            self.pg = pygame
        except ImportError:
            self.pg = None
            cv2.namedWindow(TITLE, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(TITLE, w, h)

    def show(self, img):
        if self.pg is None:
            cv2.imshow(TITLE, img)
            return
        self.screen = self.pg.display.get_surface()
        surf = self.pg.image.frombuffer(img.tobytes(), (img.shape[1], img.shape[0]), "BGR")
        if self.screen.get_size() != surf.get_size():      # the window was resized
            surf = self.pg.transform.scale(surf, self.screen.get_size())
        self.screen.blit(surf, (0, 0))
        self.pg.display.flip()

    def wait(self, seconds):
        """Wait while keeping the window responsive. False = closed (or q pressed)."""
        if self.pg is None:
            key = cv2.waitKey(max(1, int(1000 * seconds)))
            return key != ord("q") and cv2.getWindowProperty(TITLE, cv2.WND_PROP_VISIBLE) >= 1
        for e in self.pg.event.get():
            if e.type == self.pg.QUIT or (e.type == self.pg.KEYDOWN and e.key == self.pg.K_q):
                return False
        time.sleep(seconds)
        return True


class Viewer:
    def __init__(self, args):
        self.args = args
        self.beat = 0.0
        self.window = None
        if not args.hidden:
            self.window = Window(CAM_W + TOP_W + 3, HEIGHT)
            self.show(self.message("waiting for a run: press Run in Simulink"))

    def message(self, text):
        img = np.full((HEIGHT, CAM_W + TOP_W + 3, 3), BG, np.uint8)
        label(img, text, (40, HEIGHT // 2), 0.8)
        return img

    def show(self, img):
        if self.window:
            self.window.show(img)

    def idle(self, seconds):
        """Wait, keep the window alive and tell the simulation we are here. False = closed."""
        if time.time() - self.beat > 1:
            self.beat = time.time()
            try:
                with open(os.path.join(self.args.folder, "viewer.alive"), "w") as fh:
                    fh.write(str(self.beat))
            except OSError:
                pass
        if not self.window:
            time.sleep(seconds)
            return True
        return self.window.wait(seconds)

    def follow(self, head):
        """Play one run. Returns False if the window was closed."""
        scans, done, tt, speed, rate = [], False, None, 0.5, 0.5
        arrivals, shot = [], list(self.args.at)
        frames, gaps, last_poll, prev = 0, [], 0.0, time.perf_counter()
        cost = []                                    # [poll, render, show] per frame, ms
        start = last_frame = prev
        while True:
            now = time.perf_counter()
            if now - last_poll > 0.05:
                last_poll = now
                done = os.path.exists(os.path.join(self.args.folder, "done.mat"))
                other = read_header(self.args.folder)
                if other is not None and other["id"] != head["id"]:
                    return True                      # a new run has started
                added = False
                while True:
                    path = os.path.join(self.args.folder, f"scan_{len(scans) + 1:05d}.mat")
                    if not os.path.exists(path):
                        break
                    try:
                        s = world_scan(read_mat(path)["s"])
                    except Exception:
                        break
                    if scans and s["t"] <= scans[-1]["t"]:
                        break                        # left over from an earlier run
                    scans.append(s)
                    added = True
                    if len(scans) % 5 == 0 and not self.idle(0.001):
                        return False
                if added:
                    arrivals.append((now, scans[-1]["t"]))
                    arrivals = [a for a in arrivals if a[0] > now - 4]
                    span = arrivals[-1][0] - arrivals[0][0]
                    if span > 1.5:
                        speed = (arrivals[-1][1] - arrivals[0][1]) / span
            if len(scans) < 4:
                if done:
                    break
                if not self.idle(0.03):
                    return False
                prev = time.perf_counter()
                continue
            ts = scans[-1]["t"] - scans[-2]["t"]
            now = time.perf_counter()
            if tt is None:
                tt, prev = max(scans[0]["t"], scans[-1]["t"] - DELAY), now
            dt, prev = now - prev, now
            # where the simulation probably is by now, so the buffer does not jump per arrival
            est = scans[-1]["t"] + (0 if done else min(speed * (now - arrivals[-1][0]), ts))
            want = max(speed, 0.3) if done else speed * min(max(1 + 1.2 * (est - tt - DELAY - ts / 2), 0.3), 1.8)
            rate += (want - rate) * min(dt / 0.5, 1)  # change speed gently
            tt = min(tt + dt * min(rate, 2), scans[-1]["t"] - 1e-3)
            i = len(scans) - 2
            while i > 0 and scans[i]["t"] > tt:
                i -= 1
            a, b = scans[i], scans[i + 1]
            f = min(max((tt - a["t"]) / (b["t"] - a["t"]), 0), 1)
            px, py = a["sensor"][:2] + f * (b["sensor"][:2] - a["sensor"][:2])
            dyaw = np.arctan2(np.sin(b["sensor"][2] - a["sensor"][2]), np.cos(b["sensor"][2] - a["sensor"][2]))
            t0 = time.perf_counter()
            img = render(head, a, i + 1, tt, px, py, a["sensor"][2] + f * dyaw, speed)
            t1 = time.perf_counter()
            self.show(img)
            cost.append((1000 * (t0 - now), 1000 * (t1 - t0), 1000 * (time.perf_counter() - t1)))
            frames += 1
            if shot and tt >= shot[0] and self.args.save:
                cv2.imwrite(os.path.join(self.args.save, f"smooth_view_{shot.pop(0):05.1f}s.png"), img)
            end = time.perf_counter()
            gaps.append(1000 * (end - last_frame))
            last_frame = end
            if done and tt >= scans[-1]["t"] - 2e-3:
                break
            if not self.idle(max(0.001, 1 / FPS - (end - now))):
                return False
        if len(gaps) > 5:
            g = np.array(gaps[5:])
            wall = time.perf_counter() - start
            print(f"followed {len(scans)} scans: {frames} frames in {wall:.1f} s = {frames / wall:.1f} fps | "
                  f"time between frames: median {np.median(g):.0f} ms, 95% {np.percentile(g, 95):.0f} ms, "
                  f"longest {g.max():.0f} ms | simulation at {speed:.2f} x real time", flush=True)
            m = np.median(np.array(cost), axis=0)
            print(f"per frame (median): reading scans {m[0]:.1f} ms, drawing {m[1]:.1f} ms, showing {m[2]:.1f} ms", flush=True)
        return True

    def run(self):
        last = None
        print("smooth_view: waiting for a run", flush=True)
        while True:
            head = read_header(self.args.folder)
            fresh = head is not None and head["id"] != last and \
                not os.path.exists(os.path.join(self.args.folder, "done.mat"))
            if fresh:
                last = head["id"]
                print("smooth_view: following the run", flush=True)
                if not self.follow(head) or self.args.once:
                    break
            elif not self.idle(0.1):
                break
        try:
            os.remove(os.path.join(self.args.folder, "viewer.alive"))
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("folder")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--hidden", action="store_true")
    ap.add_argument("--save", default="")
    ap.add_argument("--at", type=float, nargs="*", default=[])
    ap.add_argument("--log", default="")
    args = ap.parse_args()
    os.makedirs(args.folder, exist_ok=True)
    if args.log:                                     # started without a console: keep messages
        sys.stdout = sys.stderr = open(args.log, "w", buffering=1)
    try:
        Viewer(args).run()
    except Exception:
        traceback.print_exc()
        raise


if __name__ == "__main__":
    main()
