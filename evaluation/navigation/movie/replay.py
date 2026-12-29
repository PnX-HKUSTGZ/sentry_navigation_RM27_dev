"""Silent 3D replay. Pose, chassis speed and joints come only from navigation telemetry."""

import os
import argparse
import ctypes as ct
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter1d, map_coordinates
from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QFont, QGuiApplication, QImage, QPainter, QPen, QPolygonF

CACHE = Path(os.environ["REPLAY_CACHE"])
ROOT = Path(__file__).resolve().parents[3]
W, H = 1200, 840
FPS = 30
BG = "#0b1521"
DIM = "#a3b8cb"
WHITE = "#f1f7ff"
MINT = "#43e8d0"
GOLD = "#ffc961"
PHASE = dict(
    DRIVE="自主巡航",
    ALIGN="洞口对正",
    FOLD="折叠锁定",
    CROSS="穿越通道",
    RAISE="出洞抬升",
    SETTLE="精确停靠",
    PARK="驻车保持",
    IDLE="等待发点",
    PLAN="重新规划",
    TURN="调整朝向",
    WAIT="等待通行",
    GRADE_TURN="坡前调姿",
)


def samples(run, trial, start, end, times):
    rows = [
        d
        for d in map(json.loads, (run / "status.jsonl").read_text().splitlines())
        if "pose" in d and start - 0.3 <= d["t"] <= end + 0.3
    ]
    t = np.array([d["t"] for d in rows])
    if t[0] > start + 0.15 or t[-1] < end - 0.15 or np.max(np.diff(t)) > 0.35:
        raise ValueError("Incomplete pose history")
    series = np.array(
        [
            [*d["pose"], d["joint_yaw"], d["roll"], np.hypot(*d["velocity"][:2]), d["chassis_wz"]]
            for d in rows
        ]
    )
    series[:, 3:5] = np.unwrap(series[:, 3:5], axis=0)
    x, y, z, yaw, joint, roll, speed, wz = [np.interp(times, t, col) for col in series.T]
    # The status message contains xyz and yaw. Approximate chassis tilt from
    # the matched prior under the wheel footprint for visualisation only.
    meta = trial["map"]
    terrain = ROOT / ".work" / trial["map_name"] / "terrain.bin"
    import hashlib

    if hashlib.sha256(terrain.read_bytes()).hexdigest() != meta["assets"]["terrain.bin"]:
        raise ValueError("Terrain has changed")
    heights = np.fromfile(terrain, "<f4").reshape(meta["height"], meta["width"], 4)[:, :, 0]

    def ground(dx, dy):
        xx = (x + dx - meta["origin"][0]) / meta["resolution"] - 0.5
        yy = (y + dy - meta["origin"][1]) / meta["resolution"] - 0.5
        return map_coordinates(heights, [yy, xx], order=1, mode="nearest")

    def grade(a):
        dx, dy = 0.21 * np.cos(a), 0.21 * np.sin(a)
        return np.arctan(np.clip((ground(dx, dy) - ground(-dx, -dy)) / 0.42, -0.31, 0.31))

    wz[np.abs(wz) < 0.005] = 0.0
    index = np.maximum(0, np.searchsorted(t, times, "right") - 1)
    phases = [rows[i] for i in index]
    zoom = gaussian_filter1d(
        np.array([r["phase"] in ("ALIGN", "FOLD", "CROSS", "RAISE") for r in phases], float), 6
    )
    tracking = np.column_stack([gaussian_filter1d(a, 2) for a in (x, y, z + 0.08)])
    data = np.column_stack(
        (
            x,
            y,
            z,
            np.degrees(np.column_stack((yaw, -grade(yaw), grade(yaw + np.pi / 2), joint, roll))),
            tracking,
            4.45 - 2.03 * zoom,
        )
    )
    return data.copy(order="C"), phases, speed, wz, rows


class Scene:
    def __init__(self):
        self.lib = ct.CDLL(str(CACHE / "scene.so"))
        self.lib.start.restype = ct.c_void_p
        mesh = next(
            (ROOT / ".sim").glob("*-v2/patched/src/*/rm_27_stimulation/meshes/rm27_sentry_visual")
        )
        self.ctx = ct.c_void_p(self.lib.start(W, H, bytes(mesh), bytes(CACHE / "geo.bin")))
        if not self.ctx:
            raise RuntimeError("No OpenGL context")
        self.buf = np.empty((H, W, 4), np.uint8)
        self.image = QImage(self.buf.data, W, H, 4 * W, QImage.Format_RGB32)

    def draw(self, painter, state):
        self.lib.render(self.ctx, ct.c_void_p(self.buf.ctypes.data), ct.c_void_p(state.ctypes.data))
        painter.save()
        painter.translate(32, 128 + H)
        painter.scale(1, -1)
        painter.drawImage(0, 0, self.image)
        painter.restore()

    def close(self):
        self.lib.finish(self.ctx)


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("run", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("--preview", action="store_true")
    args = cli.parse_args()
    cv2.setNumThreads(1)
    app = QGuiApplication([])
    trial = json.loads((args.run / "trial.json").read_text())
    routes = json.loads((ROOT / "evaluation/navigation/routes.json").read_text())["six_gate"]
    if trial["route"][: len(routes)] != routes:
        raise ValueError("Wrong circuit")
    legs = trial["legs"][1 : len(routes)]
    if not args.preview and (len(legs) != len(routes) - 1 or not all(d["passed"] for d in legs)):
        raise ValueError("Expected a completed lap")
    start, end = legs[0]["start"], legs[-1]["finish"]
    times = np.linspace(start, end, round((end - start) * FPS / 2) + 1)
    data, phases, speed, wz, rows = samples(args.run, trial, start, end, times)
    events = []
    for leg in legs:
        for gate in leg["passages"]:
            if not all(gate[k] for k in ("raised", "through", "locked_in_motion", "received_fold")):
                raise ValueError("Unconfirmed crossing")
            stamp = next(
                r["t"]
                for r in rows
                if leg["start"] <= r["t"] <= leg["finish"]
                and r["phase"] == "RAISE"
                and r["gate"] == gate["gate"]
                and r["upright"]
                and r["ack_up"]
            )
            events.append((stamp, gate["gate"]))
    if not args.preview and {g for _, g in events} != set(range(6)):
        raise ValueError("Incomplete gate coverage")
    scene = Scene()
    field = QImage(str(ROOT / "docs/maps/RMUC2027-XY.png"))
    if field.width() != 2480 or field.height() != 1440:
        raise ValueError("Unexpected map")
    canvas = QImage(1920, 1080, QImage.Format_RGB32)
    pixels = canvas.bits()
    pixels.setsize(canvas.sizeInBytes())
    img = np.frombuffer(pixels, np.uint8).reshape(1080, 1920, 4)

    def point(x, y):
        return QPointF(1268 + (1240 + x * 80) / 4, 181 + (840 - y * 80) / 4)

    path = QPolygonF([point(*s[:2]) for s in data])
    gates = [point(*g["center"]) for g in trial["map"]["gates"]]
    if not args.preview:
        video = cv2.VideoWriter(str(args.output), cv2.VideoWriter_fourcc(*"avc1"), FPS, (1920, 1080))
        if not video.isOpened():
            raise RuntimeError("H.264 encoder unavailable")

    def draw(i):
        state = data[i]
        d = phases[i]
        covered = [g for t, g in events if t <= times[i]]
        visited = set(covered)
        gate = d["gate"]
        elapsed = times[i] - start
        final = i == len(times) - 1
        canvas.fill(QColor(BG))
        p = QPainter(canvas)
        p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.SmoothPixmapTransform)

        def box(x, y, w, h, color):
            p.fillRect(QRectF(x, y, w, h), QColor(color))

        def text(x, y, w, h, s, sz, color=WHITE, bold=False, align=Qt.AlignLeft):
            f = QFont("Lato" if s.isascii() else "Droid Sans Fallback")
            f.setPixelSize(sz)
            f.setBold(bold)
            p.setFont(f)
            p.setPen(QColor(color))
            p.drawText(QRectF(x, y, w, h), align | Qt.AlignVCenter, s)

        def dot(c, r, fill, line, thick=2):
            p.setPen(QPen(QColor(line), thick))
            p.setBrush(QColor(fill))
            p.drawEllipse(c, r, r)

        scene.draw(p, state)
        box(32, 37, 7, 55, MINT)
        text(58, 24, 320, 78, "RMUC 2027", 48, WHITE, True)
        text(372, 27, 820, 74, "哨兵自主导航   /   六洞全场环线", 35)
        text(1256, 34, 633, 54, "仿真数据回放   ·   2× 速度", 27, DIM, False, Qt.AlignRight)
        box(1256, 128, 632, 840, "#142334")
        text(1285, 134, 360, 44, "全场轨迹", 23, WHITE, True)
        text(1530, 134, 328, 44, "MAP   /   XY", 19, DIM, True, Qt.AlignRight)
        p.drawImage(QRectF(1268, 181, 620, 360), field)
        track = path.mid(0, i + 1)
        p.setBrush(Qt.NoBrush)
        for width, color in [(7, "#092e35"), (3.5, MINT)]:
            p.setPen(QPen(QColor(color), width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            if i:
                p.drawPolyline(QPolygonF(track))
        for j, c in enumerate(gates):
            active = gate == j and d["phase"] in ("ALIGN", "FOLD", "CROSS", "RAISE")
            col = GOLD if active else MINT if j in visited else WHITE
            offset = QPointF((-1 if j in (2, 4, 5) else 1) * 26, (-1 if j in (3, 5, 1) else 1) * 7)
            p.setPen(QPen(QColor(col), 1.8))
            p.drawLine(c, c + offset)
            dot(c + offset, 11, BG, col, 1.5)
            text(
                c.x() + offset.x() - 12,
                c.y() + offset.y() - 12,
                24,
                24,
                str(j),
                16,
                col,
                True,
                Qt.AlignCenter,
            )
        dot(path[0], 5, BG, WHITE)
        dot(path[i], 8, GOLD, BG, 2)
        text(1286, 555, 370, 56, "已通过洞口", 28)
        text(1636, 555, 218, 56, f"{len(visited)} / 6", 37, MINT, True, Qt.AlignRight)
        for j in range(6):
            x = 1286 + 97 * j
            now = gate == j and j not in visited
            col = MINT if j in visited else GOLD if now else "#263c50"
            box(x, 627, 84, 53, col)
            text(x, 627, 84, 53, f"{j:02}", 25, BG if j in visited or now else DIM, True, Qt.AlignCenter)
        text(1286, 695, 570, 42, "  →  ".join(map(str, covered)) if covered else "等待首次通过", 23, DIM)
        box(1286, 758, 567, 1, "#385063")
        text(1286, 778, 512, 40, "运动状态", 22, DIM)
        label = PHASE.get(d["phase"], d["phase"])
        if gate >= 0 and d["phase"] in ("ALIGN", "FOLD", "CROSS", "RAISE"):
            label = f"{gate} 号洞   /   " + label
        if final:
            label = "已返回起点" if not args.preview else "预览"
        text(1286, 817, 580, 70, label, 38, MINT, True)
        text(1286, 896, 280, 48, f"{speed[i]:.2f}  m/s", 30, WHITE, True)
        text(1520, 896, 331, 48, f"{wz[i]:+.2f}  rad/s", 30, WHITE, True, Qt.AlignRight)
        box(32, 996, 1856, 5, "#294055")
        box(32, 996, 1856 * i / (len(times) - 1), 5, MINT)
        text(32, 1012, 800, 50, "SENTRY    /    RMUC 2027     +     GAZEBO", 21, DIM, True)
        text(
            1070,
            1012,
            818,
            50,
            f"{len(covered):02}  次穿洞      /      {elapsed:05.1f}  s",
            25,
            WHITE,
            False,
            Qt.AlignRight,
        )
        p.end()

    try:
        if args.preview:
            for i in [0, len(times) // 3, len(times) // 2, len(times) - 1]:
                draw(i)
                canvas.scaledToWidth(1056, Qt.SmoothTransformation).save(
                    str(args.output) + str(i) + ".png"
                )
        else:
            for i in range(len(times)):
                draw(i)
                if i == 0 and img[:, :, :3].std() < 8:
                    raise RuntimeError("Empty framebuffer")
                video.write(cv2.cvtColor(img, cv2.COLOR_BGRA2BGR))
                if i % 500 == 0:
                    print(i, len(times), flush=True)
            for _ in range(2 * FPS):
                video.write(cv2.cvtColor(img, cv2.COLOR_BGRA2BGR))
    finally:
        if not args.preview:
            video.release()
        scene.close()


if __name__ == "__main__":
    main()
