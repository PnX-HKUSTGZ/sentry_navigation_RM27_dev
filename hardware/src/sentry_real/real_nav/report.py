"""Bounded local field notes. Keep file I/O out of the sensor and velocity callbacks."""

from datetime import datetime
import json
import logging
from logging.handlers import RotatingFileHandler
from pathlib import Path
import queue
import resource
import sys
import threading
import time


class FieldReport:
    """One writer per work directory. No clouds, raw IMU data or motion tokens."""

    keys = (
        "name",
        "mode",
        "drive",
        "stage",
        "note",
        "sensors",
        "scans",
        "age",
        "pose",
        "yaw_mount",
        "quality",
        "inliers",
        "backend",
        "ms",
        "locked",
        "goal",
        "speed",
        "limited",
        "gate",
        "ready",
        "coverage",
        "voxels",
        "tracks",
    )

    def __init__(self, directory, warning):
        self.warning = warning
        self.directory = Path(directory)
        self.run = datetime.now().astimezone().isoformat(timespec="milliseconds")
        self.start = time.monotonic()
        self.last = -1.0
        self.key = None
        self.pending = queue.Queue(32)
        self.thread = threading.Thread(target=self._write, daemon=True)
        self.thread.start()

    def update(self, status):
        now = time.monotonic()
        key = tuple(status.get(k) for k in ("stage", "note", "gate", "goal", "limited"))
        if key == self.key and now - self.last < 2.0:
            return
        record = {k: status[k] for k in self.keys if k in status}
        if "note" in record:
            record["note"] = record["note"][:240]
        record.update(
            run=self.run,
            elapsed=round(now - self.start, 2),
            cpu_s=round(time.process_time(), 3),
            peak_mib=round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1),
        )
        try:
            self.pending.put_nowait(record)
            self.last, self.key = now, key
        except queue.Full:
            # An unavailable/slow disk must not delay navigation.
            pass

    def _write(self):
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            handler = RotatingFileHandler(
                self.directory / "field.jsonl", maxBytes=1024**2, backupCount=2, encoding="utf-8"
            )
            try:
                while True:
                    record = self.pending.get()
                    if record is None:
                        break
                    msg = json.dumps(
                        record, ensure_ascii=False, allow_nan=False, separators=(",", ":")
                    )
                    handler.emit(logging.makeLogRecord({"msg": msg}))
            finally:
                handler.close()
        except (OSError, TypeError, ValueError) as exc:
            self.warning("现场摘要记录中断 " + str(exc))

    def close(self):
        try:
            self.pending.put(None, timeout=0.1)
        except queue.Full:
            return
        self.thread.join(timeout=0.5)


def latest(directory):
    records = []
    for suffix in (".2", ".1", ""):
        path = Path(directory) / ("field.jsonl" + suffix)
        if not path.is_file():
            continue
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                try:
                    r = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if not isinstance(r, dict) or not r.get("run") or "stage" not in r:
                    continue
                if records and records[-1]["run"] != r["run"]:
                    records = []
                records.append(r)
    return records


def summary(directory):
    rows = latest(directory)
    if not rows:
        print("尚无现场记录。启动建图或导航后会自动记录摘要。")
        return
    a, b = rows[0], rows[-1]
    print(
        a["run"],
        a["name"],
        "建图" if a["mode"] == "map" else "实车平移" if a["drive"] else "仅预览",
    )
    print(f'{b["elapsed"]:.1f} 秒 · {b["scans"]} 帧 · {b["sensors"]}')
    if b["elapsed"] > a["elapsed"]:
        cpu = (b["cpu_s"] - a["cpu_s"]) * 100 / (b["elapsed"] - a["elapsed"])
        print(f'导航进程平均占单核 {cpu:.1f}% · 峰值常驻 {b["peak_mib"]:.1f} MiB')
    print("最近状态变化")
    changes = []
    for row in rows:
        key = (row["stage"], row["note"], row.get("gate", ""))
        if not changes or changes[-1][1] != key:
            changes.append((row["elapsed"], key))
    for t, key in changes[-20:]:
        print(f"  {t:7.2f} s", "  ".join(filter(None, key)))


def brake_report(directory):
    paths = list(Path(directory).glob("brake-*.jsonl"))
    if not paths:
        print("尚无有效制动记录")
        return
    path = max(paths, key=lambda p: p.stat().st_mtime_ns)
    print("最近有有效样本的标定会话", path)
    rows = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    if not rows:
        print("尚无有效制动记录")
        return

    def display(value):
        return "—" if value is None else f"{value:.3f}"

    print(
        "方向  实速(m/s)  总停距(m)  停时(s)  起步加速度  延迟(s)  拟合减速度  等效减速度  保守值(m/s²)"
    )
    for row in rows:
        print(
            row["axis"],
            "   ".join(
                display(row[k])
                for k in (
                    "speed_mps",
                    "distance_m",
                    "stop_s",
                    "accel_mps2",
                    "delay_s",
                    "decel_mps2",
                    "effective_mps2",
                    "conservative_mps2",
                )
            ),
        )
    last = rows[-1]
    print("目标速度", last["target_mps"], "m/s · 有效次数", last["counts"])
    print("— 表示分辨率或样本不足。以下结果仅适用于本次速度及现场条件。")
    if last.get("directional_mps2"):
        print("仅对应单轴的参考值 (m/s²)", last["directional_mps2"])
    if last["recommended_mps2"] is None:
        print("未给出全向建议，请确认四向各有至少 3 次有效测量且制动能力足够。")
    else:
        print("低速测评参考 --trial-braking=" + str(last["recommended_mps2"]))


if __name__ == "__main__":
    if sys.argv[2:] == ["brake"]:
        brake_report(sys.argv[1])
    else:
        summary(sys.argv[1])
