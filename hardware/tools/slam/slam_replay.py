"""Preview a sealed keyframe archive. Never starts a simulator, driver or controller."""

import argparse
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import time
import sys
import tempfile

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions

from slam_finalize import load_frames
from slam_view import SurveyView

HERE = Path(__file__).resolve().parent
FIELD = (HERE / "manual_slam.rviz").is_file()
ROOT = HERE.parents[1] if FIELD else HERE.parent
CONFIG = HERE / "manual_slam.rviz" if FIELD else ROOT / "config/manual_slam.rviz"


def recording(file):
    t, p, clouds = load_frames(file)
    axle = 0.081
    with np.load(file, allow_pickle=False) as data:
        gravity = data.get("gravity", np.empty((0, 3)))
        if "legacy" in data:
            meta = json.loads(data["legacy"].item())
            if meta.get("failure"):
                raise ValueError("incomplete field recording")
            axle = meta["pivot_height"]
            transform = np.eye(4)
            transform[:3, :3] = np.asarray(meta["basis"]).T
            transform[:2, 3] = meta["origin"][:2]
            p = transform @ p
    return t, p, clouds, axle, gravity


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", nargs="?")
    parser.add_argument("--demo", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--rate", type=float, default=2.0, help="回放速度，0.1 到 12 倍")
    parser.add_argument("--lite", action="store_true")
    ui = parser.add_mutually_exclusive_group()
    ui.add_argument("--rviz", action="store_true", help="显示回环面板，默认启用")
    ui.add_argument("--no-rviz", action="store_true", help="只在终端回放，结束即退出")
    args = parser.parse_args()
    if args.demo:
        if not FIELD or args.name:
            parser.error("请在实车工程运行 ./slam demo")
        args.name = "三站往返演示"
    if (
        not args.name
        or not all(c.isalnum() or c in "_-" for c in args.name)
        or not 0.1 <= args.rate <= 12
    ):
        parser.error("请检查会话名和回放倍速")
    if not args.no_rviz and not os.getenv("DISPLAY"):
        parser.error("请在图形桌面启动，或指定 --no-rviz")
    file = ROOT / ".work/slam" / args.name / "frames.npz"
    if args.demo:
        sys.path.insert(0, str(ROOT / "tests"))
        from field_test import demo_frames

        with tempfile.TemporaryDirectory() as tmp:
            demo_frames(Path(tmp))
            t, poses, clouds, axle, gravity = recording(Path(tmp) / "frames.npz")
    else:
        if not file.is_file():
            parser.error(f"找不到完整关键帧 {file}，实车采集请先用 --keep")
        t, poses, clouds, axle, gravity = recording(file)
    session = secrets.token_hex(16)
    for name in ("ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER"):
        os.environ.pop(name, None)
    os.environ.update(
        SLAM_SESSION=session,
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        ROS_DOMAIN_ID=str(62 + secrets.randbelow(33)),
    )
    # Do not mix old scans with live topics even on the same local domain.
    remaps = ["--ros-args"]
    for topic in (
        "/map",
        "/cloud_registered",
        "/manual_slam/ui",
        "/manual_slam/loop",
        "/manual_slam/floor",
        "/manual_slam/markers",
        "/manual_slam/scan",
        "/manual_slam/path",
    ):
        remaps.extend(["-r", topic + ":=/replay_" + session + topic])
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("survey_replay", cli_args=remaps)
    view = SurveyView(
        node, args.name, "fixture" if args.demo else "replay", axle, args.lite, session, can_save=False
    )
    stop = False
    rviz = None

    def request_stop(*_):
        nonlocal stop
        stop = True

    def playing():
        if rviz is not None and rviz.poll() is not None:
            if not stop and rviz.returncode:
                raise RuntimeError(f"RViz 未正常退出 {rviz.returncode}")
            return False
        return not stop

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        if not args.no_rviz:
            rviz = subprocess.Popen(
                ["rviz2", "-d", str(CONFIG), *remaps],
                env={**os.environ, "QT_QPA_PLATFORM": "xcb"},
                start_new_session=True,
            )
            start = time.monotonic()
            while playing() and not view.ui.get_subscription_count():
                if time.monotonic() - start > 15:
                    raise RuntimeError("RViz 回环面板未连接，请重新编译并检查插件")
                rclpy.spin_once(node, timeout_sec=0.05)
        print(f"只读回放 {args.name}，共 {len(t)} 个关键帧，速度 {args.rate:g} 倍", flush=True)
        start = time.monotonic()
        for stamp, pose, cloud in zip(t, poses, clouds):
            due = start + (stamp - t[0]) / args.rate
            while playing() and time.monotonic() < due:
                view.tick()
                rclpy.spin_once(node, timeout_sec=max(0.0001, min(0.04, due - time.monotonic())))
            if not playing():
                return
            view.update(stamp, pose, cloud, cloud, gravity=gravity[gravity[:, 0] <= stamp])
            view.tick()
        while playing() and view.live.job:
            view.tick()
            rclpy.spin_once(node, timeout_sec=0.03)
        if not playing():
            return
        view.preview.update(t, view.live.corrected, clouds, force=True)
        view.note = "关键帧回放结束，可查看地图或关闭窗口。"
        view.tick(force=True)
        print("回放结束", json.dumps(view.status(), ensure_ascii=False), flush=True)
        while rviz is not None and playing():
            view.tick()
            rclpy.spin_once(node, timeout_sec=0.16)
    finally:
        if rviz is not None and rviz.poll() is None:
            rviz.send_signal(signal.SIGINT)
            try:
                rviz.wait(timeout=4.0)
            except subprocess.TimeoutExpired:
                rviz.kill()
                rviz.wait()
        view.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
