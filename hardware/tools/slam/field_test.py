"""Exercise the survey over DDS inside a temporary, localhost-only test domain."""

import argparse
from dataclasses import replace
import json
import math
import multiprocessing
import os
from pathlib import Path
import sys
import subprocess
import tempfile
import time
from unittest.mock import patch

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tests"))
from bench_clock import sensor
from room import V, frame
from real_nav.maps import load
from ros_frames import message
from slam_field import FieldSurvey, commands
from slam_legacy import TOPIC
from rm27_localization_interfaces.msg import FrontendFrame

REMAP = [
    "--ros-args",
    "-r",
    TOPIC + ":=/ci/frames",
    "-r",
    "/map:=/ci/grid",
    "-r",
    "/cloud_registered:=/ci/cloud",
]


def require(expr, note):
    if not expr:
        raise RuntimeError(note)


def recorder(folder, target, epoch):
    # DDS fixture and the spawned receiver must use the same synthetic epoch.
    # A host clock correction must not masquerade as a sensor outage.
    sensor.epoch = epoch
    with patch("slam_field.time", sensor):
        record_frames(folder, target)


def record_frames(folder, target):
    rclpy.init(args=[])
    survey = FieldSurvey(V, folder, target, "f" * 32, lite=True, remaps=REMAP)
    try:
        allowed = {
            "/ci/grid",
            "/ci/cloud",
            "/manual_slam/path",
            "/manual_slam/ui",
            "/manual_slam/scan",
            "/manual_slam/floor",
            "/manual_slam/markers",
            "/manual_slam/loop",
            "/parameter_events",
        }
        require(all(p.topic_name in allowed for p in survey.publishers), "非建图发布者")
        end = time.monotonic() + 65
        while survey.view.phase != "saved" and not survey.failure:
            if time.monotonic() > end:
                raise TimeoutError("采集器超时")
            rclpy.spin_once(survey, timeout_sec=0.04)
        if survey.failure:
            raise ValueError(survey.failure)
    finally:
        survey.close()
        rclpy.try_shutdown()


def route():
    def leg(x, angle, length):
        return zip(np.broadcast_to(x, (length,)), np.broadcast_to(angle, (length,)))

    turn = np.linspace(0.0, math.tau, 20)
    yield from leg(0.0, turn, len(turn))
    yield from leg(np.linspace(0.15, 2.0, 12), 0.0, 12)
    yield from leg(2.0, -turn, len(turn))
    yield from leg(np.linspace(1.85, 0.0, 12), 0.0, 12)
    yield from leg(0.0, turn, len(turn))
    yield from leg(0.0, 0.0, 23)


def demo_frames(folder):
    """Synthetic synchronized measurements only. No ROS publisher or driver."""
    from slam_legacy import Capture

    capture = Capture(vehicle=V)
    for i, (x, a) in enumerate(route(), 1):
        stamp = 1000.0 + i * 0.28
        raw = message(frame(i, x=x, a=a, origin=(0.0, -0.126, 0.0)), wall=stamp)
        capture.ingest(raw, round(stamp * 1e9), stamp)
    capture.finish(folder)


def fixture(executor, publisher):
    i = 0
    begin = time.monotonic()
    for i, (x, a) in enumerate(route(), 1):
        deadline = begin + 0.055 * i
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=max(0.0001, deadline - time.monotonic()))
        publisher.publish(message(frame(i, x=x, a=a, origin=(0.0, -0.126, 0.0))))
    return i


def raw(on_scan):
    from spin_run import Lidar, step
    from raw_frontend import exercise

    def state(t, k, nav=False):
        x = step(t, 4.0, 11.0, 2.1, k) - step(t, 4.0, 23.0, 2.1, k)
        a = sum(step(t, 6.0, s, math.tau, k) for s in (4.0, 16.0, 28.0))
        return x, np.zeros_like(t), a

    def inertial(t):
        a, w = float(state(t, 0)[2]), float(state(t, 1)[2])
        acc, _, b = map(float, state(t, 2))
        x, y, _ = V.imu_xyz
        return (
            w,
            (acc * math.cos(a) - w * w * x - b * y) / 9.81,
            (-acc * math.sin(a) + b * x - w * w * y) / 9.81,
        )

    def point_lio(log, stride):
        # Exercise the exact native mapping arguments. Only its topic names
        # are isolated. The old navigation test keeps its normal stride.
        config = ROOT / "src/sentry_real/config"
        ((name, cmd),) = commands(ROOT, config, "external_driver")
        require(
            name == "Point-LIO" and "point_filter_num:=" + str(stride) in cmd, "核对实车建图启动参数"
        )
        return subprocess.Popen(
            [
                *cmd,
                "-r",
                "/livox/lidar:=/ci/lidar",
                "-r",
                "/livox/imu:=/ci/imu",
                "-r",
                TOPIC + ":=/ci/frames",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
        )

    with patch("raw_frontend.raw_process", point_lio):
        passed, _ = exercise(
            36.0, callback=on_scan, scanner=Lidar(False, pose=state), inertial=inertial, stride=2
        )
    return len(passed)


def capture(tmp, sensors):
    folder, target = tmp / "survey", tmp / "map"
    folder.mkdir()
    statuses = []
    node = rclpy.create_node("survey_check")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(
        String, "/manual_slam/ui", lambda s: statuses.append(json.loads(s.data)), qos
    )
    client = node.create_client(Trigger, "/manual_slam/finish")
    publisher = None if sensors else node.create_publisher(FrontendFrame, "/ci/frames", 5)
    child = multiprocessing.get_context("spawn").Process(target=recorder, args=(folder, target, sensor.epoch))
    child.start()

    def until(ok, timeout=6):
        deadline = time.monotonic() + timeout
        while not ok():
            require(
                child.is_alive() and time.monotonic() < deadline,
                f"等待采集进程失败 {child.exitcode}, 最后状态 {statuses[-1:]}",
            )
            executor.spin_once(timeout_sec=0.02)

    try:
        until(
            lambda: client.service_is_ready() and (not publisher or publisher.get_subscription_count())
        )
        premature = client.call_async(Trigger.Request())
        until(premature.done)
        require(not premature.result().success, "不允许空图保存")
        final, request = None, None

        def ready():
            return (
                statuses
                and statuses[-1].get("still")
                and statuses[-1].get("confirmed_home")
                and statuses[-1].get("fresh")
                and "track_clear_fraction" in statuses[-1].get("coverage", {})
            )

        def during_scan(_, t):
            # Send the same request as the RViz operator while the last
            # stationary scans are still arriving, before stopping Point-LIO.
            nonlocal final, request
            executor.spin_once(timeout_sec=0.0)
            if t >= 34.9 and request is None and ready():
                final = statuses[-1]
                request = client.call_async(Trigger.Request())

        if sensors:
            count = raw(during_scan)
            require(request is not None, f"最后停车段未满足回环和停稳条件 {statuses[-1:]}")
        else:
            count = fixture(executor, publisher)
            until(ready)
            final = statuses[-1]
            request = client.call_async(Trigger.Request())
        until(request.done)
        require(request.result().success, request.result().message)
        child.join(timeout=25.0)
        require(child.exitcode == 0, f"地图未完成 {child.exitcode}")
    finally:
        if child.is_alive():
            child.terminate()
            child.join(3.0)
        executor.shutdown()
        node.destroy_node()
    load(target, V)
    info = json.loads((target / "manifest.json").read_text())
    report = json.loads((target / "slam.json").read_text())
    require(not (folder / "frames.npz").exists(), "成功后未清理大文件")
    require(report["accepted"] == 1 and len(report["stations"]) == 3, "回环结果有误")
    require(report["live"]["inputs"] == ["/ci/frames"], "输入源异常")
    require(report["coverage"] == info["coverage"], "最终净空统计与原生地图不一致")
    require(report["coverage"]["track_clear_fraction"] >= 0.95, "合成场景的巡检路线出现未扫区域")
    require(final["coverage"]["checked_frames"] <= info["frames"], "在线检查帧数量错误")
    require(abs(final["pose"][1] - 0.126) < 0.05 and abs(final["pose"][0]) < 0.05, "坐标系不符")
    return dict(
        sensor_frames=count,
        points=info["points"],
        coverage=info["coverage"],
        preview_coverage=final["coverage"],
        keys=info["frames"],
        live=report["live"],
        loops=report["loops"],
        final_position=final["pose"],
    )


def negative(tmp):
    require(not list(commands(ROOT, ROOT, "external_frames")), "外部前端不应启动其他进程")
    folder, target = tmp / "joint", tmp / "bad-joint"
    folder.mkdir()
    s = FieldSurvey(replace(V, yaw_mount="encoder"), folder, target, "c" * 32, lite=True, remaps=REMAP)
    try:
        s.accept(message(frame(1)))
        require(not s.capture.valid and s.capture.skipped == 1, "没有编码器时不能假设零位")
        m = message(frame(2, joint=0.2))
        s.joints.joint(JointState(header=m.cloud.header, name=["gimbal_yaw_joint"], position=[0.2]))
        s.accept(m)
        require(len(s.capture.keys) == 1, "同步编码器未生效")
        ns, _, pivot = s.capture.valid
        s.capture.valid = (ns - 300_000_000, time.monotonic() - 0.3, pivot)
        require(not s.recent() and not s.request(None, Trigger.Response()).success, "过期扫描不能提交")
    finally:
        s.close()
    require(not target.exists(), "不完整数据不能生成地图")

    folder, target = tmp / "busy", tmp / "bad-busy"
    folder.mkdir()
    s = FieldSurvey(V, folder, target, "d" * 32, lite=True, remaps=REMAP)
    try:
        for i in range(14):
            s.accept(message(frame(i + 1, a=i * 0.32)))
        require(len(s.capture.keys) >= 12 and not s.view.still, "旋转状态未被识别")
        require(not s.request(None, Trigger.Response()).success, "旋转时不能提交")
    finally:
        s.close()
    require(not target.exists(), "旋转中止数据不能生成地图")
    for case in ("reset", "gap", "jump"):
        folder, target = tmp / case, tmp / ("bad-" + case)
        folder.mkdir()
        s = FieldSurvey(V, folder, target, "a" * 32, lite=True, remaps=REMAP)
        try:
            s.accept(message(frame(1)))
            if case == "reset":
                m = message(frame(2))
                m.epoch += 1
                s.accept(m)
            elif case == "jump":
                s.accept(message(frame(2, x=1.5)))
            else:
                ns, _, p = s.capture.valid
                s.capture.valid = (ns, time.monotonic() - 1.0, p)
                s.tick()
            require(s.failure and not s.request(None, Trigger.Response()).success, case)
        finally:
            s.close()
        require((folder / "frames.partial.npz").exists() and not target.exists(), case)
        print("已拦截模拟故障", case, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sensors", action="store_true")
    args = parser.parse_args()
    require(
        os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
        and int(os.environ.get("ROS_DOMAIN_ID", 0)) >= 100,
        "请运行 ./slam test",
    )
    require(V.yaw_mount == "locked", "合成场景使用仓库默认锁定配置")
    with tempfile.TemporaryDirectory(dir=ROOT / ".work") as scratch:
        tmp = Path(scratch)
        rclpy.init(args=[])
        try:
            with patch("slam_field.time", sensor):
                negative(tmp)
            result = capture(tmp, args.sensors)
        finally:
            rclpy.try_shutdown()
        if args.sensors:
            from spin_run import bench

            nav = bench(tmp / "map", nav=True, stride=8, cuda=False)
            require(
                nav["route_ready"] and nav["max_xy"] < 0.08 and nav["max_yaw_deg"] < 1.0,
                "重定位或路线生成失败",
            )
            result["localization"] = nav
    path = ROOT / ".work" / ("slam_sensors.json" if args.sensors else "slam_test.json")
    path.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n")
    print("手控建图回归通过", path)
