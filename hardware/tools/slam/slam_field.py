"""Manual-only Point-LIO survey with online loop checks and native map export."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rm27_localization_interfaces.msg import FrontendFrame
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from real_nav.inputs import Frames
from real_nav.maps import inspect_survey
from slam_finalize import fuse, reconstruct
from slam_legacy import Capture, TOPIC, load_vehicle, stamp_ns
from slam_real_export import export
from slam_view import SurveyView

HERE = Path(__file__).resolve().parent


def inspect_prefix(vehicle, native, poses, clouds):
    """Measure current support using the unmodified real vehicle geometry."""
    # Use the same pivot-local voxel lattice as the final reconstruction.
    points = fuse(np.linalg.inv(native) @ poses, clouds)[:, :3]
    if len(points) < 1000:
        raise ValueError("多帧重复观测不足，请继续扫测")
    world = points @ native[:3, :3].T.astype(np.float32) + native[:3, 3].astype(np.float32)
    return inspect_survey(world, poses[:, :3, 3], vehicle)


def finish(folder, target, vehicle, keep):
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"地图已存在，请使用新名称 {target}")
    if not (folder / "frames.npz").is_file() or not (folder / "legacy.json").is_file():
        raise ValueError("缺少完整的实车关键帧和标定记录，不可完成建图")
    report, poses = reconstruct(folder)
    manifest = export(folder, target, vehicle)
    print(f"地图已校验 {target}  {manifest['coverage']}", flush=True)
    if not keep:
        # Delete only our own temporary artifacts after a successful readback.
        for name in ("frames.npz", "points.npy", "odometry.csv", "trajectory.csv"):
            try:
                (folder / name).unlink()
            except OSError as exc:
                print("请手动清理本次中间文件", exc, flush=True)
    return report, poses


class FieldSurvey(Node):
    """Single-threaded ROS owner. The worker sees a frozen recording only."""

    def __init__(self, vehicle, folder, target, session, *, lite=False, keep=False, remaps=()):
        super().__init__(
            "rm27_slam_survey",
            enable_rosout=False,
            start_parameter_services=False,
            cli_args=list(remaps),
        )
        self.vehicle, self.folder, self.target, self.keep = vehicle, folder, target, keep
        self.view = SurveyView(
            self,
            target.name,
            "field",
            axle=vehicle.base_height,
            lite=lite,
            session=session,
            fresh_for=vehicle.frame_timeout,
        )
        self.capture = Capture(vehicle=vehicle)
        self.joints = None
        self.native = None
        self.started = time.monotonic()
        self.failure = None
        self.home_visit = None
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="seal")
        self.job = None
        self.review = None
        self.reviewed = (0, 0)
        self.next_review = 0.0
        self.timings = []
        if vehicle.yaw_mount == "encoder":
            self.joints = Frames(vehicle)
            self.create_subscription(
                JointState,
                "/joint_states",
                self.joints.joint,
                QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
        self.create_subscription(
            FrontendFrame,
            TOPIC,
            self.accept,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_service(Trigger, "/manual_slam/finish", self.request)
        self.create_timer(0.08, self.tick)

    @property
    def active(self):
        return self.view.phase in ("mapping", "waiting")

    def fault(self, message):
        self.failure = str(message) or type(message).__name__
        self.view.phase = "fault"
        self.view.note = "请停车，查看终端诊断。此次采集未生成可用地图。"
        self.view.can_save = False
        self.view.tick(force=True)
        print("采集停止", self.failure, file=sys.stderr, flush=True)

    def accept(self, msg):
        if not self.active:
            return
        capture = self.capture
        start = time.monotonic()
        try:
            if self.joints:
                try:
                    self.joints.angle(stamp_ns(msg.cloud.header) * 1e-9)
                except ValueError:
                    capture.skipped += 1
                    self.view.note = "缺少同步的云台编码器，请检查 /joint_states。"
                    return
            prev = capture.valid
            key = capture.ingest(msg, time.time_ns(), start)
            if capture.valid is prev:
                self.view.skipped = capture.skipped
                return
            if self.native is None:
                # Restore camera_init XY/heading and level-floor Z, like real_nav.maps.
                self.native = np.eye(4)
                self.native[:3, :3] = capture.basis.T
                self.native[:2, 3] = capture.origin[:2]
                print("已收到有效扫描。请在起点原地慢转一圈，再手控巡场。", flush=True)
            pose = self.native @ capture.pose
            if np.abs(pose[:2, 3]).max() > 34 or abs(pose[2, 3]) > 2.5:
                raise ValueError("轨迹超出实车建图范围")
            self.view.update(
                capture.valid[0] * 1e-9,
                pose,
                capture.local_scan,
                capture.keys[-1][2] if key else None,
                capture.skipped,
            )
        except (ValueError, RuntimeError) as exc:
            self.fault(exc)
        self.timings.append((time.monotonic() - start) * 1000.0)

    def _review(self):
        """One snapshot at a stop. Never hold up the sensor callback or queue a backlog."""
        v = self.view
        live = v.live
        revision = live.solution.index if live.solution else 0
        if self.review is not None:
            if not self.review.done():
                return
            job, self.review = self.review, None
            if revision == self.reviewed[0]:
                try:
                    v.coverage, v.recheck = job.result()
                    print(
                        f"覆盖检查至关键帧 {self.reviewed[1]}，"
                        f"轨迹净空满足率 {v.coverage['track_clear_fraction']:.1%}，"
                        f"最大连通区 {v.coverage['largest_m2']:.2f} m²",
                        flush=True,
                    )
                except Exception as exc:
                    # A partial survey often has too little supported floor.
                    v.coverage = {"error": True, "checked_frames": self.reviewed[1]}
                    v.recheck = ()
                    print("暂不能检查覆盖", exc, flush=True)
        n = len(live.times)
        if n < 12 or live.job or time.monotonic() < self.next_review:
            return
        if revision == self.reviewed[0] and n - self.reviewed[1] < 8:
            return
        if not v.still or not self.recent():
            return
        self.reviewed = (revision, n)
        self.next_review = time.monotonic() + 3.0
        poses = np.array([live.corrected(i) for i in range(n)])
        self.review = self.pool.submit(
            inspect_prefix, self.vehicle, self.native, poses, tuple(live.clouds)
        )

    def _write(self):
        self.capture.finish(self.folder)
        report, poses = finish(self.folder, self.target, self.vehicle, self.keep)
        # After the native reader has accepted the published map, a broken
        # display cannot invalidate it or turn a successful save into a retry.
        try:
            report = json.loads((self.target / "slam.json").read_text())
            poses = self.native @ poses
            live = self.view.live
            data = self.view.preview.rebuild(live.times, poses, live.clouds)
            return report, poses, data, None
        except Exception as exc:
            return report, None, None, exc

    def _complete(self):
        report, poses, data, warning = self.job.result()
        v = self.view
        try:
            if warning is not None:
                raise warning
            v.complete(report, poses, data)
        except Exception as exc:
            v.phase = "saved"
            v.final_report = report
            v.note = "地图已通过读图校验。最终预览更新失败，请查看终端。"
            print(v.note, exc, file=sys.stderr, flush=True)
        print("回环复核完成，地图已保存。", flush=True)

    def request(self, _, response):
        status = self.view.status()
        if not self.active:
            response.message = "本次采集已结束"
        elif not self.capture.valid or not status["fresh"] or not self.recent():
            response.message = "请检查传感器，等待新扫描"
        elif status["keys"] < 12:
            response.message = "请继续扫测，至少需要 12 个关键帧"
        elif not status["still"]:
            response.message = "请先停稳再保存"
        else:
            self.view.phase = "saving"
            self.view.note = ""
            self.view.can_save = False
            self.view.tick(force=True)
            response.success = True
            response.message = "正在复核并封存地图"
        return response

    def recent(self):
        ns, wall, _ = self.capture.valid
        return (
            time.monotonic() - wall < self.vehicle.frame_timeout
            and -0.025 <= (time.time_ns() - ns) * 1e-9 < self.vehicle.frame_timeout
        )

    def _record(self):
        summary = self.view.live.summary()
        summary.update(
            scans=self.view.count,
            skipped=self.capture.skipped,
            inputs=sorted(sub.topic_name for sub in self.subscriptions),
            frame_ms_p95=float(np.percentile(self.timings, 95)) if self.timings else None,
            failure=self.failure,
        )
        (self.folder / "live.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")

    def tick(self):
        v = self.view
        try:
            if self.active:
                self.capture.check_gap(time.monotonic())
                if not self.capture.keys and time.monotonic() - self.started > 30.0:
                    raise ValueError("30 秒无有效帧，请检查 Point-LIO、时间戳和 ROS 域")
                self._review()
            if v.phase == "saving":
                if self.job is None:
                    v.poll()
                    if v.live.job is None:
                        self._record()
                        self.job = self.pool.submit(self._write)
                if self.job and self.job.done():
                    self._complete()
        except Exception as exc:
            self.fault(exc)
        v.tick()
        if (
            v.phase == "mapping"
            and v.live.phase == "confirmed"
            and v.live.groups.start != self.home_visit
            and v.status().get("confirmed_home")
        ):
            self.home_visit = v.live.groups.start
            print("起点回环已确认。完成覆盖后停稳，点保存或按 Ctrl+C。", flush=True)

    def close(self):
        try:
            while self.view.phase == "saving":
                self.tick()
                if self.job:
                    # No live user interface remains; finish sealing before exit.
                    self.job.exception()
                else:
                    self.view.live.poll(wait=True)
            self.view.close()
            if self.view.phase != "saved":
                self._record()
                if self.capture.keys and not any(self.folder.glob("frames*.npz*")):
                    reason = self.failure or "采集已取消"
                    self.capture.finish(self.folder, reason)
                if (self.folder / "frames.npz").exists():
                    print("完整关键帧已保留，可在排除错误后离线重试 ./slam finish", self.target.name)
        finally:
            self.pool.shutdown(wait=True)
            self.destroy_node()


def stop_child(proc):
    if proc.poll() is None:
        for signum in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(proc.pid, signum)
                proc.wait(timeout=3)
                break
            except ProcessLookupError:
                proc.wait()
                break
            except subprocess.TimeoutExpired:
                continue


def commands(root, config, frontend):
    """Match the native mapping launch. Never start a controller or output guard."""
    params = ["--params-file", str(config / "frontend.yaml"), "-p", "use_sim_time:=false"]

    def exe(pkg, name):
        return str(root / "install" / pkg / "lib" / pkg / name)

    if frontend == "internal":
        yield "MID360", [
            exe("livox_ros_driver2", "livox_ros_driver2_node"),
            "--ros-args",
            "-r",
            "__node:=livox_ros_driver2",
            *params,
            "-p",
            "user_config_path:=" + str(config / "mid360_user_config.json"),
        ]
    if frontend != "external_frames":
        yield "Point-LIO", [
            exe("point_lio", "pointlio_mapping"),
            "--ros-args",
            "-r",
            "__node:=point_lio",
            *params,
            "-p",
            "point_filter_num:=2",
        ]


def run(root, config, vehicle, folder, target, args):
    session = secrets.token_hex(16)
    remaps = [
        "--ros-args",
        "-r",
        "/map:=/manual_slam/map",
        "-r",
        "/cloud_registered:=/manual_slam/cloud",
        "-r",
        "/manual_slam/finish:=/manual_slam/finish_" + session,
    ]
    interrupted = None

    def interrupt(signum, _):
        nonlocal interrupted
        interrupted = signum

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    with ExitStack() as stack:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        stack.callback(rclpy.shutdown)
        survey = FieldSurvey(
            vehicle, folder, target, session, lite=args.lite, keep=args.keep, remaps=remaps
        )
        stack.callback(survey.close)
        children = {}

        def launch(name, cmd, **env):
            proc = subprocess.Popen(cmd, env={**os.environ, **env}, start_new_session=True)
            children[name] = proc
            stack.callback(stop_child, proc)

        if not args.no_rviz:
            launch(
                "RViz",
                [
                    "rviz2",
                    "-d",
                    str(HERE / "manual_slam.rviz"),
                    *remaps,
                    "-r",
                    "__node:=slam_rviz",
                    "-p",
                    "use_sim_time:=false",
                ],
                SLAM_SESSION=session,
                QT_QPA_PLATFORM="xcb",
            )
        for name, cmd in commands(root, config, args.frontend):
            launch(name, cmd)
        print(
            f"手控建图 {target.name}。平地静止初始化，等待 {TOPIC}。"
            "停稳后点保存，或在终端按 Ctrl+C。",
            flush=True,
        )
        finished_at = None
        cancel_until = 0.0
        stopping = False
        while True:
            rclpy.spin_once(survey, timeout_sec=0.06)
            v = survey.view
            if interrupted and survey.active:
                if interrupted == signal.SIGINT:
                    if time.monotonic() < cancel_until:
                        survey.fault("已按操作员要求放弃未保存的采集")
                    else:
                        result = survey.request(None, Trigger.Response())
                        print(result.message, flush=True)
                        if not result.success:
                            interrupted = None
                            cancel_until = time.monotonic() + 2.0
                            print("仍在采集。停稳后重试，若要放弃请在 2 秒内再按 Ctrl+C。", flush=True)
                else:
                    survey.fault("终端断开或进程终止")
            for name, child in children.items():
                if survey.active and child.poll() is not None:
                    survey.fault(f"{name} 已退出，未完成本次建图")
            if not survey.active and not stopping:
                stopping = True
                for name, child in children.items():
                    if name != "RViz" and child.poll() is None:
                        # Keep the UI heartbeat alive while the native frontend exits.
                        try:
                            child.send_signal(signal.SIGINT)
                        except ProcessLookupError:
                            pass
            if v.phase in ("saved", "fault"):
                if finished_at is None:
                    finished_at = time.monotonic()
                if (
                    interrupted
                    or args.no_rviz
                    or children["RViz"].poll() is not None
                    or (v.phase == "fault" and time.monotonic() - finished_at > 5)
                ):
                    break
        if survey.failure:
            raise ValueError(survey.failure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["map", "finish"])
    parser.add_argument("name")
    parser.add_argument("--lite", action="store_true")
    parser.add_argument("--keep", action="store_true", help="保留原始关键帧和融合中间文件")
    parser.add_argument("--no-rviz", action="store_true", help="无窗口采集，停稳后按 Ctrl+C 保存")
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--external-driver", action="store_const", dest="frontend", const="external_driver"
    )
    group.add_argument(
        "--external-frames", action="store_const", dest="frontend", const="external_frames"
    )
    parser.set_defaults(frontend="internal")
    args = parser.parse_args()
    if (
        not 1 <= len(args.name) <= 60
        or args.name.startswith("-")
        or not all(c.isalnum() or c in "_-" for c in args.name)
    ):
        parser.error("地图名只用文字、数字、下划线或短横线，不能以短横线开头")
    root = HERE.parents[1]
    config = root / "src/sentry_real/config"
    folder = root / ".work/slam" / args.name
    target = root / "maps" / args.name
    try:
        vehicle = load_vehicle(config / "vehicle.yaml")
        if target.exists() or target.is_symlink():
            parser.error(f"地图已存在，请使用新名称 {target}")
        if args.action == "finish":
            if args.frontend != "internal" or args.lite or args.no_rviz:
                parser.error("离线重试只接受地图名和 --keep")
            finish(folder, target, vehicle, args.keep)
            return
        if not args.no_rviz and not os.environ.get("DISPLAY"):
            parser.error("请在图形桌面启动，或显式选择 --no-rviz")
        folder.mkdir(exist_ok=False, parents=True)
        run(root, config, vehicle, folder, target, args)
    except (OSError, RuntimeError, ValueError) as exc:
        parser.exit(1, f"手控建图未完成 {exc}\n")


if __name__ == "__main__":
    main()
