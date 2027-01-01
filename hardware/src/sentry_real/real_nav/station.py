"""Single owner of the mapping / registration / alignment / follow state machine."""

import json
import math
from . import brake
import time
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from rm27_localization_interfaces.msg import FrontendFrame
from scipy.spatial.transform import Rotation

from _real_core import Engine
from .inputs import Frames
from .display import Display
from .report import FieldReport
from .settings import Vehicle
from .model import Pose, wrap, rz, yaw
from .localization import Registration
from .motion import Controller
from .maps import Survey, load, inspect_survey, coverage
from .protocol import ACTION, PANEL, STATUS, INTENT, GATE, HEARTBEAT, packet, read, valid_token


class Station(Node):
    def __init__(self):
        super().__init__("real_station")

        def param(name, default=""):
            return self.declare_parameter(name, default).value

        self.session = param("session")
        self.mode = param("mode")
        self.drive = param("drive", False)
        if (
            self.mode not in ("map", "nav")
            or not valid_token(self.session)
            or (self.drive and self.mode != "nav")
            or self.get_parameter("use_sim_time").value
        ):
            raise ValueError("invalid real session, mode or clock")
        self.v = Vehicle.load(param("vehicle"))
        self.target = Path(param("directory")).absolute()
        self.frames = Frames(self.v)
        self.mapping = self.mode == "map"
        self.grid = None
        self.pool = ThreadPoolExecutor(1)
        self.saving = None
        self.inspecting = None
        self.coverage = {}
        self.missing = []
        self.saved = False
        self.mapping_fault = ""
        if self.mapping:
            if self.target.exists():
                raise FileExistsError(self.target)
            self.survey = Survey(self.v)
        else:
            self.grid = load(self.target, self.v)
            self.engine = Engine(
                str(self.target),
                self.v.imu_xyz,
                param("cuda", True),
                self.v.base_height,
                self.v.max_speed,
                self.v.braking,
            )
            self.loc = Registration(self.v, self.engine, self.grid, self.pool)
            self.ctrl = Controller(
                self.v,
                self.engine,
                self.grid,
                param("trial_speed", 0.0),
                param("trial_braking", 0.0),
                param("brake_speed", 0.0),
            )
        self.pose = None
        self.msg = "等待雷达和 IMU，先保持静止"
        self.notice = ""
        self.notice_at = -math.inf
        self.stage = "等待传感器"
        self.path = []
        self.preview = None
        self.panel_at = self.gate_at = self.last_op = self.last_grid = self.last_frame = -math.inf
        self.remote = ""
        self.gate = {}
        self.seq = 0
        self.stamp = 0.0
        self.count = 0
        self.last_active = ""
        self.tf = TransformBroadcaster(self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_grid = self.create_publisher(OccupancyGrid, "/map", qos)
        self.display = Display(self)
        self.status = self.create_publisher(String, STATUS, 1)
        if self.drive:
            self.intent = self.create_publisher(String, INTENT, 1)
            self.create_subscription(String, GATE, self.gate_state, 1)
        self.create_subscription(String, ACTION, self.action, 5)
        self.create_subscription(String, PANEL, self.heartbeat, 1)
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.v.yaw_mount == "encoder":
            self.create_subscription(
                JointState,
                "/joint_states",
                self.frames.joint,
                QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
        self.create_subscription(FrontendFrame, "/point_lio/backend_frame", self.accept, sensor)
        self.create_timer(0.08, self.tick)
        reports = param("reports")
        self.brake_rows = []
        self.brake_file = Path(reports) / ("brake-" + self.session + ".jsonl") if reports else None
        self.report = FieldReport(reports, self.get_logger().warning) if reports else None
        if self.grid is not None:
            self.publish_map()
        self.get_logger().info(f"{self.mode} · {self.target} · drive={self.drive}")

    def heartbeat(self, msg):
        data = read(msg, self.session, HEARTBEAT)
        if data and data["sent"] > self.panel_at:
            self.panel_at = data["sent"]
            self.remote = data.get("token", "")

    def gate_state(self, msg):
        d = read(msg, self.session, 0.35)
        if d and d["sent"] > self.gate_at:
            self.gate, self.gate_at = d, d["sent"]

    def output_ready(self):
        return not self.drive or (
            time.monotonic() - self.gate_at < 0.35 and self.gate.get("ready", False)
        )

    def action(self, msg):
        d = read(msg, self.session, 0.50)
        if not d or d["sent"] <= self.last_op:
            return
        self.last_op = d["sent"]
        op = d.get("op")
        self.notice = ""
        try:
            if self.mapping:
                if self.saved or self.saving or self.inspecting:
                    return
                if op == "inspect":
                    # Work on a private snapshot. New frames keep updating the live map.
                    points, trace = self.survey.snapshot()
                    self.inspecting = self.pool.submit(inspect_survey, points, trace, self.v)
                if op == "save":
                    if len(self.survey.trace) < 12:
                        raise ValueError("请先完成手动建图")
                    self.survey.sealed = True
                    self.saving = self.pool.submit(self.survey.save, self.target)
                    self.stage = "正在保存"
                    self.msg = "正在生成 PCD、栅格和全局定位索引，请保持停车"
                return
            c = self.ctrl
            if op in ("cancel", "locate"):
                c.stop("已取消，请重新确认朝向")
                self.finish_token()
                self.preview = None
                if op == "locate":
                    self.loc.reset()
                    self.ctrl.watch.tracks.clear()
                    self.ctrl.pose = None
                    self.pose = None
                    self.path.clear()
                    self.stage = "重新定位"
                self.msg = c.note
                return
            if (
                not self.fresh()
                or self.pose is None
                or time.monotonic() - self.panel_at > HEARTBEAT
            ):
                raise ValueError("当前没有新鲜的可靠定位")
            if op == "lock":
                c.lock()
                self.stage = "已锁向"
                self.msg = c.note
            elif op == "clear_preview" and self.preview is not None and c.goal is None:
                self.preview = None
                c.note = self.msg = "已更换目标，请重新核对坐标和路线"
                self.stage = "已锁向"
            elif op == "preview" or (op == "goal" and valid_token(d.get("token"))):
                execute = self.drive and op == "goal"
                self.preview = None
                if execute and not self.output_ready():
                    raise ValueError("请确认 IMU、底盘订阅和唯一速度发布者")
                options = {}
                if "slalom" in d:
                    if not isinstance(d["slalom"], list):
                        raise ValueError("无效的绕行选点")
                    options = dict(marks=d["slalom"], radius=d.get("radius"))
                if c.accept(d.get("xy"), d["token"] if execute else "", **options):
                    step = c.path[c.lookahead()] - c.pose.xy
                    blind = np.linalg.norm(step) > self.v.goal_tolerance and not c.view.covers(step)
                    if execute and blind:
                        c.stop("起步方向低处视野不足，已解锁。请手动换向")
                        self.notice, self.notice_at = c.note, time.monotonic()
                        self.stage = "已定位"
                    elif execute:
                        self.last_active = c.token
                        self.stage = "导航中"
                    else:
                        self.preview = (c.goal.copy(), c.path.copy())
                        note = "预览模式，只显示路径，不输出速度"
                        if self.drive:
                            note = "预览未授权运动。点击发送目标后会重新规划"
                        if c.run:
                            note = f"标定 {c.run.axis} · 直线末端是安全边界，自动提前刹停"
                        if c.course:
                            note = f"四标绕行 · {c.course.length:.2f} m · 仅预览"
                            if c.profile:
                                note = f"测评 · {c.course.length:.1f} m · 计划 {c.profile.duration:.1f} s · 仅预览"
                            if c.profile and (warning := c.course_warning(c.course)):
                                note = warning
                            elif not c.profile and not c.view.clear.all():
                                note += " · 存在低处盲区，行驶可能中止"
                        if blind and not c.profile:
                            note = "仅预览。起步方向低处视野不足，实车会拒绝"
                        c.stop(note, False)
                        self.stage = "路线预览"
                else:
                    self.preview = None
                self.msg = c.note
        except (TypeError, ValueError, RuntimeError, OverflowError) as exc:
            self.notice = str(exc)
            self.notice_at = time.monotonic()
            if not self.mapping and self.ctrl.goal is not None:
                self.ctrl.stop("操作失败，已取消")
                self.finish_token()

    def fresh(self):
        return (
            time.monotonic() - self.last_frame < self.v.frame_timeout
            and -0.025 <= time.time() - self.stamp < self.v.frame_timeout
        )

    def finish_token(self):
        if self.last_active:
            self.intent.publish(packet(self.session, token=self.last_active, end=True))
            self.last_active = ""

    def invalidate(self, note, reset=False):
        self.msg = note
        self.pose = None
        self.stage = "暂停"
        if not self.mapping:
            self.ctrl.stop(note)
            self.preview = None
            self.finish_token()
            if reset:
                self.loc.reset()
                self.path.clear()

    def accept(self, msg):
        if self.mapping and (self.survey.sealed or self.mapping_fault):
            return
        try:
            old = self.frames.previous
            frame = self.frames.decode(msg, time.time())
            if old and (
                frame.identity != old.identity or frame.stamp - old.stamp >= self.v.frame_timeout
            ):
                if self.mapping and (
                    frame.identity != old.identity or frame.stamp - old.stamp > 1.0
                ):
                    self.mapping_fault = "里程计已重启或长时间中断，只可保存中断前的数据"
                    self.invalidate(self.mapping_fault)
                    return
                if not self.mapping and frame.identity != old.identity:
                    self.ctrl.watch.tracks.clear()
                    self.ctrl.pose = None
                self.invalidate("扫描中断，重新确认位姿", True)
            self.last_frame = time.monotonic()
            self.stamp = frame.stamp
            self.seq = frame.seq
            self.count += 1
            if self.mapping:
                center = self.survey.add(frame)
                heading = yaw(frame.r)
                self.pose = Pose(center, wrap(heading - frame.joint), heading, frame.stamp)
                self.display.update_scan(
                    frame.points + [0, 0, self.survey.shift], msg.cloud.header.stamp
                )
                self.path = self.survey.trace
                self.stage = "手控建图"
                self.msg = "手动行驶并原地慢转，检查覆盖后停车保存"
                if self.last_frame - self.last_grid > self.display.map_period:
                    self.grid = self.survey.preview()
                    if self.display.cloud.get_subscription_count():
                        self.display.survey(self.survey.voxels.preview())
                    if self.grid is not None:
                        self.publish_map()
            else:
                self.navigate(frame, msg.cloud.header.stamp)
            if self.pose is not None:
                self.publish_tf(frame, msg.odometry.header.stamp)
        except Exception as exc:
            self.invalidate(str(exc), True)
            if isinstance(exc, (MemoryError, OverflowError)) or "budget" in str(exc):
                self.mapping_fault = str(exc)
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)

    def navigate(self, f, stamp):
        p = self.loc.observe(f)
        if p is None:
            self.invalidate(self.loc.note)
            self.stage = "全场定位"
            return
        self.pose = p
        points = self.loc.in_map(f.points)
        self.display.update_scan(points, stamp)
        self.path.append(p.xy)
        if len(self.path) > 4500:
            del self.path[:1200]
        c = self.ctrl
        before = c.reference
        authorized = bool(c.run and self.lease_ok() and self.gate.get("token") == c.token)
        if c.run:
            c.run.sample(f, self.v)
            if c.run.request is not None and c.run.zero is None and authorized:
                zero = self.gate.get("zero_stamp")
                if isinstance(zero, float) and c.run.request <= zero <= c.run.request + 0.4:
                    c.run.zero = zero
        c.update(p, points, time.time() - p.stamp)
        if c.brake_result is not None:
            self.finish_token()
            row, c.brake_result = c.brake_result, None
            if authorized and self.fresh():
                self.brake_rows.append(row)
                stats = brake.summary(self.brake_rows)
                if self.brake_file:
                    try:
                        self.brake_file.parent.mkdir(exist_ok=True, parents=True)
                        with self.brake_file.open("a") as out:
                            out.write(json.dumps(dict(row, **stats), allow_nan=False) + "\n")
                    except OSError as exc:
                        self.get_logger().error(f"制动记录写入失败 {exc}")
                if stats["recommended_mps2"]:
                    c.note += f" · 建议 {stats['recommended_mps2']:.2f} m/s²"
                self.get_logger().info(f"{c.note} {stats} {self.brake_file}")
            else:
                c.note = "标定无效，授权或传感器状态异常"
        if before is not None and c.reference is None:
            self.preview = None
            self.notice, self.notice_at = c.note, time.monotonic()
        self.msg = c.note if c.reference else self.loc.note
        self.stage = (
            "导航中"
            if c.goal is not None
            else "路线预览" if self.preview else "已锁向" if c.reference else "已定位"
        )
        # A timed finish is terminal. Release the output lease (zero burst)
        # and verify the parked pose without re-authorizing any correction.
        if c.goal is None or c.parked_trial:
            self.finish_token()
            return
        if not self.fresh() or not self.lease_ok():
            self.invalidate("授权或定位超时，请停车复核")
            return
        err = max(abs(wrap(p.heading - c.reference[0])), abs(wrap(p.turret - c.reference[1])))
        vx, vy = c.output()
        self.intent.publish(
            packet(self.session, token=c.token, x=vx, y=vy, frame=p.stamp, error=math.degrees(err))
        )

    def lease_ok(self):
        t = time.monotonic()
        c = self.ctrl
        return (
            self.drive
            and self.output_ready()
            and t - self.panel_at < HEARTBEAT
            and (self.remote == c.token or self.panel_at < self.last_op)
            and self.gate.get("blocked") != c.token
            and (self.gate.get("token") == c.token or t - self.last_op < 0.45)
        )

    def publish_tf(self, frame, stamp):
        # No fake joint TF. Point-LIO publishes no transform in this configuration.
        if self.mapping:
            a, t = 0.0, np.array([0.0, 0.0, self.survey.shift])
        else:
            a, t = self.loc.transform
        transforms = []
        for parent, child, p, r in [
            ("map", "camera_init", t, rz(a)),
            ("camera_init", "base_link", frame.center(self.v), frame.r @ rz(-frame.joint)),
            ("base_link", "gimbal_yaw", np.zeros(3), rz(frame.joint)),
            # The legacy URDF names both compensated logical frames at
            # the IMU mount. Point-LIO applies the optical offset internally.
            ("gimbal_yaw", "left_mid360", np.asarray(self.v.imu_xyz), np.eye(3)),
            ("gimbal_yaw", "imu_link", np.asarray(self.v.imu_xyz), np.eye(3)),
        ]:
            tr = TransformStamped()
            tr.header.stamp = stamp
            tr.header.frame_id, tr.child_frame_id = parent, child
            tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = (
                p.tolist()
            )
            q = tr.transform.rotation
            q.x, q.y, q.z, q.w = Rotation.from_matrix(r).as_quat().tolist()
            transforms.append(tr)
        self.tf.sendTransform(transforms)

    def publish_map(self):
        g = self.grid
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(g.res)
        msg.info.height, msg.info.width = g.cells.shape
        msg.info.origin.position.x, msg.info.origin.position.y = g.origin.tolist()
        msg.info.origin.orientation.w = 1.0
        msg.data = g.cells.reshape(-1)
        self.pub_grid.publish(msg)
        self.last_grid = time.monotonic()

    def tick(self):
        now = time.monotonic()
        if self.inspecting and self.inspecting.done():
            try:
                self.coverage, self.missing = self.inspecting.result()
            except Exception as exc:
                self.notice = str(exc)
                self.notice_at = now
            self.inspecting = None
        if self.saving and self.saving.done():
            try:
                self.grid = self.saving.result()
                self.saved = True
                self.coverage, self.missing = coverage(self.grid, np.array(self.survey.trace))
                self.publish_map()
                self.stage = "已保存"
                self.msg = f"地图已保存到 {self.target}，可以关闭建图窗口"
            except Exception as exc:
                self.survey.sealed = False
                self.stage = "保存失败"
                self.msg = self.notice = str(exc)
                self.notice_at = now
                self.get_logger().error(self.msg)
            self.saving = None
        if self.pose is not None and not self.saved and not self.saving and not self.fresh():
            self.invalidate("扫描超时，等待传感器", True)
        if not self.mapping and self.ctrl.reference is not None:
            if now - self.panel_at >= HEARTBEAT or (
                self.ctrl.goal is not None and not self.ctrl.parked_trial and not self.lease_ok()
            ):
                self.invalidate("底盘或面板授权已结束，请重新锁定")
        if self.mapping_fault and not self.saved and not self.saving:
            self.msg = self.mapping_fault
        d = dict(
            mode=self.mode,
            drive=self.drive,
            stage=self.stage,
            name=self.target.name,
            note=self.notice if now - self.notice_at < 3 and self.notice else self.msg,
            yaw_mount=self.v.yaw_mount,
            scans=self.count,
            age=round(time.time() - self.stamp, 3) if self.stamp else None,
            sensors=self.display.sensors(),
            pose=(
                None if self.pose is None else [*self.pose.xy, self.pose.heading, self.pose.turret]
            ),
        )
        if self.mapping:
            d.update(
                voxels=len(self.survey.voxels),
                saved=self.saved,
                saving=bool(self.saving),
                inspecting=bool(self.inspecting),
                coverage=self.coverage,
            )
        else:
            c = self.ctrl
            goal, path = self.preview if self.preview else (c.goal, c.path)
            d.update(
                quality=self.loc.quality,
                inliers=self.loc.inliers,
                alternative=self.loc.alternative,
                sweep=math.degrees(abs(self.loc.turn)),
                backend=self.loc.backend,
                fallback=self.loc.fallback,
                reason=self.loc.reason,
                ms=self.loc.search_ms,
                still=c.still(),
                locked=c.reference[0] if c.reference else None,
                token=c.token,
                ready=self.output_ready(),
                gate=self.gate.get("note", ""),
                limited=bool(self.pose is not None and not c.view.clear.all()),
                tracks=len(c.watch.tracks),
                goal=None if goal is None else goal.tolist(),
                speed=float(np.linalg.norm(c.command)),
            )
            self.display.route(path)
        if not self.count and self.display.init:
            d["note"] = "正在进行雷达与 IMU 联合初始化，请先保持静止"
        self.display.draw(now, None if self.mapping else goal)
        if self.grid is not None:
            extent = self.grid.res * np.array(self.grid.cells.shape[::-1])
            d["bounds"] = [*(self.grid.origin + 0.5 * extent).tolist(), *extent.tolist()]
        self.status.publish(packet(self.session, **d))
        if self.report:
            self.report.update(d)


def main():
    from rclpy.signals import SignalHandlerOptions
    import signal

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Station()
    done = False

    def finish(*_):
        nonlocal done
        done = True

    signal.signal(signal.SIGINT, finish)
    signal.signal(signal.SIGTERM, finish)
    try:
        while rclpy.ok() and not done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        if rclpy.ok():
            node.finish_token()
        node.pool.shutdown()
        if node.report:
            node.report.close()
        node.destroy_node()
        rclpy.try_shutdown()
