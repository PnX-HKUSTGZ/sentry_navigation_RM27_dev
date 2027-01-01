"""Independent final publisher. A lost sensor, goal or UI lease is terminal."""

import math
import time

import rclpy
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException

from .settings import Vehicle, trial_limit, brake_test_limit
from .protocol import ACTION, GATE, HEARTBEAT, INTENT, PANEL, packet, read, valid_token, value


class ImuWatch:
    """Independent of scan matching. A buffered LIO frame cannot renew IMU liveness."""

    timeout = 0.120

    def __init__(self):
        self.last = self.stamp = -1.0
        self.samples = 0

    def fresh(self, mono, wall):
        return 0 <= mono - self.last < self.timeout and -0.025 <= wall - self.stamp < self.timeout

    def observe(self, msg, mono, wall):
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        a, w = msg.linear_acceleration, msg.angular_velocity
        if (
            not all(map(math.isfinite, (a.x, a.y, a.z, w.x, w.y, w.z)))
            or stamp <= self.stamp
            or not -0.025 <= wall - stamp < self.timeout
        ):
            self.samples = 0
            return False
        continuous = self.fresh(mono, wall) and stamp - self.stamp < self.timeout
        self.samples = min(3, self.samples + 1) if continuous else 1
        self.last, self.stamp = mono, stamp
        return self.samples == 3

    def ready(self, mono, wall):
        return self.samples == 3 and self.fresh(mono, wall)


class Lease:
    """Each operator action is single-use. A timeout cannot re-arm an old goal."""

    def __init__(self, v, trial_speed=0.0, brake_speed=0.0):
        self.brake_speed = brake_test_limit(brake_speed, trial_speed)
        self.trial_speed = trial_limit(trial_speed)
        self.v = v
        self.action = -1.0
        self.panel_at = -1.0
        self.panel_token = ""
        self.token = ""
        self.blocked = ""
        self.stop("等待授权")

    def stop(self, note):
        if self.token:
            self.blocked = self.token
        self.token = ""
        self.note = note
        self.xy = None
        self.frame = -1.0
        self.received = -1.0
        self.intent_at = -1.0

    def control(self, d):
        if not d or d["sent"] <= self.action:
            return
        self.action = d["sent"]
        self.stop("已取消授权")
        t = d.get("token")
        if self.brake_speed and "slalom" in d:
            return
        if (
            self.trial_speed
            and d.get("op") == "goal"
            and (not isinstance(d.get("slalom"), list) or len(d["slalom"]) != 6)
        ):
            self.note = "测评仅接受六点任务"
            return
        if d.get("op") == "goal" and valid_token(t) and t != self.blocked:
            self.token = t
            self.note = "等待有效速度"

    def panel(self, d):
        if d and d["sent"] > self.panel_at:
            if (
                self.token
                and self.panel_at >= self.action
                and d["sent"] - self.panel_at >= HEARTBEAT
            ):
                self.stop("面板离线")
            self.panel_at = d["sent"]
            self.panel_token = d.get("token", "")
            if self.token and self.panel_at >= self.action and self.token != self.panel_token:
                self.stop("面板已撤销目标")

    def receive(self, d, mono, wall):
        if not self.token or not d or d.get("token") != self.token:
            return
        if d["sent"] < self.action or d["sent"] <= self.intent_at:
            self.stop("速度请求乱序")
            return
        if d.get("end") is True:
            self.stop("任务结束")
            return
        # A callback can arrive just before an overdue timer fires. Never
        # replace the evidence of an expired command with a new request.
        if self.xy is None and mono - self.action > 0.5:
            self.stop("等待首帧超时")
            return
        if self.xy is not None and not self.fresh(mono, wall):
            self.stop("指令或扫描超时")
            return
        x, y, stamp, error = [d.get(k) for k in ("x", "y", "frame", "error")]
        if (
            not all(value(f) for f in (x, y, stamp, error))
            or math.hypot(x, y) > (self.brake_speed or self.trial_speed or self.v.max_speed) + 0.00001
            or abs(error) > self.v.yaw_limit_deg
            or stamp <= self.frame
            or (self.xy is not None and stamp - self.frame >= self.v.frame_timeout)
            or not -0.025 <= wall - stamp < self.v.frame_timeout
        ):
            self.stop("速度、航向或时间戳异常")
            return
        self.received = mono
        self.intent_at = d["sent"]
        self.frame = stamp
        self.xy = (x, y)

    def fresh(self, mono, wall):
        return (
            0 <= mono - self.received < self.v.frame_timeout
            and -0.025 <= wall - self.frame < self.v.frame_timeout
        )

    def output(self, mono, wall, exclusive=True):
        if not self.token:
            return None
        if not exclusive:
            self.stop("底盘订阅丢失或速度话题存在其他发布者")
            return None
        if self.xy is None or self.panel_at < self.action:
            if mono - self.action > 0.5:
                self.stop("等待首帧超时")
            return None
        if self.panel_token != self.token or mono - self.panel_at >= HEARTBEAT:
            self.stop("面板离线")
            return None
        if not self.fresh(mono, wall):
            self.stop("指令或扫描超时")
            return None
        self.note = "底盘平移输出中"
        return self.xy


class Output(Node):
    def __init__(self):
        super().__init__("real_output")
        self.session = self.declare_parameter("session", "").value
        if (
            not valid_token(self.session)
            or self.get_parameter("use_sim_time").value
            or not self.declare_parameter("drive", False).value
        ):
            raise RuntimeError("output requires explicit drive launch with a real clock")
        self.lease = Lease(
            Vehicle.load(self.declare_parameter("vehicle", "").value),
            self.declare_parameter("trial_speed", 0.0).value,
            self.declare_parameter("brake_speed", 0.0).value,
        )
        self.zero_token = ""
        self.zero_stamp = None
        self.imu = ImuWatch()
        self.create_subscription(Imu, "/livox/imu", self.inertial, qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 1)
        self.status = self.create_publisher(String, GATE, 1)
        self.pending = 0
        self.last_status = -1.0
        self.create_subscription(String, ACTION, self.control, 5)
        self.create_subscription(
            String, PANEL, lambda m: self.lease.panel(read(m, self.session, HEARTBEAT)), 1
        )
        self.create_subscription(
            String,
            INTENT,
            lambda m: self.lease.receive(
                read(m, self.session, 0.20), time.monotonic(), time.time()
            ),
            1,
        )
        self.create_timer(0.03, self.tick)

    def control(self, msg):
        self.lease.control(read(msg, self.session, 0.5))
        self.tick()

    def inertial(self, msg):
        if not self.imu.observe(msg, time.monotonic(), time.time()) and self.lease.token:
            self.lease.stop("IMU 中断或时间异常，需重新授权")
            self.tick()

    def tick(self):
        mono, wall = time.monotonic(), time.time()
        imu_ok = self.imu.ready(mono, wall)
        if not imu_ok and self.lease.token:
            self.lease.stop("IMU 中断或时间异常，需重新授权")
        ready = (
            imu_ok
            and self.count_publishers(self.pub.topic_name) == 1
            and self.pub.get_subscription_count() > 0
        )
        xy = self.lease.output(mono, wall, ready)
        if xy is not None:
            cmd = Twist()
            cmd.linear.x, cmd.linear.y = xy
            # All angular components stay zero, even on slopes.
            if self.lease.brake_speed:
                # Once a run has requested zero, never resume it on a late intent.
                if self.zero_token == self.lease.token:
                    cmd = Twist()
                elif xy == (0., 0.):
                    self.zero_token = self.lease.token
                    self.zero_stamp = time.time()
            self.pub.publish(cmd)
            self.pending = 4
        elif self.pending > 0:
            self.pub.publish(Twist())
            self.pending -= 1
        if mono - self.last_status > 0.09:
            self.last_status = mono
            self.status.publish(
                packet(
                    self.session,
                    ready=ready,
                    token=self.lease.token,
                    blocked=self.lease.blocked,
                    zero_stamp=self.zero_stamp if self.zero_token == self.lease.token else None,
                    note=self.lease.note if imu_ok else "等待连续且新鲜的 IMU",
                )
            )

    def close(self):
        if self.pending and rclpy.ok():
            self.pub.publish(Twist())
        self.destroy_node()


def main():
    from rclpy.signals import SignalHandlerOptions
    import signal

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Output()
    done = False

    def finish(*_):
        nonlocal done
        done = True

    signal.signal(signal.SIGINT, finish)
    signal.signal(signal.SIGTERM, finish)
    try:
        while rclpy.ok() and not done:
            rclpy.spin_once(node, timeout_sec=0.03)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        rclpy.try_shutdown()
