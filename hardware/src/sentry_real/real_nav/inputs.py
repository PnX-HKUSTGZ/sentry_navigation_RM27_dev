"""Strict conversion at the Point-LIO and measured joint boundaries."""

from collections import deque
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .model import Frame, wrap


def seconds(t):
    return t.sec + t.nanosec * 1.0e-9


class Frames:
    def __init__(self, v):
        self.v = v
        self.joints = deque(maxlen=256)
        self.previous = None

    def joint(self, m):
        key = "gimbal_yaw_joint"
        if m.name.count(key) != 1:
            return
        i = m.name.index(key)
        t = seconds(m.header.stamp)
        if (
            i < len(m.position)
            and math.isfinite(m.position[i])
            and t > 0
            and (not self.joints or t > self.joints[-1][0])
        ):
            self.joints.append((t, m.position[i]))

    def angle(self, t):
        if self.v.yaw_mount == "locked":
            return 0.0
        for i in range(len(self.joints) - 1, -1, -1):
            a, x = self.joints[i]
            if a > t:
                continue
            if t - a <= 0.002:
                return wrap(x)
            if i + 1 < len(self.joints):
                b, y = self.joints[i + 1]
                if b - a <= 0.08:
                    return wrap(x + wrap(y - x) * (t - a) / (b - a))
            if t - a <= 0.025:
                return wrap(x)
            break
        raise ValueError("缺少同时刻云台编码器反馈")

    def decode(self, msg, now):
        od, cl = msg.odometry, msg.cloud
        t = seconds(cl.header.stamp)
        if (
            od.header.stamp != cl.header.stamp
            or cl.header.frame_id != "camera_init"
            or od.header.frame_id != "camera_init"
            or od.child_frame_id != "body"
            or not msg.instance_id
            or not msg.sequence
        ):
            raise ValueError("里程计与点云不属于同一有效扫描")
        if not -0.025 <= now - t < self.v.frame_timeout:
            raise ValueError("传感器时间戳过期或超前")
        if (
            msg.imu_saturated
            or msg.rejected_imu_updates
            or msg.effective_points < 20
            or not msg.lidar_updates
        ):
            raise ValueError("IMU 或点云匹配质量异常")
        pos, ori = od.pose.pose.position, od.pose.pose.orientation
        p = np.array([pos.x, pos.y, pos.z])
        q = np.array([ori.x, ori.y, ori.z, ori.w])
        if (
            not np.isfinite(p).all()
            or np.linalg.norm(p) > 100.0
            or not abs(np.linalg.norm(q) - 1.0) < 0.005
        ):
            raise ValueError("位姿无效")
        r = Rotation.from_quat(q).as_matrix()
        if r[2, 2] < 0.85:
            raise ValueError("姿态倾斜异常，请检查外参、IMU 或地面")
        if (
            cl.height != 1
            or cl.is_bigendian
            or not 150 <= cl.width <= 120000
            or not 12 <= cl.point_step <= 256
            or cl.row_step < cl.width * cl.point_step
            or len(cl.data) != cl.row_step
        ):
            raise ValueError("点云大小或编码异常")
        names = {f.name: f.offset for f in cl.fields if f.datatype == 7 and f.count == 1}
        if not all(k in names and names[k] + 4 <= cl.point_step for k in "xyz"):
            raise ValueError("缺少浮点 XYZ")
        xyz = np.stack(
            [
                np.ndarray(
                    (cl.width,), "<f4", buffer=cl.data, offset=names[k], strides=(cl.point_step,)
                )
                for k in "xyz"
            ],
            axis=1,
        )
        dist = np.square(xyz - p).sum(axis=1)
        xyz = xyz[(dist > 0.46**2) & (dist < 25**2) & (abs(xyz[:, 2] - p[2]) < 4.75)]
        if len(xyz) < 150:
            raise ValueError("有效点云过少")
        f = Frame(t, (msg.instance_id, msg.epoch), msg.sequence, p, r, xyz, self.angle(t))
        old = self.previous
        if old and old.identity == f.identity:
            dt = t - old.stamp
            if dt <= 0 or f.seq <= old.seq:
                raise ValueError("重复或逆序扫描")
            if np.linalg.norm(f.center(self.v) - old.center(self.v)) > 4.0 * dt + 0.055:
                raise ValueError("里程计跳变")
        self.previous = f
        return f
