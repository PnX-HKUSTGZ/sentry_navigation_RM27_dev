#!/usr/bin/env python3
"""Passively record an already-running real RM27 Point-LIO FrontendFrame stream.

Source the real Jazzy workspace and run python3 tools/slam_legacy.py NEW_FOLDER.
Add --vehicle /path/to/vehicle.yaml at capture time for native real map export.
Start stationary on level ground. Stop with Ctrl+C after returning to the start.
The orientation follows the yaw pivot (head), not necessarily the chassis.
"""
import argparse
from collections import deque
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path
import signal
import time

import numpy as np
from scipy.spatial.transform import Rotation

from slam_frontend import sample


TOPIC = "/point_lio/backend_frame"
MAX_GAP = .52
MAX_KEYS = 2000
KEY_DISTANCE = .14
KEY_ANGLE = .20
NEAR_RADIUS = 2.8
# Compensated real IMU in yaw pivot coordinates. No simulated lidar mount here.
REAL_IMU_XYZ = (0., -.126, .130)


def load_vehicle(path):
    """Use the real stack's validation of vehicle, frontend and driver config."""
    try:
        from real_nav.settings import Vehicle
    except ImportError as error:
        raise RuntimeError("source the built sentry_real workspace to use --vehicle") from error
    return Vehicle.load(path)


def stamp_ns(header):
    stamp = header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError("invalid sensor timestamp")
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def read_cloud(msg, imu):
    """Decode the deskewed world points, ignoring unrelated padded PCL fields."""
    if (msg.height != 1 or msg.is_bigendian or not 150 <= msg.width <= 120000
            or not 12 <= msg.point_step <= 256 or msg.row_step < msg.width*msg.point_step
            or len(msg.data) != msg.row_step):
        raise ValueError("invalid PointCloud2 layout")
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    if not all(k in offsets and 0 <= offsets[k] <= msg.point_step-4 for k in "xyz"):
        raise ValueError("expected float32 x, y, z fields")
    xyz = np.column_stack([np.ndarray((msg.width,), "<f4", buffer=msg.data,
                                     offset=offsets[k], strides=(msg.point_step,)) for k in "xyz"])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    dist = np.sum((xyz-imu)**2, axis=1)
    return xyz[(dist > .46**2) & (dist < 25**2) & (abs(xyz[:, 2]-imu[2]) < 4.75)]


class Capture:
    def __init__(self, imu_xyz=None, pivot_height=None, *, vehicle=None):
        self.geometry = self.yaw_mount = None
        if vehicle is not None:
            if imu_xyz is not None or pivot_height is not None:
                raise ValueError("--vehicle cannot be combined with --imu-xyz or --pivot-height")
            self.geometry = deepcopy(vehicle.geometry())
            self.yaw_mount = vehicle.yaw_mount
            imu_xyz, pivot_height = vehicle.imu_xyz, vehicle.base_height
        if imu_xyz is None:
            imu_xyz = REAL_IMU_XYZ
        if pivot_height is None:
            pivot_height = .080
        self.lever = np.asarray(imu_xyz, dtype=float)
        if (self.lever.shape != (3,) or not np.linalg.norm(self.lever) < 1.
                or not 0 < pivot_height < 1.):
            raise ValueError("check IMU offset and starting pivot height in metres")
        self.height = pivot_height
        self.frame_timeout = vehicle.frame_timeout if vehicle else .24
        self.identity = self.last_input = self.valid = None
        self.pose = self.local_scan = None
        self.keys = []
        self.near = deque(maxlen=16)
        self.skipped = 0

    def ingest(self, msg, now_ns, wall):
        od, cloud = msg.odometry, msg.cloud
        ns = stamp_ns(cloud.header)
        if (ns != stamp_ns(od.header) or ns <= 0 or cloud.header.frame_id != "camera_init"
                or od.header.frame_id != "camera_init" or od.child_frame_id != "body"
                or not msg.instance_id or msg.sequence < 1):
            raise ValueError("expected synchronized camera_init cloud and camera_init <- body pose")
        identity = (msg.instance_id, msg.epoch)
        if self.identity is not None and self.identity != identity:
            raise ValueError("Point-LIO restarted or reset; cannot mix coordinate origins")
        if self.last_input and (ns <= self.last_input[0] or msg.sequence <= self.last_input[1]):
            raise ValueError("duplicate or out-of-order Point-LIO frames")
        self.identity, self.last_input = identity, (ns, msg.sequence)
        self.check_gap(wall)
        if self.valid and (ns-self.valid[0])*1e-9 > MAX_GAP:
            raise ValueError("sensor timestamp gap; start a new survey")
        if (not -.025 <= (now_ns-ns)*1e-9 < self.frame_timeout or msg.imu_saturated or msg.rejected_imu_updates
                or msg.effective_points < 20 or msg.lidar_updates < 1):
            self.skipped += 1
            return False

        p, q = od.pose.pose.position, od.pose.pose.orientation
        imu = np.array([p.x, p.y, p.z])
        quat = np.array([q.x, q.y, q.z, q.w])
        if not np.linalg.norm(imu) < 100 or not abs(np.linalg.norm(quat)-1) < .005:
            raise ValueError("invalid Point-LIO pose")
        rot = Rotation.from_quat(quat).as_matrix()
        if rot[2, 2] < .85:
            raise ValueError("excessive tilt; check gravity and mounting compensation")
        center = imu-rot @ self.lever
        if self.valid and np.linalg.norm(center-self.valid[2]) > 4.*(ns-self.valid[0])*1e-9+.055:
            raise ValueError("Point-LIO pivot jumped")
        xyz = read_cloud(cloud, imu)
        if len(xyz) < 150:
            self.skipped += 1
            return False
        if not self.keys:
            self.origin = center.copy()
            self.basis = Rotation.from_euler("z", -math.atan2(rot[1, 0], rot[0, 0])).as_matrix()
        pose = np.eye(4)
        pose[:3, :3] = self.basis @ rot
        pose[:3, 3] = self.basis @ (center-self.origin) + [0., 0., self.height]
        self.pose = pose
        self.local_scan = (xyz-center) @ rot
        self.valid = (ns, wall, center)
        local = sample(self.local_scan, .032, 8500).astype(np.float32)
        if self.keys:
            last_t, last_pose, _ = self.keys[-1]
            angle = Rotation.from_matrix(last_pose[:3, :3].T @ pose[:3, :3]).magnitude()
            if ((ns-last_t) < 1_600_000_000 and angle < KEY_ANGLE
                    and np.linalg.norm(pose[:3, 3]-last_pose[:3, 3]) < KEY_DISTANCE):
                # The tilted MID360 has sparse low returns outside its blind
                # zone. Retain those observations until the next keyframe.
                radius2 = np.sum(local[:, :2]**2, axis=1)
                keep = ((radius2 > .415**2) & (radius2 < NEAR_RADIUS**2)
                        & (np.abs(local[:, 2]) < .35))
                if keep.any():
                    self.near.append((pose, local[keep]))
                return False
        if len(self.keys) >= MAX_KEYS:
            raise ValueError("keyframe budget exhausted; start a new survey")
        if len(local) < 100:
            raise ValueError("too few distinct lidar voxels for a usable keyframe")
        if self.near:
            # All points in the interval get a single vote per voxel. No
            # interpolation of missing floor and no reuse in later intervals.
            rows = [local]
            inverse = np.linalg.inv(pose)
            for old, points in self.near:
                tr = inverse @ old
                rows.append((points @ tr[:3, :3].T + tr[:3, 3]).astype(np.float32))
            local = sample(np.vstack(rows), .032, 8500)
            self.near.clear()
        self.keys.append((ns, pose, local))
        return True

    def check_gap(self, wall):
        if self.valid and wall-self.valid[1] > MAX_GAP:
            raise ValueError("no valid observations for over 0.52 s; start a new survey")

    def finish(self, folder, failure=None):
        if not self.keys:
            raise ValueError("no valid keyframes received")
        if len(self.keys) < 4 and not failure:
            failure = "fewer than four keyframes"
        times, poses, clouds = zip(*self.keys)
        offsets = np.cumsum([0]+[len(cloud) for cloud in clouds], dtype=np.int64)
        name = "frames.partial.npz" if failure else "frames.npz"
        # local = basis @ (camera_init - origin) + [0, 0, pivot_height].
        meta = dict(topic=TOPIC, instance_id=self.identity[0], epoch=self.identity[1],
                    frame="yaw_pivot", imu_xyz=self.lever.tolist(), pivot_height=self.height,
                    origin=self.origin.tolist(), basis=self.basis.tolist(),
                    vehicle_geometry=self.geometry, yaw_mount=self.yaw_mount,
                    sampling=dict(distance_m=KEY_DISTANCE, angle_rad=KEY_ANGLE,
                                  near_radius_m=NEAR_RADIUS, max_pending=self.near.maxlen),
                    keyframes=len(times), skipped=self.skipped, failure=failure, file=name)
        tmp = folder / "frames.npz.tmp"
        with tmp.open("xb") as stream:
            np.savez(stream, times=np.asarray(times)*1e-9, poses=np.stack(poses),
                     points=np.concatenate(clouds), offsets=offsets,
                     legacy=json.dumps(meta, allow_nan=False))
        with tmp.open("rb") as stream:
            meta["frames_sha256"] = hashlib.file_digest(stream, "sha256").hexdigest()
        (folder/"legacy.json").write_text(json.dumps(meta, indent=2, allow_nan=False)+"\n")
        tmp.rename(folder/name)
        return name


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="new output directory; never overwrite a survey")
    parser.add_argument("--vehicle", type=Path,
                        help="register real vehicle.yaml and adjacent calibration for native export")
    parser.add_argument("--imu-xyz", nargs=3, type=float,
                        help="compensated IMU origin in yaw pivot coordinates, metres")
    parser.add_argument("--pivot-height", type=float,
                        help="starting yaw pivot height above the level floor, metres")
    args = parser.parse_args()
    try:
        vehicle = load_vehicle(args.vehicle) if args.vehicle else None
        capture = Capture(args.imu_xyz, args.pivot_height, vehicle=vehicle)
    except (ValueError, RuntimeError, OSError) as error:
        parser.error(str(error))
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rm27_localization_interfaces.msg import FrontendFrame

    args.folder.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("slam_legacy_recorder", enable_rosout=False, start_parameter_services=False)
    stop = False

    def request_stop(signum, frame):
        nonlocal stop
        stop = True

    def accept(msg):
        if capture.ingest(msg, time.time_ns(), time.monotonic()):
            print(f"关键帧 {len(capture.keys)}  已跳过 {capture.skipped} 帧", flush=True)

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    failure = None
    try:
        node.create_subscription(FrontendFrame, TOPIC, accept, qos_profile_sensor_data)
        print("仅监听 "+TOPIC+"，在平地保持静止，收到关键帧后可手动巡场。Ctrl+C 保存。", flush=True)
        start = time.monotonic()
        while not stop:
            rclpy.spin_once(node, timeout_sec=.05)
            capture.check_gap(time.monotonic())
            if not capture.keys and time.monotonic()-start > 30.:
                raise ValueError("no valid frames for 30 s; check Point-LIO, ROS domain and timestamps")
    except Exception as error:
        failure = str(error) or type(error).__name__
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if capture.keys:
        name = capture.finish(args.folder, failure)
        print("已保存", args.folder/name)
        if not failure and name == "frames.partial.npz":
            raise SystemExit("关键帧少于 4 帧，已隔离不完整的采集")
    if failure:
        raise SystemExit(failure)
    if not capture.keys:
        raise SystemExit("无有效关键帧，未生成地图")


if __name__ == "__main__":
    main()
