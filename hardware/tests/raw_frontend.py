"""Exercise the actual Point-LIO executable without a physical Livox device."""

import os
import signal
import subprocess
import tempfile
import time
from bench_clock import sensor

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from rm27_localization_interfaces.msg import FrontendFrame
from room import V, ROOT, returns
from ros_frames import stamp
from real_nav.inputs import Frames


def samples():
    p = np.array([0, 0, V.base_height]) + V.imu_xyz
    # Points from the logical driver frame. Point-LIO then applies imu_from_lidar.
    extrinsic = np.asarray(V.calibration["lidar_to_imu_T"])
    result = []
    for i in range(7):
        points = returns(p + extrinsic, 905 + i, n=22000) - p - extrinsic
        m = CustomMsg()
        m.header.frame_id = "left_mid360"
        m.point_num = len(points)
        m.points = [
            CustomPoint(
                x=x,
                y=y,
                z=z,
                reflectivity=78,
                tag=16,
                line=j % 4,
                offset_time=int(j * 1e8 / len(points)),
            )
            for j, (x, y, z) in enumerate(points.tolist())
        ]
        result.append(m)
    return result


def raw_process(log, stride=8, config=None):
    exe = ROOT / "install/point_lio/lib/point_lio/pointlio_mapping"
    cfg = config or ROOT / "src/sentry_real/config/frontend.yaml"
    return subprocess.Popen(
        [
            str(exe),
            "--ros-args",
            "-r",
            "__node:=point_lio",
            "--params-file",
            str(cfg),
            "-p",
            "point_filter_num:=" + str(stride),
            "-r",
            "/livox/lidar:=/ci/lidar",
            "-r",
            "/livox/imu:=/ci/imu",
            "-r",
            "/point_lio/backend_frame:=/ci/frames",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
    )


def exercise(seconds=6, callback=None, scanner=None, inertial=None, stride=8):
    assert (
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        and int(os.environ["ROS_DOMAIN_ID"]) >= 100
    )
    own = not rclpy.ok()
    if own:
        rclpy.init()
    node = rclpy.create_node("fixture_livox")
    imu = node.create_publisher(Imu, "/ci/imu", 200)
    lidar = node.create_publisher(CustomMsg, "/ci/lidar", 8)
    msgs = samples() if scanner is None else []
    msg = Imu()
    msg.header.frame_id = "livox_frame"
    msg.linear_acceleration.z = 1.0
    passed = []
    bad = []
    decoder = Frames(V)

    def collect(m):
        try:
            f = decoder.decode(m, sensor.time())
            passed.append((sensor.time() - f.stamp, len(f.points), m.effective_points, *f.p))
        except ValueError as exc:
            bad.append(str(exc))
        if callback is not None:
            (
                callback(m)
                if scanner is None
                else callback(m, m.cloud.header.stamp.sec + m.cloud.header.stamp.nanosec * 1.0e-9 - t0)
            )

    node.create_subscription(FrontendFrame, "/ci/frames", collect, qos_profile_sensor_data)
    with tempfile.TemporaryFile() as log:
        p = raw_process(log, stride)
        try:
            deadline = time.monotonic() + 8
            while not (imu.get_subscription_count() and lidar.get_subscription_count()):
                if p.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("no raw subscriptions")
                rclpy.spin_once(node, timeout_sec=0.03)
            t0 = sensor.time()
            for i in range(1, int(seconds * 200) + 1):
                t = t0 + i * 0.005
                while sensor.time() < t:
                    rclpy.spin_once(node, timeout_sec=min(0.003, max(0.00001, t - sensor.time())))
                stamp(msg.header.stamp, t)
                if inertial is not None:
                    msg.angular_velocity.z, msg.linear_acceleration.x, msg.linear_acceleration.y = (
                        inertial(i * 0.005)
                    )
                imu.publish(msg)
                if i % 20 == 0:
                    scan = msgs[i // 20 % len(msgs)] if scanner is None else scanner(i * 0.005)
                    stamp(scan.header.stamp, t - 0.1)
                    scan.timebase = round((t - 0.1) * 1e9)
                    lidar.publish(scan)
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
            log.seek(0)
            print(log.read().decode(errors="replace")[-1300:])
            node.destroy_node()
            if own:
                rclpy.shutdown()
    print("valid", len(passed), "rejections", bad[:4])
    if passed:
        print("last", passed[-1])
    return passed, bad


if __name__ == "__main__":
    assert len(exercise()[0]) > 12
