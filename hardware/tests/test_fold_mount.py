"""Regression against the 2026-12-26 real URDF and fake_vel_transform."""
import os
import runpy
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist, TwistStamped
from real_nav.localization import pose_from
from real_nav.motion import Controller
from real_nav.station import Station
from room import ROOT, V, frame, DRIVER_R


def test_mid360_driver_and_point_lio():
    # Stock MID360 lever arm expressed in the rotated driver frame.
    np.testing.assert_allclose(DRIVER_R @ [-.011, -.02329, .04412],
                               V.calibration["lidar_to_imu_T"], atol=5e-6)
    np.testing.assert_array_equal(V.calibration["lidar_to_imu_R"], np.eye(3).ravel())
    np.testing.assert_allclose(DRIVER_R[:, 2], [0., -.5, np.sqrt(.75)], atol=1e-12)


def test_fold_mount_and_velocity():
    robot = ET.parse(ROOT / "src/sentry_real_rviz/rviz/visual.urdf")
    roll = next(v for v in robot.iter("visual") if
                v.find("geometry/mesh").get("filename").endswith("/roll_body.stl"))
    assert roll.find("origin").get("rpy") == "0 0 0"
    f = frame(5, a=.6, joint=np.pi/2 - .6)
    messages = []
    station = SimpleNamespace(mapping=True, survey=SimpleNamespace(shift=.21), v=V,
                              tf=SimpleNamespace(sendTransform=messages.extend))
    Station.publish_tf(station, f, Time())
    transforms = {t.child_frame_id: t for t in messages}
    for child in ("imu_link", "left_mid360"):
        msg = transforms[child]
        assert msg.header.frame_id == "gimbal_yaw"
        p = msg.transform.translation
        assert [p.x, p.y, p.z] == [0., -.126, .130]
        assert msg.transform.rotation.w == 1.
    pose = pose_from((0., np.array([0., 0., .21])), f, V)
    np.testing.assert_allclose(pose.laser, [.13853, -.02329, .25371], atol=1e-9)
    c = SimpleNamespace(pose=pose, command=np.array([.12, -.08]))
    np.testing.assert_allclose(Controller.output(c), [-.08, -.12], atol=1e-9)


def test_interface_probe():
    assert os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    assert int(os.environ["ROS_DOMAIN_ID"]) >= 100
    inspect = runpy.run_path(str(ROOT / "tools/check.py"))["inspect_cmd_vel"]
    rclpy.init()
    node = rclpy.create_node("ci_probe", cli_args=["--ros-args", "-r", "/cmd_vel:=/ci/probe"])
    try:
        with pytest.raises(ValueError, match="未发现"):
            inspect(node)
        sub = node.create_subscription(TwistStamped, "/ci/probe", lambda _: None, 1)
        with pytest.raises(ValueError, match="类型"):
            inspect(node)
        node.destroy_subscription(sub)
        node.create_subscription(Twist, "/ci/probe", lambda _: None, 1)
        inspect(node)
        assert node.count_publishers("/ci/probe") == 0
        node.create_publisher(Twist, "/ci/probe", 1)
        with pytest.raises(ValueError, match="已有"):
            inspect(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
