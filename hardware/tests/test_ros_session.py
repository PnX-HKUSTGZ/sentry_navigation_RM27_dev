"""Wall-clock tests exercise the RViz protocol, ROS topics and watchdog, remapped to a sink."""

import os
import time
import uuid
import pytest
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from real_nav.protocol import ACTION, PANEL, packet
from rm27_localization_interfaces.msg import FrontendFrame

from room import ROOT, frame
from ros_frames import message, stationary_imu
from real_nav.guard import Output

from real_nav.station import Station


from bench_clock import synthetic_epoch


@pytest.fixture(autouse=True)
def test_epoch():
    with synthetic_epoch():
        yield


class Rig:
    def __init__(self, folder, mode, live, *, rviz_lite=False, raw=False, trial_speed=0., trial_braking=0., brake_speed=0., reports="", vehicle=None):
        assert os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
        assert int(os.environ["ROS_DOMAIN_ID"]) >= 100
        self.token = ""
        self.session = session = uuid.uuid4().hex
        sink = "/ci/unused_" + session
        displays = [] if rviz_lite else ["-r", "/map:=/ci/map", "-r", "/tf:=/ci/tf"]
        rclpy.init(
            args=[
                "--ros-args",
                "-p",
                "mode:=" + mode,
                "-p",
                "session:=" + session,
                "-p",
                "drive:=" + str(live).lower(),
                "-p",
                "cuda:=false",
                "-p",
                "directory:=" + str(folder),
                "-p",
                "trial_braking:=" + str(float(trial_braking)),
                "-p",
                "trial_speed:=" + str(float(trial_speed)),
                "-p",
                "brake_speed:=" + str(float(brake_speed)),
                *(["-p", "reports:=" + str(reports)] if reports else []),
                "-p",
                "vehicle:=" + str(vehicle or ROOT / "src/sentry_real/config/vehicle.yaml"),
                "-r",
                "/cmd_vel:=" + sink,
                "-p",
                "lite:=" + str(rviz_lite).lower(),
                *displays,
                "-r",
                "/point_lio/backend_frame:=/ci/frames",
                "-r",
                "/livox/imu:=/ci/imu",
            ]
        )
        self.ros = rclpy.create_node("test_panel")
        self.guard = Output() if live else None
        if live:
            assert self.guard.pub.topic_name == sink
            if not raw:
                self.imu_timer = stationary_imu(self.ros)
        self.station = Station()
        self.out = []
        self.ros.create_subscription(Twist, sink, self.out.append, 10)
        self.pub = self.ros.create_publisher(FrontendFrame, "/ci/frames", 1)
        self.action = self.ros.create_publisher(String, ACTION, 5)
        self.panel = self.ros.create_publisher(String, PANEL, 1)
        self.renew = self.ros.create_timer(
            0.08, lambda: self.panel.publish(packet(session, token=self.token))
        )
        self.i = 0
        self.pump(0.3)
        assert self.ros.count_publishers("/cmd_vel") == 0
        assert self.ros.count_publishers(sink) == int(live)

    def pump(self, sec):
        deadline = time.monotonic() + sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self.ros, timeout_sec=0.001)
            rclpy.spin_once(self.station, timeout_sec=0.001)
            if self.guard:
                rclpy.spin_once(self.guard, timeout_sec=0.001)
            time.sleep(0.001)

    def feed(self, n):
        for _ in range(n):
            start = time.monotonic()
            self.i += 1
            f = frame(990 + self.i, -1.95, -0.45, 1.32, origin=(1.0, 1.0, 1.8), n=9600)
            self.pub.publish(message(f))
            self.pump(max(0.01, 0.1 - (time.monotonic() - start)))

    def close(self):

        self.station.pool.shutdown()
        if self.guard:
            self.guard.close()
        self.station.destroy_node()
        self.ros.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("live", [False, True])
def test_ui_sequence(arena, live):
    d, g, _ = arena
    rig = Rig(d, "nav", live)
    try:
        rig.feed(23)
        assert not rig.out and rig.station.ctrl.still(), rig.station.msg
        rig.action.publish(packet(rig.session, op="lock"))
        rig.feed(4)
        assert rig.station.ctrl.reference
        rig.action.publish(packet(rig.session, op="preview", xy=[2.35, 1.87]))
        rig.feed(4)
        assert rig.station.preview and not rig.station.ctrl.token and not rig.out
        if live:
            assert not rig.guard.lease.token
        rig.action.publish(packet(rig.session, op="clear_preview"))
        rig.feed(2)
        assert rig.station.ctrl.reference and not rig.station.preview and not rig.out
        rig.token = uuid.uuid4().hex
        rig.action.publish(packet(rig.session, op="goal", token=rig.token, xy=[2.35, 1.87]))
        rig.feed(6)
        assert len(rig.station.display.last_route) > 2, (rig.station.msg, rig.station.gate)
        if not live:
            assert not rig.out and rig.station.preview
        else:
            assert any(m.linear.x or m.linear.y for m in rig.out)
            assert all(m.angular.x == m.angular.y == m.angular.z == 0.0 for m in rig.out)
            # Kill sensor input without clicking stop.
            rig.pump(0.43)
            assert rig.out[-1] == Twist()
            assert not rig.guard.lease.token
            k = len(rig.out)
            rig.feed(9)
            assert all(m == Twist() for m in rig.out[k:])
            assert rig.station.ctrl.reference is None
    finally:
        rig.close()


def test_manual_map_save(tmp_path):
    d = tmp_path / "test"
    rig = Rig(d, "map", False)
    try:
        rig.feed(17)
        assert rig.station.grid is not None and not rig.out
        rig.action.publish(packet(rig.session, op="save"))
        rig.pump(1.1)
        assert rig.station.saved, rig.station.msg
        assert (d / "map.pcd").is_file() and (d / "manifest.json").is_file()
        assert not rig.out
    finally:
        rig.close()


@pytest.mark.parametrize("fault", ["panel", "conflict", "cancel", "imu"])
def test_stale_panel_and_output_conflicts(arena, fault):
    folder, _, _ = arena
    rig = Rig(folder, "nav", True)
    try:
        rig.feed(19)
        rig.action.publish(packet(rig.session, op="lock"))
        rig.feed(3)
        assert rig.station.ctrl.reference
        rig.token = uuid.uuid4().hex
        rig.action.publish(packet(rig.session, op="goal", token=rig.token, xy=[2.35, 1.87]))
        rig.feed(5)
        assert any(m.linear.x or m.linear.y for m in rig.out)
        if fault == "panel":
            rig.renew.cancel()
        elif fault == "imu":
            # Atomic point clouds, operator heartbeat and odometry stay live.
            rig.imu_timer.cancel()
        elif fault == "conflict":
            extra = rig.ros.create_publisher(Twist, rig.guard.pub.topic_name, 1)
        else:
            rig.action.publish(packet(rig.session, op="cancel"))
        rig.feed(7)
        assert rig.out[-1] == Twist()
        n = len(rig.out)
        assert not rig.guard.lease.token and rig.station.ctrl.goal is None
        assert rig.station.ctrl.reference is None
        if fault == "panel":
            rig.renew.reset()
        elif fault == "imu":
            assert rig.guard.lease.blocked == rig.token
            rig.imu_timer.reset()
        elif fault == "conflict":
            rig.ros.destroy_publisher(extra)
        rig.feed(5)
        assert all(m == Twist() for m in rig.out[n:])
    finally:
        rig.close()


def test_map_does_not_mix_restart_or_clock_jump(tmp_path):
    from bench_clock import sensor

    for identity in (True, False):
        rig = Rig(tmp_path / ("epoch" if identity else "clock"), "map", False)
        try:
            rig.feed(3)
            previous = rig.station.count
            f = frame(1010, -1.95, -0.45, 1.32, origin=(1.0, 1.0, 1.8))
            if identity:
                msg = message(f)
                msg.epoch += 1
                rig.pub.publish(msg)
                rig.pump(0.12)
            else:
                old = sensor.epoch
                try:
                    sensor.epoch += 1.7
                    rig.pub.publish(message(f))
                    rig.pump(0.12)
                finally:
                    sensor.epoch = old
            assert rig.station.mapping_fault
            rig.feed(2)
            assert previous == rig.station.count == len(rig.station.survey.trace)
            assert not rig.out
        finally:
            rig.close()
