"""Load the two shipped RViz profiles and exercise native buttons on a local display."""

import os
from pathlib import Path
import subprocess
import tempfile
import time
from bench_clock import sensor, synthetic_epoch
import uuid
import sys
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from real_nav.guard import Output
from real_nav.protocol import ACTION, read, valid_token
from rm27_localization_interfaces.msg import FrontendFrame
from room import ROOT, V, frame, make_map, slalom_map, SLALOM_BOXES
from ros_frames import message, stationary_imu
from real_nav.station import Station


def run(mode, out, folder):
    assert (
        os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
        and int(os.environ["ROS_DOMAIN_ID"]) > 100
    )
    session = uuid.uuid4().hex
    sink = "/ci/unused_" + session
    formation = mode == "formation"
    slalom = formation or mode == "slalom"
    drive = mode == "sink"
    if drive or slalom:
        mode = "nav"
    if mode not in ("nav", "map"):
        raise ValueError(mode)
    rclpy.init(
        args=[
            "--ros-args",
            "-p",
            "mode:=" + mode,
            "-p",
            "session:=" + session,
            "-p",
            "vehicle:=" + str(ROOT / "src/sentry_real/config/vehicle.yaml"),
            "-p",
            "directory:=" + str(folder),
            "-p",
            "cuda:=false",
            "-p", "trial_speed:=" + ("2.4" if formation else "0.0"),
            "-p", "trial_braking:=4.0",
            "-p",
            "drive:=" + str(drive).lower(),
            "-r",
            "/cmd_vel:=" + sink,
            "-r",
            "/point_lio/backend_frame:=/ci/frames",
            "-r",
            "/livox/imu:=/ci/imu",
        ]
    )
    station = Station()
    ros = rclpy.create_node("render_fixture")
    outputs = []
    actions = []

    def control(m):
        d = read(m, session, 1.0)
        if d and d["op"] in ("preview", "goal"):
            actions.append((d["op"], valid_token(d.get("token"))))

    ros.create_subscription(String, ACTION, control, 5)
    guard = Output() if drive else None
    if drive:
        assert guard.pub.topic_name == sink and not station.count_publishers("/cmd_vel")
        ros.create_subscription(Twist, sink, outputs.append, 10)
        stationary_imu(ros)
    executor = rclpy.executors.SingleThreadedExecutor()
    for n in (station, ros, guard):
        if n is not None:
            executor.add_node(n)
    pub = ros.create_publisher(FrontendFrame, "/ci/frames", 1)
    profile = ROOT / "src/sentry_real_rviz/rviz" / (mode + ".rviz")
    ui = subprocess.Popen(
        [str(ROOT / "build/sentry_real_rviz/gui_test"), str(profile), str(out)],
        env=dict(
            os.environ,
            SENTRY_DRIVE="1" if drive else "0",
            SENTRY_TEST_SINK=sink,
            SENTRY_TRIAL="2.4" if formation else "",
            SENTRY_SESSION=session,
            SENTRY_MODE=mode,
            QT_QPA_PLATFORM="xcb",
            **({"SENTRY_TEST_SLALOM": "1"} if slalom else {}),
        ),
    )
    start = time.monotonic()
    i = 0
    last = None
    phase = ""
    previewed = moving = False
    try:
        while ui.poll() is None:
            elapsed = time.monotonic() - start
            if elapsed > 22:
                raise TimeoutError(mode)
            if elapsed >= i * 0.1:
                i += 1
                angle = 1.32 if mode == "nav" else i * 0.18
                x = -1.95 if mode == "nav" else -1.95 + 0.084 * min(i, 19)
                f = frame(i + 666, x, -0.45, angle, (0.4, -0.8, 1.83))
                if slalom:
                    f = frame(i + 666, -3., -2., np.pi if formation else angle, (.4, -.8, 1.83), boxes=SLALOM_BOXES)
                if mode == "nav":
                    # Restrict this panoramic fixture to the same tilted vertical
                    # field as the rolling-scan test. Exercise the red arc overlay.
                    rays = f.scan() - V.calibration["lidar_to_imu_T"]
                    sine = (rays[:, 2] * np.cos(np.pi / 6) - rays[:, 1] * 0.5) / np.linalg.norm(
                        rays, axis=1
                    )
                    f.points = f.points[(sine > np.sin(-0.125)) & (sine < np.sin(0.9))].copy()
                m = message(f)
                t = m.cloud.header.stamp.sec + m.cloud.header.stamp.nanosec * 1e-9
                if last is not None and not 0.045 < t - last < 0.175:
                    print("INPUT DT", i, round(t - last, 4), time.monotonic() - start)
                last = t
                pub.publish(m)
            executor.spin_once(timeout_sec=0.01)
            if station.preview:
                if slalom:
                    assert len(station.preview[1]) > 700 and not station.drive
                previewed = True
                assert not station.ctrl.token and not outputs
                if guard:
                    # Independent subscriptions can process the next Send
                    # before Station sees it. The guard must still have no
                    # intent until the planner processed that same action.
                    assert guard.lease.xy is None
                    if guard.lease.action <= station.last_op:
                        assert not guard.lease.token
            if station.stage == "导航中":
                assert drive and previewed and station.preview is None
                moving = True
            if phase != station.stage:
                phase = station.stage
                print("TRACE", i, phase, station.msg, sensor.time() - station.stamp)
        print("GUI", mode, ui.returncode, station.stage, station.msg, station.count, flush=True)
        assert ui.returncode == 0
        assert station.count > 10 and station.drive == drive
        if mode == "nav":
            assert previewed
            assert actions == ([("preview", False), ("goal", True)] if drive else [("preview", False)])
            assert station.ctrl.view.clear.any() and not station.ctrl.view.clear.all()
        if drive:
            assert moving and any(x.linear.x or x.linear.y for x in outputs)
            assert outputs[-1] == Twist() and not guard.lease.token
            assert all(not (x.linear.z or x.angular.x or x.angular.y or x.angular.z) for x in outputs)
            print("GUI sink", len(outputs), "Twist · ESC stopped · no angular velocity")
        assert station.count_publishers("/cmd_vel") == 0
    finally:
        if ui.poll() is None:
            ui.kill()
            ui.wait()
        station.pool.shutdown()
        executor.shutdown()
        if guard:
            guard.close()
        station.destroy_node()
        ros.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as d, synthetic_epoch():
        for mode in sys.argv[1:] or ["map", "nav", "sink"]:
            dest = Path(d) / mode
            if mode in ("nav", "sink"):
                make_map(dest)
            elif mode in ("slalom","formation"):
                slalom_map(dest)
            run(mode, ROOT / (".work/rviz-" + mode + ".png"), dest)
