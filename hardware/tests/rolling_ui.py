"""Exercise the native RViz workflow with actual rolling scan input and a local sink.

Only the generator and final assertions see the simulated body. All operator
actions are Qt mouse events. No live driver, vehicle topic or field domain.
"""

import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import numpy as np
from geometry_msgs.msg import Twist
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu

from bench_clock import synthetic_epoch, sensor
from closed_drive import Body
from raw_frontend import raw_process
from room import ROOT, V
from ros_frames import stamp
from spin_run import Lidar, inertial
from test_ros_session import Rig


def workflow(folder, mode):
    nav = mode == "nav"
    rig = Rig(folder, mode, nav, rviz_lite=True, raw=True)
    rig.renew.cancel()
    st = rig.station
    sink = "/ci/unused_" + rig.session
    assert not rig.ros.count_publishers("/cmd_vel")
    assert not nav or rig.guard.pub.topic_name == sink
    imu = rig.ros.create_publisher(Imu, "/ci/imu", 200)
    cloud = rig.ros.create_publisher(CustomMsg, "/ci/lidar", 8)
    body = Body(1.83 - np.pi)
    scanner = Lidar(True, body.scan_pose) if nav else Lidar(False)
    data = Imu()
    data.header.frame_id = "livox_frame"
    data.linear_acceleration.z = 1.0
    log = tempfile.TemporaryFile()
    proc = raw_process(log, 8 if nav else 2)
    ui = None
    try:
        deadline = time.monotonic() + 10
        while not (imu.get_subscription_count() and cloud.get_subscription_count()):
            if time.monotonic() > deadline or proc.poll() is not None:
                raise RuntimeError("Point-LIO did not subscribe")
            rig.pump(0.01)
        # A separate native RViz window supplies both the lease heartbeat
        # and the only operator actions. Never grant authority from the test.
        start = sensor.time()
        ui = subprocess.Popen(
            [
                str(ROOT / "build/sentry_real_rviz/gui_test"),
                str(
                    ROOT
                    / "install/sentry_real_rviz/share/sentry_real_rviz/rviz"
                    / (mode + "_lite.rviz")
                ),
                str(ROOT / ".work" / ("live-" + mode + ".png")),
            ],
            env=dict(
                os.environ,
                SENTRY_SESSION=rig.session,
                SENTRY_TEST_SINK=sink,
                SENTRY_MODE=mode,
                SENTRY_DRIVE="1" if nav else "0",
                SENTRY_TEST_START=str(time.monotonic()),
                QT_QPA_PLATFORM="xcb",
            ),
        )
        stages = []
        target = None
        sent = arrived = end = None
        sampled = ""
        displayed = False
        last_step = 0
        for i, t in enumerate(body.times[1:], 1):
            while sensor.time() < start + t:
                rig.pump(0.0003)
            if ui.poll() is not None and end is None:
                end = t
            if end is not None and t - end > 0.50:
                break
            cmd = rig.out[-1] if rig.out else Twist()
            measurement = body.step(i, cmd) if nav else inertial(t, False)
            last_step = i
            data.angular_velocity.z, data.linear_acceleration.x, data.linear_acceleration.y = (
                measurement
            )
            stamp(data.header.stamp, start + t)
            imu.publish(data)
            if i % 20:
                continue
            msg = scanner(t)
            msg.timebase = round((start + t - 0.10) * 1e9)
            stamp(msg.header.stamp, start + t - 0.10)
            cloud.publish(msg)
            if proc.poll() is not None:
                raise RuntimeError("Point-LIO stopped")
            if not stages or stages[-1][1] != st.stage:
                stages.append([round(t, 2), st.stage, st.msg.replace(str(folder), folder.name)])
                print("rolling UI", mode, *stages[-1], flush=True)
            if t > 12 and "—" not in st.display.sensors():
                sampled = st.display.sensors()
                displayed |= bool(
                    st.pub_grid.get_subscription_count()
                    and st.count_subscribers("/tf")
                    and st.display.scan.get_subscription_count()
                    and st.display.marks.get_subscription_count()
                )
            if nav:
                if st.preview:
                    assert not rig.out and not st.ctrl.token
                    target = st.preview[0].copy()
                if st.ctrl.goal is not None and sent is None:
                    assert target is not None and np.allclose(target, st.ctrl.goal)
                    sent = t
                if st.ctrl.note.startswith("已到达") and arrived is None:
                    arrived = t
        assert (
            ui.poll() == 0 and sampled and displayed and not rig.ros.count_publishers("/cmd_vel")
        ), stages
        score = dict(stages=stages, frames=st.count, sensors=sampled, messages=len(rig.out))
        if nav:
            assert sent and arrived and st.ctrl.reference is None and rig.out[-1] == Twist()
            assert all(not (v.angular.x or v.angular.y or v.angular.z or v.linear.z) for v in rig.out)
            final = body.poses[last_step, :2] + [0.0, 0.126]
            error = np.linalg.norm(final - target)
            score.update(
                goal=target.tolist(),
                duration_s=round(arrived - sent, 2),
                goal_error_m=float(error),
                max_speed_mps=float(body.peak),
                nonzero_angular=0,
                final_speed_mps=float(np.linalg.norm(body.v)),
            )
            assert np.linalg.norm(target - [-0.65, -0.75]) < 0.04 and error < 0.065, score
            assert 0 < body.peak <= V.max_speed + 1.0e-5 and np.linalg.norm(body.v) < 0.003, score
        else:
            assert not rig.out and st.saved and st.coverage and (folder / "manifest.json").is_file()
            score["coverage"] = st.coverage
        return score
    finally:
        for child in (ui, proc):
            if child and child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
        log.close()
        rig.close()


if __name__ == "__main__":
    if not (
        os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
        and 150 <= int(os.environ.get("ROS_DOMAIN_ID", -1)) <= 193
    ):
        raise RuntimeError("Use ./real test-gui --rolling")
    with tempfile.TemporaryDirectory(dir=ROOT / ".work") as d, synthetic_epoch():
        out = Path(d) / "practice"
        scores = {mode: workflow(out, mode) for mode in ("map", "nav")}
        (ROOT / ".work/rolling_ui.json").write_text(
            json.dumps(scores, ensure_ascii=False, indent=2) + "\n"
        )
        print("ROLLING GUI OK", scores["nav"], flush=True)
