"""Operator preflight. Exercise the installed ROS launch and real RViz executable.

All stimulus is local synthetic sensor data. No motion authority, no driver,
no device addresses, no old controllers, and no ROS graph on the site domain.
"""

from pathlib import Path
import json
import os
import signal
import subprocess
import sys
import tempfile
import time


class ClockJump(RuntimeError):
    pass


def require_isolation():
    if (
        os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or not 150 <= int(os.environ.get("ROS_DOMAIN_ID", -1)) <= 193
    ):
        raise RuntimeError("Run via ./real test-stack")
    if not os.getenv("DISPLAY"):
        raise RuntimeError("A desktop DISPLAY is required")


def launch_test(mode, target):
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription, LaunchService
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch_ros.actions import SetRemap

    path = Path(get_package_share_directory("sentry_real")) / "launch/real.launch.py"
    args = dict(
        mode=mode,
        directory=str(target),
        reports=str(target.parent / "reports"),
        frontend="external_driver",
        drive="false",
        cuda="false",
        lite=os.environ.get("SENTRY_BENCH_LITE", "false"),
    )
    actions = [
        SetRemap(src=a, dst=b)
        for a, b in (
            ("/livox/lidar", "/ci/lidar"),
            ("/livox/imu", "/ci/imu"),
            ("/cmd_vel", "/ci/never"),
            ("/point_lio/backend_frame", "/ci/frames"),
        )
    ]
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)), launch_arguments=args.items()
        )
    )
    runner = LaunchService()
    runner.include_launch_description(LaunchDescription(actions))
    return runner.run()


class Metrics:
    def __init__(self, pid):
        import psutil

        self.parent = psutil.Process(pid)
        self.last = 0.0
        self.samples = []

    def update(self, t):
        import psutil

        if t - self.last < 0.5:
            return
        self.last = t
        samples = {}
        for p in self.parent.children(recursive=True):
            try:
                with p.oneshot():
                    cmd = " ".join(p.cmdline()[:2])
                    kind = next(
                        (k for k in ("pointlio_mapping", "real_station", "rviz2") if k in cmd), None
                    )
                    if not kind:
                        continue
                    cpu = p.cpu_times()
                    samples[kind] = (cpu.user + cpu.system, p.memory_info().rss / (1024 * 1024))
            except psutil.NoSuchProcess:
                continue
        if len(samples) == 3:
            self.samples.append((t, samples))

    def summary(self):
        stable = [s for s in self.samples if s[0] > 4]
        if len(stable) < 3:
            raise RuntimeError("missing launch processes")
        a, b = stable[0], stable[-1]
        result = {}
        for k in a[1]:
            result[k] = dict(
                core_percent=round(100 * (b[1][k][0] - a[1][k][0]) / (b[0] - a[0]), 1),
                sampled_peak_rss_mib=round(max(s[k][1] for _, s in self.samples), 1),
            )
        return result


def scenario(mode, folder):
    import numpy as np
    import rclpy
    from std_msgs.msg import String
    from sensor_msgs.msg import Imu
    from livox_ros_driver2.msg import CustomMsg
    from real_nav.protocol import ACTION, STATUS, packet
    from spin_run import Lidar, inertial
    from ros_frames import stamp

    nav = mode == "nav"
    rclpy.init()
    node = rclpy.create_node("isolated_stack_fixture")
    pub = node.create_publisher(String, ACTION, 5)
    imu = node.create_publisher(Imu, "/ci/imu", 200)
    lidar = node.create_publisher(CustomMsg, "/ci/lidar", 8)
    latest = {}
    ages = []
    stages = []

    def status(m):
        d = json.loads(m.data)
        if d.get("mode") != mode or d["name"] != folder.name:
            return
        assert not d["drive"]
        if d.get("scans", 0) > latest.get("scans", 0) and d["age"] is not None:
            ages.append(d["age"] * 1000)
        if not stages or stages[-1] != d["stage"]:
            stages.append(d["stage"])
            print(mode, d["stage"], d.get("note", ""), d.get("sensors", ""), flush=True)
        latest.update(d)

    node.create_subscription(String, STATUS, status, 1)
    scan = Lidar(nav)
    m = Imu()
    m.header.frame_id = "livox_frame"
    m.linear_acceleration.z = 1.0
    logfile = Path(".work/stack-" + mode + ".log")
    with logfile.open("wb") as log:
        proc = subprocess.Popen(
            [sys.executable, __file__, "--child", mode, str(folder)],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        metrics = Metrics(proc.pid)
        try:
            deadline = time.monotonic() + 15
            while not (
                imu.get_subscription_count()
                and lidar.get_subscription_count()
                and latest
                and pub.get_subscription_count()
            ):
                if proc.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("launch failed, see " + str(logfile))
                rclpy.spin_once(node, timeout_sec=0.02)

            def assert_preview():
                if not all(node.count_publishers(t) == 0 for t in ("/cmd_vel", "/ci/never")):
                    raise RuntimeError("unexpected output publisher")

            assert_preview()
            start = time.monotonic()
            t0 = time.time()
            requested = set()

            def ask(op, **kw):
                if op not in requested:
                    requested.add(op)
                    pub.publish(packet(latest["session"], op=op, **kw))

            for i in range(1, (17 if nav else 24) * 200 + 1):
                t = i * 0.005
                while True:
                    dt = t - (time.monotonic() - start)
                    if dt <= 0:
                        break
                    rclpy.spin_once(node, timeout_sec=min(0.003, dt))
                stamp(m.header.stamp, t0 + t)
                m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y = inertial(
                    t, nav
                )
                imu.publish(m)
                if i % 20:
                    continue
                cloud = scan(t)
                stamp(cloud.header.stamp, t0 + t - 0.1)
                cloud.timebase = round((t0 + t - 0.1) * 1.0e9)
                lidar.publish(cloud)
                metrics.update(t)
                jump = (time.time() - t0) - (time.monotonic() - start)
                if abs(jump) > 0.05:
                    raise ClockJump(f"Host clock jumped {jump:+.3f} s during {mode}")
                if not nav and t > 14:
                    ask("inspect")
                if nav and t > 13.5 and latest.get("still"):
                    if latest.get("locked") is None:
                        ask("lock")
                    else:
                        ask("preview", xy=[-0.65, -0.75])
                if proc.poll() is not None:
                    raise RuntimeError("unexpected shutdown, see " + str(logfile))
            if nav:
                if latest.get("stage") != "路线预览":
                    raise RuntimeError(str(latest))
                ask("cancel")
                end = time.monotonic() + 0.18
                while time.monotonic() < end and latest.get("locked") is not None:
                    rclpy.spin_once(node, timeout_sec=0.01)
                assert latest.get("locked") is None
            else:
                if not latest.get("coverage"):
                    raise RuntimeError("no ground inspection")
                ask("save")
                end = time.monotonic() + 20
                while time.monotonic() < end and not latest.get("saved"):
                    rclpy.spin_once(node, timeout_sec=0.01)
                if not latest.get("saved"):
                    raise RuntimeError(str(latest))
            assert_preview()
            out = dict(
                stages=stages,
                scans=latest["scans"],
                sensors=latest["sensors"],
                age_in_ui_p95_ms=round(float(np.percentile(ages, 95)), 2),
                processes=metrics.summary(),
            )
            print(json.dumps(out, ensure_ascii=False, indent=2))
            return out
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=9)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                    raise
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    require_isolation()
    if len(sys.argv) == 4 and sys.argv[1] == "--child":
        sys.exit(launch_test(sys.argv[2], Path(sys.argv[3])))
    with tempfile.TemporaryDirectory(dir=Path(".work").absolute()) as tmp:
        data = {}
        for mode in ("map", "nav"):
            for attempt in range(3):
                try:
                    data[mode] = scenario(mode, Path(tmp) / "test_room")
                    data[mode]["retries_after_clock_jump"] = attempt
                    break
                except ClockJump as exc:
                    print(str(exc), flush=True)
                    if attempt == 2:
                        raise
        data["lite"] = os.environ.get("SENTRY_BENCH_LITE") == "true"
        from real_nav.report import latest

        notes = latest(Path(tmp) / "reports")
        assert notes[-1]["mode"] == "nav"
        assert "路线预览" in [s["stage"] for s in notes]
        assert not any("session" in s or "token" in s for s in notes)
        folder = Path(".work")
        (folder / ("stack_lite.json" if data["lite"] else "stack.json")).write_text(
            json.dumps(data, ensure_ascii=False, indent=2) + "\n"
        )
