"""Real output executable on a UUID sink with a deliberately stalled upstream."""

import json
import os
import signal
import subprocess
import tempfile
import time
import uuid

import pytest
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from real_nav.protocol import ACTION, GATE, INTENT, PANEL, packet, HEARTBEAT
from real_nav.guard import ImuWatch
from ros_frames import stationary_imu
from room import ROOT, V


@pytest.mark.parametrize("missing", ["intent", "panel", "imu"])
def test_independent_output_process(missing):
    if os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or not (
        150 <= int(os.environ.get("ROS_DOMAIN_ID", -1)) <= 193
    ):
        raise RuntimeError("Use ./real test in an isolated local domain")
    session = uuid.uuid4().hex
    token = uuid.uuid4().hex
    sink = "/ci/unused_" + session
    rclpy.init(args=[])
    n = rclpy.create_node("test_command_source")
    action = n.create_publisher(String, ACTION, 5)
    panel = n.create_publisher(String, PANEL, 1)
    intent = n.create_publisher(String, INTENT, 1)
    imu = stationary_imu(n, time.time)
    statuses = []
    commands = []
    n.create_subscription(Twist, sink, lambda v: commands.append((time.monotonic(), v)), 20)
    n.create_subscription(String, GATE, lambda m: statuses.append(json.loads(m.data)), 10)
    log = tempfile.TemporaryFile()
    child = None

    def pump(duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=0.003)

    def send(topic):
        if topic == "panel":
            panel.publish(packet(session, token=token))
        else:
            intent.publish(packet(session, token=token, frame=time.time(), x=0.11, y=-0.05, error=0.0))

    try:
        assert n.count_publishers("/cmd_vel") == 0
        child = subprocess.Popen(
            [
                str(ROOT / "install/sentry_real/lib/sentry_real/real_guard"),
                "--ros-args",
                "-r",
                "/cmd_vel:=" + sink,
                "-r",
                "/livox/imu:=/ci/imu",
                "-p",
                "drive:=true",
                "-p",
                "session:=" + session,
                "-p",
                "vehicle:=" + str(ROOT / "src/sentry_real/config/vehicle.yaml"),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and child.poll() is None:
            pump(0.03)
            if (
                statuses
                and statuses[-1]["session"] == session
                and statuses[-1]["ready"]
                and all(p.get_subscription_count() == 1 for p in (action, panel, intent))
            ):
                break
        else:
            raise AssertionError("guard failed to discover the test source")
        assert n.count_publishers(sink) == 1 and not n.count_publishers("/cmd_vel")
        assert not commands
        action.publish(packet(session, op="goal", token=token))
        pump(0.035)
        for _ in range(6):
            send("panel")
            send("intent")
            pump(0.045)
        assert commands and commands[-1][1].linear.x > 0.0, statuses[-2:]
        # Keep the other two streams active. Measure the first zero delivered
        # by the real output process, including ROS delivery and timer phase.
        begin = time.monotonic()
        if missing == "imu":
            imu.cancel()
        else:
            send(missing)
        first = len(commands)
        limit = {"panel": HEARTBEAT, "intent": V.frame_timeout, "imu": ImuWatch.timeout}[missing]
        while time.monotonic() - begin < limit + 0.24:
            for topic in ("intent", "panel"):
                if missing != topic:
                    send(topic)
            pump(0.045)
        zeros = [t for t, v in commands[first:] if v == Twist()]
        assert zeros and limit - 0.04 <= zeros[0] - begin < limit + 0.135, statuses[-3:]
        assert statuses[-1]["blocked"] == token and not statuses[-1]["token"]
        if missing == "imu":
            imu.reset()
        for _ in range(6):
            send("panel")
            send("intent")
            pump(0.045)
        assert all(v == Twist() for t, v in commands if t >= zeros[0])
        assert all(not (v.linear.z or v.angular.x or v.angular.y or v.angular.z) for _, v in commands)
        assert child.poll() is None and n.count_publishers("/cmd_vel") == 0
        print(
            "guard",
            missing,
            "zero_after_ms",
            round((zeros[0] - begin) * 1000, 1),
            "old_goal_did_not_resume",
        )
    finally:
        if child and child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        log.close()
        n.destroy_node()
        rclpy.shutdown()
