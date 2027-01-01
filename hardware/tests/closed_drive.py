"""Closed-loop synthetic motion using Point-LIO, Station and the guarded Twist sink.

Only the sensor generator and the score calculation see the simulated body.
No simulator truth is sent to the driver, localizer, planner or controller.
"""

from pathlib import Path
import json
import os
import signal
import subprocess
import tempfile
import time
import uuid

import numpy as np
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg
from geometry_msgs.msg import Twist

from bench_clock import synthetic_epoch, sensor
from raw_frontend import raw_process
from room import V
from ros_frames import stamp
from spin_run import Lidar, inertial, state
from test_ros_session import Rig
from real_nav.protocol import packet
from real_nav.model import rz


class Body:
    dt = 0.005
    seconds = 30.0

    def __init__(self, heading):
        self.times = np.arange(int(self.seconds / self.dt) + 1) * self.dt
        # The operator holds the car still, spins it, and stops at 12 s.
        self.poses = np.stack(state(self.times, 0, True), axis=1)
        self.heading = heading
        self.poses[:, 2] += heading - 1.83
        self.rotation = rz(self.heading)[:2, :2]
        self.v = np.zeros(2)
        self.peak = 0.0

    def scan_pose(self, t, derivative, nav):
        assert not derivative and nav
        return tuple(np.interp(t, self.times, axis) for axis in self.poses.T)

    def step(self, i, cmd):
        t = self.times[i]
        if t <= 12.0:
            if cmd != Twist():
                raise AssertionError("output before end of manual scan")
            return inertial(t, True)
        if not (cmd.angular.x == cmd.angular.y == cmd.angular.z == cmd.linear.z == 0.0):
            raise AssertionError("angular or vertical command")
        request = np.array([cmd.linear.x, cmd.linear.y])
        self.peak = max(self.peak, np.linalg.norm(request))
        # Bounded first-order wheel response with a 60 ms time constant.
        delta = (request - self.v) * (self.dt / 0.060)
        dv = delta * min(1.0, 0.52 * self.dt / max(1.0e-10, np.linalg.norm(delta)))
        self.poses[i, :2] = self.poses[i - 1, :2] + self.dt * (self.rotation @ (self.v + 0.5 * dv))
        self.v += dv
        acc = dv / (9.81 * self.dt)
        return 0.0, float(acc[0]), float(acc[1])


def walking_box(t, close):
    x, event = (-0.23, 15.22) if close else (-0.58, 15.55)
    y = -0.74 + 0.72 * np.clip(t - event, -2.2, 2.7)
    return x - 0.16, y - 0.16, x + 0.16, y + 0.16, 0.40


def run(site, case="clear"):
    if case not in ("clear", "crossing", "blind", "lost"):
        raise ValueError(case)
    crossing = case != "clear"
    heading = 1.83 if case == "blind" else 1.83 - np.pi

    def obstacle(t):
        return walking_box(t, case != "crossing")

    if not (
        os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
        and int(os.environ.get("ROS_DOMAIN_ID", -1)) >= 100
    ):
        raise RuntimeError("Use ./real test-sensors --loop")
    with synthetic_epoch(), tempfile.TemporaryFile() as log:
        rig = Rig(Path(site), "nav", True, raw=True)
        assert rig.guard.pub.topic_name.startswith("/ci/unused_")
        assert rig.ros.count_publishers("/cmd_vel") == 0
        body = Body(heading)
        lidar = rig.ros.create_publisher(CustomMsg, "/ci/lidar", 8)
        imu = rig.ros.create_publisher(Imu, "/ci/imu", 200)
        scan = Lidar(True, body.scan_pose, obstacle if crossing else None)
        m = Imu()
        m.header.frame_id = "livox_frame"
        m.linear_acceleration.z = 1.0
        goal = [-0.65, -0.75]
        proc = raw_process(log, 8)
        try:
            deadline = time.monotonic() + 8
            while not (imu.get_subscription_count() and lidar.get_subscription_count()):
                if time.monotonic() > deadline or proc.poll() is not None:
                    raise RuntimeError("no raw subscriptions")
                rig.pump(0.02)
            st = rig.station
            start = sensor.time()
            locked = False
            sent = None
            moved = None
            arrived = None
            min_gap = float("inf")
            tracked_frames = hit_frames = 0
            waiting = None
            resumed = None
            end = None
            outcome = ""
            last = ""
            for i, t in enumerate(body.times[1:], 1):
                while sensor.time() < start + t:
                    rig.pump(0.0003)
                cmd = rig.out[-1] if rig.out else Twist()
                m.angular_velocity.z, m.linear_acceleration.x, m.linear_acceleration.y = body.step(
                    i, cmd
                )
                if crossing and t >= 13.7:
                    x, y, r, b, _ = obstacle(t)
                    p = body.poses[i, :2]
                    gap = np.linalg.norm(p - np.clip(p, [x, y], [r, b])) - 0.3791
                    min_gap = min(min_gap, gap)
                stamp(m.header.stamp, start + t)
                imu.publish(m)
                if i % 20:
                    continue
                cloud = scan(t)
                cloud.timebase = round((start + t - 0.1) * 1e9)
                stamp(cloud.header.stamp, start + t - 0.1)
                lidar.publish(cloud)
                if crossing and t >= 13.8:
                    tracked_frames += bool(st.ctrl.watch.tracks)
                    hit_frames += scan.last_hits > 0
                if (st.stage + " " + st.msg) != last:
                    last = st.stage + " " + st.msg
                    print(round(t, 2), last, len(st.ctrl.watch.tracks), flush=True)
                if t > 13.25 and not locked and st.ctrl.still():
                    assert not rig.out
                    rig.action.publish(packet(rig.session, op="lock"))
                    locked = True
                elif sent is None and st.ctrl.reference is not None and st.output_ready():
                    rig.token = uuid.uuid4().hex
                    rig.action.publish(packet(rig.session, op="goal", token=rig.token, xy=goal))
                    sent = t
                if moved is None and body.peak > 0.0:
                    moved = t
                if moved and st.ctrl.wait_since is not None and waiting is None:
                    waiting = t
                if (
                    waiting
                    and resumed is None
                    and st.ctrl.wait_since is None
                    and np.linalg.norm(st.ctrl.command) > 0.01
                ):
                    resumed = t
                if arrived is None and st.ctrl.note.startswith("已到达"):
                    arrived = t
                if sent and t > sent and st.ctrl.goal is None and end is None:
                    end = t
                    outcome = st.ctrl.note
                if end and t - end > 0.6 and (case != "blind" or t > 17.8):
                    break
                if proc.poll() is not None:
                    raise RuntimeError("Point-LIO stopped")
            if end is None or sent > 13.6:
                raise RuntimeError((st.ctrl.note, st.gate, st.loc.note))
            center = body.poses[i, :2] + [0.0, 0.126]
            score = dict(
                heading_rad=heading,
                outcome=outcome,
                duration_s=round(end - sent, 3),
                received_commands=len(rig.out),
                maximum_speed_mps=float(body.peak),
                nonzero_angular_commands=sum(
                    bool(m.angular.x or m.angular.y or m.angular.z) for m in rig.out
                ),
                goal_error_m=float(np.linalg.norm(center - goal)) if arrived else None,
                final_speed_mps=float(np.linalg.norm(body.v)),
                backend=st.loc.backend,
            )
            if crossing:
                score.update(
                    min_clearance_m=float(min_gap),
                    tracked_frames=tracked_frames,
                    hit_frames=hit_frames,
                    wait_s=round((resumed or end) - waiting, 3) if waiting else None,
                )
            print(case, json.dumps(score, indent=2, ensure_ascii=False), flush=True)
            if (
                score["final_speed_mps"] > 0.003
                or score["nonzero_angular_commands"]
                or any(c != Twist() for c in rig.out[-1:])
                or score["maximum_speed_mps"] > V.max_speed + 0.00001
                or rig.ros.count_publishers("/cmd_vel") != 0
                or min_gap < 0
            ):
                raise AssertionError(score)
            if case == "blind":
                assert (
                    "低处视野不足" in outcome
                    and not moved
                    and not rig.out
                    and st.ctrl.reference is None
                ), score
            elif case == "lost":
                assert moved and waiting and not resumed and "持续受阻" in outcome, score
            else:
                assert moved and arrived and score["goal_error_m"] < 0.065, score
                if crossing:
                    assert waiting and resumed and tracked_frames and hit_frames, score
            return score
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            rig.close()
