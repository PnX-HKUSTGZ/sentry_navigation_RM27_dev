#!/usr/bin/env python3
"""Start exactly one headless frozen world and a new, independent navigation process."""

import argparse
import bisect
import contextlib
import copy
import csv
import datetime as dt
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import secrets
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import time
import traceback

import circuit
import field_trace
from encoder_log import EncoderReader, compare_recorders
from actors import Actor, SCENARIOS, ENTRANCE_TESTS, COURSE_ACTORS, FIELD_ONLY
from challenge import ready_after_spawn
from criteria import vehicle_passed, hold_metrics, shadow_metrics
from dropout import STREAMS, TRANSFER, channels, grade
from priors import names, default_prior
import psutil
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SPEC_FILE = HERE.parent/"baseline/protocol.json"
PROTOCOL = json.loads(SPEC_FILE.read_text())
COURSES = {"baseline": PROTOCOL["route"], **json.loads((HERE/"routes.json").read_text())}
COURSES["manual_patrol"] = [
    ["outbound", 5.35, .12], ["northeast", 8.85, 3.92], ["revisit", 6.6, 1.5],
    ["south", 5.32, -3.05], ["southeast", 6.31, -5.2],
    ["cross", 2.19, -3.51], ["southwest", -.07, -6.19],
    ["west", .06, -4.12], ["return", 2.2, .05], ["home", 0., 0.]]
COURSES["manual_loop"] = [["outbound", 4.7, .05], ["return", 2.5, .35], ["home", 0., 0.]]
COURSES["manual_terrace"] = [["approach", 2.2, 0.], ["climb", 2.2, 3.4], ["upper", 3.9, 3.45],
                             ["descend", 4., 0.], ["home", 0., 0.]]
COURSES["manual_circuit_edge"] = COURSES["manual_terrace"][:-1] + [
    ["south", 5.25, -3.2], ["far", 4.8, -5.25], ["west", 1.85, -3.05], ["home", 0., 0.]]
# Keep the initial edge goal reproducible. It was only 0.32 m from a surveyed
# low obstacle, insufficient for a full stationary spin of this robot.
COURSES["manual_circuit"] = [(["far", 5.3, -5.25] if goal[0] == "far" else goal)
                             for goal in COURSES["manual_circuit_edge"]]
SIM = [str(ROOT/"simulation/sim"), "run", "world:=RMUC2027", "gui:=false", "gimbal_panel:=false",
       "navigation_mode:=minco", "use_ground_truth_odom:=false", "hardware_acceleration:=true"]
monotonic = time.monotonic
stop_signal = None


def simulation_launch(gui=False):
    """Keep the frozen server and sensors, select only the graphics context."""
    env = os.environ.copy()
    wslg = bool(env.get("DISPLAY") and Path("/dev/dxg").exists()
                and Path("/usr/lib/wsl/lib/libd3d12.so").is_file())
    command = SIM.copy()
    if gui:
        command[command.index("gui:=false")] = "gui:=true"
    if wslg:
        env.pop("LIBGL_ALWAYS_SOFTWARE", None)
        env.update(GALLIUM_DRIVER="d3d12", MESA_D3D12_DEFAULT_ADAPTER_NAME="NVIDIA")
        # In the frozen launch file this flag adds --headless-rendering (EGL).
        # WSLg needs desktop GL via XWayland even with the server alone (-s).
        if not gui:
            command[command.index("hardware_acceleration:=true")] = "hardware_acceleration:=false"
    elif not gui:
        env.pop("DISPLAY", None)
        env.pop("WAYLAND_DISPLAY", None)
    return command, env


def cpu_navigation_env():
    env = os.environ.copy()
    env.update(CUDA_VISIBLE_DEVICES="", OPENCV_OPENCL_RUNTIME="disabled")
    for key in ("DISPLAY", "WAYLAND_DISPLAY", "GALLIUM_DRIVER", "MESA_D3D12_DEFAULT_ADAPTER_NAME"):
        env.pop(key, None)
    return env


def request_stop(signum, frame):
    # Keep the observer alive long enough to close the separate process
    # groups. In particular, a SIGTERM must not orphan a running world.
    global stop_signal
    stop_signal = signum


def cancel_queued(signum, frame):
    # No child processes exist yet. Unwind the snapshot context even
    # while blocked in flock, without starting or interrupting a world.
    raise SystemExit(128 + signum)


def check_stop():
    if stop_signal is not None:
        raise InterruptedError(signal.Signals(stop_signal).name)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


OBSERVER_HASHES = {name: digest(HERE/name) for name in
                   ("run.py", "circuit.py", "actors.py", "routes.json", "dropout.py", "criteria.py",
                    "challenge.py", "priors.py", "encoder_log.py")}


def dump(path, obj):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(obj, indent=2, allow_nan=False, ensure_ascii=False)+"\n")
    temp.replace(path)


def seconds(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9


def heading(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def terminate(process, simulator=False):
    if process.poll() is not None:
        return False
    supervised = simulator and os.environ.get("RM27_SIM_VERSION") == "v2"
    try:
        if simulator and not supervised:
            children = psutil.Process(process.pid).children(recursive=True)
            server = next((c for c in children if " ".join(c.cmdline()).startswith("gz sim ")), None)
            if server:
                server.send_signal(signal.SIGINT)
            else:
                process.send_signal(signal.SIGINT)
        else:
            process.send_signal(signal.SIGINT)
        # The frozen v2 wrapper owns the server. Let its normal SIGINT
        # path notify the launch process and handle a stuck EGL shutdown.
        process.wait(timeout=22 if supervised else 18)
        return False
    except (psutil.Error, subprocess.TimeoutExpired):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=6)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        return True


def close(process, simulator=False, forced=None, log=None):
    # gz sim may outlive its shell and the launch supervisor on EGL shutdown.
    # Confine fallback cleanup to our own process group *and* unique partition.
    if forced is None:
        forced = []
    log = log or ("sim.log" if simulator else "subprocess")
    try:
        if terminate(process, simulator):
            forced.append(log)
    finally:
        owned = []
        for proc in psutil.process_iter(["pid"]):
            try:
                if (os.getpgid(proc.pid) == process.pid and
                        proc.environ().get("GZ_PARTITION") == os.environ["GZ_PARTITION"]):
                    owned.append(proc)
            except (ProcessLookupError, psutil.Error):
                continue
        for proc in owned:
            with contextlib.suppress(psutil.Error):
                proc.kill()
        if owned:
            if log not in forced:
                forced.append(log)
            psutil.wait_procs(owned, timeout=3)


class Score:
    """A goal source and passive observer. Truth cannot reach the navigation process."""

    def __init__(self, sim, nav, out, trial):
        self.sim, self.nav = sim, nav
        self.trial, self.out = trial, out
        self.node = rclpy.create_node("sentry_evaluation",
                                      parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.wait_timeout = .04
        if trial.get("pool", {}).get("wait_mode") == "steady":
            from rclpy.clock import Clock, ClockType
            # A finite timeout causes rclpy to construct a fresh ROS timer
            # on every wait-set rebuild. Keep a single 40 ms wakeup for
            # process/deadline checks, independent of the simulation clock.
            self.wakeup = self.node.create_timer(.04, lambda: None, clock=Clock(
                clock_type=ClockType.STEADY_TIME))
            self.wait_timeout = None
        self.client = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")
        self.buffer = Buffer(cache_time=Duration(seconds=80))
        self.listener = TransformListener(self.buffer, self.node)
        self.truth, self.diagnostics, self.commands = [], [], []
        self.saved_diagnostics = 0
        self.resources = []
        self.actor = None
        self.process = psutil.Process(nav.pid)
        self.last_sample = monotonic()
        self.process.cpu_percent()
        self.node.create_subscription(Odometry, "/ground_truth/odometry", self.score_pose,
                                      qos_profile_sensor_data)
        self.node.create_subscription(String, "/sentry/status", self.status, 100)
        self.node.create_subscription(Twist, "/cmd_vel", self.command, 10)
        self.odom_stamps = []
        self.node.create_subscription(Odometry, "/odometry", self.odom_sample, 100)
        self.joints = []
        self.encoder_log = None
        self.recorder = EncoderReader(out/"observer.native") if trial.get("joint_recorder") == "native" else None
        if trial["cad"] and not self.recorder:
            # The independent observer may spend several milliseconds
            # processing TF or a fleet. A five-message queue can then lose
            # a whole 1 kHz burst. Retain the publisher's best-effort QoS.
            encoder_qos = copy.copy(qos_profile_sensor_data)
            encoder_qos.depth = 400
            self.node.create_subscription(JointState, "/joint_states", self.joint, encoder_qos)
            if trial["encoder_only"] or trial.get("sensor_profile") or (
                    trial["drop"] and "joints" in channels(trial["drop"][0])):
                # CAD-only trials retain the original 1 kHz samples without
                # recording point clouds. Keep the same passive channel
                # alongside a full journal during a joint relay fault.
                self.encoder_log = bytearray(b"RM27ENC1")

    def score_pose(self, msg):
        # Only the observer transforms truth. Goals, TF and node configuration
        # always use the native SLAM frame, even for the cold start.
        origin = self.trial.get("scoring_origin")
        if origin:
            pose = msg.pose.pose
            p, q = pose.position, pose.orientation
            x, y = p.x-origin["x"], p.y-origin["y"]
            c, s = math.cos(origin["yaw"]), math.sin(origin["yaw"])
            p.x, p.y, p.z = c*x+s*y, -s*x+c*y, p.z-origin["z"]
            c, s = math.cos(origin["yaw"]/2), math.sin(origin["yaw"]/2)
            q.x, q.y, q.z, q.w = c*q.x+s*q.y, c*q.y-s*q.x, c*q.z-s*q.w, c*q.w+s*q.z
        self.truth.append(msg)

    def odom_sample(self, msg):
        stamp = seconds(msg)
        if (msg.header.frame_id == "odom" and msg.child_frame_id == "base_footprint" and
                (not self.odom_stamps or stamp > self.odom_stamps[-1])):
            self.odom_stamps.append(stamp)

    def joint(self, msg):
        t = seconds(msg)
        due = not self.joints or t-self.joints[-1][0] >= .0039
        if not due and self.encoder_log is None:
            return
        try:
            i = msg.name.index("gimbal_yaw_joint")
            j = msg.name.index("gimbal_roll_joint")
            if due:
                self.joints.append((t, msg.position[i], msg.position[j]))
            if self.encoder_log is not None:
                if len(self.encoder_log) >= 32*1024**2:
                    raise RuntimeError("Independent encoder log budget exhausted")
                self.encoder_log.extend(struct.pack("<5d", t, msg.position[i], msg.position[j],
                                                    msg.velocity[i], msg.velocity[j]))
        except (ValueError, IndexError):
            return

    def geometry_sample(self, stamp, q):
        """Independent measurements for offline clearance scoring only."""
        k = bisect.bisect_left(self.joints, (stamp,))
        nearest = min(self.joints[max(0,k-1):k+1], default=None, key=lambda a: abs(a[0]-stamp))
        result = [q.x,q.y,q.z,q.w]
        if nearest and abs(nearest[0]-stamp) <= .015:
            return result+[nearest[1],nearest[2],nearest[0]-stamp]
        return result+[None]*3

    def now(self):
        return self.node.get_clock().now().nanoseconds*1e-9

    def status(self, msg):
        self.diagnostics.append(json.loads(msg.data))

    def command(self, m):
        self.commands.append((self.now(), m.linear.x, m.linear.y, m.angular.z))

    def wait(self, predicate, deadline):
        while not predicate():
            check_stop()
            if self.sim.poll() is not None or self.nav.poll() is not None:
                raise RuntimeError(f"process exited sim={self.sim.poll()} nav={self.nav.poll()}")
            wall = monotonic()
            if wall >= deadline:
                return False
            if wall-self.last_sample >= 1.:
                self.resources.append([self.now(), self.process.cpu_percent(),
                                       self.process.memory_info().rss/2**20])
                self.last_sample = wall
            rclpy.spin_once(self.node, timeout_sec=self.wait_timeout)
        return True

    def startup(self, start):
        def ready():
            return (self.now() > 0 and len(self.truth) >= 25 and self.client.server_is_ready()
                    and self.diagnostics and self.diagnostics[-1]["trusted"]
                    and self.buffer.can_transform("map", "base_footprint", rclpy.time.Time()))
        deadline = start+PROTOCOL["startup_wall_s"]
        if not self.wait(ready, deadline):
            raise TimeoutError("initial localization: "+str(self.diagnostics[-1:]))
        first = self.diagnostics[-1]
        begin = self.now()
        if not self.wait(lambda: ready() and self.now() >= begin+1., deadline):
            raise TimeoutError("startup hold")
        inputs = sorted(name for name, _ in
                        self.node.get_subscriber_names_and_types_by_node("sentry_navigation", "/"))
        self.trial["subscriptions"] = inputs
        if self.trial.get("drive_delay_ms"):
            link_inputs = sorted(name for name, _ in
                self.node.get_subscriber_names_and_types_by_node("sentry_drive_delay", "/"))
            self.trial["drive_subscriptions"] = link_inputs
            if set(link_inputs)-{"/parameter_events"} != {"/clock", "/transfer/drive"}:
                raise RuntimeError("unexpected drive delay inputs "+str(link_inputs))
        sensors = {"/clock", "/joint_states", "/livox/imu", "/sim/gimbal/state", "/velodyne_points"}
        if self.trial.get("sensor_profile"):
            sensors = (sensors - TRANSFER.keys()) | set(TRANSFER.values())
            relay_inputs = sorted(name for name, _ in
                self.node.get_subscriber_names_and_types_by_node("sentry_sensor_fixture", "/"))
            if set(relay_inputs) - {"/parameter_events"} != set(TRANSFER) | {"/clock"}:
                raise RuntimeError("unexpected sensor fixture inputs "+str(relay_inputs))
            self.trial["sensor_subscriptions"] = relay_inputs
        if self.trial.get("drop") or self.trial.get("boot_shadow"):
            shadow = bool(self.trial.get("boot_shadow"))
            relay_expected = {"/clock", "/sentry/status"}
            if shadow:
                relay_expected.add("/joint_states")
            for source, relay in channels("lidar" if shadow else self.trial["drop"][0]).values():
                if self.trial.get("sensor_profile"):
                    source = TRANSFER.get(source, source)
                sensors.remove(source)
                sensors.add(relay)
                relay_expected.add(source)
            relay_inputs = sorted(name for name, _ in
                self.node.get_subscriber_names_and_types_by_node("startup_shadow" if shadow else "transport_loss", "/"))
            if set(relay_inputs)-{"/parameter_events"} != relay_expected:
                raise RuntimeError("unexpected relay inputs "+str(relay_inputs))
            self.trial["relay_subscriptions"] = relay_inputs
        if set(inputs)-{"/parameter_events"} != sensors:
            raise RuntimeError("unexpected navigation inputs "+str(inputs))
        stationary = [math.hypot(vx, vy) for _, vx, vy, _ in self.commands]
        startup = self.position_error(first)
        if any(v > 1.e-6 for v in stationary):
            raise RuntimeError("translation command during stationary initialization")
        self.trial.update(ready_wall_s=monotonic()-start, initial=first,
                          initial_error=startup, prestart_max_cmd_mps=max(stationary, default=None))
        self.resources.clear()
        self.first_cpu = self.process.cpu_times()
        self.cpu_start = self.now()
        print("READY", self.trial["ready_wall_s"], first["pose"], flush=True)

    def position_error(self, reading):
        # Retrospective score only. The request generator never uses the result.
        pose = reading["pose"]
        msg = min(self.truth, key=lambda m: abs(seconds(m)-reading["t"]))
        ref = msg.pose.pose
        return dict(dt_s=seconds(msg)-reading["t"],
                    xy_m=math.dist(pose[:2], [ref.position.x, ref.position.y]),
                    z_m=pose[2]-ref.position.z,
                    yaw_deg=math.degrees(math.remainder(pose[3]-heading(ref.orientation), 2*math.pi)))

    def measure(self, name, records, x, y, until, writer):
        if self.recorder:
            self.recorder.read_into(self.joints)
        path, peak, errors, angles, heights = [], [], [], [], []
        live_errors = []
        for msg in records:
            p, v = msg.pose.pose.position, msg.twist.twist.linear
            xy = (p.x, p.y)
            speed = math.hypot(v.x, v.y)
            stamp = seconds(msg)
            if stamp >= until-PROTOCOL["stop_window_s"]:
                peak.append(speed)
            path.append(xy)
            angle = heading(msg.pose.pose.orientation)
            try:
                tf = self.buffer.lookup_transform("map", "base_footprint",
                                                  rclpy.time.Time.from_msg(msg.header.stamp)).transform
                e = math.dist((tf.translation.x, tf.translation.y), xy)
                dz = tf.translation.z-p.z
                da = math.remainder(heading(tf.rotation)-angle, 2*math.pi)
                errors.append(e)
                heights.append(dz)
                angles.append(da)
            except TransformException:
                e = dz = da = None
            # Preserve the baseline retrospective TF score. tf2 can also
            # interpolate straight through a long outage. Separately require
            # that a real navigation broadcast brackets the scored stamp.
            k = bisect.bisect_left(self.odom_stamps, stamp)
            live = e is not None and k < len(self.odom_stamps) and (
                self.odom_stamps[k] == stamp or
                (k > 0 and self.odom_stamps[k] - self.odom_stamps[k-1] <= .060))
            if live:
                live_errors.append(e)
            sample = [name, stamp, *xy, p.z, angle, speed, e, dz, da, msg.twist.twist.angular.z, int(live)]
            if self.trial["cad"]:
                sample.extend(self.geometry_sample(stamp, msg.pose.pose.orientation))
            writer.writerow(sample)
        return dict(path_m=sum(map(math.dist, path, path[1:])), endpoint_m=math.dist(path[-1], (x, y)),
                    final_position=path[-1], stop_peak_mps=max(peak, default=None), stop_n=len(peak),
                    truth_n=len(path), tf_n=len(errors), tf_xy_sq_m2=sum(e*e for e in errors),
                    live_n=len(live_errors), live_xy_sq_m2=sum(e*e for e in live_errors),
                    live_xy_max_m=max(live_errors, default=None),
                    tf_z_sq_m2=sum(z*z for z in heights), tf_yaw_sq_rad2=sum(a*a for a in angles),
                    tf_xy_max_m=max(errors, default=None))

    def mobility(self, start, finish):
        cruise = [d for d in self.diagnostics if start <= d["t"] <= finish and
                  d["phase"] == "DRIVE" and d["left"] > 1.15 and
                  math.hypot(*d["cmd"][:2]) > .15]
        requests = sum(abs(d["cmd"][2]) > .6 for d in cruise)
        spinning = sum(abs(d.get("chassis_wz", 0)) > .6 and
                       d["cmd"][2]*d["chassis_wz"] > 0 for d in cruise)
        crossing = [d for d in self.diagnostics if start <= d["t"] <= finish and
                    d["phase"] == "CROSS"]
        gates = []
        for gate in sorted(set(d["gate"] for d in crossing)):
            rows = [d for d in crossing if d["gate"] == gate]
            moving = [d for d in rows if math.hypot(*d["cmd"][:2]) > .001]
            before = [d for d in self.diagnostics if start <= d["t"] < rows[0]["t"] and
                      d["gate"] == gate and d["phase"] == "FOLD"]
            after = [d for d in self.diagnostics if rows[-1]["t"] < d["t"] <= finish and
                     d["gate"] == gate and d["phase"] == "RAISE"]
            gates.append(dict(gate=gate, samples=len(rows),
                              through=circuit.through(rows[0].get("gate_along", 0),
                                                      rows[-1].get("gate_along", 0),
                                                      self.trial["map"]["gates"][gate]["length"]),
                              axis_fallback=any(d.get("axis_fallback") for d in rows),
                              received_fold=bool(before and not rows[0]["ack_up"] and
                                                 rows[0]["ack"] >= before[0]["t"]-.02),
                              locked_in_motion=bool(moving and all(d["locked"] for d in moving)),
                              raised=any(d["ack_up"] and d["upright"] for d in after),
                              max_lateral_m=max(abs(d["lateral"]) for d in rows),
                              min_margin_m=min(d.get("clearance", 0) for d in rows),
                              max_yaw_error=max(abs(math.remainder(d["target_yaw"]-d["pose"][3], 2*math.pi))
                                                for d in rows if "pose" in d)))
        return dict(cruise=len(cruise), spin_commanded=requests, spin_observed=spinning,
                    passages=gates)

    def relocalize(self, label):
        """Request a fresh scan match at rest, carrying only the last estimate."""
        client = self.node.create_client(Trigger, "/sentry/relocalize")
        try:
            if not self.wait(client.service_is_ready, monotonic()+5):
                raise TimeoutError("relocalization service")
            # An action result can precede the last parking correction on
            # the delayed driver topic. The opt-in stationary trial records
            # this wait separately, using commands and sensors only.
            stationary = self.trial.get("stationary_recovery", False)
            ready = self.now()
            if stationary:
                brake = self.node.create_client(Trigger, "/sentry/prepare_relocalization")
                deadline = monotonic()+5
                try:
                    if not self.wait(brake.service_is_ready, deadline):
                        raise TimeoutError("pre-relocalization service")
                    while True:
                        attempt = self.now()
                        sent = len(self.commands)
                        response = brake.call_async(Trigger.Request())
                        if not self.wait(response.done, deadline):
                            raise TimeoutError("pre-relocalization request")
                        if response.result().success:
                            break
                        if response.result().message == "busy" or not self.wait(
                                lambda: self.now()-attempt >= .1, deadline):
                            raise RuntimeError("pre-relocalization " + response.result().message)
                finally:
                    self.node.destroy_client(brake)

                def quiet():
                    last = self.diagnostics[-1]
                    now = self.now()
                    if (now-attempt < .12 or len(self.commands) == sent or
                            any(self.commands[-1][1:]) or last["t"] < attempt):
                        return False
                    for t, x, y, w in reversed(self.commands):
                        if t < now-.12:
                            break
                        if abs(x)+abs(y)+abs(w)>1.e-6:
                            return False
                    return (last["trusted"] and
                            last["phase"] == "IDLE" and
                            -.02 <= now-last["t"] < .15 and
                            math.hypot(*last.get("velocity", (math.inf,))) < .09 and
                            abs(last.get("chassis_wz", math.inf)) < .09 and
                            not any(last["cmd"]))
                if not self.wait(quiet, deadline):
                    raise TimeoutError("pre-relocalization braking")
            count = self.diagnostics[-1]["acquired"]
            fixes = self.diagnostics[-1].get("anchored_fixes", 0)
            begin = self.now()
            response = client.call_async(Trigger.Request())
            if not self.wait(response.done, monotonic()+5) or not response.result().success:
                raise RuntimeError("relocalization request failed")
            def done():
                last = self.diagnostics[-1]
                return (last["trusted"] and last["acquired"] > count and
                        (not stationary or last["upright"]))
            if not self.wait(done, monotonic()+35):
                raise TimeoutError("relocalization")
            first = self.diagnostics[-1]
            if not self.wait(lambda: done() and self.now()-first["t"] >= .42, monotonic()+8):
                raise TimeoutError("relocalization verification")
            speeds = [math.hypot(vx, vy) for t, vx, vy, _ in self.commands if t >= begin]
            event = dict(after=label, time_s=first["t"]-begin, attempts=first["acquired"]-count,
                         max_linear_cmd=max(speeds, default=0.), **self.position_error(first))
            if stationary:
                event.update(preparation_s=begin-ready,
                             anchored=first.get("anchored_fixes", 0)>fixes)
            self.trial.setdefault("recovery", []).append(event)
            if event["max_linear_cmd"] > 1.e-6:
                raise RuntimeError("translation during relocalization")
        finally:
            self.node.destroy_client(client)

    def cancel_passage(self, request, goal, done, deadline, start):
        narrow = self.trial["cancel_in_gap"]
        def crossing():
            d = self.diagnostics[-1]
            if narrow:
                return d["phase"] == "NARROW" and d["upright"] and .32 < d["left"] < .50
            return d["phase"] == "CROSS" and d["locked"] and abs(d.get("gate_along", 100)) < .16
        if not self.wait(lambda: done.done() or crossing() or self.now()-start >= PROTOCOL["leg_sim_s"],
                         deadline) or not crossing():
            return goal, done
        entry = self.diagnostics[-1]
        reply = goal.cancel_goal_async()
        if not self.wait(lambda: reply.done() and done.done(), min(deadline, monotonic()+6)):
            raise TimeoutError("cancellation handshake")
        if not reply.result().goals_canceling or done.result().status != 5:
            raise RuntimeError("goal was not canceled")
        when = self.now()
        if not self.wait(lambda: self.now() > when+.85, min(deadline, monotonic()+8)):
            raise TimeoutError("cancellation hold")
        hold = [r for r in self.diagnostics if when+.06 < r["t"] <= self.now()]
        cmd = [math.hypot(x, y)+abs(w) for t, x, y, w in self.commands if t > when+.06]
        event = dict(phase=entry["phase"], gate=entry["gate"], along=entry.get("gate_along"),
                     remaining=entry["left"], stop_samples=len(hold),
                     zero_cmd=max(cmd, default=0.) < 1.e-6 and
                              all(max(map(abs, d["cmd"])) < 1.e-6 for d in hold))
        if narrow:
            event["stayed_upright"] = all(d["phase"] == "NARROW" and not d["spinning"]
                                          and abs(d["roll"]-math.pi/2) < .025 for d in hold)
            secured = event["stayed_upright"] and bool(hold and hold[-1]["upright"])
        else:
            event["stayed_folded"] = all(d["gate"] == entry["gate"] and not d["spinning"]
                                         and not d["upright"] and not d["ack_up"] for d in hold)
            event["locked_at_restart"] = bool(hold and hold[-1]["locked"])
            secured = event["stayed_folded"] and event["locked_at_restart"]
        event["secured"] = secured
        self.trial["interruption"] = event
        if not event["zero_cmd"] or not secured or len(hold) < 5:
            raise RuntimeError("interrupted passage interlock")
        request.pose.header.stamp = self.node.get_clock().now().to_msg()
        confirmation = self.client.send_goal_async(request)
        if not self.wait(confirmation.done, min(deadline, monotonic()+10)):
            raise TimeoutError("resumption handshake")
        goal = confirmation.result()
        if not goal.accepted:
            raise RuntimeError("resumption rejected")
        return goal, goal.get_result_async()

    def target(self, target, writer):
        name, x, y = target[:3]
        yaw = float(target[3]) if len(target) > 3 else 0.
        request = NavigateToPose.Goal()
        request.pose.header.frame_id = "map"
        request.pose.header.stamp = self.node.get_clock().now().to_msg()
        request.pose.pose.position.x, request.pose.pose.position.y = float(x), float(y)
        request.pose.pose.orientation.w = math.cos(yaw/2)
        request.pose.pose.orientation.z = math.sin(yaw/2)
        start = self.now()
        if self.actor:
            self.actor.begin(start)
        wall = monotonic()
        first = len(self.truth)-1
        # In the explicit burst tests a waypoint can become due while
        # the previous stop is still safe but the pose has just expired.
        # Queue *before* dispatch. Keep the original sim/wall budgets and
        # never replay a request that has already reached the server.
        sent = None
        if (self.trial.get("real_trace") in ("moving", "handoff") and
                not field_trace.ready_for_goal(self.diagnostics, start)):
            pause = self.trial.get("field_pause")
            if pause is not None and "queued" not in pause:
                pause["queued"] = start
            def releasable():
                now = self.now()
                return (now-start >= PROTOCOL["leg_sim_s"] or
                        field_trace.ready_for_goal(self.diagnostics, now, waiting_since=start))
            if (not self.wait(releasable, wall+PROTOCOL["leg_wall_s"]) or
                    self.now()-start >= PROTOCOL["leg_sim_s"]):
                return dict(name=name, status="TIMEOUT", reason="GOAL_WAIT_FOR_POSE", passed=False,
                            start=start, finish=self.now(), sim_s=self.now()-start, wall_s=monotonic()-wall)
            sent = self.now()
            request.pose.header.stamp = self.node.get_clock().now().to_msg()
            if pause is not None and pause.get("queued") == start:
                pause.update(end=sent, sent=sent)
        confirmation = self.client.send_goal_async(request)
        ack_deadline = wall+10 if sent is None else min(monotonic()+10, wall+PROTOCOL["leg_wall_s"])
        if not self.wait(confirmation.done, ack_deadline):
            raise TimeoutError("acknowledgement")
        goal = confirmation.result()
        if not goal.accepted:
            return dict(name=name, status="REJECTED", passed=False)
        done = goal.get_result_async()
        if self.interrupt_pending():
            goal, done = self.cancel_passage(request, goal, done, wall+PROTOCOL["leg_wall_s"], start)
        self.wait(lambda: done.done() or self.now()-start >= PROTOCOL["leg_sim_s"],
                  wall+PROTOCOL["leg_wall_s"])
        finish, wall_s = self.now(), monotonic()-wall
        state = "TIMEOUT"
        why = ""
        if done.done():
            answer = done.result()
            state = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}.get(answer.status, "UNKNOWN")
            why = answer.result.error_msg
        else:
            goal.cancel_goal_async()
            self.wait(done.done, monotonic()+5)
        until = self.now()+PROTOCOL["settle_sim_s"]
        if not self.wait(lambda: self.now() >= until, monotonic()+12):
            raise TimeoutError("settling window")
        scores = self.measure(name, self.truth[first:], x, y, until, writer)
        if sent is not None:
            scores.update(sent=sent, queued_s=sent-start)
        final_yaw = heading(self.truth[-1].pose.pose.orientation)
        scores["goal_yaw_rad"] = yaw
        scores["endpoint_yaw_deg"] = abs(math.degrees(math.remainder(final_yaw-yaw, 2*math.pi)))
        scores.update(self.mobility(start, finish))
        ok = (state == "SUCCEEDED" and scores["endpoint_m"] <= PROTOCOL["max_error_m"]
              and scores["stop_n"] >= 10 and scores["stop_peak_mps"] < PROTOCOL["stop_below_mps"])
        if self.actor and self.trial["actor"] not in COURSE_ACTORS:
            scores["actor"] = self.actor.measure(start, until)
            scores["avoidance_passed"] = vehicle_passed(scores["actor"])
        return dict(name=name, status=state, reason=why, passed=ok, start=start, finish=finish,
                    sim_s=finish-start, wall_s=wall_s, **scores)

    def execute(self, start, launch, fixture):
        self.startup(start)
        if fixture:
            self.actor = Actor(self, launch, fixture)
            created, deadline = self.now(), monotonic()+20
            if not self.wait(self.actor.ready, deadline):
                raise TimeoutError("vehicle odometry")
            # Gazebo may pause scans while adding meshes. Check sensor health
            # before starting both clocks. Never retry a dispatched action.
            if self.trial.get("sensor_profile"):
                ready_at = self.now()
                if not self.wait(lambda: self.diagnostics and ready_after_spawn(
                        self.diagnostics[-1], created, self.now()), deadline):
                    raise TimeoutError("sensor recovery after vehicle spawn")
                self.trial["actor_sensor_wait_s"] = self.now()-ready_at
            # A short encounter can finish before the first qualified
            # one-second tracking interval after t=10. Start both action
            # clocks together after warmup, never extend a dispatched leg.
            if self.trial.get("field_warmup"):
                if not self.wait(lambda: self.now() >= 10. and self.diagnostics and ready_after_spawn(
                        self.diagnostics[-1], created, self.now()), monotonic()+40):
                    raise TimeoutError("no trusted pose after field warmup")
                self.trial["field_ready_s"] = self.now()
        with (self.out/"trace.csv").open("w") as f:
            rows = csv.writer(f)
            fields = ["leg", "ros_s", "x_m", "y_m", "z_m", "yaw", "speed", "xy_error",
                      "z_error", "yaw_error", "wz", "live"]
            if self.trial["cad"]:
                fields += ["qx", "qy", "qz", "qw", "joint_yaw", "joint_roll", "joint_dt"]
            rows.writerow(fields)
            for target in self.trial["route"]:
                check_stop()
                try:
                    leg = self.target(target, rows)
                except Exception as exc:
                    self.trial["legs"].append(dict(name=target[0], status="INTERRUPTED" if
                        isinstance(exc, InterruptedError) else "ERROR", reason=str(exc), passed=False))
                    raise
                f.flush()
                self.trial["legs"].append(leg)
                self.save()
                print(json.dumps(leg), flush=True)
                if self.trial["course"] == "six_gate":
                    size = len(COURSES["six_gate"])-1
                    count = len(self.trial["legs"])-1
                    if not leg["passed"]:
                        break
                    if count and count % size == 0:
                        summary = circuit.summarize(self.trial["legs"], size)[-1]
                        print("LAP", json.dumps(summary), flush=True)
                        if not summary["passed"]:
                            break
                if leg["status"] != "SUCCEEDED":
                    break
                if (self.trial.get("real_trace") == "handoff" and
                        not self.trial.get("field_pause") and self.now() >= 42.):
                    # A fixed operator schedule separate from the health
                    # gate in target(). Neither uses the scoring pose.
                    begin = self.now()
                    if begin >= 58.:
                        raise RuntimeError("missed the pre-handoff stop")
                    self.trial["field_pause"] = dict(begin=begin, after=leg["name"])
                    if not self.wait(lambda: self.now() >= 61., monotonic()+100):
                        raise TimeoutError("scheduled handoff")
                station = self.trial["course"] in ("mirror_west", "mirror_east")
                if (self.trial.get("real_trace") == "blocked" and
                        not self.trial.get("field_pause") and
                        (leg["name"] == "station" if station else self.now() >= 30.)):
                    # The recorded stall coincided with MPC=BLOCKED. Use an
                    # idle interval between goals as a stationary proxy.
                    # No access to a scored pose or extension of any action.
                    begin = self.now()
                    if begin >= 58.:
                        raise RuntimeError("missed the pre-burst stop")
                    self.trial["field_pause"] = dict(begin=begin, after=leg["name"])
                    # A dedicated mirror stop has no travelling action
                    # pending. Fail it after ten extra simulated seconds
                    # of observation so a permanent ambiguity cannot fill
                    # the sensor journal with identical untrusted scans.
                    if (not self.wait(lambda: (self.now() >= 72. and self.diagnostics[-1]["trusted"])
                                      or (station and self.now() >= 82.), monotonic()+120)
                            or not self.diagnostics[-1]["trusted"]):
                        raise TimeoutError("no trusted state after the onboard burst")
                    self.trial["field_pause"]["end"] = self.now()
                if self.trial["relocalize"]:
                    self.relocalize(leg["name"])
        if self.actor and fixture in COURSE_ACTORS:
            first = self.trial["legs"][0].get("start")
            if first is not None:
                self.trial["actor_result"] = self.actor.measure(first, self.now())
                self.trial["avoidance_passed"] = vehicle_passed(self.trial["actor_result"])
                print("FLEET", json.dumps(self.trial["actor_result"]), flush=True)
        if self.interrupt_pending():
            raise RuntimeError("no passage interruption was exercised")
        if self.trial.get("hold_seconds") and len(self.trial["legs"]) == len(self.trial["route"]):
            if self.trial["legs"][-1]["passed"]:
                self.hold_final_pose()
        if self.trial.get("drop"):
            path = self.out/"drop.json"
            record = json.loads(path.read_text()) if path.exists() else {}
            score = grade(record, self.diagnostics, self.commands)
            self.trial["drop_result"] = dict(**record, **score)
            print("TRANSPORT", json.dumps(self.trial["drop_result"]), flush=True)
            if not score["ok"]:
                raise RuntimeError("transport loss: hold or recovery failed")
        if self.trial.get("survey"):
            client = self.node.create_client(Trigger, "/sentry/save_map")
            response = client.call_async(Trigger.Request())
            if not self.wait(response.done, monotonic()+6):
                raise TimeoutError("survey close timeout")
            result = response.result()
            self.trial["survey_result"] = result.message
            if not result.success:
                raise RuntimeError(result.message)
            path = self.out/"survey"/"observations.bin"
            self.trial["observations"] = digest(path)
            dump(path.with_name("source.json"), dict(prior=self.trial["terrain"],
                                                     observations=self.trial["observations"]))
            print(result.message, path, flush=True)

    def hold_final_pose(self):
        # Do not extend the underlying protocol's scoring window. Leave
        # the navigator alone after completion and independently measure
        # whether the vehicle actually remains parked.
        duration = self.trial["hold_seconds"]
        first = len(self.truth)-1
        start = seconds(self.truth[first])
        if not self.wait(lambda: seconds(self.truth[-1])-start >= duration,
                         monotonic()+max(15.,6.*duration)):
            raise TimeoutError("post-arrival observation")
        rows = []
        for msg in self.truth[first:]:
            p,v = msg.pose.pose.position, msg.twist.twist.linear
            rows.append((seconds(msg),p.x,p.y,heading(msg.pose.pose.orientation),math.hypot(v.x,v.y)))
        path = self.out/"hold.csv"
        with path.open("w") as stream:
            writer = csv.writer(stream)
            writer.writerow(("ros_s","x_m","y_m","yaw","speed"))
            writer.writerows(rows)
        result = hold_metrics(rows,self.trial["route"][-1],duration,PROTOCOL)
        self.trial["hold_result"] = dict(result,trace=digest(path))
        print("HOLD", json.dumps(result),flush=True)

    def interrupt_pending(self):
        trial = self.trial
        return (trial["cancel_in_gate"] or trial["cancel_in_gap"]) and not trial.get("interruption")

    def save(self, final=False):
        self.trial.update(resources=self.resources)
        if final and self.trial.get("stationary_recovery") and self.truth:
            # The normal per-leg trace ends before the manual restart.
            # Keep a small, observer-only reference for offline replay.
            # No consumer in the live estimator or command source.
            path = self.out/"station_score.bin"
            with path.open("wb") as stream:
                stream.write(b"RM27REF1")
                prior = -1.
                for msg in self.truth:
                    t = seconds(msg)
                    if t <= prior:
                        continue
                    p = msg.pose.pose.position
                    stream.write(struct.pack("<5d", t, p.x, p.y, p.z, heading(msg.pose.pose.orientation)))
                    prior = t
            self.trial["station_score"] = digest(path)
        if hasattr(self, "cpu_start") and self.now() > self.cpu_start:
            with contextlib.suppress(psutil.Error):
                used = self.process.cpu_times()
                self.trial["cpu_s_per_sim_s"] = ((used.user-self.first_cpu.user) +
                                                (used.system-self.first_cpu.system))/(self.now()-self.cpu_start)
        self.trial["command_samples"] = len(self.commands)
        temp = self.out/"status.tmp"
        status = self.out/"status.jsonl"
        # Diagnostics are immutable observations. Serialize only new rows
        # during a batch checkpoint; seal the entire stream atomically at
        # the end. This avoids repeatedly pausing the action client.
        incremental = bool(self.trial.get("pool") and not final)
        start = self.saved_diagnostics if incremental else 0
        with (status if incremental else temp).open("a" if start else "w") as f:
            for d in self.diagnostics[start:]:
                print(json.dumps(d, separators=(",", ":")), file=f)
        self.saved_diagnostics = len(self.diagnostics)
        if not incremental:
            temp.replace(status)
        dump(self.out/"trial.json", self.trial)


def verify_map(folder):
    sys.path.insert(0, str(ROOT/"tools"))
    from terrain import sha
    m = json.loads((folder/"terrain.json").read_text())
    if m["mode"] == "slam":
        if m.get("sources") or m["builder"] != sha(ROOT/"tools/slam_export.py"):
            raise RuntimeError("invalid manual map or changed SLAM exporter")
    elif m["builder"] != sha(ROOT/"tools/terrain.py"):
        raise RuntimeError("terrain builder changed, use tools/nav build")
    if m["mode"] == "adapted":
        builders = {"fusion_builder": "adapt.py", "foreground_builder": "background.py",
                    "registration_builder": "registration.py", "observations_reader": "observations.py"}
        for key, script in builders.items():
            if m.get(key) != sha(ROOT/"tools"/script):
                raise RuntimeError(f"{script} changed, use tools/nav adapt")
        if not any((ROOT/".work"/prior/"terrain.json").is_file() and
                   m.get("prior") == sha(ROOT/".work"/prior/"terrain.json")
                   for prior in ("coarse", "drawing")):
            raise RuntimeError("prior changed, use tools/nav adapt")
    if m["mode"] == "coarse" and "drawing_builder" in m and (
            m["drawing_builder"] != sha(ROOT/"tools/drawing.py") or
            m["drawing_source"] != sha(ROOT/".work/coarse/terrain.json")):
        raise RuntimeError("drawing changed, use tools/nav drawing")
    for name, expected in m["assets"].items():
        if sha(folder/name) != expected:
            raise RuntimeError(f"bad map cache {name}")
    for name, expected in m["sources"].items():
        field = "map" if name.endswith((".pgm", ".yaml")) else "pcd"
        if sha(Path(os.environ["RM27_BASE"])/field/"simulation"/name) != expected:
            raise RuntimeError(f"wrong field asset {name}")
    return m


def trial(args, out, snapshot, terrain, map_hash):
    out.mkdir(parents=True)
    domain = args.domain or 32+secrets.randbelow(60)
    os.environ.update(ROS_DOMAIN_ID=str(domain), GZ_PARTITION="sentry_"+secrets.token_hex(8),
                      ROS_LOG_DIR=str(out/"ros"))
    meta = verify_map(terrain)
    if digest(terrain/"terrain.json") != map_hash:
        raise RuntimeError("Map changed while waiting for simulation")
    node = snapshot/"sentry_node"
    params = out/"navigation.yaml"
    shutil.copyfile(snapshot/params.name,params)
    command = [str(node), "--ros-args", "--params-file", str(params), "-p", f"terrain:={terrain}"]
    if meta["mode"] == "slam":
        command += ["-p", "team_side:=0"]
    if args.shortest:
        command += ["-p", "shortest_distance:=true"]
    command += ["-p", "cuda_search:=" + str(args.cuda).lower()]
    sim_command, sim_env = simulation_launch()
    if args.axis_fallback:
        command += ["-p", "allow_axis_fallback:=true"]
    if args.gate_speed is not None:
        command += ["-p", f"gate_speed:={args.gate_speed}", "-p", "gate_speed_profile:=false"]
    if args.survey:
        command += ["-p", f"survey_directory:={out/'survey'}"]
    if args.record:
        command += ["-p", f"sensor_journal:={out/'sensors.bin'}"]
    if args.dense:
        command += ["-p", "dense_journal:=true"]
    if args.stops:
        command += ["-p", "stop_journal:=true"]
    if args.views:
        command += ["-p", "view_journal:=true"]
    if args.timed:
        command += ["-p", "timed_journal:=true"]
    remaps = dict(TRANSFER) if args.sensor_profile else {}
    if args.drive_delay_ms:
        remaps["/cmd_vel"] = "/transfer/drive"
        link = [str(snapshot/"sentry_drive_delay"), "--ros-args", "-p", "use_sim_time:=true",
                "-p", "delay_ms:="+str(args.drive_delay_ms)]
        command += ["-p", "additional_drive_latency_s:="+str(args.drive_estimate_ms*.001)]
    if args.drop or args.boot_shadow:
        remaps.update(channels("lidar" if args.boot_shadow else args.drop[0]).values())
    for source, relay in remaps.items():
        command += ["-r", f"{source}:={relay}"]
    if args.sensor_profile:
        command += ["-p", "filter_snapshot_body:=true"]
        if not args.flatten_time:
            command += ["-p", "minimum_exposure_s:=0.07"]
        if args.sensor_profile == "driver":
            command += ["-p", "livox_dual:=true", "-p", "driver_roll_rad:=0.5235987755982988"]
        if args.sensor_profile != "rolling":
            # Nominal fixture calibration only. Do not transplant this to a vehicle.
            command += ["-p", "imu_accel_unit:=g", "-p", "imu_clock_offset_s:=-0.002",
                        "-p", "imu_position_in_lidar_m:=[0.011,0.04223,-0.02656]",
                        "-p", "imu_rpy_in_lidar_rad:=[0.012,-0.021,0.025]"]
        model = [str(snapshot/"sentry_sensor_model"), "--ros-args", "-p", "use_sim_time:=true",
                 "-p", "profile:="+args.sensor_profile, "-p", "seed:="+str(args.sensor_seed),
                 "-p", "flatten_time:="+str(args.flatten_time).lower()]
    if args.real_trace:
        dump(out/"field_schedule.json", args.field_plan)
        model += ["-p", "field_schedule:=field_schedule.json"]
        if args.drive_delay_ms:
            link += ["-p", "field_timing:=true"]
        command += ["-p", "record_arrivals:=true", "-p", "verify_hold_lift:=true",
                    "-p", "check_initial_wall:=true", "-p", "field_grade_control:=true",
                    "-p", "field_stop_correction:=true", "-p", "field_travel_guard:=true",
                    "-p", "field_return_checks:=true"]
        if not args.no_delayed_overlap:
            command += ["-p", "check_delayed_overlap:=true"]
        if not args.no_imu_bracket:
            command += ["-p", "bounded_imu_interval:=true"]
        if args.landing_limit is not None:
            command += ["-p", "downhill_landing_limit:="+str(args.landing_limit)]
        if args.relocalize:
            command += ["-p", "stationary_recovery:=true"]
    spec = dict(course=args.course, actor=args.actor, route=args.route, legs=[], map=meta,
                sampling=args.sampling, dense_journal=args.dense, stop_journal=args.stops, view_journal=args.views,
                map_name=args.map, gate_speed=args.gate_speed, shortest=args.shortest, cuda=args.cuda,
                cancel_in_gate=args.cancel_in_gate, cancel_in_gap=args.cancel_in_gap, relocalize=args.relocalize,
                hold_seconds=args.hold_seconds, boot_shadow=args.boot_shadow,
                encoder_only=bool(args.cad and not args.record),
                survey=args.survey, axis_fallback=args.axis_fallback, cad=args.cad, drop=args.drop,
                revision=(ROOT/"simulation/revision").read_text().strip(),
                sim_version=os.environ.get("RM27_SIM_VERSION", "original"), domain=domain,
                sim=sim_command, command=command, protocol=digest(SPEC_FILE), config=digest(params),
                code=digest(node), observer=OBSERVER_HASHES, terrain=digest(terrain/"terrain.json"),
                sim_digest=digest(Path(os.environ["RM27_SIM_PREFIX"]).parent/"SHA256SUMS"))
    if args.pool:
        spec["pool"] = dict(**args.pool, partition=os.environ["GZ_PARTITION"])
        recorder = args.pool.get("joint_recorder", "python")
        if recorder != "python" and args.cad and (not args.record or args.sensor_profile or
                                                (args.drop and "joints" in channels(args.drop[0]))):
            spec.update(joint_recorder=recorder, recorder_code=digest(snapshot/"sentry_joint_recorder"))
    if args.sensor_profile:
        spec.update(sensor_profile=args.sensor_profile, sensor_seed=args.sensor_seed,
                    flatten_time=args.flatten_time, timed_journal=args.timed,
                    sensor_command=model, sensor_code=digest(Path(model[0])))
    if args.real_trace:
        spec.update(real_trace=args.real_trace, field_source=args.field_plan["source_sha256"],
                    delayed_overlap=not args.no_delayed_overlap, field_code=args.field_code,
                    bounded_imu=not args.no_imu_bracket, verify_hold_lift=True, field_stop_correction=True,
                    field_return_checks=True,
                    field_offset_s=args.trace_offset_s, field_travel_guard=True,
                    field_schedule=digest(out/"field_schedule.json"))
        if args.landing_limit is not None:
            spec["landing_limit"] = args.landing_limit
        if args.field_warmup:
            spec["field_warmup"] = True
        if args.relocalize:
            spec["stationary_recovery"] = True
            spec["prepare_relocalization"] = True
    if args.drive_delay_ms:
        spec.update(drive_delay_ms=args.drive_delay_ms, drive_estimate_ms=args.drive_estimate_ms,
                    drive_command=link, drive_code=digest(Path(link[0])))
    if meta["mode"] == "slam" and args.mode == "evaluate":
        # A fixed, initial-only alignment from a separate mapping run.
        survey = ROOT/".work"/"slam"/terrain.name.removeprefix("slam-")
        audit = json.loads((survey/"score.json").read_text())
        if any(audit["inputs"][k] != value for k, value in meta["slam_inputs"].items()):
            raise RuntimeError("mismatched SLAM score and navigation map")
        spec["scoring_origin"] = audit["world_from_map"]
    dump(out/"trial.json", spec)
    print(out, "ROS_DOMAIN_ID="+str(domain), flush=True)
    observer = None
    start = monotonic()
    observer_start = time.process_time()
    forced = []
    helpers = {}
    with contextlib.ExitStack() as stack:
        def launch(cmd, log, env=None):
            stream = stack.enter_context((out/log).open("w"))
            controls = (args.pool or {}).get("affinity", {}).get("control")
            if controls and log in ("drive_delay.log", "nav.log", "sensor_model.log"):
                cmd = ["taskset", "-c", ",".join(map(str, controls)), *cmd]
            process = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT,
                                       cwd=out, start_new_session=True, env=env)
            if log not in ("sim.log", "nav.log"):
                helpers[log] = process
            stack.callback(close, process, log == "sim.log", forced, log)
            return process
        sim = launch(sim_command, "sim.log", sim_env)
        if "joint_recorder" in spec:
            launch([str(snapshot/"sentry_joint_recorder")], "encoder.log", cpu_navigation_env())
        if args.drive_delay_ms:
            launch(link, "drive_delay.log", cpu_navigation_env())
        if args.sensor_profile:
            launch(model, "sensor_model.log", cpu_navigation_env())
        if args.drop:
            transport = [sys.executable, str(snapshot/"dropout.py"), *args.drop, str(out/"drop.json")]
            if args.sensor_profile:
                transport.append("--from-fixture")
            launch(transport, "transport.log")
        if args.boot_shadow:
            launch([sys.executable, str(snapshot/"dropout.py"), "boot-shadow",
                    *map(str,args.boot_shadow), str(out/"shadow.json")] +
                   (["--from-fixture"] if args.sensor_profile else []) +
                   (["--driver"] if args.sensor_profile == "driver" else []), "shadow.log")
        nav = launch(command, "nav.log", None if args.cuda else cpu_navigation_env())
        try:
            if args.mode == "run":
                while sim.poll() is None and nav.poll() is None:
                    check_stop()
                    time.sleep(.2)
                raise RuntimeError(f"sim={sim.poll()} nav={nav.poll()}")
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            observer = Score(sim, nav, out, spec)
            observer.execute(start, launch, args.actor)
        except InterruptedError as exc:
            spec["interrupted"] = spec["error"] = str(exc)
        except Exception as exc:
            spec["error"] = str(exc)
            traceback.print_exc()
        finally:
            if observer:
                observer.save(final=True)
                if args.real_trace:
                    field_trace.record_effects(out, args.field_plan, observer.truth, observer.commands)
                observer.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    # The supervisor may finish with status zero after reaping a blocked
    # renderer. Keep such trials separate from clean shutdowns.
    if "Gazebo shutdown timed out" in (out/"sim.log").read_text(errors="replace"):
        forced.append("Gazebo server")
    spec.update(sim_exit=sim.returncode, nav_exit=nav.returncode, forced_shutdown=forced,
                helper_exits={log: process.returncode for log, process in helpers.items()},
                wall_s=monotonic()-start)
    if (out/"sensors.bin").is_file():
        spec["journal"] = digest(out/"sensors.bin")
    if (out/"gap_views.bin").is_file():
        spec["gap_journal"] = digest(out/"gap_views.bin")
    if args.drive_delay_ms:
        link_report = out/"drive_delay.json"
        if link_report.is_file():
            spec["drive_model"] = json.loads(link_report.read_text())
        actual = spec.get("drive_model", {})
        if (actual.get("delay_ms") != args.drive_delay_ms or not actual.get("moving")
                or actual.get("expired") != 0 or actual.get("mean_delay_ms", 0) < args.drive_delay_ms-.001):
            spec.setdefault("error", "missing or invalid drive delay evidence")
    if args.sensor_profile:
        model_report = out/"sensor_model.json"
        if model_report.is_file():
            spec["sensor_model"] = json.loads(model_report.read_text())
        if not spec.get("sensor_model", {}).get("published"):
            spec.setdefault("error", "missing rolling model output")
    if args.real_trace:
        spec["field_evidence"] = field_trace.evidence(out)
        if ("arrivals.bin" not in spec["field_evidence"] or
                spec.get("sensor_model", {}).get("real_trace") != args.real_trace):
            spec.setdefault("error", "missing onboard trace evidence")
        elif not spec.get("error"):
            try:
                observed = [json.loads(row) for row in (out/"status.jsonl").read_text().splitlines()]
                report = field_trace.audit(out, spec, observed)
                print("ONBOARD", json.dumps(field_trace.metrics(report)), flush=True)
                if not report["verified"]:
                    spec["error"] = "onboard input or response check failed"
            except (OSError, KeyError, ValueError) as exc:
                spec["error"] = "invalid onboard trace evidence "+str(exc)
    if args.boot_shadow and (out/"shadow.json").is_file():
        record = json.loads((out/"shadow.json").read_text())
        spec["shadow_result"] = dict(shadow_metrics(record,spec),trace=digest(out/"shadow.json"))
        print("SHADOW", json.dumps(spec["shadow_result"]), flush=True)
    if args.pool:
        spec["observer_cpu_s"] = time.process_time()-observer_start
    if "joint_recorder" in spec:
        try:
            native = out/"observer.native"
            if observer and observer.recorder:
                observer.recorder.read_into(observer.joints, final=True)
            elif observer and observer.encoder_log is not None:
                summary = compare_recorders(native, observer.encoder_log)
                spec["encoder_comparison"] = summary
                if summary["unequal"] or summary["common"] < max(summary["native"], summary["original"])*.99:
                    spec.setdefault("error", "inconsistent encoder streams")
            else:
                raise ValueError("missing encoder observer")
            if spec["joint_recorder"] == "native":
                native.replace(out/"observer_joints.bin")
                spec["observer_joints"] = digest(out/"observer_joints.bin")
            else:
                spec["native_encoders"] = digest(native)
        except (OSError, ValueError) as exc:
            spec.setdefault("error", "invalid encoder log "+str(exc))
    if observer and observer.encoder_log is not None:
        path = out/"observer_joints.bin"
        path.write_bytes(observer.encoder_log)
        spec["observer_joints"] = digest(path)
    for target in spec["route"][len(spec["legs"]):]:
        spec["legs"].append(dict(name=target[0], status="NOT_RUN", passed=False))
    covered = True
    if args.course == "six_gate":
        spec["circuit"] = circuit.summarize(spec["legs"], len(COURSES["six_gate"])-1)
        covered = all(lap["passed"] for lap in spec["circuit"])
    dump(out/"trial.json", spec)
    avoidance = (spec.get("avoidance_passed") if args.actor in COURSE_ACTORS else
                 all(x.get("avoidance_passed") for x in spec["legs"]))
    held = not args.hold_seconds or spec.get("hold_result",{}).get("ok") is True
    boot = not args.boot_shadow or spec.get("shadow_result",{}).get("ok") is True
    clean = (not forced and sim.returncode == 0 and nav.returncode == 0
             and all(code == 0 for code in spec["helper_exits"].values()))
    return clean and covered and held and boot and not spec.get("error") and all(x["passed"] for x in spec["legs"]) and (
        not args.actor or avoidance is True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    # Retain the exact target pool across training runs. The same seed
    # indexes different cells after even a one-cell change to the prior.
    priors = names()
    parser.add_argument("mode", choices=["run", "evaluate"])
    parser.add_argument("course", choices=[*COURSES, "random"], default="baseline", nargs="?")
    parser.add_argument("--seed", type=int, help="seed for the random course")
    parser.add_argument("--cross-field", action="store_true",
                        help="alternate random goals between the eastern and western thirds")
    parser.add_argument("--count", type=int, help="goals in the random course (default 12)")
    parser.add_argument("--sample-map", choices=priors, metavar="PRIOR",
                        help="random goal source, including a saved learned-* generation")
    parser.add_argument("--laps", type=int, default=1, help="continuous laps of six_gate in the same world")
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--domain", type=int)
    parser.add_argument("--map", choices=["map", *priors], metavar="PRIOR",
                        help="map, coarse, drawing, adapted, updated, learned-* or slam-*")
    parser.add_argument("--survey", action="store_true",
                        help="start from the perturbed drawing and capture sensor keyframes")
    parser.add_argument("--shortest", action="store_true")
    parser.add_argument("--cuda", action="store_true", help="prewarm CUDA for global registration, report CPU fallback")
    parser.add_argument("--record", action="store_true", help="bounded diagnostic IMU, joint and registration point recording")
    policy = parser.add_mutually_exclusive_group()
    policy.add_argument("--dense", action="store_true",
                        help="retain full lidar frames for a short detector test within the journal budget")
    policy.add_argument("--stops", action="store_true",
                        help="retain full lidar frames at action stops for independent restarts")
    policy.add_argument("--views", action="store_true",
                        help="retain full lidar frames while waiting for visibility (40 MiB extra budget)")
    policy.add_argument("--timed", action="store_true",
                        help="retain all rolling returns and offsets before body masking for short A/B tests")
    parser.add_argument("--cad", action="store_true", help="record 6D poses and retain high-rate joints for full audits, even without --record")
    parser.add_argument("--gate-speed", type=float, help="compare against a constant passage speed")
    parser.add_argument("--axis-fallback", action="store_true",
                        help="test a square-body passage if the chassis ignores yaw")
    parser.add_argument("--actor", choices=SCENARIOS)
    parser.add_argument("--sensor-profile", choices=["rolling", "field", "centered", "stress", "sparse", "driver"],
                        help="test-only sensor relay for rolling lidar and nonideal inputs")
    parser.add_argument("--sensor-seed", type=int, default=None, help="random seed of the sensor fixture")
    parser.add_argument("--real-trace", choices=field_trace.MODES,
                        help="opt-in driver timing from onboard logs, moving is an additional stress test")
    parser.add_argument("--no-delayed-overlap", action="store_true",
                        help="control for --real-trace, discard all late scans without testing stationarity")
    parser.add_argument("--no-imu-bracket", action="store_true",
                        help="control for --real-trace, reject every calibrated IMU gap above 32 ms")
    parser.add_argument("--landing-limit", type=float,
                        help="optional --real-trace downhill landing speed limit (0.40..0.61 m/s)")
    parser.add_argument("--trace-offset-s", type=int, default=0,
                        help="shift moving or mapping burst by whole seconds (-30..60), positive is later")
    parser.add_argument("--field-warmup", action="store_true",
                        help="wait for t>=10 before a short --real-trace normal vehicle encounter")
    parser.add_argument("--drive-delay-ms", type=int, default=0,
                        help="evaluation only, delay /cmd_vel delivery by 1..40 ms")
    parser.add_argument("--drive-estimate-ms", type=int, default=0,
                        help="additional command latency assumed by navigation, 0..40 ms")
    parser.add_argument("--flatten-time", action="store_true",
                        help="negative control, hide per-point time after simulating a moving scanner")
    parser.add_argument("--drop", nargs=3, metavar=("STREAM", "PHASE", "SECONDS"),
                        help="auxiliary fault, lidar / imu / joints / gimbal / all / timing (point clock) / late (stale cloud)")
    parser.add_argument("--relocalize", action="store_true", help="repeat registration after each goal")
    parser.add_argument("--hold-seconds", type=float, help="extra stationary observation after the last goal")
    parser.add_argument("--boot-shadow", nargs=2, type=float, metavar=("WIDTH_DEG", "CENTRE_DEG"),
                        help="obscure a chassis-fixed azimuth sector until initial localization")
    cancel = parser.add_mutually_exclusive_group()
    cancel.add_argument("--cancel-in-gate", action="store_true", help="cancel, hold folded and reissue the first passage")
    cancel.add_argument("--cancel-in-gap", action="store_true", help="cancel and resume in an upright diagonal gap")
    args = parser.parse_args()
    if args.field_warmup and not (args.real_trace == "normal" and args.actor):
        parser.error("--field-warmup requires --real-trace normal with an actor")
    if args.landing_limit is not None and not (args.real_trace and .40 <= args.landing_limit <= .61):
        parser.error("--landing-limit requires --real-trace and a value between 0.40 and 0.61 m/s")
    if (args.no_delayed_overlap or args.no_imu_bracket or args.trace_offset_s) and not args.real_trace:
        parser.error("field trace controls require --real-trace")
    if args.real_trace:
        if (args.sensor_profile != "driver" or args.mode != "evaluate" or args.drop or
                args.boot_shadow or args.flatten_time or args.cancel_in_gap or args.cancel_in_gate or
                ((args.relocalize or args.hold_seconds) and args.real_trace != "normal")):
            parser.error("--real-trace needs evaluate --sensor-profile driver without other fault modes")
        station = args.real_trace == "blocked" and args.course in ("mirror_west", "mirror_east")
        if (args.real_trace in ("blocked", "moving", "tracking", "handoff") and
                ((args.course != "six_gate" and not station) or args.survey)):
            parser.error("navigation trace bursts need six_gate or a blocked mirror station")
        if args.real_trace == "mapping" and (not args.survey or args.course != "survey_all"):
            parser.error("mapping trace needs evaluate survey_all --survey")
        args.field_code = digest(HERE/"field_trace.py")
        try:
            args.field_plan = field_trace.schedule(args.real_trace, offset_s=args.trace_offset_s)
        except ValueError as exc:
            parser.error(str(exc))
    if not 0 <= args.drive_delay_ms <= 40 or not 0 <= args.drive_estimate_ms <= 40:
        parser.error("drive delay and estimate must be in [0,40] ms")
    if args.drive_estimate_ms and not args.drive_delay_ms:
        parser.error("--drive-estimate-ms requires --drive-delay-ms")
    if args.drive_delay_ms and args.mode != "evaluate":
        parser.error("drive delay requires evaluate mode")
    if args.sensor_profile:
        if args.sensor_profile == "driver" and args.flatten_time:
            parser.error("driver uses absolute point clocks. Use --timed and retrack --compare-timing")
        if args.mode != "evaluate" or (args.boot_shadow and args.flatten_time):
            parser.error("--sensor-profile needs evaluate and per-ray timing for --boot-shadow")
        if args.sensor_seed is None:
            args.sensor_seed = 27
        if not 0 <= args.sensor_seed <= 2147483647:
            parser.error("--sensor-seed must be a nonnegative 32-bit signed integer")
    elif args.flatten_time or args.sensor_seed is not None:
        parser.error("--flatten-time and --sensor-seed need --sensor-profile")
    if args.hold_seconds is not None and (
        not 1. <= args.hold_seconds <= 30. or args.mode != "evaluate" or args.actor
        or args.drop or args.survey or args.relocalize or args.cancel_in_gate or args.cancel_in_gap
    ):
        parser.error("--hold-seconds requires an ordinary evaluation and 1 to 30 seconds")
    if args.timed and (not args.sensor_profile or args.flatten_time):
        parser.error("--timed needs a sensor profile with point times")
    if args.dense or args.stops or args.views or args.timed:
        args.record = True
    if args.boot_shadow:
        width,centre = args.boot_shadow
        if (args.mode!="evaluate" or args.actor or args.survey or args.drop or args.hold_seconds or
                args.relocalize or args.cancel_in_gate or args.cancel_in_gap or
                not 1.<=width<360. or not 0.<=centre<360.):
            parser.error("--boot-shadow needs a separate evaluation, width in [1,360), centre in [0,360)")
    if args.drop:
        key, phase, duration = args.drop
        if args.mode != "evaluate" or args.survey or args.actor or args.relocalize or args.cancel_in_gate or args.cancel_in_gap:
            parser.error("use a separate evaluation for a transport fault")
        if key == "timing" and (not args.sensor_profile or args.flatten_time):
            parser.error("a timing fault requires a sensor profile with point times")
        if (key not in STREAMS and key not in ("all", "timing", "late")) or phase not in ("DRIVE", "CROSS", "NARROW"):
            parser.error("drop expects a sensor and DRIVE, CROSS or NARROW")
        try:
            if not .5 <= float(duration) <= 8.:
                raise ValueError()
        except ValueError:
            parser.error("drop duration must be within 0.5 to 8 seconds")
    if args.survey and args.map not in (None, "coarse", "drawing"):
        parser.error("a survey requires a coarse prior or an incomplete drawing")
    if args.map is None:
        args.map = default_prior(args.survey)
        print("Selected prior", args.map, flush=True)
    if args.map.startswith("slam-") != args.course.startswith("manual_"):
        parser.error("manual courses use local SLAM goals, pair it with --map slam-NAME")
    if args.actor:
        if args.actor in FIELD_ONLY and not args.real_trace:
            parser.error(f"{args.actor} requires --real-trace")
        course = COURSE_ACTORS.get(args.actor, "detour" if args.actor in ENTRANCE_TESTS else "obstacle")
        if args.course != course or args.mode != "evaluate":
            parser.error(f"use evaluate {course} --actor {args.actor}")
    if (args.cancel_in_gate or args.cancel_in_gap or args.relocalize) and (args.mode != "evaluate" or args.survey or args.actor):
        parser.error("interruption and recovery tests require an ordinary evaluation run")
    if args.laps < 1 or (args.laps != 1 and (args.mode != "evaluate" or args.course != "six_gate")):
        parser.error("--laps requires evaluate six_gate and a positive count")
    if args.repeat < 1:
        parser.error("--repeat must be positive")
    if args.gate_speed is not None and not .2 < args.gate_speed <= 1.3:
        parser.error("--gate-speed must be in (.2, 1.3]")
    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%S")
    work = ROOT/".work"
    terrain = (work/args.map).resolve(strict=True)
    args.sampling = None
    if args.course == "random":
        from challenge import from_terrain
        source = args.sample_map or ("drawing" if args.map == "map" else args.map)
        targets = terrain if source == args.map else (work/source).resolve(strict=True)
        args.route, args.sampling = from_terrain(targets,
            202701 if args.seed is None else args.seed, 12 if args.count is None else args.count,
            cross_field=args.cross_field)
    else:
        if args.seed is not None or args.count is not None or args.sample_map or args.cross_field:
            parser.error("--seed, --count, --sample-map and --cross-field require the random course")
        args.route = COURSES[args.course]
        if args.course == "six_gate":
            args.route = circuit.repeat_laps(args.route, args.laps)
    # Several batches can be waiting behind the frozen single-world lock.
    # Pin the code, parameters and selected generation before queueing.
    # No copy of the large map or of the sensor recording is needed.
    map_hash = digest(terrain/"terrain.json")
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, cancel_queued)
    with tempfile.TemporaryDirectory(dir=work,prefix="queued-") as scratch, (work/"simulation.lock").open("a") as lock:
        snapshot=Path(scratch)
        binary = Path(os.environ["NAV_BIN"])
        config = binary/"navigation.yaml" if "RM27_BATCH_FD" in os.environ and (
            binary/"navigation.yaml").is_file() else ROOT/"config/navigation.yaml"
        sources = [binary/"sentry_node", config, HERE/"dropout.py"]
        if "RM27_BATCH_FD" in os.environ and (binary/"sentry_joint_recorder").is_file():
            sources.append(binary/"sentry_joint_recorder")
        if args.sensor_profile:
            sources.append(Path(os.environ["NAV_BIN"])/"sentry_sensor_model")
        if args.drive_delay_ms:
            sources.append(Path(os.environ["NAV_BIN"])/"sentry_drive_delay")
        for source in sources:
            shutil.copy2(source,snapshot/source.name)
            if digest(source)!=digest(snapshot/source.name):
                raise RuntimeError(f"Changed during snapshot: {source.name}")
        if digest(snapshot/"dropout.py")!=OBSERVER_HASHES["dropout.py"]:
            raise RuntimeError("Dropout module changed during startup")
        # One exclusive world lease across all workers of a batch. The
        # controller passes its open fd, never a flag to skip locking.
        args.pool = None
        descriptor = lock.fileno()
        if "RM27_BATCH_FD" in os.environ:
            from batch import inherited_lock
            descriptor, args.pool = inherited_lock(lock, args.mode, args.domain, args.repeat)
        fcntl.flock(descriptor, fcntl.LOCK_EX)
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, request_stop)
        batch = work/"runs"/(stamp+"-"+args.course+"-"+secrets.token_hex(2))
        results = []
        for i in range(args.repeat):
            if stop_signal is not None:
                break
            results.append(trial(args, batch/f"{i+1:02d}", snapshot, terrain, map_hash))
    if stop_signal is not None:
        return 128 + stop_signal
    return 0 if all(results) else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
