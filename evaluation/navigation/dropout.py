#!/usr/bin/env python3
"""Isolated transport faults and starting occlusions for auxiliary trials.

This process has no reference subscriber and cannot command the robot. Both
the start condition and the timing of the interruption are derived from the
navigation status and the simulation clock. The normal trial has no relay.
"""

import json
import math
from collections import deque
from pathlib import Path
import signal
import sys

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import String

STREAMS = {
    "lidar": ("/velodyne_points", PointCloud2, 1, ReliabilityPolicy.RELIABLE),
    "imu": ("/livox/imu", Imu, 160, ReliabilityPolicy.BEST_EFFORT),
    "joints": ("/joint_states", JointState, 400, ReliabilityPolicy.BEST_EFFORT),
    "gimbal": ("/sim/gimbal/state", String, 1, ReliabilityPolicy.RELIABLE),
}
RELAY = "/evaluation/received_sensor"
TRANSFER = {"/velodyne_points": "/transfer/points", "/livox/imu": "/transfer/imu",
            "/joint_states": "/transfer/joints"}


def spin_relay(node):
    """Only destroy the ROS context between callbacks, including during large cloud copies."""
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    previous = {sig: signal.signal(sig, request_stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)


def mask_lidar(message, yaw, width, centre, driver_roll=0.):
    """Hide rays in a chassis-fixed horizontal sector, preserving the scan layout."""
    import numpy as np
    if (message.header.frame_id != "left_mid360" or message.is_bigendian or message.height != 1
            or message.point_step < 12 or len(message.data) < message.width*message.point_step):
        raise ValueError("Unsupported scan layout")
    offsets = {f.name:f.offset for f in message.fields if f.datatype == 7 and f.count == 1}
    if [offsets.get(name) for name in "xyz"] != [0,4,8]:
        raise ValueError("Unsupported scan fields")
    xyz = np.ndarray((message.width,3), dtype="<f4", buffer=message.data, strides=(message.point_step,4))
    valid = np.isfinite(xyz).all(axis=1)
    x,y,z = xyz[valid].T
    # Rotate directions out of the -30 degree scanner roll and then
    # use the yaw encoder at exposure. No map orientation is involved.
    angles = np.asarray(yaw)
    if angles.ndim and angles.shape != valid.shape:
        raise ValueError("missing point orientations")
    angle = math.pi/6 + driver_roll
    azimuth = np.arctan2(math.cos(angle)*y+math.sin(angle)*z, x) + (angles[valid] if angles.ndim else yaw)
    shadow = np.cos(azimuth-math.radians(centre)) >= math.cos(math.radians(.5*width))
    xyz[np.flatnonzero(valid)[shadow]] = np.nan
    message.is_dense = False
    return len(x), int(shadow.sum())


def exposure_yaw(message, encoders):
    """Interpolate chassis-fixed shadow directions at actual ray times."""
    import numpy as np
    fields = [f for f in message.fields if f.name in ("timestamp", "offset_time")]
    if len(fields) != 1 or message.is_bigendian or message.height != 1 or not message.width:
        raise ValueError("missing rolling scan time")
    field = fields[0]
    absolute = field.name == "timestamp"
    if (field.count != 1 or field.datatype != (8 if absolute else 6)
            or not 12 <= field.offset <= message.point_step-(8 if absolute else 4)):
        raise ValueError("unsupported point time layout")
    ns = np.ndarray((message.width,), dtype="<f8" if absolute else "<u4", buffer=message.data,
                    offset=field.offset, strides=(message.point_step,))
    stamp = message.header.stamp
    base = stamp.sec*1000000000 + stamp.nanosec
    times = (ns.astype(np.float64) + (0 if absolute else base))*1.e-9
    if not np.isfinite(times).all() or np.ptp(times)<.07 or np.ptp(times)>.120001:
        raise ValueError("invalid rolling exposure")
    if len(encoders)<2:
        return None
    clock, yaw = np.asarray(encoders).T
    if np.any(np.diff(clock)<=0.) or clock[0]>times.min() or clock[-1]<times.max():
        return None
    indices = np.searchsorted(clock,times).clip(1,len(clock)-1)
    skew = np.minimum(times-clock[indices-1],clock[indices]-times)
    if skew.max()>.008 or (clock[indices]-clock[indices-1]).max()>.016:
        return None
    angles = np.interp(times,clock,np.unwrap(yaw))
    last = int(np.argmax(times))
    return angles, [float(times[last]),float(skew.max()),float(angles[last])]


def startup_shadow(width, centre, file, from_fixture=False, driver=False):
    """Lift the obstruction only after trust is reported, or fail at a fixed limit."""
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("startup_shadow", parameter_overrides=[Parameter("use_sim_time", value=True)])
    encoders = deque(maxlen=800)
    pub = node.create_publisher(PointCloud2, channels("lidar")["lidar"][1], 1)
    record = dict(width=width, centre=centre, samples=[], skipped=0)

    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec*1.e-9

    def save():
        tmp = file.with_suffix(".tmp")
        tmp.write_text(json.dumps(record, allow_nan=False)+"\n")
        tmp.replace(file)

    def joint(msg):
        if "release" not in record and "gimbal_yaw_joint" in msg.name:
            yaw = msg.position[msg.name.index("gimbal_yaw_joint")]
            if math.isfinite(yaw):
                encoders.append((stamp(msg),yaw))

    def status(msg):
        if "release" in record:
            return
        state = json.loads(msg.data)
        if state["trusted"] and "pose" in state:
            record.update(release="trusted", trusted_stamp=state["t"], trusted_scan=state["scan"])
            save()

    def relay(msg):
        if "release" not in record:
            t = stamp(msg)
            if t-record.setdefault("first", t) >= 18.:
                record["release"] = "timeout"
                save()
            else:
                if from_fixture:
                    sample = exposure_yaw(msg, encoders)
                    if sample is None:
                        record["skipped"] += 1
                        return
                    angles, meta = sample
                else:
                    nearest = min(encoders, key=lambda item: abs(item[0]-t), default=None)
                    if not nearest or abs(nearest[0]-t) > .008:
                        record["skipped"] += 1
                        return
                    angles, meta = nearest[1], [t,nearest[0]-t,nearest[1]]
                count,removed = mask_lidar(msg, angles, width, centre, math.pi/6 if driver else 0.)
                record["samples"].append([*meta,count,removed])
                if len(record["samples"]) % 10 == 1:
                    save()
        pub.publish(msg)

    node.create_subscription(JointState, STREAMS["joints"][0], joint,
                             QoSProfile(depth=400,reliability=ReliabilityPolicy.BEST_EFFORT))
    node.create_subscription(String, "/sentry/status", status, 10)
    topic = STREAMS["lidar"][0]
    node.create_subscription(PointCloud2, TRANSFER[topic] if from_fixture else topic, relay, 1)
    spin_relay(node)


def channels(key):
    """All means the three localization inputs, as in the journal replay."""
    if key in ("timing", "late"):
        key = "lidar"
    names = ("lidar", "imu", "joints") if key == "all" else (key,)
    return {name: (STREAMS[name][0], RELAY + "/" + name) for name in names}


def grade(record, rows, commands):
    """Independently observe the stop and the first trusted recovery."""
    if not record.get("count") or "resumed" not in record:
        return dict(ok=False, reason="incomplete fault")
    if record.get("stream") == "all":
        complete = all(record.get("missed", {}).get(name, 0) > 0 and
                       name in record.get("restored", {}) for name in channels("all"))
        if not complete:
            return dict(ok=False, reason="partial fault")
    start = record["start"]
    outage = next((r for r in rows if r["t"] >= start and not r["trusted"]), None)
    if outage is None:
        return dict(ok=False, reason="missing hold")
    recovery = next((r for r in rows if r["t"] > outage["t"] and r["trusted"]), None)
    if recovery is None:
        return dict(ok=False, reason="missing recovery", held=outage["t"])
    end = recovery["t"]
    during = [r for r in rows if outage["t"] <= r["t"] < end]
    # The command topic is unstamped. Omit the two boundary ticks when
    # matching receipt times, but check every status, including the first.
    actual = [max(map(abs, c[1:])) for c in commands if outage["t"]+.04 < c[0] < end-.04]
    command = max((max(map(abs, r["cmd"])) for r in during), default=None)
    protected = record["phase"] != "CROSS" or all(
        r["phase"] == "CROSS" and not r["spinning"] and not r["ack_up"] for r in during)
    if record["phase"] == "NARROW":
        protected = all(r["phase"] == "NARROW" and not r["spinning"] and
                        abs(r["roll"]-math.pi/2) < .025 for r in during)
    ok = bool(actual and max(actual) == 0. and command == 0. and
              end >= record["resumed"]-.02 and outage["t"] < record["resumed"] and protected)
    if record.get("stream") == "timing":
        ok = ok and any(r.get("clock_invalid", 0) > record.get("before", 0) for r in during)
    if record.get("stream") == "late":
        sent = record.get("late_sent", math.inf)
        ok = (ok and start < sent < record["resumed"] and
              sent-record.get("first_missed",sent) >= .48 and
              any(r.get("cloud_stale",0)>record.get("before",0) and r["t"]>=sent for r in during))
    return dict(ok=ok, held=outage["t"], recovered=end, delay_s=outage["t"]-start,
                recovery_s=end-record["resumed"], peak_command=max(actual, default=None),
                command_samples=len(actual), peak_status=command, protected=protected)


def eligible(state, phase):
    if not state["trusted"] or state["phase"] != phase:
        return False
    if phase == "CROSS":
        return state["locked"] and abs(state.get("gate_along", math.inf)) < .44
    if phase == "NARROW":
        return .34 < state["left"] < .58 and math.hypot(*state["cmd"][:2]) > .35
    return math.hypot(*state["cmd"][:2]) > .85 and state["left"] > .8


def main(key, phase, duration, file, from_fixture=False):
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("transport_loss", parameter_overrides=[Parameter("use_sim_time", value=True)])
    links = channels(key)
    record = dict(stream=key, phase=phase, duration=duration, count=0,
                  missed={name: 0 for name in links}, restored={})
    delayed = None

    def now():
        return node.get_clock().now().nanoseconds * 1.e-9

    def save():
        tmp = file.with_suffix(".tmp")
        tmp.write_text(json.dumps(record, indent=2, allow_nan=False)+"\n")
        tmp.replace(file)

    def arm(message):
        if "start" in record:
            return
        state = json.loads(message.data)
        if eligible(state, phase):
            record.update(start=now(), status=state["t"], gate=state["gate"])
            if key == "timing":
                record["before"] = state.get("clock_invalid", 0)
            elif key == "late":
                record["before"] = state.get("cloud_stale", 0)
            save()

    def relay(name, publisher, message):
        nonlocal delayed
        if "start" in record and name not in record["restored"]:
            t = now()
            if key=="late" and "late_sent" not in record:
                # Bound buffering at one packet. When transport unblocks,
                # send the oldest packet before a fresh scan. A delayed
                # packet must not restart the vehicle, even for one tick.
                if delayed is None:
                    delayed = message
                elif t-record["first_missed"] >= duration-1.e-6:
                    record["late_sent"] = t
                    record["late_header_age_s"] = t-(delayed.header.stamp.sec+delayed.header.stamp.nanosec*1.e-9)
                    publisher.publish(delayed)
                    delayed = None
                    save()
                    return
            if t < record["start"]+duration or (key=="late" and "late_sent" not in record):
                if not record["count"]:
                    record["first_missed"] = t
                record["last_missed"] = t
                record["count"] += 1
                record["missed"][name] += 1
                if key == "timing":
                    # Preserve every XYZ and packet header, corrupt only
                    # the per-point clock. The node must stop on its own.
                    import numpy as np
                    field = next(f for f in message.fields if f.name in ("offset_time", "timestamp"))
                    dtype = "<f8" if field.name == "timestamp" else "<u4"
                    offsets = np.ndarray((message.width,), dtype=dtype, buffer=message.data,
                                         offset=field.offset, strides=(message.point_step,))
                    offsets.fill(0)
                    publisher.publish(message)
                return
            record["restored"][name] = t
            if len(record["restored"]) == len(links):
                record["resumed"] = t
            save()
        publisher.publish(message)

    node.create_subscription(String, "/sentry/status", arm, 10)
    for name, (source, target) in links.items():
        if from_fixture:
            source = TRANSFER.get(source, source)
        _, msg_type, depth, reliability = STREAMS[name]
        qos = QoSProfile(depth=depth, reliability=reliability)
        publisher = node.create_publisher(msg_type, target, qos)
        node.create_subscription(msg_type, source,
                                 lambda message, channel=name, pub=publisher: relay(channel, pub, message),
                                 qos)
    spin_relay(node)


if __name__ == "__main__":
    if sys.argv[1] == "boot-shadow":
        startup_shadow(float(sys.argv[2]), float(sys.argv[3]), Path(sys.argv[4]),
                       "--from-fixture" in sys.argv[5:], "--driver" in sys.argv[5:])
    else:
        main(sys.argv[1], sys.argv[2], float(sys.argv[3]), Path(sys.argv[4]),
             sys.argv[5:] == ["--from-fixture"])
