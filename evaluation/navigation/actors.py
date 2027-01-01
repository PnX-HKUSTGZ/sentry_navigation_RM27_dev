"""Independent Gazebo test fixture. No actor topic is a navigation input.

Dimensions and drive constants follow the f7d5554 validation vehicle in
tools/stimulation/vehicle_avoidance_scenario.py. No pose reset of the sentry.
"""
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as xml

import numpy as np
import yaml
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

from challenge import VehicleScript, shuttle

SCENARIOS = {
    "parked": (-9.7, 3.2, 0., 0., 0.),
    "crossing": (-9.7, 2.2, 0., .60, 2.45),
    "oncoming": (-8.6, 3.2, -.60, 0., 5.3),
    "stop": (-9.7, 2.2, 0., .60, 1.68),
    "reverse": (-9.7, 3.68, 0., -.55, 2.6),
    "fast": (-9.40, 1.46, 0., 1.38, 1.78),
    "weave": [(-10.22, 3.52, 0., -.60, 2.2), (-8.48, 2.37, 0., .58, 2.5)],
    "traffic": [(-10.19, 2.18, 0., .72, 2.10), (-8.47, 3.65, 0., -.62, 2.55),
                (-9.31, .65, 0., .27, 3.90)],
    # Elapsed seconds since action dispatch. No event depends on robot
    # position or navigation output. Gaps in the schedule command a stop.
    "restart": VehicleScript(-9.72, 2.18, (
        (0., 1.25, 0., .80), (2.65, 4.40, 0., .64))),
    "reversal": VehicleScript(-9.80, 3.83, (
        (0., 1.45, 0., -.92), (1.80, 3.67, 0., .76))),
    "cut_in": VehicleScript(-9.88, 1.72, (
        (.52, 1.82, 0., 1.20), (1.82, 3.42, .72, .12))),
    "junction": [
        VehicleScript(-8.50, 3.28, ((0., 1.57, -.84, 0.), (1.57, 3.33, 0., -.88))),
        VehicleScript(-8.35, 1.75, ((1.02, 3.60, 0., .85),))],
}
# Single-leg entrance tests. The ordinary route goes through the inner
# north lane. The long lane remains open if the first one is blocked.
# Timed motions use only the elapsed mission clock.
ENTRANCE_TESTS = {
    "queue": (-2.55, 7.60, 0., 0., 0.),
    "in_lane": (-1.37, 7.60, 0., 0., 0.),
    "joining": (-2.70, 6.55, 0., .42, 2.45, 3.2),
    # A second entrance approach can conflict with the sentry after
    # its initial look. Move back through the same space without
    # consulting its pose, plan, phase, or commands.
    "leave_queue": VehicleScript(-2.72, 7.54, ((3.15, 5.20, 0., -.58),)),
    "swing_back": VehicleScript(-2.75, 6.40, (
        (1.42, 3.04, 0., .69), (4.32, 6.02, 0., -.66))),
    "late_merge": VehicleScript(-2.73, 6.45, (
        (2.64, 4.16, 0., .73), (6.30, 8.18, 0., -.61))),
}
SCENARIOS.update(ENTRANCE_TESTS)
# Extended runs use one clock across multiple goals. Motions and spawn
# locations are fixed before launch, independent of the navigation estimate.
# The stationary vehicle changes location between training and competition.
COURSE_ACTORS = {"patrol": "survey", "patrol_all": "survey_all", "rematch": "field",
                 "field_traffic": "six_gate",
                 "adjacent": "side_stop", "occupied": "side_stop", "pull_out": "side_stop"}
SCENARIOS.update({
    # Five independent vehicle bodies in open areas of the adapted maps.
    # One dispatch clock, even if arrival at a junction is early or late.
    "field_traffic": [
        shuttle((-9.70, 2.33), (-9.70, 3.70), 1.60, .70, (.10, 1)),
        shuttle((9.15, 3.18), (9.15, 4.59), 1.95, .50, (27., 5)),
        shuttle((4.22, -2.74), (5.81, -.42), 3.20, .60, (34., 3), (108., 3)),
        shuttle((-4.61, 5.62), (-3.40, 5.62), 1.80, .80, (65., 4)),
        shuttle((-7.80, -.64), (-5.25, -.64), 3., .60, (69., 4)),
    ],
    # Fixed placements separate variation in the actor's final odometry
    # from the near-goal decision. Occupied is a negative control.
    "adjacent": [(-9.70, 2.39, 0., 0., 0.)],
    "occupied": [(-9.86, 2.72, 0., 0., 0.)],
    "pull_out": VehicleScript(-9.70, 2.39, ((2.35, 5.55, 0., .56),)),
    "patrol": [
        (-9.55, 2.35, 0., .57, 2.40, 1.),
        (-10.27, .60, .54, 0., 2.30, 2.75),
        (11.35, 3.52, 0., 0., 0.),
    ],
    "rematch": [
        (-9.70, 3.55, 0., -.55, 2.25, .60),
        (-8.25, 3.40, 0., 0., 0.),
        (11.82, 4.51, 0., 0., 0.),
    ],
})
SCENARIOS["patrol_all"] = SCENARIOS["patrol"]
# Exercise the same lateral crossing on both sides of a direction
# change. These clocks are fixed before launch, including the run-in
# from the normal spawn point to centre_west.
FIELD_ONLY = {"field_traffic"}
# Prefixes with exactly the same five scripts as the circuit. Even
# parked vehicles in the distance can affect association and replans.
for scenario, course in (("field_opening_multi", "opening_turn"), ("field_east_multi", "east_return")):
    FIELD_ONLY.add(scenario)
    SCENARIOS[scenario] = SCENARIOS["field_traffic"]
    COURSE_ACTORS[scenario] = course
# Independent full-lap checks. Shift the clocks of the four remote
# vehicles together; the first encounter, speeds, pauses, number of
# passes, maps, goals and acceptance criteria all stay unchanged.
for scenario, advance in (("field_traffic_early", 1.65), ("field_traffic_late", -1.65)):
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "six_gate"
    first_car, *others = SCENARIOS["field_traffic"]
    SCENARIOS[scenario] = [first_car, *(
        VehicleScript(car.x, car.y, tuple(
            (a-advance, b-advance, x, y) for a, b, x, y in car.segments
        )) for car in others
    )]
# Stop scoring after the third goal to isolate the first east crossing.
# Keep the other four clocks identical to the late circuit. The middle
# case is its exact prefix, including the return of the north shuttle.
for start_ms in range(26250, 31051, 400):
    scenario = f"field_junction_{start_ms}"
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "east_junction"
    fleet = SCENARIOS["field_traffic_late"].copy()
    east = fleet[1]
    shift = (start_ms-28650)/1000.
    fleet[1] = VehicleScript(east.x, east.y, tuple(
        (a+shift, b+shift, x, y) for a, b, x, y in east.segments))
    SCENARIOS[scenario] = fleet
# Keep a moving object in view beyond the exit. These are separate
# fixtures for the existing two-direction ramp courses.
FIELD_ONLY.update(("field_south_guard", "field_north_guard"))
COURSE_ACTORS.update(field_south_guard="ramp_south", field_north_guard="ramp_north")
SCENARIOS["field_south_guard"] = shuttle((-5.25, -.64), (-7.80, -.64), 3., .60,
                                          (18., 1), (38., 1))
SCENARIOS["field_north_guard"] = shuttle((9.15, 3.18), (9.15, 4.59), 1.95, .50, (8., 10))
# Reuse the first car and destination of the full circuit. Vary the
# standstill at its turning point independently of both vehicles' poses.
for delay_ms in (250, 450, 700, 950, 1250, 1550):
    scenario = f"field_opening_{delay_ms}"
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "opening_turn"
    SCENARIOS[scenario] = shuttle((-9.70, 2.33), (-9.70, 3.70), 1.60, delay_ms/1000., (.10, 1))
# Isolate the oblique shuttle during the first four goals of the loop.
# Vary its start on the fixed dispatch clock, without any pose feedback.
for start_ms in (28500, 29100, 29700, 30300, 30900, 31500, 32800, 33400, 34000, 34600, 35200):
    scenario = f"field_diagonal_{start_ms}"
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "east_return"
    SCENARIOS[scenario] = shuttle((4.22, -2.74), (5.81, -.42), 3.20, .60,
                                  (start_ms/1000., 3))
for start_ms in (5000, 6000, 7000, 8000, 9000, 10000):
    scenario = f"field_west_{start_ms}"
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "west_return"
    SCENARIOS[scenario] = shuttle((-7.80, -.64), (-5.25, -.64), 3., .60, (start_ms/1000., 2))
# Observe the last return of the diagonal shuttle while the sentry
# raises its head and looks for a way out on the upper landing.
for start_ms in range(7800, 15001, 900):
    scenario = f"field_exit_{start_ms}"
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "south_exit"
    SCENARIOS[scenario] = shuttle((4.22, -2.74), (5.81, -.42), 3.20, .60, (start_ms/1000., 1))
for scenario, start in (("field_turn_early", 11.), ("field_turn", 14.), ("field_turn_late", 17.)):
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "north_return"
    SCENARIOS[scenario] = shuttle((-4.61, 5.62), (-3.40, 5.62), 1.80, .80, (start, 4))
# Short five-vehicle diagnostic for the last two goals of the northern
# run. Keep the four-second stagger between the two western shuttles.
# The approach from spawn and sensor history differ from a full lap.
for start in range(12, 20):
    scenario = f"field_turn_group_{start}"
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "north_return"
    fleet = SCENARIOS["field_traffic"]
    offset = fleet[3].segments[0][0] - start
    SCENARIOS[scenario] = fleet[:3] + [
        VehicleScript(car.x, car.y, tuple(
            (a-offset, b-offset, vx, vy) for a, b, vx, vy in car.segments
        )) for car in fleet[3:]
    ]
    # The two-goal course never visits either eastern intersection.
    # Isolate the two western shuttles so both must actually be seen.
    # Score the full five-vehicle mission separately on six_gate.
    pair = f"field_turn_pair_{start}"
    FIELD_ONLY.add(pair)
    COURSE_ACTORS[pair] = "north_return"
    SCENARIOS[pair] = SCENARIOS[scenario][3:]
# A full-width interruption around the end of the leg. Trigger off
# the action clock, never off the location of the vehicle under test.
for start in (19, 21, 23):
    scenario = f"field_turn_extended_{start}"
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "north_return"
    SCENARIOS[scenario] = shuttle((-4.61, 5.62), (-3.40, 5.62), 1.80, .80, (start, 4))
# Longer end stops challenge the distinction between temporary rest
# and a parked vehicle. Schedule the second return at 29.5 s in each
# scenario. The last departure is still independent of the sentry.
for pause_ms in (1150, 1500, 1900):
    scenario = f"field_turn_pause_{pause_ms}"
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "north_return"
    pause = pause_ms/1000.
    SCENARIOS[scenario] = shuttle((-4.61, 5.62), (-3.40, 5.62), 1.80, pause,
                                  (29.5-7.20-3*pause, 3))
# Round-trip to the same parking bay, changing only the time at
# which the neighbour pulls out. The clock never uses the ego pose.
# Continue beyond the original 8.9 s sweep to check whether a controller
# has only shifted the vulnerable handoff to the next observation cycle.
for start_ms in (5500, 5900, 6200, 6500, 6800, 7100, 7400, 7700, 8000, 8300, 8600, 8900,
                 9200, 9500, 9800, 10100, 10400, 10700, 11000, 11300, 11600):
    scenario = f"field_pull_{start_ms}"
    start = start_ms/1000.
    FIELD_ONLY.add(scenario)
    COURSE_ACTORS[scenario] = "side_stop"
    SCENARIOS[scenario] = VehicleScript(-9.70, 2.39, ((start, start+3.20, 0., .56),))
# Move the same neighbour before, during and after the usual braking
# approach. No trigger follows the live pose or waits for a successful stop.
for scenario, start in (("pull_out_early", 1.60), ("pull_out_mid", 3.20), ("pull_out_late", 4.40),
                        ("pull_out_turn", 5.60), ("pull_out_finish", 6.80)):
    COURSE_ACTORS[scenario] = "side_stop"
    SCENARIOS[scenario] = VehicleScript(-9.70, 2.39, ((start, start+3.20, 0., .56),))
PREFIX = "/validation_vehicle"


def element(parent, tag, value=None, **attrs):
    node = xml.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def body(model, name, mass, inertia, shape, params, color):
    link = element(model, "link", name=name)
    inertial = element(link, "inertial")
    element(inertial, "mass", mass)
    tensor = element(inertial, "inertia")
    for key, value in zip(["ixx", "iyy", "izz"], inertia):
        element(tensor, key, value)
    for kind in ["collision", "visual"]:
        item = element(link, kind, name=name+"_"+kind)
        geom = element(element(item, "geometry"), shape)
        element(geom, *params)
        if kind == "visual":
            element(element(item, "material"), "ambient", color)
        else:
            ode = element(element(element(item, "surface"), "friction"), "ode")
            for tag in ["mu", "mu2"]:
                element(ode, tag, .02)
    return link


def vehicle(x, y, prefix=PREFIX):
    sdf = xml.Element("sdf", version="1.9")
    model = element(sdf, "model", name=prefix[1:])
    element(model, "pose", f"{x} {y} 0.16 0 0 0")
    body(model, "body", 5, (.1, .16, .24), "box", ("size", ".60 .46 .16"), ".8 .03 .03 1")
    for i in range(4):
        name = f"wheel_{i}"
        wheel = body(model, name, .1, [.000256]*3, "sphere", ("radius", .08), ".03 .03 .03 1")
        element(wheel, "pose", f"{.22 if i >= 2 else -.22} {.18 if i%2 else -.18} -.08 0 0 0")
        joint = element(model, "joint", name="joint_"+name, type="ball")
        element(joint, "parent", "body")
        element(joint, "child", name)
    plugins = [
        ("cmd_vel_pose_control", "CmdVelPoseControl",
         dict(topic=prefix+"/cmd_vel", body_frame="false", command_timeout=.3, linear_velocity_gain=25,
              linear_velocity_integral_gain=15, angular_velocity_gain=8, max_planar_force=35,
              max_planar_integral_force=15, max_yaw_torque=8)),
        ("ground_truth_odometry", "GroundTruthOdometry",
         dict(odom_topic=prefix+"/odometry", robot_base_frame=prefix[1:], odom_publish_frequency=50)),
    ]
    for library, name, values in plugins:
        plugin = element(model, "plugin", filename=f"librm27_{library}_system.so",
                         name=f"rm_27_stimulation::{name}System")
        for k, v in values.items():
            element(plugin, k, v)
    return xml.tostring(sdf, encoding="unicode")


def xy_time(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    a = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return m.header.stamp.sec + m.header.stamp.nanosec*1e-9, p.x, p.y, a


def vertices(poly, poses):
    c, s = np.cos(poses[:, 3]), np.sin(poses[:, 3])
    rot = np.stack((c, -s, s, c), axis=1).reshape(-1, 2, 2)
    return poses[:, None, 1:3] + np.einsum("nij,kj->nki", rot, poly)


def signed_gap(a, b):
    # Separating axis test, in metres. A positive value is a lower bound on
    # distance, negative means the two *projected hulls* intersect.
    margin = np.full(len(a), -np.inf)
    for hull in (a, b):
        for e in np.moveaxis(np.roll(hull, -1, axis=1)-hull, 1, 0):
            u = np.column_stack((-e[:, 1], e[:, 0]))/np.linalg.norm(e, axis=1)[:, None]
            pa = np.einsum("nki,ni->nk", a, u)
            pb = np.einsum("nki,ni->nk", b, u)
            gap = np.maximum(pa.min(axis=1)-pb.max(axis=1), pb.min(axis=1)-pa.max(axis=1))
            margin = np.maximum(margin, gap)
    return margin


class Vehicle:
    def __init__(self, score, key, index, specification):
        self.monitor = score
        self.pose = []
        self.key = key
        self.start = None
        self.index = index
        if isinstance(specification, VehicleScript):
            self.script = specification
        else:
            x, y, vx, vy, duration, *offset = specification
            delay = offset[0] if offset else 0.
            self.script = VehicleScript(x, y, ((delay, delay+duration, vx, vy),) if duration else ())
        x, y = self.script.x, self.script.y
        prefix = PREFIX + ("_" + str(index) if index else "")
        self.pub = score.node.create_publisher(Twist, prefix+"/cmd_vel", 1)
        score.node.create_subscription(Odometry, prefix+"/odometry",
                                       lambda m: self.pose.append(xy_time(m)), qos_profile_sensor_data)
        score.node.create_timer(.04, self.move)
        self.topics = [prefix+"/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                       prefix+"/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"]
        request = "sdf: "+json.dumps(vehicle(x, y, prefix))
        result = subprocess.run(["gz", "service", "-s", "/world/default/create",
                                 "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
                                 "--timeout", "5000", "--req", request],
                                capture_output=True, text=True, timeout=10, check=True)
        if "data: true" not in result.stdout:
            raise RuntimeError(result.stdout+result.stderr)

    def move(self):
        cmd = Twist()
        if self.start is not None:
            cmd.linear.x, cmd.linear.y = self.script.velocity(self.monitor.now()-self.start)
        self.pub.publish(cmd)

    def measure(self, start, finish):
        out = self.monitor.out
        own = np.array([xy_time(m) for m in self.monitor.truth if start <= xy_time(m)[0] <= finish])
        other = np.asarray(self.pose)
        selected = np.searchsorted(other[:, 0], own[:, 0])
        selected = np.clip(selected, 1, len(other)-1)
        i = np.where(other[selected, 0]-own[:, 0] < own[:, 0]-other[selected-1, 0], selected, selected-1)
        valid = np.abs(own[:, 0]-other[i, 0]) < .03
        config = Path(os.environ["RM27_BASE"])/"config/simulation/minco_params.yaml"
        polygon = yaml.safe_load(config.read_text())["planner_server"]["ros__parameters"]["MincoPlanner"][
            "safety"]["footprint_points"]
        ego = vertices(np.array(polygon).reshape(-1, 2), own[valid])
        fixture = vertices(np.array([[-.30, -.26], [.30, -.26], [.30, .26], [-.30, .26]]), other[i[valid]])
        gaps = signed_gap(ego, fixture)
        with (out/(f"actor_{self.index}.csv" if self.index else "actor.csv")).open("w") as f:
            writer = csv.writer(f)
            writer.writerow(["t", "actor_x", "actor_y", "actor_yaw", "gap"])
            writer.writerows(np.column_stack((own[valid, 0], other[i[valid], 1:], gaps)))
        matched, moving = [], []
        for d in self.monitor.diagnostics:
            if not start-.45 <= d["t"] <= finish:
                continue
            for _, x, y, vx, vy, _, t, _ in d["tracks"]:
                index = np.argmin(np.abs(other[:, 0]-t))
                if (d["t"]-t < .38 and abs(other[index, 0]-t)<.05 and
                        math.dist([x, y], other[index, 1:3]) < .65):
                    matched.append(d["t"])
                    if math.hypot(vx, vy) > .15:
                        moving.append(d["t"])
                    break
        return dict(scenario=self.key, samples=int(valid.sum()), coverage=float(valid.mean()),
                    min_gap_m=float(gaps.min()), overlap_samples=int((gaps <= 0).sum()),
                    matched=len(matched), moving=len(moving),
                    first_detection_s=min(matched)-start if matched else None,
                    actor_travel_m=math.dist(other[i[0], 1:3], other[i[-1], 1:3]),
                    actor_path_m=float(np.linalg.norm(np.diff(other[i[valid], 1:3], axis=0), axis=1).sum()))


class Actor:
    """Timed obstacle group. Its motion is independent of the sentry trajectory."""
    def __init__(self, score, launch, key):
        self.key = key
        specs = SCENARIOS[key]
        self.vehicles = [Vehicle(score, key, i, spec) for i, spec in enumerate(
            specs if isinstance(specs, list) else [specs])]
        # Hold the bridge PID itself. SIGINT to a standalone ros2 CLI
        # session may leave its child running until the cleanup timeout.
        bridge = Path(get_package_prefix("ros_gz_bridge"))/"lib/ros_gz_bridge/parameter_bridge"
        launch([str(bridge),
                *(topic for v in self.vehicles for topic in v.topics)], "actor.log")

    def ready(self):
        return all(len(v.pose) >= 35 for v in self.vehicles)

    def begin(self, start):
        for v in self.vehicles:
            if v.start is None:
                v.start = start

    def measure(self, start, finish):
        results = [v.measure(start, finish) for v in self.vehicles]
        if len(results) == 1:
            return results[0]
        # Each target must be detected at least once. The worst separation
        # over all targets is the separation of the scenario.
        return dict(scenario=self.key, vehicles=results, samples=min(r["samples"] for r in results),
                    min_gap_m=min(r["min_gap_m"] for r in results),
                    coverage=min(r["coverage"] for r in results),
                    matched=min(r["matched"] for r in results),
                    moving=min(r["moving"] for r in results),
                    overlap_samples=sum(r["overlap_samples"] for r in results))
