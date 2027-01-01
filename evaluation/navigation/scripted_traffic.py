"""Clock-driven RMUC shuttles. Never subscribe to vehicle poses or plans."""
import json
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

# Endpoints and period in simulation seconds. Distinct cycles prevent convoys.
LANES = (
    ((-9.72, 2.24), (-9.72, 3.64), 6.4),
    ((-8.68, 3.40), (-6.31, 3.40), 9.4),
    ((-7.94, -.65), (-5.13, -.65), 10.8),
    ((-9.58, -1.08), (-9.58, 1.00), 8.6),
    ((-5.75, .42), (-5.75, 2.56), 8.8),
    ((9.14, 3.14), (9.14, 4.56), 7.8),
    ((5.10, -1.33), (5.80, -.22), 6.8),
    ((6.85, -.25), (9.97, -.25), 12.6),
    ((5.28, 4.14), (7.78, 4.14), 10.4),
    ((11.88, 3.5), (11.88, 5.7), 10.2),
)


HIGHLAND = (
    ((-2.98, -.24), (-2.98, 3.13), 12.4),
    ((2.91, 3.15), (2.91, -.21), 13.2),
    ((-2.12, 4.39), (-.61, 4.39), 6.2),
    ((2.55, 4.39), (.67, 4.39), 7.7),
    ((-.55, 5.76), (-1.60, 5.76), 5.4),
    ((.64, 5.76), (2.00, 5.76), 5.8),
    ((-1.96, -1.24), (1.85, -1.24), 14.4),
    ((1.50, -2.44), (-1.90, -2.44), 12.9),
)
OUTER = (
    ((-11.68, -4.43), (-11.68, -.95), 13.2),
    ((-12.96, .1), (-12.96, 3.08), 11.6),
    ((13.01, .35), (13.01, 3.12), 10.2),
    ((12.95, 4.33), (12.95, 5.56), 5.2),
)
# Lateral sweeps across gate 3 and gate 2 approaches. Each pauses on
# the centreline before clearing the portal, regardless of S1's state.
BLOCKERS = (
    ((6.08, 5.35), (4.64, 5.35), 21.0),
    ((-6.22, -2.29), (-4.72, -2.29), 24.0),
)
SWEEPS = (
    ((6.08, 5.09), (4.64, 5.09), 16.0),
    ((-6.22, -1.99), (-4.72, -1.99), 19.0),
)
DENSE = LANES + HIGHLAND + OUTER + BLOCKERS
SWEEP_TRAFFIC = LANES + HIGHLAND + OUTER + SWEEPS
# Leave the western highland approach and the east diagonal open.
MEDIUM = tuple(LANES[i] for i in (0, 2, 3, 4, 5, 7, 8, 9)) + tuple(
    HIGHLAND[i] for i in (1, 3, 4, 6)) + SWEEPS
PROFILES = {"pulse": DENSE, "closed": DENSE, "sweep": SWEEP_TRAFFIC,
            "medium": MEDIUM, None: LANES}


def blocker_speed(lane, elapsed):
    a, b, period = lane
    t = elapsed % period
    if t < 3.:
        return speed((a, b, 6.), t)
    release = 5. if lane in SWEEPS else 7.
    if release <= t < release+3.:
        return speed((b, a, 6.), t-release)
    return 0., 0.


def course(flow):
    # Approach the low southern lane from its flat diagonal, even after a
    # detour onto the elevated outer road. Regular rolling handoffs apply.
    i = next(i for i, item in enumerate(flow) if item[0] == "south_inner")
    return flow[:i] + [["east_diagonal", 4.08, -2.60],
                       ["south_portal", 2.18, -4.29]] + flow[i:]


def vehicle_sdf(start, prefix, elevation=0., blocker=False, observer=None, first=False):
    from actors import vehicle
    model = ET.fromstring(vehicle(*start, prefix))
    if observer:
        wrapper, original = observer
        body = model.find("model")
        odom = body.find("plugin[@name='rm_27_stimulation::GroundTruthOdometrySystem']")
        if first:
            dispatcher = ET.Element("plugin", filename=str(wrapper), name="rm27_demo::Dispatcher")
            body.insert(list(body).index(odom), dispatcher)
        odom.set("filename", str(wrapper))
        odom.set("name", "rm27_demo::Reader")
        ET.SubElement(odom, "observer_library").text = str(original)
    if elevation:
        model.find("model/pose").text = f"{start[0]} {start[1]} {elevation+.16} 0 0 0"
    # Give the low vehicles contrast against both the ramp and the asphalt.
    material = model.find(".//link[@name='body']/visual/material")
    ET.SubElement(material, "diffuse").text = "1 0.34 0.025 1"
    ET.SubElement(material, "emissive").text = "0.48 0.085 0.004 1"
    if blocker:
        material.find("emissive").text = ".85 .008 .02 1"
        material.find("diffuse").text = ".95 .01 .01 1"
    elif elevation:
        material.find("emissive").text = ".01 .38 .42 1"
        material.find("diffuse").text = ".01 .72 .85 1"
    return ET.tostring(model, encoding="unicode")


def speed(lane, elapsed):
    a, b, period = lane
    rate = math.pi / period * math.sin(2*math.pi*elapsed/period)
    return tuple((y-x)*rate for x, y in zip(a, b))


class Shuttles:
    def __init__(self, node, launch, out, pressure=None, observer=None):
        from ament_index_python.packages import get_package_prefix
        from geometry_msgs.msg import Twist
        self.node = node
        self.pressure = pressure
        self.lanes = PROFILES[pressure]
        self.blockers = SWEEPS if pressure in ("sweep", "medium") else BLOCKERS
        self.start = None
        self.commands = []
        topics = []
        names = []
        for i, lane in enumerate(self.lanes):
            a, b, _ = lane
            if lane in self.blockers and pressure == "closed":
                a = b
            z = .30 if lane in HIGHLAND else 0.
            name = f"shuttle_{i+1:02d}"
            names.append(name)
            prefix = "/"+name
            result = subprocess.run(["gz", "service", "-s", "/world/default/create",
                "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000", "--req", "sdf: "+json.dumps(vehicle_sdf(a, prefix, z, lane in self.blockers, observer, i == 0))],
                text=True, capture_output=True, check=True, timeout=10)
            if "data: true" not in result.stdout:
                raise RuntimeError(name + result.stderr + result.stdout)
            self.commands.append((node.create_publisher(Twist, prefix+"/cmd_vel", 1), Twist()))
            topics.extend([prefix+"/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                           prefix+"/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"])
        bridge = Path(get_package_prefix("ros_gz_bridge"))/"lib/ros_gz_bridge/parameter_bridge"
        launch("shuttle_bridge", [str(bridge), *topics])
        if observer:
            launch("observer", [observer[0].with_name("shuttle_log"), out/"traffic.jsonl", *names])
        else:
            launch("observer", ["python3", Path(__file__).with_name("fleet_log.py"),
                                out/"traffic.jsonl", "", *names])
        self.timer = node.create_timer(.02, self.tick)

    def tick(self):
        if self.start is None:
            return
        elapsed = self.node.get_clock().now().nanoseconds*1e-9-self.start
        for lane, (pub, cmd) in zip(self.lanes, self.commands):
            if lane in self.blockers:
                velocity = (0., 0.) if self.pressure == "closed" else blocker_speed(lane, elapsed)
            else:
                velocity = speed(lane, elapsed)
            cmd.linear.x, cmd.linear.y = velocity
            pub.publish(cmd)
