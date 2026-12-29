"""Same-world RM27 peers. Separate sensor and actuator topics, with shared pose estimates for patrols."""

import json
import math
import os
from pathlib import Path
import runpy
import subprocess
import xml.etree.ElementTree as ET

import xacro
import yaml
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from std_msgs.msg import String

# Spawn at the first vertex. Cross patrol routes on both flat halves of the arena.
ROUTES = {
    "west": ((-5.15, 3.55), (-10.20, 3.27), (-10.04, -0.80), (-5.45, -0.66)),
    "west_cross": ((-8.62, -1.32), (-8.87, 3.95), (-5.65, 3.60), (-9.76, 3.46)),
    "east": ((5.05, -0.18), (10.10, -0.32), (10.11, 4.09), (5.23, 4.20)),
    "east_cross": ((8.9, 4.63), (8.98, -0.55), (5.60, -0.30), (9.97, 0.03)),
}
NAMES = ("", *ROUTES)
CHANNELS = (
    "joint_states",
    "sim/gimbal/yaw_position",
    "sim/gimbal/roll_position",
    "sim/gimbal/state",
    "sim/gimbal/set_spin",
    "sim/gimbal/set_upright",
    "livox/lidar",
    "livox/imu",
    "velodyne_points",
    "cmd_vel",
    "tf",
    "odometry",
    "sentry/status",
    "sentry/path",
    "sentry/save_map",
    "sentry/relocalize",
    "navigate_to_pose",
)


def prepare(out, launch):
    """Spawn the installed frozen model with prefixed transport topics and ROS remaps."""
    prefix = Path(os.environ["RM27_SIM_PREFIX"])
    sim = prefix / "rm_27_stimulation"
    share = sim / "share/rm_27_stimulation"
    converter = runpy.run_path(str(share / "launch/spawn_robot.launch.py"))[
        "_convex_collision_description"
    ]
    model = converter(xacro.process_file(str(share / "urdf/simulation_waking_robot.xacro")).toxml())
    channels = yaml.safe_load((share / "config/ros_gz_bridge.yaml").read_text())
    params = yaml.safe_load(
        (Path(os.environ["RM27_BASE"]) / "config/simulation/minco_params.yaml").read_text()
    )
    adapter = prefix / "ign_sim_pointcloud_tool/lib/ign_sim_pointcloud_tool/ign_sim_pointcloud_tool_node"
    for name, route in ROUTES.items():
        ns = "/" + name
        root = ET.fromstring(model)
        root.find("model").set("name", "sentry_" + name)
        for topic in root.iter():
            if topic.tag in ("topic", "odom_topic"):
                topic.text = ns + "/" + topic.text.lstrip("/")
        path = out / (name + ".sdf")
        ET.ElementTree(root).write(path, encoding="unicode")
        x, y = route[0]
        request = f"sdf_filename: {json.dumps(str(path))}, pose: {{position: {{x: {x}, y: {y}, z: 0.08}}, orientation: {{w: 1.0}}}}"
        result = subprocess.run(
            [
                "gz",
                "service",
                "-s",
                "/world/default/create",
                "--reqtype",
                "gz.msgs.EntityFactory",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                "5000",
                "--req",
                request,
            ],
            capture_output=True,
            text=True,
            timeout=10,
            check=True,
        )
        if "data: true" not in result.stdout:
            raise RuntimeError(result.stdout + result.stderr)
        bridges = [
            {**c, **{k: ns + "/" + c[k].lstrip("/") for k in ("gz_topic_name", "ros_topic_name")}}
            for c in channels
            if c["gz_topic_name"] != "/clock"
        ]
        config = out / (name + "-bridge.yaml")
        config.write_text(yaml.safe_dump(bridges))
        launch(
            name + "_bridge",
            [
                "/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge",
                "--ros-args",
                "-r",
                "__node:=" + name + "_bridge",
                "-p",
                "config_file:=" + str(config),
            ],
        )
        args = ["--ros-args", "-r", "__ns:=" + ns]
        for channel in CHANNELS:
            args.extend(["-r", "/" + channel + ":=" + ns + "/" + channel])
        options = out / (name + "-params.yaml")
        gimbal = yaml.safe_load((share / "config/gimbal_control.yaml").read_text())
        options.write_text(
            yaml.safe_dump(
                {
                    ns + "/sim_gimbal_control": gimbal["sim_gimbal_control"],
                    ns + "/ign_sim_pointcloud_tool": params["ign_sim_pointcloud_tool"],
                }
            )
        )
        launch(
            name + "_gimbal",
            [sim / "lib/rm_27_stimulation/gimbal_control.py", *args, "--params-file", options],
        )
        launch(
            name + "_lidar",
            [adapter, *args, "-r", "__node:=ign_sim_pointcloud_tool", "--params-file", options],
        )
        yield name, args


def start_nav(out, prepared, launch, node, folder, run, cuda_search=True):
    # Keep the primary stack CPU-only. Patrols may offload global search without
    # enabling a GUI or OpenCL, respecting the user's existing device mask.
    env = run.cpu_navigation_env()
    if cuda_search:
        if "CUDA_VISIBLE_DEVICES" in os.environ:
            env["CUDA_VISIBLE_DEVICES"] = os.environ["CUDA_VISIBLE_DEVICES"]
        else:
            env.pop("CUDA_VISIBLE_DEVICES", None)
    base = yaml.safe_load((run.ROOT / "config/navigation.yaml").read_text())["sentry_navigation"][
        "ros__parameters"
    ]
    for name, args in prepared:
        params = dict(
            base,
            share_estimate=True,
            peer_namespaces=["/" + k if k else "" for k in NAMES if k != name],
            team_side=-1 if ROUTES[name][0][0] < 0 else 1,
            max_speed=1.65,
            slope_speed=1.5,
            terrain=str(folder),
            rolling_goals=True,
            cuda_search=cuda_search,
        )
        path = out / (name + "-nav.yaml")
        path.write_text(yaml.safe_dump({"/" + name + "/sentry_navigation": {"ros__parameters": params}}))
        launch(name, [node, *args, "--params-file", path], env=env)


class Patrol:
    def __init__(self, node, name):
        self.name = name
        self.node = node
        self.client = ActionClient(node, NavigateToPose, "/" + name + "/navigate_to_pose")
        node.create_subscription(String, "/" + name + "/sentry/status", self.update, 2)
        self.route = ROUTES[name]
        self.index = 0
        self.state = {}
        self.busy = False
        self.serial = 0
        self.next_send = 0.0
        self.last_fix = None

    def update(self, msg):
        self.state = json.loads(msg.data)
        if self.state["trusted"]:
            self.last_fix = self.state["t"]

    def ready(self, t):
        return (
            self.state.get("trusted")
            and "pose" in self.state
            and -0.1 <= t - self.state["t"] < 0.6
            and self.client.server_is_ready()
        )

    def tick(self, t):
        if not self.ready(t) or t < self.next_send:
            return
        dest = self.route[self.index]
        if self.busy and (
            self.state["phase"] != "DRIVE"
            or self.state["gate"] != -1
            or self.state["left"] > 1.05
            or math.dist(self.state["pose"][:2], dest) > 0.85
        ):
            return
        self.index = (self.index + 1) % len(self.route)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = self.route[self.index]
        goal.pose.pose.orientation.w = 1.0
        self.serial += 1
        serial = self.serial
        self.busy = True
        self.next_send = t + 0.4

        def finish(f):
            if self.serial == serial:
                self.busy = False
                if f.result().status != 4:
                    print("PATROL", self.name, "retry", f.result().result.error_msg, flush=True)

        def accepted(f):
            if self.serial != serial:
                return
            handle = f.result()
            if not handle.accepted:
                self.busy = False
                print("PATROL", self.name, "rejected", flush=True)
            else:
                handle.get_result_async().add_done_callback(finish)

        self.client.send_goal_async(goal).add_done_callback(accepted)
