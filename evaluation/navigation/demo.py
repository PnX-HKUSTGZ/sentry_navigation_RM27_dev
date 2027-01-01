"""RViz goal input for the frozen simulator, using the normal sensor-only navigator."""
import argparse
import contextlib
import fcntl
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

import run
import telemetry
from circuit import FLAT_STOPS, FLOW, Loop
from priors import WORK, default_prior, names


def display_map(folder, meta):
    """Render the navigator's own prior. Grey indicates height or restricted clearance."""
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    info = grid.info
    info.width, info.height = meta["width"], meta["height"]
    info.resolution = float(meta["resolution"])
    info.origin.position.x, info.origin.position.y = map(float, meta["origin"])
    info.origin.orientation.w = 1.
    cells = np.fromfile(folder/"terrain.bin", "<f4").reshape(info.height*info.width, 4)
    z, ceiling, slope, blocked = cells.T
    pixels = np.clip(z*90, 0, 35).astype(np.int8)
    pixels[slope > .085] = 45
    pixels[ceiling < .45] = 60
    pixels[blocked != 0] = 100
    grid.data.frombytes(pixels.tobytes())
    return grid


def target(msg, heading):
    """A point keeps current yaw. A dragged pose supplies its own final yaw."""
    if msg.header.frame_id != "map":
        raise ValueError("RViz Fixed Frame must be map")
    result = NavigateToPose.Goal()
    result.pose.header = msg.header
    pose = result.pose.pose
    if isinstance(msg, PointStamped):
        position = msg.point
        pose.orientation.z = math.sin(heading/2)
        pose.orientation.w = math.cos(heading/2)
    else:
        position = msg.pose.position
        pose.orientation = msg.pose.orientation
    pose.position.x, pose.position.y = position.x, position.y
    return result


class Console(Node):
    def __init__(self, grid, loop=None):
        super().__init__("sentry_rviz", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.display = None
        if grid is not None:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched)
            self.map_pub.publish(grid)
            self.display = self.create_publisher(MarkerArray, "/sentry/display", 1)
        self.lap_wall_start = None
        self.loop = loop
        self.patrols = []
        self.shuttles = None
        self.started = False
        self.limit = None
        self.done = False
        self.failed = False
        self.last_fix = time.monotonic()
        self.record_path = None
        self.lap_start = None
        self.passed_gates = []
        self.handoffs = []
        self.settled = 0
        self.active_since = None
        self.last_status = time.monotonic()
        self.was_ready = False
        self.state = {}
        self.serial = 0
        self.destination = None
        self.result = "READY"
        self.create_subscription(String, "/sentry/status", self.status, 5)
        self.create_subscription(PoseStamped, "/goal_pose", self.send, 1)
        self.create_subscription(PointStamped, "/clicked_point", self.send, 1)
        self.create_timer(.04, self.draw)

    def status(self, msg):
        data = json.loads(msg.data)
        if data["t"] < self.state.get("t", 0):
            self.failed = bool(self.loop)
            self.loop = None
            self.serial += 1
            self.destination = None
            self.result = "READY"
        self.last_status = time.monotonic()
        self.state = data
        if hasattr(self, "audit"):
            print(msg.data, file=self.audit)
        if data["trusted"]:
            self.last_fix = time.monotonic()
        if self.loop:
            pending = self.loop.pending
            self.loop.observe(data)
            if (pending and pending[2] and self.loop.pending is None and
                    (not data.get("fixed_fold") or data.get("why") == "FOLDED_EXIT")):
                self.passed_gates.append(pending[0])
                print(f'CLEAR {pending[0]} t={data["t"]:.2f}', flush=True)
            if self.result is None and self.loop.passing(data) and self.ready():
                speed = math.hypot(*data["velocity"][:2])
                self.handoffs.append(round(speed, 2))
                print(f'PASS t={data["t"]:.2f} speed={speed:.2f} left={data["left"]:.2f}', flush=True)
                self.advance()
                self.dispatch()

    def advance(self):
        lap = self.loop.lap
        boundary = self.loop.index in (0, len(self.loop.route)-1)
        missing = self.loop.arrived(self.get_clock().now().nanoseconds*1e-9)
        if missing:
            self.result = "MISSING GATES " + str(missing)
            print(self.result, flush=True)
            self.loop = None
            self.failed = True
        if boundary:
            t = self.state["t"]
            wall = time.monotonic()
            if self.lap_start is not None:
                elapsed = wall - self.lap_wall_start
                print(f"LAP_TIMING lap={lap} wall_s={elapsed:.3f} rtf={(t-self.lap_start)/elapsed:.4f}", flush=True)
                row = dict(lap=lap, start=self.lap_start, end=t,
                           seconds=round(t-self.lap_start,3), missing=missing,
                           gates=self.passed_gates, handoff_mps=self.handoffs,
                           waypoint_stops=self.settled)
                if self.loop.flat_stops:
                    row["course"] = "flat_stops"
                print("LAP_COMPLETE", json.dumps(row), flush=True)
                if self.record_path:
                    with (self.record_path/"laps.jsonl").open("a") as f:
                        print(json.dumps(row), file=f)
                if self.limit and lap >= self.limit:
                    self.done = True
            self.lap_wall_start = wall
            self.lap_start = t
            self.passed_gates = []
            self.handoffs = []
            self.settled = 0

    def dispatch(self):
        if self.done or not self.loop or not self.ready():
            return
        now = self.get_clock().now()
        if self.shuttles and self.shuttles.start is None:
            if not all(pub.get_subscription_count() for pub, _ in self.shuttles.commands):
                return
            self.shuttles.start = now.nanoseconds*1e-9
            print("SHUTTLES READY", self.shuttles.start, flush=True)
        if self.patrols and not self.started:
            if not all(peer.ready(now.nanoseconds*1e-9) for peer in self.patrols):
                return
            self.started = True
            print("FLEET READY",flush=True)
        item = self.loop.next_goal(now.nanoseconds*1e-9)
        if item:
            self.active_since = now.nanoseconds*1e-9
            print(f"LAP {self.loop.lap}  {item[0]}", flush=True)
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = now.to_msg()
            msg.pose.position.x, msg.pose.position.y = item[1:3]
            msg.pose.orientation.w = 1.
            self.send(msg, automatic=True)

    def ready(self):
        return (self.state.get("trusted") and "pose" in self.state and
                -.05 <= self.get_clock().now().nanoseconds*1e-9-self.state["t"] < .6 and
                self.client.server_is_ready())

    def send(self, msg, automatic=False):
        if not self.ready():
            self.get_logger().warning("等待定位与导航服务就绪，请在 READY 后重新点选。")
            return
        try:
            goal = target(msg, self.state["pose"][3])
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        if not automatic:
            self.loop = None
        p = goal.pose.pose.position
        print(f"GOAL  map ({p.x:.2f}, {p.y:.2f})", flush=True)
        self.serial += 1
        serial = self.serial
        self.destination = goal.pose.pose
        self.result = "SENDING"

        def complete(future):
            if serial != self.serial:
                return
            response = future.result()
            self.result = {GoalStatus.STATUS_SUCCEEDED: "ARRIVED",
                           GoalStatus.STATUS_CANCELED: "CANCELED"}.get(
                               response.status, "FAILED " + response.result.error_msg)
            if self.loop and self.result == "ARRIVED":
                self.settled += 1
                self.advance()
            elif self.loop:
                self.failed = True
                self.loop = None
            print(self.result, flush=True)

        def accepted(future):
            handle = future.result()
            if serial != self.serial:
                return
            if not handle.accepted:
                self.failed = bool(self.loop)
                self.loop = None
                self.result = "REJECTED"
                self.get_logger().warning("目标被拒绝，请检查定位和目标坐标。")
                return
            self.result = None
            handle.get_result_async().add_done_callback(complete)

        # The action server handles preemption, including the folded passage interlock.
        self.client.send_goal_async(goal).add_done_callback(accepted)

    def draw(self):
        ready = self.ready()
        if ready and not self.was_ready:
            print("READY  定位完成" if self.display is None else
                  "READY  定位完成，使用 RViz 的 2D Goal Pose 拖箭头，或 Publish Point 单击。", flush=True)
        self.was_ready = bool(ready)
        self.dispatch()
        t = self.get_clock().now().nanoseconds*1e-9
        for i,peer in enumerate(self.patrols):
            if self.started and not self.done:
                peer.tick(t)
                if t-peer.last_fix>6.:
                    print("LOST",peer.name,flush=True)
                    self.failed = True
        # Dispatch, through-point handoff and patrol watchdogs still run
        # on the original timer even without a display.
        if self.display is None:
            return
        markers = MarkerArray()

        def add(idx, kind, color):
            m = Marker()
            m.header.frame_id = "map"
            m.id, m.type = idx, kind
            m.pose.orientation.w = 1.
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.)
            markers.markers.append(m)
            return m

        for i, peer in enumerate(self.patrols):
            alert = peer.state.get("why") in {"PREDICTED_COLLISION","BRAKING","YIELD_CROSSING","BACK_OFF","YIELD"}
            color = (1.,.44,.02) if alert else (.88,.05,.15)
            arrow = add(10+i,Marker.ARROW,color)
            tag = add(20+i,Marker.TEXT_VIEW_FACING,color)
            if peer.ready(t):
                x,y,z,a = peer.state["pose"]
                arrow.pose.position.x,arrow.pose.position.y,arrow.pose.position.z=x,y,z+.7
                arrow.pose.orientation.z,arrow.pose.orientation.w=math.sin(a/2),math.cos(a/2)
                arrow.scale.x,arrow.scale.y,arrow.scale.z=.77,.23,.26
                tag.text = f"S{i+2}" + (" / "+peer.state["why"] if alert else "")
                tag.pose.position.x,tag.pose.position.y,tag.pose.position.z=x,y+.48,1.4
                tag.scale.z=.30
            else:
                arrow.action=tag.action=Marker.DELETE
        label = add(0, Marker.TEXT_VIEW_FACING, (.95, .98, 1.))
        label.pose.position.y = 11.25
        label.scale.z = .58
        label.text = "RMUC2027 | " + ((self.result or self.state["phase"]) if ready else "LOCALIZING")
        if ready and not self.result and self.state["gate"] >= 0:
            label.text += f" | GATE {self.state['gate']}"
        if self.shuttles:
            label.text += f" | {len(self.shuttles.commands)} SHUTTLES"
        if self.loop:
            label.text += f" | LAP {self.loop.lap} | {len(self.loop.visited)}/6"
        if self.patrols and ready:
            if self.state["why"] in {"PREDICTED_COLLISION","BRAKING","YIELD_CROSSING","BACK_OFF","YIELD"}:
                label.text += " | "+self.state["why"]
        telemetry.dashboard(add, self.state, ready, self.patrols, t)
        car = add(1, Marker.ARROW, (.03, .32, .94))
        if ready:
            x, y, z, angle = self.state["pose"]
            car.pose.position.x, car.pose.position.y, car.pose.position.z = x, y, z+.8
            car.pose.orientation.z, car.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
            car.scale.x, car.scale.y, car.scale.z = .83, .16, .30
        else:
            car.action = Marker.DELETE
        dest = add(2, Marker.ARROW, (1., .30, .04))
        if self.destination:
            dest.pose = self.destination
            dest.pose.position.z = .75
            dest.scale.x, dest.scale.y, dest.scale.z = .83, .16, .30
        else:
            dest.action = Marker.DELETE
        self.display.publish(markers)


def main():
    parser = argparse.ArgumentParser(prog="./tools/nav demo", description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--rviz-only", action="store_true", help="render Gazebo sensors headlessly")
    mode.add_argument("--headless", action="store_true", help="test the bridge without either window")
    parser.add_argument("--fast-headless", action="store_true",
                        help="headless scripted traffic with grouped Gazebo observer callbacks")
    parser.add_argument("--cuda-search", action="store_true",
                        help="allow CUDA global pose search on the primary vehicle (opt-in)")
    parser.add_argument("--map", choices=names(), default=default_prior(False), metavar="PRIOR",
                        help="updated, adapted, drawing, coarse or learned-* (default: %(default)s)")
    parser.add_argument("--flat-stops", action="store_true", help="separate flat circuit with full stops, no gates")
    parser.add_argument("--fixed-fold", action="store_true", help="fixed yaw and folded head, XY commands only")
    parser.add_argument("--circuit", action="store_true", help="repeat the continuous six-gate route until interrupted or overridden by a manual goal")
    parser.add_argument("--record", action="store_true", help="record live Gazebo and RViz windows with a fixed 3D arena view")
    traffic = parser.add_mutually_exclusive_group()
    traffic.add_argument("--shuttles",action="store_true",help="ten fixed-route vehicles without avoidance")
    traffic.add_argument("--pressure",choices=["medium","pulse","closed","sweep"],
                         help="14 (medium) or 24 scripted vehicles including highland and gate blockers")
    traffic.add_argument("--fleet",action="store_true",help="add four independent RM27 sentry patrols")
    parser.add_argument("--laps",type=int,help="stop after this many complete laps")
    parser.add_argument("--cpu", action="store_true", help="also use CPU global search for patrols")
    args = parser.parse_args()
    if args.flat_stops:
        args.circuit = True
    args.shuttles = args.shuttles or bool(args.pressure)
    if args.cuda_search and args.cpu:
        parser.error("--cuda-search conflicts with --cpu")
    observer = None
    if args.fast_headless:
        if args.rviz_only or args.record or not args.shuttles:
            parser.error("--fast-headless requires --shuttles or --pressure and no windows")
        args.headless = True
        build = run.ROOT/".work/headless"
        original = Path(os.environ["RM27_SIM_PREFIX"])/"rm_27_stimulation/lib"
        observer = ((build/"librm27_shuttle_observer.so").resolve(strict=True),
                    (original/"librm27_ground_truth_odometry_system.so").resolve(strict=True))
        if not os.access(build/"shuttle_log", os.X_OK):
            parser.error("missing observer executable, build using tools/nav demo --fast-headless")

    if (args.fleet or args.shuttles or args.laps is not None) and (not args.circuit or not args.laps or args.laps<1):
        parser.error("traffic or --laps requires --circuit and positive --laps")
    if args.record and (args.rviz_only or args.headless or not os.getenv("DISPLAY")):
        parser.error("--record requires both windows on an X11 display")
    if os.environ["RM27_SIM_VERSION"] != "v2":
        parser.error("demo requires RM27_SIM_VERSION=v2")
    if not args.headless and not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        parser.error("未检测到图形桌面，请在 WSLg 或本机图形终端中启动。")
    node = Path(os.environ["NAV_BIN"])/"sentry_node"
    if not node.exists() or not (WORK/args.map/"terrain.json").exists():
        parser.error("请先运行 ./tools/nav build 并检查地图目录。")
    with (WORK/"simulation.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error("已有仿真在运行，请先关闭上一次仿真。")
        folder = (WORK/args.map).resolve(strict=True)
        meta = run.verify_map(folder)
        if args.circuit and not args.flat_stops and len(meta["gates"]) != 6:
            parser.error("六洞环线需要包含六个洞口的地图")
        flow = FLOW
        if args.flat_stops:
            flow = FLAT_STOPS
        elif args.shuttles:
            from scripted_traffic import course
            flow = course(flow)
        loop = Loop(flow, meta["gates"], flat_stops=args.flat_stops) if args.circuit else None
        grid = None if args.fast_headless else display_map(folder, meta)
        domain = str(32+secrets.randbelow(60))
        out = WORK/"demo"
        out.mkdir(exist_ok=True)
        os.environ.update(ROS_DOMAIN_ID=domain, GZ_PARTITION="demo_"+secrets.token_hex(8),
                          ROS_LOG_DIR=str(out/"ros"))
        print(f"RMUC2027  ROS_DOMAIN_ID={domain}  map={folder.name}  日志 {out}", flush=True)
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, run.request_stop)
        with contextlib.ExitStack() as stack:
            children = {}

            def launch(name, command, **options):
                log = stack.enter_context((out/(name+".log")).open("w"))
                child = subprocess.Popen(command, cwd=out, stdout=log, stderr=subprocess.STDOUT,
                                         start_new_session=True, **options)
                stack.callback(run.close, child, name == "sim")
                children[name] = child

            sim_gui = not (args.rviz_only or args.headless)
            sim, env = run.simulation_launch(sim_gui)
            graphics = ("WSLg D3D12 / NVIDIA" if env.get("GALLIUM_DRIVER") == "d3d12"
                        else "OpenGL" if sim_gui else "EGL")
            backend = "CPU + CUDA 全局搜索请求" if args.cuda_search else "CPU"
            print(f"Gazebo 请求 {graphics}  |  导航 {backend}  |  物理 CPU  |  合并旁车观测 {bool(observer)}", flush=True)
            if args.record and (args.fleet or args.shuttles):
                env["RM27_FLEET_CAPTURE"] = "1"
            launch("sim", sim, env=env)
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            stack.callback(rclpy.shutdown)
            bridge = Console(grid, None if args.record else loop)
            stack.callback(bridge.destroy_node)
            if args.fixed_fold:
                # Passive scoring only. No feedback to the action client or navigator.
                from geometry_msgs.msg import Twist
                from nav_msgs.msg import Odometry
                from rclpy.qos import qos_profile_sensor_data
                bridge.audit = stack.enter_context((out/"fixed.jsonl").open("w", buffering=1))
                commands = stack.enter_context((out/"cmd.csv").open("w", buffering=1))
                def record_command(msg):
                    print(bridge.get_clock().now().nanoseconds*1e-9, msg.linear.x, msg.linear.y,
                          msg.angular.z, file=commands)
                bridge.create_subscription(Twist, "/cmd_vel", record_command, 10)
                if not args.shuttles:
                    truth = stack.enter_context((out/"traffic.jsonl").open("w"))
                    def record_pose(msg):
                        p, q = msg.pose.pose.position, msg.pose.pose.orientation
                        stamp = msg.header.stamp
                        print(json.dumps([0, stamp.sec+stamp.nanosec*1e-9, p.x, p.y,
                                          2*math.atan2(q.z, q.w)]), file=truth)
                    bridge.create_subscription(Odometry, "/ground_truth/odometry", record_pose,
                                               qos_profile_sensor_data)
            if not args.headless:
                view=run.ROOT/"config/navigation.rviz"
                if args.record:
                    import yaml
                    layout=yaml.safe_load(view.read_text())
                    layout["Window Geometry"].update({"Width":1920,"Height":1200,"Hide Left Dock":True})
                    layout["Panels"]=[]
                    layout["Visualization Manager"]["Views"]["Current"]["Scale"]=47
                    view=out/"navigation.rviz"
                    view.write_text(yaml.safe_dump(layout,sort_keys=False))
                launch("rviz", ["rviz2", "-d", view,
                                "--ros-args", "-p", "use_sim_time:=true"], env=env if env.get("DISPLAY") else None)
            recorder = None
            if args.record or args.fleet or args.shuttles:
                # Start localization only after both windows and the first frame are in place.
                deadline = time.monotonic()+65.
                clock = bridge.get_clock()
                while not clock.ros_time_is_active or clock.now().nanoseconds < 2_000_000_000:
                    if run.stop_signal is not None:
                        return 0
                    if time.monotonic() > deadline or any(c.poll() is not None for c in children.values()):
                        raise RuntimeError("等待仿真窗口与时钟超时")
                    rclpy.spin_once(bridge, timeout_sec=.1)
            if args.record and (args.fleet or args.shuttles):
                # Wait for S1 to be live before inserting any patrols.
                from sensor_msgs.msg import PointCloud2
                from rclpy.qos import qos_profile_sensor_data
                scans = []
                sub = bridge.create_subscription(PointCloud2, "/velodyne_points",
                    lambda msg: scans.append(msg.header.stamp), qos_profile_sensor_data)
                while len(scans) < 3:
                    if run.stop_signal is not None:
                        return 0
                    if time.monotonic() > deadline:
                        raise RuntimeError("未收到主车雷达数据")
                    rclpy.spin_once(bridge, timeout_sec=.1)
                bridge.destroy_subscription(sub)
            bridge.limit = args.laps
            if args.shuttles:
                from scripted_traffic import Shuttles
                bridge.shuttles = Shuttles(bridge, launch, out, args.pressure, observer)
            if args.fleet:
                import fleet
                prepared = list(fleet.prepare(out,launch))
                bridge.patrols = [fleet.Patrol(bridge,k) for k in fleet.ROUTES]
                launch("observer",["python3",run.HERE/"fleet_log.py",out/"fleet.jsonl",*fleet.NAMES])
            if args.record:
                import recording
                dest = WORK/"recordings"/(time.strftime("%Y%m%d-%H%M%S")+"-"+domain)
                dest.mkdir(parents=True)
                recorder = recording.start(children["sim"], children["rviz"], dest)
                stack.callback(run.close, recorder)
                children["recorder"] = recorder
                bridge.record_path = dest
                bridge.loop = loop
            if args.fleet:
                fleet.start_nav(out,prepared,launch,node,folder,run,cuda_search=not args.cpu)
            nav_env = run.cpu_navigation_env()
            if args.cuda_search:
                if "CUDA_VISIBLE_DEVICES" in os.environ:
                    nav_env["CUDA_VISIBLE_DEVICES"] = os.environ["CUDA_VISIBLE_DEVICES"]
                else:
                    nav_env.pop("CUDA_VISIBLE_DEVICES", None)
            launch("nav", [node, "--ros-args", "--params-file", run.ROOT/"config/navigation.yaml",
                           "-p", f"show_planner_layers:={str(not args.headless).lower()}",
                           "-p", f"fixed_fold:={str(args.fixed_fold).lower()}",
                           "-p", f"terrain:={folder}", "-p", f"cuda_search:={str(args.cuda_search).lower()}",
                           "-p", "share_estimate:=" + str(args.fleet).lower(),
                           "-p", "rolling_goals:=" + str(args.circuit).lower()],
                   env=nav_env)
            print("等待定位。按 Ctrl+C 关闭整套仿真。", flush=True)
            deadline = time.monotonic()+65.
            lap = 1
            while run.stop_signal is None:
                for name, process in children.items():
                    if process.poll() is not None:
                        print(f"{name} 已退出 ({process.returncode})，详见 {out}/{name}.log", flush=True)
                        return process.returncode
                rclpy.spin_once(bridge, timeout_sec=.1)
                if bridge.failed:
                    return 1
                if bridge.done:
                    return 0
                if bridge.loop and bridge.active_since is None and time.monotonic() > deadline:
                    raise RuntimeError("等待初始定位超时")
                if bridge.loop and bridge.active_since is not None:
                    if (time.monotonic()-bridge.last_status > 6. or
                            time.monotonic()-bridge.last_fix > 6. or
                            bridge.get_clock().now().nanoseconds*1e-9-bridge.active_since > 80.):
                        print("FAILED  反馈或导航超时", flush=True)
                        return 1
                    if bridge.loop.lap != lap:
                        lap = bridge.loop.lap
                        if recorder:
                            recorder.send_signal(signal.SIGUSR1)


if __name__ == "__main__":
    raise SystemExit(main())
