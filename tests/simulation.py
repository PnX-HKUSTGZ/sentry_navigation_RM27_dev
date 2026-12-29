"""Exercise the real Gazebo bridge in a separate localhost ROS domain and GZ partition."""

import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import time

import psutil
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage


def probe(node, process, gt):
    messages = {}
    fixed = os.getenv("RM27_SIM_VERSION") == "v2"
    frames = set()
    base_tf_stamps = []
    cloud_stamps = []
    measurements = []
    output = "/registered_scan" if gt else "/velodyne_points"

    def seconds(stamp):
        return stamp.sec + 1e-9 * stamp.nanosec

    def receive(topic, msg):
        messages[topic] = msg
        if topic == output:
            cloud_stamps.append(seconds(msg.header.stamp))
        elif topic == "/ground_truth/odometry":
            twist = msg.twist.twist
            q = msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            measurements.append((seconds(msg.header.stamp), yaw, twist.angular.z,
                                 math.hypot(twist.linear.x, twist.linear.y)))

    topics = {
        "/clock": Clock, "/ground_truth/odometry": Odometry, "/joint_states": JointState,
        "/livox/lidar": PointCloud2, "/livox/imu": Imu,
        "/sim/gimbal/yaw_position": Float64, "/sim/gimbal/roll_position": Float64,
        "/sim/gimbal/state": String,
    }
    if gt:
        topics.update({"/odometry": Odometry, "/lidar_odometry": Odometry,
                       "/registered_scan": PointCloud2})
    else:
        topics["/velodyne_points"] = PointCloud2
    for topic, msg_type in topics.items():
        node.create_subscription(msg_type, topic, lambda msg, t=topic: receive(t, msg),
                                 1 if topic == "/velodyne_points" else qos_profile_sensor_data)

    def tf(msg):
        for t in msg.transforms:
            frames.add((t.header.frame_id, t.child_frame_id))
            if t.child_frame_id == "base_footprint":
                base_tf_stamps.append(seconds(t.header.stamp))

    node.create_subscription(TFMessage, "/tf", tf, qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf_static", tf,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    command = node.create_publisher(Twist, "/cmd_vel", 1)

    def wait(ready, timeout=30):
        end = time.monotonic() + timeout
        while not ready():
            if process.poll() is not None or time.monotonic() > end:
                raise RuntimeError(f"Simulation check failed: missing {topics.keys() - messages.keys()}, "
                                   f"TF {frames}, launch status {process.poll()}")
            rclpy.spin_once(node, timeout_sec=0.05)

    controls = [node.create_client(SetBool, "/sim/gimbal/" + service)
                for service in ("set_spin", "set_upright")]
    wait(lambda: messages.keys() == topics.keys() and command.get_subscription_count()
         and all(client.service_is_ready() for client in controls)
         and ("gimbal_yaw", "left_mid360") in frames
         and (not gt or {("map", "odom"), ("odom", "base_footprint")} <= frames), 90)
    cloud = messages["/livox/lidar"]
    assert cloud.header.frame_id == "left_mid360" and cloud.width * cloud.height == 360 * 192
    assert messages["/livox/imu"].header.frame_id == "imu_link"
    assert {"gimbal_yaw_joint", "gimbal_roll_joint"} <= set(messages["/joint_states"].name)
    if gt:
        assert ("odom", "base_footprint") in frames
        assert messages["/registered_scan"].header.frame_id == "odom"
    else:
        assert {"ring", "time"} <= {f.name for f in messages["/velodyne_points"].fields}
        assert ("map", "odom") not in frames

    def odom():
        return messages["/ground_truth/odometry"]

    def now():
        stamp = messages["/clock"].clock
        return stamp.sec + 1e-9 * stamp.nanosec

    initial = odom().pose.pose.position
    assert abs(initial.x + 11.7) < .05 and abs(initial.y - 3.1) < .05, initial
    assert odom().header.frame_id == "world" and odom().child_frame_id == "base_footprint"
    subscribers = node.get_subscriptions_info_by_topic("/cmd_vel")
    if [s.node_name for s in subscribers] != ["rm_27_ros_gz_bridge"]:
        raise RuntimeError(f"Unexpected command subscribers: {subscribers}")
    # A single short command must move the simulated chassis, then expire on its own.
    sensors = ["/livox/lidar", "/livox/imu", "/ground_truth/odometry"]
    stamps = {t: messages[t].header.stamp for t in sensors}
    start = now()
    msg = Twist()
    msg.linear.x = 0.25
    command.publish(msg)
    wait(lambda: now() > start + 1.5 and odom().pose.pose.position.x > initial.x + .03)
    for topic in sensors:
        assert stamps[topic] != messages[topic].header.stamp, topic
    assert abs(odom().twist.twist.linear.x) < .05, odom().twist.twist
    dx = odom().pose.pose.position.x - initial.x
    if fixed:
        imu = messages["/livox/imu"]
        assert imu.orientation_covariance[0] == -1, imu.orientation_covariance
        assert imu.orientation.x == imu.orientation.y == imu.orientation.z == 0.0
        assert len(cloud_stamps) >= 10, cloud_stamps
        if gt:
            # A finite return can occur at 10.5 m, but an entire sphere of
            # synthesized misses must never be advertised as real obstacles.
            assert 0 < messages[output].width < 360*192, messages[output].width
            assert all(a < b for a, b in zip(base_tf_stamps, base_tf_stamps[1:]))
        else:
            assert not base_tf_stamps and ("map", "odom") not in frames
            assert not node.count_publishers("/odometry")

        def drive(duration, x=0., y=0., wz=0.):
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = x, y, wz
            begin = now()
            end = begin + duration
            offset = len(measurements)
            while now() < end:
                command.publish(msg)
                tick = now() + .02
                wait(lambda: now() >= tick, 5)
            command.publish(Twist())
            samples = measurements[offset:]
            assert len(samples) > duration * 25, len(samples)
            return samples

        for sign in (1., -1.):
            samples = drive(.85, wz=sign * 3.)
            turn = sum(math.remainder(b[1]-a[1], 2*math.pi)
                       for a, b in zip(samples, samples[1:]))
            print(f"gt={gt} wz={sign*3:+.0f} turn={turn:.3f} rad", flush=True)
            assert sign*turn > .5 and sign*samples[-1][2] > .7, samples[-1]
            drive(.55)
            assert abs(odom().twist.twist.angular.z) < .1

        def state():
            return json.loads(messages["/sim/gimbal/state"].data)

        if gt:
            def control(index, enable, success=True):
                future = controls[index].call_async(SetBool.Request(data=enable))
                wait(future.done, 5)
                assert future.result().success == success, future.result()

            control(0, True, False)
            control(1, True)
            wait(lambda: state()["upright"])
            control(0, True)
            wait(lambda: state()["yaw"] > .25)
            control(1, False)
            wait(lambda: state()["status"] == "Folded" and abs(state()["roll"]) < .025)
            assert all(a < b for a, b in zip(base_tf_stamps, base_tf_stamps[1:]))
            gap = max(b-a for a, b in zip(cloud_stamps, cloud_stamps[1:]))
            assert gap <= .31, f"registered scan gap {gap:.3f} s"
            print(f"gimbal cycle OK, {len(cloud_stamps)} clouds, largest gap={gap:.3f}s",
                  flush=True)
        else:
            # Leave the narrow spawn bay before testing diagonal translation.
            drive(1.2, x=1.5)
            drive(.6)
            samples = drive(.58, x=3., y=3.)
            peak = max(row[3] for row in samples)
            vx, vy = odom().twist.twist.linear.x, odom().twist.twist.linear.y
            print(f"diagonal peak={peak:.3f} m/s, vx={vx:.3f}, vy={vy:.3f}", flush=True)
            assert 2.4 < peak <= 3.03 and vx > 1.5 and vy > 1.5, samples[-1]

        # Gazebo discards dynamically inserted robots on time rewind.
        # Confirm fresh post-reset messages, not a cached pre-reset pose.
        before = now()
        subprocess.run(["gz", "service", "-s", "/world/default/control",
                        "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                        "--timeout", "3000", "--req", "reset: {time_only: true}"],
                       check=True, timeout=8)
        wait(lambda: now() < before - 1.)
        frames.clear()
        messages.clear()
        expected_tf = {("gimbal_yaw", "left_mid360")}
        refreshed = sensors + [output, "/joint_states"]
        if gt:
            expected_tf.update({("map", "odom"), ("odom", "base_footprint")})
            refreshed.append("/odometry")
        wait(lambda: messages.keys() == topics.keys() and
             expected_tf <= frames and state()["connected"] and command.get_subscription_count() and
             all(0 < seconds(messages[t].header.stamp) < before and
                 -.05 < now()-seconds(messages[t].header.stamp) < .35
                 for t in refreshed), 60)
        assert abs(odom().pose.pose.position.x + 11.7) < .05
        if not gt:
            assert ("map", "odom") not in frames and not base_tf_stamps
        drive(.4, x=.5)
        assert odom().pose.pose.position.x > -11.65
        print(f"gt={gt} reset recovered robot, commands, joint feedback, TF, IMU and scans",
              flush=True)
    print(f"PASS gt={gt}: {len(topics)} topics, TF, spawn, command and stop; "
          f"dx={dx:.3f} m", flush=True)


def run(gt):
    os.environ.update(ROS_DOMAIN_ID=str(100 + secrets.randbelow(100)),
                      ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                      GZ_PARTITION="rmuc_test_" + secrets.token_hex(8))
    rclpy.init()
    node = rclpy.create_node("rmuc_sim_probe")
    sim = Path(__file__).resolve().parents[1] / "simulation/sim"
    process = subprocess.Popen([str(sim), "run", "gui:=false", "gimbal_panel:=false",
                                "use_ground_truth_odom:=" + str(gt).lower(),
                                "navigation_mode:=" + ("legacy" if gt else "minco")],
                               start_new_session=True)
    try:
        probe(node, process, gt)
    finally:
        if process.poll() is None:
            # Interrupt only this launch's Gazebo server. ROS launch then stops the
            # bridge and adapters once, without a second Ctrl-C during cleanup.
            try:
                children = psutil.Process(process.pid).children(recursive=True)
                server = next(p for p in children if " ".join(p.cmdline()).startswith("gz sim "))
                server.send_signal(signal.SIGINT)
                process.wait(timeout=15)
            except (StopIteration, psutil.NoSuchProcess, subprocess.TimeoutExpired):
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                raise
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run(True)
    run(False)
