"""Independent actuator diagnostic on the unchanged world; never starts navigation."""
import fcntl
import json
import os
from pathlib import Path
import secrets
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState

from run import simulation_launch, ROOT, close, heading, seconds, digest
# Open-loop system identification only. The diagnostic does not feed pose back.
SEGMENTS = [
    ("static", 1., 0., 0., 0.),
    ("yaw_pos", 2., 0., 0., 3.0),
    ("yaw_neg", 2., 0., 0., -5.8),
    ("yaw_max", 1., 0., 0., 6.0),
    ("forward_spin", 1., 1.65, 0., 3.5),
    ("back_spin", 1., -1.65, 0., -3.5),
    ("lateral_spin", .45, 0., .5, 4.5),
    ("reverse_spin", .45, 0., -.5, -4.5),
    ("stop", 1.3, 0., 0., 0.),
]


def main():
    from gz.transport13 import Node
    from gz.msgs10.twist_pb2 import Twist as TransportTwist

    with (ROOT/".work/simulation.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        out = ROOT/".work/drive"/secrets.token_hex(4)
        out.mkdir(parents=True)
        os.environ.update(GZ_PARTITION="spin_"+secrets.token_hex(8),
                          ROS_DOMAIN_ID=str(120+secrets.randbelow(40)), ROS_LOG_DIR=str(out/"ros"))
        print(out, flush=True)
        rclpy.init()
        ros = rclpy.create_node("drive_response", parameter_overrides=[Parameter("use_sim_time", value=True)])
        bridge = Node()
        received, actual, encoder, gyro = [], [], [], []
        now = lambda: ros.get_clock().now().nanoseconds*1e-9
        bridge.subscribe(TransportTwist, "/cmd_vel", lambda m: received.append(
            [now(), m.linear.x, m.linear.y, m.angular.z]))
        pub = ros.create_publisher(Twist, "/cmd_vel", 1)

        def score(m):
            p = m.pose.pose.position
            actual.append([seconds(m), p.x, p.y, heading(m.pose.pose.orientation),
                           m.twist.twist.angular.z, m.twist.twist.linear.x, m.twist.twist.linear.y])

        def imu(m):
            w = m.angular_velocity
            gyro.append([seconds(m), -.5*w.y + .8660254037844386*w.z])

        def joint(m):
            encoder.append([seconds(m), m.position[m.name.index("gimbal_yaw_joint")]])

        ros.create_subscription(Imu, "/livox/imu", imu, qos_profile_sensor_data)
        ros.create_subscription(JointState, "/joint_states", joint, qos_profile_sensor_data)
        ros.create_subscription(Odometry, "/ground_truth/odometry", score, qos_profile_sensor_data)
        started = time.monotonic()
        command, env = simulation_launch()
        launch = subprocess.Popen(command, env=env, cwd=out, start_new_session=True,
                                  stdout=(out/"sim.log").open("w"), stderr=subprocess.STDOUT)
        last, first = 0., None
        times = np.cumsum([s[1] for s in SEGMENTS])
        try:
            while launch.poll() is None and time.monotonic()-started < 90:
                rclpy.spin_once(ros, timeout_sec=.05)
                if not gyro or not encoder or not pub.get_subscription_count():
                    continue
                t = now()
                if first is None:
                    first = t
                if t-last >= .019:
                    idx = int(np.searchsorted(times, t-first))
                    msg = Twist()
                    if idx == len(SEGMENTS):
                        pub.publish(msg)
                        break
                    _, _, msg.linear.x, msg.linear.y, msg.angular.z = SEGMENTS[idx]
                    pub.publish(msg)
                    last = t
            else:
                raise TimeoutError("command test did not finish")
            a, r, j, g = map(np.asarray, (actual, received, encoder, gyro))
            rows = []
            for i, (name, duration, x, y, wz) in enumerate(SEGMENTS):
                start, end = first+times[i]-duration, first+times[i]
                take = lambda arr: arr[(arr[:, 0] >= start+.05) & (arr[:, 0] < end-.03)]
                u, s, v, w = map(take, (r, a, j, g))
                if len(u) == 0 or len(s) < 5 or len(w) < 5:
                    raise RuntimeError("insufficient samples for "+name)
                row = dict(name=name, seconds=duration, input=[x, y, wz], gz_count=len(u),
                           received=np.median(u[:, 1:], 0).tolist(),
                           max_abs_wz=float(np.abs(s[:, 4]).max()),
                           rotation=float(np.ptp(np.unwrap(s[:, 3]))),
                           imu_minus_joint=float(np.trapz(w[:, 1], w[:, 0])-v[-1, 1]+v[0, 1]),
                           displacement=float(np.linalg.norm(s[-1, 1:3]-s[0, 1:3])))
                print(row, flush=True)
                rows.append(row)
            result = dict(revision=(ROOT/"simulation/revision").read_text().strip(),
                          sim_version=os.environ.get("RM27_SIM_VERSION", "original"),
                          command=command, script=digest(__file__), domain=os.environ["ROS_DOMAIN_ID"], rows=rows)
            (out/"result.json").write_text(json.dumps(result, indent=2)+"\n")
        finally:
            close(launch, True)
            ros.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
