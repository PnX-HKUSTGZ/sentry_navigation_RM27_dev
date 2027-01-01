"""Gazebo sensors -> Livox packets -> actual field nodes -> Gazebo partition."""

import json
import sys, os, uuid, time, signal, math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data as qos
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2, Imu, JointState
from sensor_msgs_py.point_cloud2 import read_points_numpy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from livox_ros_driver2.msg import CustomMsg
from gz.transport13 import Node
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.twist_pb2 import Twist as Command
from test_ros_session import Rig
from room import SLALOM
from raw_frontend import raw_process
from real_nav import guard, station, protocol
from real_nav.protocol import packet
from ros_frames import stamp
import struct
from rclpy.serialization import serialize_message

rng = np.random.default_rng(753)
tag = sys.argv[1]
assert os.environ["GZ_PARTITION"].startswith("slalom_")


class Sim:
    now = 0.0

    def time(self):
        return self.now + 100000

    def monotonic(self):
        return self.now + 100000


clock = Sim()
guard.time = station.time = protocol.time = clock
brake_speed = float(os.environ.get("BRAKE_SPEED", 0))
rig = Rig(
    Path(Path("site.txt").read_text()).resolve(),
    "nav",
    True,
    vehicle=Path("cfg/vehicle.yaml").resolve(),
    raw=True,
    rviz_lite=True,
    brake_speed=brake_speed,
    reports=Path.cwd() if brake_speed else "",
    trial_braking=0.0 if brake_speed else 4.0,
    trial_speed=0.0 if brake_speed else float(os.environ.get("TOP", 2.4)),
)
st = rig.station
n = rig.ros
mount = st.v.calibration["driver_mount"]
r = Rotation.from_euler(
    "xyz", [mount[k] for k in ("roll", "pitch", "yaw")], degrees=True
).as_matrix()
gz = Node()
pub = gz.advertise("/cmd_vel", Command)
contacts = []
for i in range(1, 5):
    assert gz.subscribe(
        Contacts,
        f"/world/default/model/post{i}/link/body/sensor/touch/contact",
        lambda m: contacts.append(len(m.contact)) if m.contact else None,
    )


def sec(t):
    return t.sec + t.nanosec * 1e-9


def tick(m):
    clock.now = sec(m.clock)


n.create_subscription(Clock, "/clock", tick, qos)
lidar = n.create_publisher(CustomMsg, "/ci/lidar", 5)
imu = n.create_publisher(Imu, "/ci/imu", 200)
attitudes = []
truth = []
logs = []
joints = []
cmds = []
scans = []


def odom(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    attitudes.append(
        [
            sec(m.header.stamp),
            *Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("xyz", degrees=True),
        ]
    )
    truth.append([sec(m.header.stamp), p.x, p.y, 2 * math.atan2(q.z, q.w)])


def joint(m):
    joints.append(
        [
            sec(m.header.stamp),
            *[m.position[m.name.index("gimbal_" + k + "_joint")] for k in ("yaw", "roll")],
        ]
    )


def inertial(m):
    for v, scale in [(m.angular_velocity, 1.0), (m.linear_acceleration, 9.81)]:
        v.x, v.y, v.z = map(float, r @ [v.x, v.y, v.z] / scale)
    t = sec(m.header.stamp)
    stamp(m.header.stamp, 100000 + t)
    imu.publish(m)


def cloud(m):
    t = sec(m.header.stamp)
    xyz = read_points_numpy(m, ["x", "y", "z"], skip_nans=True)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    rng.shuffle(xyz)
    xyz = xyz[:24576] @ r.T
    msg = CustomMsg()
    msg.header.frame_id = "left_mid360"
    stamp(msg.header.stamp, 100000 + t)
    msg.timebase = round((100000 + t) * 1e9)
    msg.point_num = len(xyz)
    # Jazzy CustomPoint CDR stride is 20 bytes, with no trailing padding.
    data = np.zeros((len(xyz), 5), dtype="<u4")
    data[:, 0] = np.arange(len(xyz)) * 20
    data[:, 1:4] = xyz.astype("<f4").view("<u4")
    data[:, 4] = 78 + 16 * 256 + (np.arange(len(xyz)) % 4) * 65536
    lidar.publish(serialize_message(msg)[:-4] + struct.pack("<I", len(xyz)) + data.tobytes()[:-1])
    scans.append(t)
    if len(scans) % 20 == 0:
        print(
            "INPUT",
            len(xyz),
            round(clock.now - t, 3),
            "IMU",
            rig.guard.imu.samples,
            round(clock.time() - rig.guard.imu.stamp, 3),
            "mask",
            "".join("+" if v else "." for v in st.ctrl.view.clear),
        )


def out(m):
    assert not any([m.angular.x, m.angular.y, m.angular.z, m.linear.z])
    c = Command()
    c.linear.x = m.linear.x
    c.linear.y = m.linear.y
    pub.publish(c)
    cmds.append([clock.now, m.linear.x, m.linear.y])


sim = rclpy.create_node("formation_bridge", use_global_arguments=False)
sim.create_subscription(Imu, "/livox/imu", inertial, 250)
sim.create_subscription(PointCloud2, "/livox/lidar", cloud, qos)
sim.create_subscription(Odometry, "/ground_truth/odometry", odom, qos)
sim.create_subscription(JointState, "/joint_states", joint, qos)
n.create_subscription(Twist, rig.guard.pub.topic_name, out, 10)
executor = SingleThreadedExecutor()
for node in [n, st, rig.guard, sim]:
    executor.add_node(node)
proc = raw_process(open(tag + ".lio", "w"), 2, Path("cfg/frontend.yaml").resolve())
last = ""
locked = False
sent = None
last_t = -1.0
finish = None
path = []
apex = []
try:
    end = time.monotonic() + 150
    while time.monotonic() < end and proc.poll() is None:
        executor.spin_once(timeout_sec=0.005)
        t = clock.now
        if t == last_t:
            continue
        c = st.ctrl
        state = (st.stage, st.msg, st.notice, rig.guard.lease.note)
        if state != last or t - last_t > 0.98:
            print(
                round(t, 3),
                *state,
                "frames",
                st.count,
                len(scans),
                "view",
                c.view.clear.sum(),
                "pose",
                None if not st.pose else st.pose.center.round(3),
                "age",
                round(clock.time() - st.stamp, 3),
            )
            last = state
            last_t = t
        if st.pose is not None and (not logs or logs[-1][0] != st.stamp - 100000):
            logs.append(
                [
                    st.stamp - 100000,
                    *st.pose.xy,
                    st.pose.heading,
                    c.view.clear.sum(),
                    getattr(c, "passed", 0),
                ]
            )
        if not locked and c.still() and st.pose is not None:
            rig.action.publish(packet(rig.session, op="lock"))
            locked = True
        elif (
            sent is None
            and c.reference
            and st.output_ready()
            and clock.monotonic() - st.last_op > 0.25
        ):
            rig.token = uuid.uuid4().hex
            rig.action.publish(
                packet(
                    rig.session,
                    op="goal",
                    token=rig.token,
                    **(
                        dict(xy=[-1.0, 2.5] if os.environ.get("BRAKE_AXIS") == "Y" else [2.0, -2.0])
                        if brake_speed
                        else dict(xy=SLALOM[-1].tolist(), slalom=SLALOM.tolist(), radius=0.1)
                    ),
                )
            )
            sent = t
        if c.course is not None and not len(path):
            path = c.path.copy()
            apex = c.course.apex
        if sent is not None and t - sent > 0.55 and not c.token:
            if finish is None:
                finish = t
                print("END", c.note, st.notice)
            if t - finish > 1:
                break
        if t > 18 and sent is None or sent and t - sent > 48:
            break
finally:
    print("RESULT", sent, finish, len(contacts), truth[-1:], len(cmds), "scans", len(scans))
    np.savez(
        tag,
        attitudes=attitudes,
        brake_rows=json.dumps(st.brake_rows),
        outcome=st.notice or st.ctrl.note,
        finish=finish if finish is not None else np.nan,
        truth=truth,
        logs=logs,
        joints=joints,
        contacts=contacts,
        start=sent if sent is not None else np.nan,
        path=path,
        apex=apex,
        posts=SLALOM[1:5],
        cmds=cmds,
    )
    pub.publish(Command())
    proc.send_signal(signal.SIGINT)
    proc.wait(timeout=5)
    executor.shutdown()
    sim.destroy_node()
    rig.close()
