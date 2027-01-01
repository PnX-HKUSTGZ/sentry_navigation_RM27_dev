import math
import uuid
from dataclasses import replace

import pytest
from sensor_msgs.msg import Imu, JointState

from real_nav.inputs import Frames
from real_nav.guard import ImuWatch, Lease
from room import V, frame
from ros_frames import message, stamp


def armed():
    token = uuid.uuid4().hex
    l = Lease(V)
    l.control(dict(sent=6.0, op="goal", token=token))
    l.panel(dict(sent=6.01, token=token))
    d = dict(sent=6.04, token=token, x=0.2, y=0.1, frame=500.0, error=0.0)
    l.receive(d, 6.05, 500.04)
    assert l.output(6.06, 500.05) == (0.2, 0.1)
    return l, d


@pytest.mark.parametrize(
    "delta",
    [
        dict(x=math.nan),
        dict(y=0.4),
        dict(x=0.26),
        dict(error=-2.1),
        dict(frame=500.0),
        dict(frame=500.9),
        dict(frame=499.6),
        dict(sent=6.01),
        dict(end=True),
    ],
)
def test_invalid_and_lost_commands_are_terminal(delta):
    l, d = armed()
    new = dict(d, sent=6.12, frame=500.10)
    l.receive({**new, **delta}, 6.13, 500.12)
    assert l.output(6.14, 500.13) is None
    l.receive(dict(new, sent=6.2, frame=500.2), 6.22, 500.21)
    assert l.output(6.22, 500.21) is None and not l.token


def test_multiple_publishers_and_timeouts():
    l, d = armed()
    assert l.output(6.1, 500.1, False) is None
    assert l.output(6.12, 500.12) is None
    l, d = armed()
    assert l.output(6.09, 500.25) is None
    l, d = armed()
    assert l.output(6.30, 500.12) is None
    l, d = armed()
    # Keep scanner and request alive so only the panel heartbeat expires.
    l.receive(dict(d, sent=6.19, frame=500.18), 6.20, 500.20)
    l.receive(dict(d, sent=6.34, frame=500.32), 6.35, 500.34)
    assert l.output(6.37, 500.36) is None and l.note == "面板离线"
    l, d = armed()
    l.control(dict(sent=6.1, op="cancel"))
    assert l.output(6.11, 500.1) is None


@pytest.mark.parametrize(
    "mono,wall,frame_at", [(6.31, 500.20, 500.18), (6.20, 500.26, 500.23), (6.24, 500.23, 500.25)]
)
def test_late_callback_cannot_rearm_between_timer_ticks(mono, wall, frame_at):
    l, d = armed()
    l.receive(dict(d, sent=mono - 0.01, frame=frame_at), mono, wall)
    assert l.output(mono, wall) is None and l.blocked == d["token"]


def test_independent_imu_liveness():
    imu = ImuWatch()
    m = Imu()
    for i in range(3):
        stamp(m.header.stamp, 100 + 0.005 * i)
        assert imu.observe(m, 10 + 0.005 * i, 100.01 + 0.005 * i) == (i == 2)
    assert imu.ready(10.04, 100.04)
    assert not imu.ready(10.14, 100.04)
    assert not imu.ready(10.04, 100.14)
    assert not imu.observe(m, 10.04, 100.04)  # replay
    stamp(m.header.stamp, 100.965)
    assert not imu.observe(m, 10.97, 100.97)  # 955 ms gap
    stamp(m.header.stamp, 100.970)
    m.angular_velocity.y = math.nan
    assert not imu.observe(m, 10.98, 100.98)
    assert not imu.ready(10.98, 100.98)


def test_heartbeat_and_first_request_cannot_overwrite_a_timeout():
    lease, d = armed()
    lease.receive(dict(d, sent=6.19, frame=500.18), 6.20, 500.20)
    lease.panel(dict(sent=6.37, token=d["token"]))
    assert lease.output(6.38, 500.38) is None and lease.note == "面板离线"
    new = uuid.uuid4().hex
    lease.control(dict(sent=7.0, op="goal", token=new))
    lease.panel(dict(sent=7.24, token=new))
    lease.panel(dict(sent=7.46, token=new))
    lease.receive(dict(d, token=new, sent=7.50, frame=501.50), 7.51, 501.51)
    assert lease.output(7.52, 501.52) is None and lease.blocked == new


def test_scan_contract():
    m = message(frame(1), 500.0)
    dec = Frames(V)
    f = dec.decode(m, 500.08)
    assert f.seq == 1
    with pytest.raises(ValueError, match="逆序"):
        dec.decode(m, 500.09)
    with pytest.raises(ValueError, match="时间戳"):
        dec.decode(m, 501.0)
    m.imu_saturated = True
    with pytest.raises(ValueError, match="IMU"):
        dec.decode(m, 500.02)
    m.imu_saturated = False
    m.cloud.header.frame_id = "map"
    with pytest.raises(ValueError, match="扫描"):
        dec.decode(m, 500.02)


def test_joint_wrap_and_loss():
    d = Frames(replace(V, yaw_mount="encoder"))
    with pytest.raises(ValueError):
        d.angle(300.0)
    for t, angle in [(299.98, 3.13), (300.02, -3.13)]:
        msg = JointState(name=["gimbal_yaw_joint"], position=[angle])
        stamp(msg.header.stamp, t)
        d.joint(msg)
    assert abs(abs(d.angle(300.0)) - math.pi) < 1e-7
    with pytest.raises(ValueError):
        d.angle(300.18)
