"""Brake metrology, opt-in limits and straight corridor rejection."""

import numpy as np
import pytest

from real_nav.brake import measure, summary, AXES
from real_nav.guard import Lease
from real_nav.settings import brake_test_limit
from real_nav.motion import Controller
from real_nav.model import Pose
from room import V


def curve(delay=0.12, duration=0.5, speed=0.8):
    t = np.arange(-1.43, 2.0, 0.1)
    u = np.clip(t - delay, 0, duration)
    x = speed * (np.minimum(t, delay) + u - 0.5 * u * u / duration)
    return np.column_stack([t + 10, x, np.zeros_like(t)])


def test_measure():
    row = measure(curve(), 10, 0.8)
    assert row["distance_m"] == pytest.approx(0.296)
    assert row["delay_s"] == pytest.approx(0.12, abs=0.001)
    assert row["decel_mps2"] == pytest.approx(1.6, abs=0.001)
    assert row["conservative_mps2"] < row["effective_mps2"] < row["decel_mps2"]
    short = measure(curve(0, 0.045), 10, 0.8)
    assert short["decel_mps2"] is None and short["delay_s"] is None


@pytest.mark.parametrize("bad", ["gap", "reverse", "slow", "drift", "nan", "rolling"])
def test_invalid(bad):
    data = curve()
    if bad == "gap":
        data = np.delete(data, 14, axis=0)
    elif bad == "reverse":
        data[:, 1] *= -1
    elif bad == "slow":
        data[:, 1] *= 0.5
    elif bad == "drift":
        data[-1, 2] = 0.07
    elif bad == "nan":
        data[-3, 1] = np.nan
    else:
        data[-4:, 1] += np.arange(4) * 0.01
    with pytest.raises(ValueError):
        measure(data, 10, 0.8)


def test_no_early_rating():
    rows = [
        dict(axis=a, conservative_mps2=2.0, target_mps=0.8, distance_m=0.1)
        for a in AXES
        for _ in range(3)
    ]
    assert summary(rows[:-1])["recommended_mps2"] is None
    rows[-1]["conservative_mps2"] = 0.619
    assert summary(rows)["recommended_mps2"] == 0.61


def test_limits_and_guard():
    for value in [-1, 0.1, 1.1, np.nan, np.inf]:
        with pytest.raises(ValueError):
            brake_test_limit(value)
    with pytest.raises(ValueError):
        Lease(V, 1, 0.5)
    lease = Lease(V, brake_speed=0.5)
    token = "c" * 32
    lease.control(dict(sent=1.0, op="goal", token=token, slalom=[]))
    assert not lease.token
    lease.control(dict(sent=2.0, op="goal", token=token))
    lease.receive(dict(sent=2.1, token=token, x=0.51, y=0.0, frame=2.0, error=0), 2.1, 2.1)
    assert not lease.token


def test_straight(arena):
    _, grid, engine = arena
    c = Controller(V, engine, grid, brake_speed=0.5)
    for i in range(10):
        c.pose = Pose(np.array([-1.94, -0.67, 0.08]), 0, 0, i * 0.1)
        c.history.append(c.pose)
    c.lock()
    for g in [[-1.75, -0.67], [0.1, 0.1]]:
        with pytest.raises(ValueError):
            c.accept(g, "")
    assert c.accept([1.4, -0.67], "") and c.run.axis == "X+"
    c.stop("cancel")
    assert c.run is None and not c.command.any()


def test_directional_only_and_invalid_ranges():
    row = dict(axis="Y-", conservative_mps2=0.879, target_mps=0.5, distance_m=0.04)
    result = summary([row] * 3)
    assert result["directional_mps2"] == {"Y-": 0.87}
    assert result["recommended_mps2"] is None
    for field in [dict(distance_m=0.005), dict(target_mps=0.8)]:
        assert not summary([row, row, dict(row, **field)])["directional_mps2"]


def test_zero_latch():
    from types import SimpleNamespace
    from real_nav.guard import Output

    sent = []
    lease = SimpleNamespace(brake_speed=0.5, token="a" * 32, output=lambda *_: (0.0, 0.0))
    obj = SimpleNamespace(
        lease=lease,
        imu=SimpleNamespace(ready=lambda *_: True),
        pub=SimpleNamespace(
            topic_name="/ci/sink", get_subscription_count=lambda: 1, publish=sent.append
        ),
        count_publishers=lambda name: 1,
        zero_token="",
        zero_stamp=None,
        last_status=float("inf"),
    )
    Output.tick(obj)
    first = obj.zero_stamp
    lease.output = lambda *_: (0.5, 0.0)
    Output.tick(obj)
    assert first and obj.zero_stamp == first
    assert len(sent) == 2 and not any(m.linear.x for m in sent)
