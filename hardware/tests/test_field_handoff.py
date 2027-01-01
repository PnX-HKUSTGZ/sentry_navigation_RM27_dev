"""V313 field adapter. All poses and point returns are offline fixtures."""

import numpy as np
import pytest

from _real_core import FaceMotion, core_version
from real_nav.maps import Grid
from real_nav.model import Pose
from real_nav.motion import Obstacle, Watch
from room import V
from test_navigation import prepared


def face(advance=0.0):
    y = np.repeat(np.arange(-5, 5) * 0.04 + 0.015, 30)
    front = np.column_stack((np.full_like(y, 0.765), y))
    side = np.column_stack((np.linspace(0.765, 1.195, 14), np.full(14, y[0])))
    return np.vstack((front, side)) - [advance, 0.0]


@pytest.mark.parametrize("swap", [False, True])
@pytest.mark.parametrize("sign", [-1, 1])
def test_native_closing_face(swap, sign):
    assert core_version == "V313"

    def observe(track, d, stamp):
        xy = face(d) * sign
        return track.observe(xy[:, ::-1] if swap else xy, np.zeros(2), stamp)

    for step, expected in ((0.022, 0.022), (-0.022, 0.0), (0.003, 0.0)):
        track = FaceMotion()
        for i in range(4):
            assert observe(track, 0.0, 1 + i * 0.1) == 0.0
        assert observe(track, step, 1.4) == pytest.approx(expected, abs=1e-6)
    assert observe(track, 0.025, 2.36) == 0.0  # stale history
    assert track.observe(face()[:60], np.zeros(2), 2.46) == 0.0


def test_dense_face_adds_reserve_and_sparse_disk_does_not_disappear():
    grid = Grid(np.array([-2.0, -2.0]), 0.05, np.zeros((80, 80), np.int8), np.zeros((80, 80)))
    watch = Watch(grid, V)

    def scan(t, d=0.0, sparse=False, expected=1):
        xy = face(d)
        if sparse:
            xy = xy[::4]
        watch.update(
            np.c_[xy, np.full(len(xy), 0.2)], Pose(np.array([0.0, 0.0, 0.08]), 0.0, 0.0, t)
        )
        assert len(watch.tracks) == expected
        return watch.tracks[0]

    for i in range(4):
        assert scan(1 + i * 0.1).advance == 0.0
    assert not watch.stop_conflict(np.zeros(2), 1.3)
    edge = scan(1.4, 0.03)
    assert edge.advance > 0.18 and watch.stop_conflict(np.zeros(2), 1.4)
    assert watch.obstacles(1.4)[0, 4] > edge.radius
    after = scan(1.5, 0.03, True)
    assert after.advance == edge.advance and after.face is None
    assert after.envelope(2.1) == after.radius > 0.0
    # A separate sparse obstacle cannot inherit the previous track's motion.
    fresh = scan(2.2, 0.03, True, expected=2)
    assert fresh.hits == 1 and fresh.advance == 0.0
    # The last sighting inside the blind ring remains a separate veto.
    assert watch.tracks[1] is after and watch.stop_conflict(np.zeros(2), 2.2)


def obstacle(p, delta, velocity=(0.0, 0.0), t=1.0):
    return Obstacle(p + delta, np.array(velocity), 0.10, t)


def test_stop_sweep_and_departure_direction(arena):
    c, _ = prepared(arena)
    p = c.pose.xy
    c.watch.tracks = [obstacle(p, [1.25, 0.0], [-1.0, 0.0])]
    assert c.watch.stop_conflict(p, 1.0)
    assert not c.accept([0.6, -0.67], "next")
    assert not c.command.any() and not c.token and c.goal is None
    assert "交接" in c.note
    c.watch.tracks = [obstacle(p, [1.25, 0.0], [1.0, 0.0])]
    assert not c.watch.stop_conflict(p, 1.0)
    assert c.accept([0.6, -0.67], "fresh")


def test_wait_before_braking_and_reset_dwell(arena):
    c, update = prepared(arena)
    p = c.pose.xy.copy()
    assert c.accept(p + [0.20, 0.0], "goal")
    c.watch.tracks = [obstacle(p, [0.2, 1.93], [0.0, -1.0])]
    # Outside the old 750 ms lookahead but crosses the parking place soon after braking.
    assert not c.watch.blocked(p, c.goal, 1.0)
    c.follow(0.1)
    assert c.wait_since == 1.0 and not c.command.any() and "停车位" in c.note
    c.watch.tracks.clear()
    update(1.1)
    assert c.wait_since is None and c.command.any()
    c.stop("fixture", False)
    assert c.accept(p + [0.02, 0.0], "park")
    for i in range(12, 17):
        update(i / 10)
    assert c.arrived is not None
    c.watch.tracks = [obstacle(p, [0.55, 0.0], t=1.6)]
    c.follow(0.1)
    assert c.arrived is None and not c.command.any() and c.goal is not None
    c.watch.tracks.clear()
    for i in range(17, 22):
        update(i / 10)
        assert c.goal is not None and not c.command.any()
    update(2.2)
    assert c.note.startswith("已到达") and not c.token


def test_occupied_parking_cannot_be_reported_as_success(arena):
    c, update = prepared(arena)
    p = c.pose.xy.copy()
    assert c.accept(p + [0.02, 0.0], "park")
    for i in range(11, 85):
        xyz = np.array([[*(p + [0.51, y]), 0.20] for y in (-0.01, 0.0, 0.01, 0.02)])
        update(i / 10, points=xyz)
        assert not c.command.any() and not c.note.startswith("已到达")
    assert c.goal is None and not c.token and "持续受阻" in c.note
