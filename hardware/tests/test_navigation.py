from dataclasses import replace
import shutil

import numpy as np
import pytest

from _real_core import Engine
from real_nav import maps
from real_nav.localization import Registration
from real_nav.model import Pose, wrap, rz
from real_nav.motion import Controller
from room import V, frame, BOXES, returns


def test_sealed_map(arena, tmp_path):
    d, g, _ = arena
    assert (d / "map.pcd").stat().st_size > 10000
    grid = maps.load(d, V)
    assert np.array_equal(grid.cells, g.cells)
    assert (grid.cells == -1).any() and (grid.cells == 100).any()
    assert not grid.valid([0.81, 1.05])
    assert not grid.valid([-0.01, 12.45])
    assert grid.valid([2.0, -1.0])
    with pytest.raises(ValueError):
        maps.load(d, replace(V, imu_xyz=[0, 0.2, 0.4]))
    copy = tmp_path / "copy"
    shutil.copytree(d, copy)
    with (copy / "terrain.bin").open("ab") as f:
        f.write(b"1")
    with pytest.raises(ValueError, match="terrain.bin"):
        maps.load(copy, V)
    with pytest.raises(FileExistsError):
        maps.seal(copy, V, None, None)


@pytest.mark.parametrize(
    "xy,a",
    [
        ((0.0, 0.0), 0.43),
        ((2.32, 0.23), -0.72),
        ((-2.0, -1.0), -3.11),
        ((-0.95, -1.73), 2.45),
        ((2.5, 1.73), 0.01),
    ],
)
def test_no_seed(arena, xy, a):
    _, g, e = arena
    l = Registration(V, e, g)
    for i in range(121, 133):
        p = l.observe(frame(i, *xy, a, (-0.64, 1.4, 1.624), n=6700))
    assert p is not None, l.reason
    assert np.linalg.norm(p.xy - xy) < 0.015 and abs(wrap(p.heading - a)) < 0.008


def test_static_then_manual_spin(arena):
    _, g, e = arena
    l = Registration(V, e, g)
    xy = (-1.95, -0.7)
    for i in range(1, 18):
        p = l.observe(frame(i, *xy, 0.7, (2.0, 1.0, 1.3), fov=(-0.055, 0.055)))
        assert p is None
    # LIO's common frame integrates changing fields of view up to wrap-around.
    good = []
    for i in range(18, 79):
        angle = 0.7 + (i - 18) * 0.108
        p = l.observe(frame(i, *xy, angle, (2.0, 1.0, 1.3), n=5600, fov=(angle - 1.24, angle + 1.24)))
        if p:
            good.append(np.linalg.norm(p.xy - xy))
            assert abs(wrap(p.heading - angle)) < 0.015
    assert len(good) >= 20 and max(good) < 0.035, (len(good), l.reason, l.note)


def test_symmetric_room_refused(tmp_path):
    survey = maps.Survey(V)
    box = [BOXES[0]]
    for i in range(1, 44):
        survey.add(frame(i, np.sin(i / 7) * 2.0, 1.3 * np.cos(i / 7), i * 0.27, boxes=box))
    grid = survey.save(tmp_path / "symmetric")
    e = Engine(str(tmp_path / "symmetric"), V.imu_xyz, False)
    l = Registration(V, e, grid)
    for i in range(100, 123):
        assert l.observe(frame(i, 0.9, 0.67, i * 0.3, boxes=box)) is None


def test_cpu_gpu(arena):
    d, g, e = arena
    cpu = Engine(str(d), V.imu_xyz, False)
    f = frame(984, -1.0, 0.64, 0.32)
    args = f.scan(), f.quat
    a, b = e.acquire(*args), cpu.acquire(*args)
    assert b["backend"] == "cpu" and a["confident"] == b["confident"]
    assert np.linalg.norm(a["p"] - b["p"]) < 1e-7


def test_field_planning_limits(arena):
    folder, _, engine = arena
    for speed, braking in [(0., .4), (2.95, 4.8), (.25, np.nan)]:
        with pytest.raises(ValueError, match="commissioning limits"):
            Engine(str(folder), V.imu_xyz, False, V.base_height, speed, braking)
    start = np.array([-1.94, -0.67])
    goal = np.array([2.36, 1.8])
    for angle in (0.3, -1.6):
        plan = engine.route(start, goal, angle, np.empty((0, 5)))
        assert not plan["error"] and np.linalg.norm(plan["path"][-1] - goal) <= 0.01
        before = start
        for after in plan["path"]:
            assert engine.clear(before, after, angle)
            before = after
    blocked = engine.route(start, [98., 0.], 0., np.empty((0, 5)))
    assert blocked["error"] and len(blocked["path"]) == 0


def prepared(arena):
    _, grid, e = arena
    c = Controller(V, e, grid)
    x = np.array([-1.94, -0.67, 0.08])

    def update(t, xyz=x, a=0.3, turret=0.3, points=None):
        if points is None:
            lens = np.asarray(V.imu_xyz) + V.calibration["lidar_to_imu_T"]
            points = returns(xyz + rz(turret) @ lens, round(t * 10), n=3800)
        c.update(Pose(xyz, a, turret, t), points)

    with pytest.raises(ValueError):
        c.lock()
    for i in range(11):
        update(i * 0.1)
    c.lock()
    return c, update


def test_lock_and_rejection(arena):
    c, update = prepared(arena)
    for bad in [[np.nan, 0.0], [np.inf, 1.0], [99.0, 4.0], [0.0, 0.0, 0.0]]:
        with pytest.raises(ValueError):
            c.accept(bad, "bad")
    assert c.goal is None
    assert c.accept([2.36, 1.8], "goal")
    update(1.1)
    assert np.linalg.norm(c.command) > 0.0
    update(1.2, turret=0.34)
    assert c.reference is None and c.goal is None and not c.command.any()
    update(1.3)
    assert not c.command.any()


def test_new_obstacle_held(arena):
    c, update = prepared(arena)
    assert c.accept([0.6, -0.67], "goal")
    points = np.array(
        [[-1.28, -0.66, 0.26], [-1.28, -0.67, 0.20], [-1.28, -0.65, 0.23], [-1.29, -0.67, 0.15]]
    )
    update(1.1, points=points)
    assert len(c.watch.tracks) == 1 and not c.command.any()
    for i in range(12, 30):
        update(i * 0.1)
        assert not c.command.any()


def test_low_rays_required_even_with_clear_grid(arena):
    c, update = prepared(arena)
    assert c.accept([0.6, -0.67], "goal")
    update(1.1)
    assert np.linalg.norm(c.command) > 0
    # Walls at eye level keep scan matching possible but do not give
    # forward visibility at bumper height.
    high = np.tile([0.0, -0.67, 1.35], (400, 1))
    for t in (1.2, 1.3, 1.4):
        update(t, points=high)
    assert c.goal is None and c.reference is None and not c.command.any()
    assert "低处视野不足" in c.note
    update(1.5)
    assert c.goal is None and not c.command.any()


@pytest.mark.parametrize("a", [-0.5, 1.6, 3.04])
def test_closed_loop(arena, a):
    _, grid, e = arena
    c = Controller(V, e, grid)
    l = Registration(V, e, grid)
    xy = np.array([-1.95, -0.45])
    goal = np.array([2.35, 1.87])
    for i in range(370):
        f = frame(100 + i, *xy, a, (0.54, -0.44, 1.13), n=3900)
        p = l.observe(f)
        if p is None:
            assert i < 12
            continue
        c.update(p, l.in_map(f.points))
        if i == 20:
            c.lock()
            assert c.accept(goal, "test")
        if i >= 20 and c.goal is None:
            break
        cmd = c.output()
        assert np.linalg.norm(cmd) <= V.max_speed + 1e-6
        xy += 0.1 * rz(a)[:2, :2] @ cmd
    assert c.note.startswith("已到达"), c.note
    assert np.linalg.norm(xy - goal) < 0.05
    assert not c.command.any()


def test_tilt_unknown_and_low_roof_are_blocked():
    x, y = np.meshgrid(np.arange(-3, 3, 0.03), np.arange(-2, 2, 0.03))
    z = np.clip(x, 0, 1) * 0.12
    floor = np.c_[x.ravel(), y.ravel(), z.ravel()]
    floor = floor[np.linalg.norm(floor[:, :2] - [-1.0, -0.7], axis=1) > 0.25]
    cover = floor[(floor[:, 0] > 1.4) & (floor[:, 0] < 1.92) & (floor[:, 1] > 0.7)].copy()
    cover[:, 2] += 0.28
    trace = np.array([[a, 0, 0.08 + np.clip(a, 0, 1) * 0.12] for a in np.arange(-2.5, 2.5, 0.05)])
    g, _ = maps.terrain(np.vstack((floor, cover)), trace, V)
    assert g.valid([0.5, 0]) and g.valid([1.7, 0.15])
    assert not g.valid([1.6, 1.1])
    assert not g.valid([-1.0, -0.7])
