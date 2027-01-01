"""Single-vehicle course checks. No ROS publishers, no chassis access."""
import math

import numpy as np
import pytest

from _real_core import Engine
from real_nav.motion import Controller
from real_nav.model import Pose, rz
from real_nav.slalom import build
from room import V, SLALOM, slalom_map


@pytest.fixture(scope="module")
def course_map(tmp_path_factory):
    directory = tmp_path_factory.mktemp("slalom") / "field"
    grid = slalom_map(directory)
    return grid, Engine(str(directory), V.imu_xyz, False)


def ready(course_map):
    grid, engine = course_map
    ctrl = Controller(V, engine, grid)
    for i in range(11):
        ctrl.update(Pose(np.r_[SLALOM[0], .08], 0., 0., .1*i), np.empty((0, 3)))
    ctrl.lock()
    assert ctrl.accept(SLALOM[-1], "test", marks=SLALOM, radius=.10)
    return ctrl


@pytest.mark.parametrize("angle,mirror", [(0., 1), (.83, -1), (2.14, 1)])
def test_order_and_inside_clearance(angle, mirror):
    xy = SLALOM * [mirror, 1] @ rz(angle)[:2, :2].T + [2.7, -1.6]
    course = build(xy, .10, xy[0], V.static_margin)
    assert 37 < course.length < 40
    assert all(course.clear(a, b) for a, b in zip(course.path, course.path[1:]))
    assert np.allclose(course.path[-1], xy[-1])
    for i, apex in enumerate(course.apex):
        assert (course.path[apex] - xy[i+1]) @ (xy[i+1]-xy[i]) > 3.
    assert not course.clear(xy[1] - [1, 0], xy[1] + [1, 0])


def test_bad_clicks():
    for marks in (SLALOM[:5], SLALOM[[0,2,1,3,4,5]], SLALOM * .5, np.full((6,2), np.nan)):
        with pytest.raises(ValueError):
            build(marks, .1, SLALOM[0], .06)
    with pytest.raises(ValueError):
        build(SLALOM, .1, SLALOM[0]+.3, .06)


def test_wait_does_not_replan_directly_to_finish(course_map):
    c = ready(course_map)
    c.pose.stamp += 1.
    path = c.path
    c.wait("暂停")
    assert c.path is path and c.course is not None and not c.command.any()
    c.stop("取消")
    assert c.course is None and not c.token and c.goal is None


def test_blind_sector_retains_veto(course_map):
    c = ready(course_map)
    c.update(Pose(np.r_[SLALOM[0], .08], 0., 0., 1.1), np.empty((0,3)))
    assert not c.command.any() and c.goal is None and "视野不足" in c.note


def test_drive_all_four_turns(course_map):
    # Ideal translation with a first-order lag. Supply full synthetic low-ray
    # coverage so this measures path following independently of mounting/FOV.
    c = ready(course_map)
    course = c.course
    xy = SLALOM[0].copy()
    v = np.zeros(2)
    theta = np.linspace(0, math.tau, 1440, endpoint=False)
    ring = np.column_stack((1.2*np.cos(theta), 1.2*np.sin(theta), np.zeros_like(theta)))
    closest, passed = np.inf, []
    for i in range(1, 2201):
        v += .55*(c.output() - v)
        xy += .1*v
        closest = min(closest, np.min(np.linalg.norm(xy - course.posts, axis=1)))
        pose = Pose(np.r_[xy, .08], 0., 0., 1. + .1*i)
        c.update(pose, ring + np.r_[xy, .115])
        if c.passed > len(passed):
            passed.append(c.passed)
        if c.goal is None:
            break
    print(c.note, "post distance", closest, "finish error", np.linalg.norm(xy-SLALOM[-1]))
    assert "绕行完成" in c.note
    assert passed == [1,2,3,4] and closest > course.keepout
    assert np.linalg.norm(xy-SLALOM[-1]) < V.goal_tolerance
    assert not c.command.any() and not c.token
