"""Focused checks for the opt-in, fixed-yaw time trial."""

import math
import uuid

import numpy as np
import pytest

from real_nav.formation import plan, limit, brake_limit
from real_nav.guard import Lease
from real_nav.motion import Controller
from real_nav.model import Pose
from room import SLALOM, V


def make_profile(clear=lambda a, b: True):
    return plan(SLALOM, 0.10, SLALOM[0], 0.06, 3.0, 4.0, clear)


def test_speed_and_turns():
    profile = make_profile()
    assert 18 < profile.duration < 22
    speed = np.linalg.norm(np.diff(profile.path, axis=0), axis=1) / np.diff(profile.ts)
    assert 2.95 < speed.max() <= 3.000001
    assert np.all(speed[profile.course.apex] < 1.5)
    assert np.all(np.diff(profile.ts) > 0)
    assert np.allclose(profile.ref(profile.duration), SLALOM[-1])
    with pytest.raises(ValueError):
        make_profile(lambda a, b: False)


def test_cardinal_alignment():
    ctrl = Controller(V, None, None, 3.0, 4.0)
    profile = make_profile()
    # Visibility across the upper half of the map plus the shallow transverse links.
    ctrl.view.clear[:38] = True
    ctrl.view.clear[-1] = True
    for degrees in (0, 90, 180, 270):
        ctrl.reference = (math.radians(degrees), 0.0)
        assert not ctrl.course_warning(profile.course)
    ctrl.reference = (0.3, 0.0)
    assert "平行" in ctrl.course_warning(profile.course)
    ctrl.reference = (0.0, 0.0)
    ctrl.view.clear = np.roll(ctrl.view.clear, 18)
    assert "90°" in ctrl.course_warning(profile.course)
    ctrl.view.clear = np.roll(ctrl.view.clear, 18)
    assert "180°" in ctrl.course_warning(profile.course)
    ctrl.view.clear[:] = False
    assert ctrl.course_warning(profile.course)
    assert profile.visible_velocity(np.array([1.0, 0.0]), ctrl.view) is None
    ctrl.view.clear[0] = True
    assert np.allclose(profile.visible_velocity(np.array([1.0, -0.1]), ctrl.view), [1.0, 0.0])
    assert profile.visible_velocity(np.array([0.0, -1.0]), ctrl.view) is None


def test_no_start_without_returns():
    ctrl = Controller(V, None, None, 3.0, 4.0)
    ctrl.reference = (0.0, 0.0)
    assert ctrl.course_warning(make_profile().course)
    assert Controller(V, None, None).view.shoulder_bins == 4


def test_authority_and_speed():
    lease = Lease(V, 2.4)
    token = uuid.uuid4().hex
    lease.control(dict(sent=1.0, op="goal", token=token))
    assert not lease.token
    lease.control(dict(sent=2.0, op="goal", token=token, slalom=SLALOM.tolist()))
    assert lease.token == token
    lease.panel(dict(sent=2.01, token=token))
    for t, v in [(2.02, 2.4), (2.12, 2.41)]:
        lease.receive(dict(sent=t, frame=t, x=v, y=0.0, token=token, error=0.0), t, t)
        assert (lease.output(t, t) is not None) == (v <= 2.4)
    assert not lease.token
    for value in (-1, 3.01, True, math.nan):
        with pytest.raises(ValueError):
            limit(value)
    with pytest.raises(ValueError):
        brake_limit(3.0, 0.0, V.braking)
    assert brake_limit(3.0, 4.0, V.braking) == 4.0
