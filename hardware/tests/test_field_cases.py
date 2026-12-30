"""Real map, vehicle and display regressions independent of a particular field."""

import math
import uuid

import numpy as np
import pytest

from _real_core import Voxels
from real_nav.maps import Grid, coverage, terrain
from real_nav.motion import Watch
from real_nav.model import rz, Pose
from real_nav.inputs import Frames
from real_nav.guard import Lease
from real_nav.protocol import read, packet
from room import V, frame
from ros_frames import message


def test_display_limit_preserves_full_survey():
    xy = np.mgrid[0:320, 0:260].reshape(2, -1).T * 0.04
    pts = np.column_stack((xy, np.zeros(len(xy)))).astype("f")
    vox = Voxels()
    vox.add(np.repeat(pts, 2, axis=0))
    assert len(vox) == len(pts)
    assert len(vox.points(2)) == 0
    vox.add(pts)
    assert vox.preview().shape == (65000, 3)
    assert len(vox.points(2)) == len(pts)


def test_high_returns_are_never_floor_and_track_does_not_erase_a_drop():
    xy = np.mgrid[-2.0:2.0:0.025, -2.0:2.0:0.025].reshape(2, -1).T
    z = np.zeros(len(xy))
    # A reported drop under the surveyed center must not become support.
    z[np.linalg.norm(xy, axis=1) < 0.11] = -0.22
    observed = np.linalg.norm(xy - [0.55, 0.73], axis=1) > 0.30
    floor = np.column_stack((xy, z))[observed]
    ceiling = np.column_stack((xy, z + 3.5))
    trace = np.array([[u, 0, V.base_height] for u in np.arange(-1.5, 1.55, 0.05)])
    g, _ = terrain(np.vstack((floor, ceiling)), trace, V)
    assert not g.valid([0.0, 0.0])
    assert not g.valid([0.55, 0.73])
    assert g.valid([-0.98, 0.94])
    info, missing = coverage(g, trace)
    assert 0.1 < info["track_clear_fraction"] < 1 and len(missing) > 0


@pytest.mark.parametrize("offset", [[0, 0], [-9.2, -6.1]])
def test_near_field_cropped_obstacles_have_map_coordinates(offset):
    g = Grid(np.array(offset), 0.05, np.zeros((410, 760), np.int8), np.zeros((410, 760)))
    w = Watch(g, V)
    p = g.origin + np.array([0.075, 0.075])
    obj = np.array([[*p, 0.16], [*(p + 0.008), 0.27], [*(p - 0.008), 0.2], [*(p + [0.08, 0]), 0.14]])
    found = w.clusters(obj, p)
    assert len(found) == 1 and np.linalg.norm(found[0][0] - p) < 0.08
    p = g.origin + [11.73, 10.42]
    bar = np.repeat(np.arange(0.05, 1.9, 0.04), 3)
    obj = np.column_stack((p[0] + bar, np.full(len(bar), p[1]), np.full(len(bar), 0.18)))
    found = w.clusters(obj, p)
    assert len(found) > 3
    for x in (0.1, 1.0, 1.8):
        assert min(np.linalg.norm(o - p - [x, 0]) - r for o, r in found) < 0
    w.update(obj, Pose(np.r_[p, 0.08], 0.0, 0.0, 500.0))
    w.update(obj + [0.0, 0.09, 0.0], Pose(np.r_[p, 0.08], 0.0, 0.0, 500.1))
    assert any(o.hits == 2 and o.velocity[1] > 0.2 for o in w.tracks)


def test_time_jump_cannot_be_revived():
    l = Lease(V)
    token = uuid.uuid4().hex
    l.control({"sent": 30.0, "op": "goal", "token": token})
    l.panel({"sent": 30.04, "token": token})
    l.receive(dict(sent=30.05, token=token, x=0.1, y=0.1, frame=200.0, error=0.0), 30.07, 200.04)
    assert l.output(30.08, 200.06)
    assert not l.output(30.09, 201.98)
    assert not l.output(30.10, 200.09)
    assert not l.token
    f = Frames(V)
    with pytest.raises(ValueError, match="时间戳"):
        f.decode(message(frame(12), 506.0), 504.0)
    with pytest.raises(ValueError, match="时间戳"):
        f.decode(message(frame(13), 506.0), 508.0)
    assert f.previous is None


def test_prior_session_and_invalid_goal_ignored():
    ident = uuid.uuid4().hex
    m = packet(ident, op="goal", token="fault")
    assert read(m, "other", 0.4) is None
    l = Lease(V)
    l.control(read(m, ident, 0.4))
    assert not l.token
    m.data = '{"session":false}'
    assert not read(m, ident, 0.4)


def test_yaw_convention_matches_old_fake_vel_transform(arena):
    from real_nav.motion import Controller

    _, g, e = arena
    c = Controller(V, e, g)
    for a in np.linspace(-math.pi, math.pi, 11):
        c.pose = Pose(np.array([0.0, 0.0, 0.08]), a - 0.4, a, 200.0)
        c.command = np.array([0.14, -0.098])
        assert np.allclose(rz(a)[:2, :2] @ c.output(), c.command, atol=1.0e-10)


@pytest.mark.parametrize("shape", [(20, 31, 90), (38, 43, 63)])
def test_slab_index_matches_dense_edt(tmp_path, shape):
    from real_nav.volume import write_index
    from scipy import ndimage as nd

    ids = np.unique(np.random.default_rng(637).integers(0, np.prod(shape), 270))
    volume = np.full(shape[::-1], -1, dtype="<i4")
    volume.flat[ids] = np.arange(len(ids))
    d, indices = nd.distance_transform_edt(volume < 0, return_indices=True)
    ref = volume[tuple(indices)]
    ref[d > 6.0] = -1
    scores = np.rint(255 * np.exp(-0.5 * (d * 0.08 / 0.145) ** 2)).astype("u1")
    write_index(tmp_path, ids, shape, 0.08)
    assert ref.tobytes() == (tmp_path / "nearest.bin").read_bytes()
    assert scores.tobytes() == (tmp_path / "scores.bin").read_bytes()


def test_calibration_change_rejects_map_but_ip_change_does_not(tmp_path, arena):
    import shutil
    import json
    from room import ROOT
    from real_nav.settings import Vehicle
    from real_nav.maps import load

    cfg = tmp_path / "config"
    shutil.copytree(ROOT / "src/sentry_real/config", cfg)
    path = cfg / "mid360_user_config.json"
    data = json.loads(path.read_text())
    data["lidar_configs"][0]["ip"] = "192.168.1.199"
    path.write_text(json.dumps(data))
    load(arena[0], Vehicle.load(cfg / "vehicle.yaml"))
    data["lidar_configs"][0]["extrinsic_parameter"]["roll"] -= 3.0
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="外参"):
        load(arena[0], Vehicle.load(cfg / "vehicle.yaml"))
