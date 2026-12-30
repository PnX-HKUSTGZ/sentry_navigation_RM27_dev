import pytest

from _real_core import Engine
from room import V, make_map


@pytest.fixture(scope="session")
def arena(tmp_path_factory):
    d = tmp_path_factory.mktemp("real") / "room"
    g = make_map(d)
    return d, g, Engine(str(d), V.imu_xyz, True)
