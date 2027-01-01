"""Optional offline validation using the installed V313 planning core."""

import argparse
from pathlib import Path

import numpy as np
from _real_core import Engine
from real_nav import formation, maps
from real_nav.settings import Vehicle
from prepare import ROOT, read_json


def check(folder):
    vehicle = Vehicle.load(ROOT / "config/vehicle.yaml")
    course = read_json(ROOT / "course/course.json")
    for name in (
        "exam_09",
        "exam_10",
        "exam_09_refined",
        "exam_10_refined",
        "exam_10_fused",
    ):
        path = folder / "maps" / name
        grid = maps.load(path, vehicle)
        print(name, grid.cells.shape)
    path = folder / "maps" / course["name"]
    grid = maps.load(path, vehicle)
    engine = Engine(
        str(path),
        vehicle.imu_xyz,
        False,
        vehicle.base_height,
        vehicle.max_speed,
        vehicle.braking,
    )
    yaw = np.deg2rad(course["yaw_deg"])
    marks = np.asarray(course["marks"])
    expected = np.loadtxt(ROOT / "course/preview.csv", delimiter=",", skiprows=1)

    def clear(a, b):
        return (
            grid.valid(b)
            and grid.slope[tuple(grid.index(b)[::-1])] <= 0.05
            and engine.clear(a, b, yaw)
        )

    for speed in (0.25, 1.0):
        profile = formation.plan(
            marks,
            course["radius"],
            marks[0],
            vehicle.static_margin,
            speed,
            formation.brake_limit(speed, 0, vehicle.braking),
            clear,
        )
        np.testing.assert_allclose(profile.path, expected, rtol=0, atol=1e-6)
        print(
            f"{speed:.2f} m/s   {profile.course.length:.3f} m   {profile.duration:.2f} s"
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Output directory of prepare.py")
    check(parser.parse_args().folder)
