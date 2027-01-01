"""Lightweight configuration shared with the independent output guard."""

from dataclasses import dataclass, fields
import json
import math
from pathlib import Path

import yaml


@dataclass(frozen=True)
class Vehicle:
    imu_xyz: list
    yaw_mount: str
    base_height: float
    required_headroom: float
    map_resolution: float
    static_margin: float
    max_slope: float
    max_speed: float
    acceleration: float
    braking: float
    goal_tolerance: float
    yaw_limit_deg: float
    frame_timeout: float
    calibration: dict

    @classmethod
    def load(cls, path):
        path = Path(path)
        cfg = yaml.safe_load((path.parent / "frontend.yaml").read_text())
        lio = cfg["point_lio"]["ros__parameters"]
        driver = json.loads((path.parent / "mid360_user_config.json").read_text())
        lidars = driver["lidar_configs"]
        if len(lidars) != 1:
            raise ValueError("固定朝向版需要单个 MID360")
        cal = dict(
            driver_mount=lidars[0]["extrinsic_parameter"],
            lidar_to_imu_T=lio["mapping"]["extrinsic_T"],
            lidar_to_imu_R=lio["mapping"]["extrinsic_R"],
            time_offset=lio["common"]["time_diff_lidar_to_imu"],
            acc_norm=lio["mapping"]["acc_norm"],
        )

        def numbers(xs, n):
            return len(xs) == n and all(type(x) in (int, float) and math.isfinite(x) for x in xs)

        if (
            not numbers(cal["lidar_to_imu_T"], 3)
            or not numbers(cal["lidar_to_imu_R"], 9)
            or not numbers(
                [cal["driver_mount"][k] for k in ("roll", "pitch", "yaw", "x", "y", "z")], 6
            )
            or not numbers([cal["time_offset"], cal["acc_norm"]], 2)
            or cal["acc_norm"] <= 0.0
            or lio["mapping"]["extrinsic_est_en"]
        ):
            raise ValueError("雷达或 IMU 标定值无效，需要固定外参")
        v = cls(**yaml.safe_load(path.read_text()), calibration=cal)
        if v.yaw_mount not in ("locked", "encoder"):
            raise ValueError("yaw_mount must be locked or encoder")
        if (
            len(v.imu_xyz) != 3
            or not all(type(x) in (float, int) and math.isfinite(x) for x in v.imu_xyz)
            or math.hypot(*v.imu_xyz) > 0.75
        ):
            raise ValueError("invalid imu_xyz")
        if any(
            type(getattr(v, f.name)) not in (float, int) or not math.isfinite(getattr(v, f.name))
            for f in fields(v)
            if f.name not in ("imu_xyz", "yaw_mount", "calibration")
        ):
            raise ValueError("invalid vehicle parameters")
        if not (
            v.base_height == 0.08
            and 0.4 <= v.required_headroom <= 0.9
            and 0.03 <= v.map_resolution <= 0.08
            and 0.04 <= v.static_margin <= 0.3
            and 0.01 <= v.max_slope <= 0.35
            and 0.02 <= v.max_speed <= 0.6
            and 0.05 <= v.acceleration <= 1
            and 0.05 <= v.braking <= 1
            and 0.015 <= v.goal_tolerance <= 0.1
            and 0.2 <= v.yaw_limit_deg <= 5
            and 0.12 <= v.frame_timeout <= 0.30
        ):
            raise ValueError("vehicle parameters outside low-speed operating range")
        return v

    def geometry(self):
        return {
            k: getattr(self, k)
            for k in (
                "imu_xyz",
                "calibration",
                "base_height",
                "map_resolution",
                "required_headroom",
                "max_slope",
                "static_margin",
            )
        }


def trial_limit(speed):
    if type(speed) not in (float, int) or not 0 <= speed <= 3.0:
        raise ValueError("测评限速应在 0 至 3 m/s 之间")
    return float(speed)


def brake_test_limit(speed, trial=0.0):
    if (
        type(speed) not in (int, float)
        or (speed != 0 and not 0.25 <= speed <= 1)
        or (speed and trial)
    ):
        raise ValueError("制动标定限速 0.25 至 1 m/s，不可与四标测评同时开启")
    return float(speed)
