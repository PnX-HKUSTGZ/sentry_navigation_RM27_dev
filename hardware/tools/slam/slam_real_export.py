#!/usr/bin/env python3
"""Offline conversion of a registered, finalized Point-LIO survey to a real map.

Run slam_legacy.py with --vehicle, then slam_finalize.py, before this command.
Use the original survey folder, not the preview map. The installed real stack
supplies its own vehicle validation, map writer and reader. No ROS node starts.
"""
import argparse
import json
from pathlib import Path
import tempfile

import numpy as np

from slam_export import digest, read_survey
from slam_finalize import load_frames
from slam_legacy import TOPIC, load_vehicle


def registered_survey(folder, vehicle):
    """Check recording provenance, calibration and fusion outputs as a unit."""
    legacy = folder/"legacy.json"
    if not legacy.is_file():
        raise ValueError("expected a registered Point-LIO survey, not simulation data")
    meta = json.loads(legacy.read_text())
    if (meta.get("failure", True) is not None or meta.get("file") != "frames.npz"
            or meta.get("topic") != TOPIC or meta.get("frame") != "yaw_pivot"
            or not meta.get("instance_id") or not isinstance(meta.get("epoch"), int)):
        raise ValueError("incomplete or invalid Point-LIO recording")
    if not meta.get("vehicle_geometry"):
        raise ValueError("capture with --vehicle to register calibration before recording")
    if (meta["vehicle_geometry"] != vehicle.geometry() or meta.get("yaw_mount") != vehicle.yaw_mount
            or meta.get("imu_xyz") != vehicle.imu_xyz or meta.get("pivot_height") != vehicle.base_height):
        raise ValueError("vehicle geometry or calibration differs from the recording")
    origin = np.asarray(meta.get("origin"), dtype=float)
    basis = np.asarray(meta.get("basis"), dtype=float)
    if (origin.shape != (3,) or not np.isfinite(origin).all() or basis.shape != (3, 3)
            or not np.allclose(basis.T @ basis, np.eye(3), rtol=0, atol=1e-8)
            or not np.allclose(basis[2], [0., 0., 1.], rtol=0, atol=1e-8)
            or np.linalg.det(basis) < 0):
        raise ValueError("invalid camera_init origin or yaw basis")

    report = json.loads((folder/"mapping.json").read_text())
    frames = folder/"frames.npz"
    if report.get("legacy_sha256") != digest(legacy):
        raise ValueError("legacy.json does not match mapping.json")
    if not (meta.pop("frames_sha256", None) == report.get("frames_sha256") == digest(frames)):
        raise ValueError("frames.npz does not match the recording and mapping.json")
    with np.load(frames, allow_pickle=False) as data:
        if (set(data.files) != {"poses", "times", "points", "offsets", "legacy"}
                or json.loads(data["legacy"].item()) != meta):
            raise ValueError("frames.npz lacks matching embedded Point-LIO registration")
    times, poses, clouds = load_frames(frames)
    del clouds
    n = len(times)
    if (n != meta.get("keyframes") or n != report.get("keyframes")
            or report.get("seconds") != float(times[-1]-times[0])
            or not np.allclose(poses[0, :3, 3], [0., 0., vehicle.base_height], rtol=0, atol=1e-8)):
        raise ValueError("keyframes do not match recording and mapping.json")
    for name in ("trajectory.csv", "points.npy"):
        if report.get("outputs", {}).get(name) != digest(folder/name):
            raise ValueError(f"{name} does not match mapping.json")
    points, trace = read_survey(folder)
    cloud = np.load(folder/"points.npy", allow_pickle=False, mmap_mode="r")
    stamps = np.loadtxt(folder/"trajectory.csv", delimiter=",", skiprows=1, usecols=0)
    if (len(trace) != n or not np.allclose(stamps, times, rtol=0, atol=1e-8)
            or not np.allclose(trace[0], poses[0, :3, 3], rtol=0, atol=1e-8)
            or len(points) != report.get("points") or cloud.shape != (len(points), 4)
            or np.any(cloud[:, 3] > n)):
        raise ValueError("fused trajectory or repeated voxels disagree with the recording")

    # Match real_nav.maps.Survey.add: restore camera_init XY and heading, keep
    # the floor-referenced Z already applied once by Capture. Row vectors use
    # the inverse yaw as right multiplication by basis. Keep graph corrections.
    xy = [origin[0], origin[1], 0.]
    trace = trace @ basis + xy
    if (n < 12 or len(points) < 1000 or np.abs(trace[:, :2]).max() > 34
            or np.abs(trace[:, 2]).max() > 2.5):
        raise ValueError("survey count or bounds outside real_nav.maps.Survey limits")
    return points @ basis.astype(np.float32) + np.asarray(xy, np.float32), trace


def export(folder, target, vehicle):
    folder, target = Path(folder), Path(target)
    if target.exists() or target.is_symlink():
        raise FileExistsError(f"choose a new map path: {target}")
    points, trace = registered_survey(folder, vehicle)
    try:
        from real_nav.maps import load, seal
    except ImportError as error:
        raise RuntimeError("source the built sentry_real workspace for native export") from error
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".verify-", dir=target.parent) as tmp:
        staged = Path(tmp)/"map"
        seal(staged, vehicle, points, trace)
        grid = load(staged, vehicle)
        manifest = json.loads((staged/"manifest.json").read_text())
        # Keep small survey diagnostics separate from the legacy file set.
        # The native writer and original loader own the navigation manifest.
        report = json.loads((folder/"mapping.json").read_text())
        from real_nav.maps import coverage
        report["coverage"], missing = coverage(grid, trace)
        report["recheck_xyz"] = missing.tolist()
        if (folder/"live.json").is_file():
            report["live"] = json.loads((folder/"live.json").read_text())
        (staged/"slam.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
        if target.exists() or target.is_symlink():
            raise FileExistsError(target)
        staged.rename(target)
    return manifest


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="original finalized recording directory")
    parser.add_argument("target", type=Path, help="new directory under the real maps folder")
    parser.add_argument("--vehicle", type=Path, required=True, help="same vehicle.yaml as at capture")
    args = parser.parse_args()
    try:
        result = export(args.folder, args.target, load_vehicle(args.vehicle))
    except (ValueError, RuntimeError, OSError, KeyError, TypeError) as error:
        parser.error(str(error))
    print(args.target, json.dumps(result["coverage"]))
