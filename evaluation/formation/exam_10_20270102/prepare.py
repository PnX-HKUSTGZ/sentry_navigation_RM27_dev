"""Offline extraction for the frozen exam_10 dataset. No ROS publishers."""

import argparse
import csv
import hashlib
import json
import lzma
from pathlib import Path
import sqlite3
import tarfile

ROOT = Path(__file__).resolve().parent


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def verify():
    for line in (ROOT / "SHA256SUMS").read_text().splitlines():
        expected, name = line.split("  ", 1)
        if digest(ROOT / name) != expected:
            raise ValueError(f"checksum mismatch: {name}")


def extract_maps(dest):
    course = read_json(ROOT / "course/course.json")
    source = read_json(ROOT / "course/provenance.json")
    hashes = dict(source["sources"], exam_10_fused=source["new_map"])
    if hashes[course["name"]] != course["map_hash"]:
        raise ValueError("course/map mismatch")
    for archive in sorted((ROOT / "maps").glob("*.tar.xz")):
        name = archive.name.split(".")[0]
        target = dest / name
        if target.exists():
            raise FileExistsError(target)
        with tarfile.open(archive, "r|xz") as tar:
            for entry in tar:
                if entry.isdir() and entry.name == name:
                    continue
                if (
                    not entry.isfile()
                    or entry.name != name + "/" + Path(entry.name).name
                ):
                    raise ValueError(entry.name)
                target.mkdir(parents=True, exist_ok=True)
                with (dest / entry.name).open("xb") as f:
                    f.write(tar.extractfile(entry).read())
        manifest = target / "manifest.json"
        if name in hashes and digest(manifest) != hashes[name]:
            raise ValueError(name)
        for file, expected in read_json(manifest)["sha256"].items():
            if digest(target / file) != expected:
                raise ValueError(str(target / file))
        print(name, read_json(manifest)["points"], "points")


def extract_frames(dest):
    for name in ("exam_09", "exam_10"):
        folder = ROOT / "keyframes" / name
        meta = read_json(folder / "legacy.json")
        target = dest / name
        target.mkdir(parents=True)
        (target / "legacy.json").write_bytes((folder / "legacy.json").read_bytes())
        frames = target / "frames.npz"
        decoder = lzma.LZMADecompressor()
        with frames.open("xb") as stream:
            for part in sorted(folder.glob("frames.npz.xz.part*")):
                stream.write(decoder.decompress(part.read_bytes()))
        if (
            not decoder.eof
            or decoder.unused_data
            or digest(frames) != meta["frames_sha256"]
        ):
            raise ValueError(name)
        if (
            name == "exam_10"
            and meta["frames_sha256"]
            != read_json(ROOT / "course/provenance.json")["survey_frames_sha256"]
        ):
            raise ValueError("survey/fusion mismatch")
        print(name, meta["keyframes"], "keyframes")


def write_csv(path, fields, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(fields)
        writer.writerows(rows)


def samples(path, db_out=None):
    raw = lzma.decompress(path.read_bytes())
    if db_out:
        (db_out / path.stem).write_bytes(raw)
    db = sqlite3.connect(":memory:")
    try:
        db.deserialize(raw)
        if db.execute("PRAGMA integrity_check").fetchone() != ("ok",):
            raise ValueError(path)
        streams = {}
        for mono, wall, source, stamp, data in db.execute(
            "SELECT * FROM samples ORDER BY mono_ns,rowid"
        ):
            streams.setdefault(source, []).append((stamp, wall, mono, json.loads(data)))
    finally:
        db.close()
    return streams, hashlib.sha256(raw).hexdigest()


def export(path, folder, db_out):
    import numpy as np
    from scipy.spatial.transform import Rotation

    streams, sha = samples(path, db_out)
    meta = streams["meta"][0][-1]
    if meta["map"] != "exam_10" or meta["rc_offset_deg"] != 180:
        raise ValueError(path)
    events = streams.get("event", [])
    if len(events) > 1 or bool(events) != bool(streams.get("cmd")):
        raise ValueError("unexpected run structure")
    run = path.name.split("-")[2]
    info = dict(
        run=run,
        file=path.stem,
        sha256=sha,
        counts={k: len(v) for k, v in streams.items()},
        meta=meta,
    )
    if not events:
        info["role"] = "no_command"
        return info, None, None
    e = events[0][-1]
    info.update(role="step", event=e)
    z = e["interrupt"][0]
    start = (e["start_ns"] - z) * 1e-9
    last = (e["last_publish_ns"] - z) * 1e-9
    cx, cy = e.get("linear_x", 0.0), e["linear_y"]
    cmd = streams["cmd"]
    for stamp, _, _, r in cmd:
        if r["linear"] != [cx, cy, 0] or any(r["angular"]):
            raise ValueError("mixed commands")
    sec = lambda stamp: (stamp - z) * 1e-9
    folder = folder / run
    folder.mkdir()
    write_csv(
        folder / "cmd.csv",
        [
            "t_s",
            "stamp_ns",
            "wall_ns",
            "mono_ns",
            "linear_x",
            "linear_y",
            "linear_z",
            "angular_x",
            "angular_y",
            "angular_z",
        ],
        ([sec(s), s, w, m, *d["linear"], *d["angular"]] for s, w, m, d in cmd),
    )
    write_csv(
        folder / "imu.csv",
        [
            "t_s",
            "stamp_ns",
            "wall_ns",
            "mono_ns",
            "ax_raw",
            "ay_raw",
            "az_raw",
            "wx",
            "wy",
            "wz",
        ],
        ([sec(s), s, w, m, *d["acc_raw"], *d["gyro"]] for s, w, m, d in streams["imu"]),
    )
    write_csv(
        folder / "status.csv",
        [
            "t_est_s",
            "stamp_est_ns",
            "wall_ns",
            "mono_ns",
            "stage",
            "scan",
            "map_x_m",
            "map_y_m",
            "heading_rad",
            "turret_rad",
            "quality",
            "inliers",
            "still",
            "note",
        ],
        (
            [
                sec(s) if s else None,
                s,
                w,
                m,
                d["stage"],
                d["scans"],
                *(d.get("pose") or [None] * 4),
                d.get("quality"),
                d.get("inliers"),
                d.get("still"),
                d.get("note"),
            ]
            for s, w, m, d in streams["status"]
        ),
    )
    pose = np.array(
        [
            [sec(s), *d["pose"][:3]]
            for s, _, _, d in streams["status"]
            if s and d.get("pose")
        ]
    )

    def median_pose(lo, hi):
        return np.median(pose[(pose[:, 0] > lo) & (pose[:, 0] < hi), 1:], axis=0)

    base = median_pose(start - 0.6, start)
    final = median_pose(1.4, 2.4)
    delta = final - base
    cruise = pose[(pose[:, 0] > start + 1) & (pose[:, 0] < 0)]
    vx, vy = np.polyfit(cruise[:, 0], cruise[:, 1:3], 1)[0]
    od = [r for r in streams["odom"] if sec(r[0]) > start - 1]
    t = np.array([sec(r[0]) for r in od])
    if np.any(np.diff(t) <= 0) or t[-1] < 2.4 or sum(t < start) < 4:
        raise ValueError("insufficient odometry")

    def col(key):
        return np.array([r[-1][key] for r in od])

    offset = meta["vehicle"]["imu_xyz"]
    rot = Rotation.from_quat(col("q"))
    center = col("p") - rot.apply(offset)
    vel = rot.apply(col("v") - np.cross(col("w"), offset))
    yaw = np.unwrap(rot.as_euler("ZYX")[:, 0])
    angle = yaw[0] + np.pi
    c, s = np.cos(angle), np.sin(angle)
    axes = np.array([[c, -s], [s, c]])
    xy = center[:, :2] @ axes
    xy -= np.median(xy[t < start], axis=0)
    vel = vel[:, :2] @ axes
    speed = np.linalg.norm(vel, axis=1)
    dyaw = np.degrees(yaw - yaw[0])
    write_csv(
        folder / "motion.csv",
        [
            "t_s",
            "stamp_ns",
            "wall_ns",
            "mono_ns",
            "forward_m",
            "left_m",
            "forward_mps",
            "left_mps",
            "speed_mps",
            "yaw_delta_deg",
        ],
        (
            [t[i], *row[:3], *xy[i], *vel[i], speed[i], dyaw[i]]
            for i, row in enumerate(od)
        ),
    )
    end = np.median(xy[(t > 1.4) & (t < 2.4)], axis=0)

    def dist(at):
        return np.linalg.norm(end - [np.interp(at, t, y) for y in xy.T])

    settled = next(
        (
            t[i]
            for i in range(len(t) - 5)
            if t[i] >= 0 and np.max(np.linalg.norm(xy[i : i + 6] - end, axis=1)) <= 0.01
        ),
        None,
    )
    v0 = np.median(speed[(t > -0.65) & (t < 0)])
    ramp = (t > start + 0.17) & (t < start + 0.92)
    active = (t >= start) & (t <= 0)
    main = (t >= start) & (t <= 2.4)
    axis = ("X" if cx else "Y") + ("+" if cx + cy > 0 else "-")
    row = dict(
        run=run,
        axis=axis,
        cmd_x=cx,
        cmd_y=cy,
        cmd_mps=e["speed_mps"],
        sent=e["count"],
        received=len(cmd),
        start_s=start,
        first_rx_stamp_s=sec(cmd[0][0]),
        last_publish_s=last,
        last_rx_stamp_s=sec(cmd[-1][0]),
        start_x_m=base[0],
        start_y_m=base[1],
        start_heading_deg=np.degrees(base[2]),
        end_x_m=final[0],
        end_y_m=final[1],
        travel_deg=np.degrees(np.arctan2(delta[1], delta[0])),
        travel_m=np.linalg.norm(delta[:2]),
        map_vx_mps=vx,
        map_vy_mps=vy,
        map_speed_mps=np.hypot(vx, vy),
        pre_mps=v0,
        peak_mps=max(speed[main]),
        ramp_mps2=np.polyfit(t[ramp], speed[ramp], 1)[0],
        t90_s=t[active & (speed >= 0.9 * v0)][0] - start,
        last_to_rest_m=dist(last),
        interrupt_to_rest_m=dist(0),
        settled_s=settled,
        effective_mps2=v0**2 / (2 * dist(0)) if dist(0) > 0.02 else None,
        heading_change_deg=np.degrees(delta[2]),
        max_abs_yaw_deg=max(abs(dyaw[main])),
        max_odom_gap_s=max(np.diff(t[main])),
        nonlocalized=sum(
            d["stage"] != "已定位"
            for _, w, _, d in streams["status"]
            if start <= sec(w) <= 2.4
        ),
    )
    return (
        info,
        [
            round(float(x), 7) if isinstance(x, (np.floating, float)) else x
            for x in row.values()
        ],
        list(row),
    )


def build(dest):
    import numpy as np

    route = np.loadtxt(ROOT / "course/preview.csv", delimiter=",", skiprows=1)
    course = read_json(ROOT / "course/course.json")
    if not (
        np.allclose(route[[0, -1]], np.array(course["marks"])[[0, -1]])
        and np.isclose(
            np.linalg.norm(np.diff(route, axis=0), axis=1).sum(), course["length"]
        )
    ):
        raise ValueError("route mismatch")
    (dest / "sqlite").mkdir()
    (dest / "runs").mkdir()
    info, summary = [], []
    for path in sorted((ROOT / "raw").glob("*.sqlite.xz")):
        item, row, header = export(path, dest / "runs", dest / "sqlite")
        info.append(item)
        if row:
            fields = header
            summary.append(row)
    if (len(info), len(summary)) != (11, 10):
        raise ValueError("incomplete archive")
    write_csv(dest / "summary.csv", fields, summary)
    (dest / "sessions.json").write_text(
        json.dumps(info, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--maps-only",
        action="store_true",
        help="extract maps with Python standard library only",
    )
    args = parser.parse_args()
    verify()
    args.output.mkdir(parents=True, exist_ok=False)
    extract_maps(args.output / "maps")
    if not args.maps_only:
        extract_frames(args.output / "keyframes")
        build(args.output)
        print("10 steps and one no-command session verified")
