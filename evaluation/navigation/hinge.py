#!/usr/bin/env python3
"""Inspect the full encoder history between control ticks on recorded passages."""

import argparse
import json
from pathlib import Path
import struct

import numpy as np

from report import joint_yaw_error, sha


class JournalLimit(ValueError):
    """A complete record followed by the writer's terminal size marker."""


def encoder_samples(file):
    """Skip point and inertial payloads. Refuse partial diagnostic files."""
    def read_doubles(count):
        block = stream.read(count * 8)
        if len(block) != count * 8:
            raise ValueError("Truncated sensor record")
        return struct.unpack(f"<{count}d", block)

    size = file.stat().st_size
    with file.open("rb") as stream:
        magic = stream.read(8)
        if magic not in (b"RM27IN01", b"RM27TM01"):
            raise ValueError("Incorrect journal format")
        while tag := stream.read(1):
            if tag == b"i":
                stream.seek(56, 1)
            elif tag == b"j":
                yield read_doubles(5)
            elif magic == b"RM27IN01" and tag in (b"s", b"a"):
                _, n = read_doubles(2)
                if not (0 <= n <= 69120 and n == int(n)):
                    raise ValueError("Invalid scan size")
                stream.seek(12 * int(n), 1)
            elif magic == b"RM27TM01" and tag == b"r":
                _, n, duration = read_doubles(3)
                if not (0 < n <= 69120 and n == int(n) and 0 < duration <= .120):
                    raise ValueError("Invalid rolling scan")
                stream.seek(16 * int(n), 1)
            elif tag == b"!" and stream.tell() == size:
                raise JournalLimit("Sensor journal reached its size limit")
            else:
                raise ValueError("Invalid record or journal limit reached")
        if stream.tell() != size:
            raise ValueError("Truncated sensor record")


def windows(rows):
    """Include corrections made after locking, until release at the far side."""
    first, crossing = None, False
    for r in rows:
        trim = r["phase"] == "FOLD" and any(r.get("cmd", ()))
        ongoing = r["phase"] == "CROSS" or (r["phase"] == "FOLD" and not crossing)
        if first and (not ongoing or first["gate"] != r["gate"]):
            raised = crossing and r["phase"] == "RAISE" and first["gate"] == r["gate"]
            yield first["gate"], first["t"], r["t"], raised
            first, crossing = None, False
        if first is None and (r["phase"] == "CROSS" or trim):
            first = r
        if r["phase"] == "CROSS":
            crossing = True
    if first:
        yield first["gate"], first["t"], rows[-1]["t"], False


def upright_windows(rows):
    """A cancellation or transport loss must not split a committed passage."""
    begin = None
    for row in rows:
        if row["phase"] == "NARROW" and begin is None:
            begin = row["t"]
        elif begin is not None and row["phase"] != "NARROW":
            yield begin, row["t"], row["phase"] == "PLAN"
            begin = None
    if begin is not None:
        yield begin, rows[-1]["t"], False


def inspect_upright(series, begin, end, complete):
    sample = series[(series[:,0] >= begin) & (series[:,0] < end)]
    result = dict(start=begin, end=end, complete=complete, samples=len(sample), verified=False)
    if len(sample) < 2 or not np.isfinite(sample).all():
        return result
    t, yaw, roll = sample[:,:3].T
    gap = float(np.diff(np.r_[begin,t,end]).max())
    azimuth = float(joint_yaw_error(yaw).max())
    tilt = float(np.abs(roll-np.pi/2).max())
    ok = complete and gap <= .006 and azimuth < .025 and tilt < .022 and (np.diff(t)>0.).all()
    result.update(largest_gap_s=gap, peak_yaw_rad=azimuth, peak_roll_error_rad=tilt, verified=bool(ok))
    return result


def inspect_interval(series, gate, begin, end, raised):
    data = series[(series[:, 0] >= begin) & (series[:, 0] < end)]
    info = dict(gate=gate, start=begin, end=end, entered_raise=raised, samples=len(data),
                measured_envelope_verified=False)
    if len(data) < 2 or not np.isfinite(data).all():
        return info
    time, yaw, roll, _, rate = data.T
    yaw = joint_yaw_error(yaw)
    prediction = roll+.04*rate
    opening = np.maximum(0., roll)+.04*np.maximum(0., rate)
    yaw_bad = yaw >= .025
    roll_bad = (roll <= -.004) | (roll >= .017)
    bad = yaw_bad | roll_bad
    # Count runs of consecutive samples separately from sample counts.
    # Never bridge missing evidence or claim a continuous duration.
    dt = np.diff(time)
    continuous = (dt > 0.) & (dt <= .006)
    starts = np.flatnonzero(bad & ~np.r_[False, bad[:-1] & continuous])
    ends = np.flatnonzero(bad & ~np.r_[bad[1:] & continuous, False])
    gap = float(np.diff(np.r_[begin, time, end]).max())
    # This audit covers physical measurements. Separately count a forecast
    # crossing its limit, even if it occurred between two command ticks.
    info.update(
        largest_gap_s=gap, peak_yaw_rad=float(yaw.max()),
        peak_yaw_time_s=float(time[yaw.argmax()]),
        yaw_violations=int(yaw_bad.sum()), roll_violations=int(roll_bad.sum()),
        violation_groups=len(starts),
        longest_violation_samples=int(np.max(ends-starts+1, initial=0)),
        min_roll_rad=float(roll.min()), max_roll_rad=float(roll.max()),
        peak_opening_forecast_rad=float(opening.max()),
        predicted_through_stop=int(np.count_nonzero(prediction <= -.025)),
        opening_warnings=int(np.count_nonzero(opening >= .025)),
        out_of_envelope=int(np.count_nonzero(bad)),
        first_violation_s=float(time[bad][0]) if bad.any() else None,
        measured_envelope_verified=bool(raised and not bad.any() and gap <= .006
                                        and (np.diff(time) > 0.).all()),
    )
    return info


def observed_joints(file, digest, *, allow_empty=False):
    """Read the passive observer's separate, unrelayed joint stream."""
    if sha(file) != digest:
        raise ValueError("Observer encoder digest mismatch")
    with file.open("rb") as f:
        if f.read(8) != b"RM27ENC1" or (file.stat().st_size-8) % 40:
            raise ValueError("Malformed observer encoder file")
        series = np.fromfile(f, dtype="<f8").reshape(-1, 5)
    if (not len(series) and not allow_empty) or not np.isfinite(series).all() or (np.diff(series[:, 0]) <= 0).any():
        raise ValueError("Non-finite or unordered observer encoder samples")
    return series


def audit(folder):
    manifest = json.loads((folder / "trial.json").read_text())
    source = folder / "sensors.bin"
    observer = manifest.get("observer_joints")
    received = None
    # Rolling fixtures always seal independent, unperturbed encoders for
    # CAD. If a sensor journal exists, validate BOTH streams and report
    # what navigation actually received, including simulated interruptions.
    dual = bool(manifest.get("sensor_profile") and manifest.get("journal"))
    if dual and manifest.get("cad") and not observer:
        raise ValueError("Missing independent fixture encoders")
    if manifest.get("encoder_only") and not dual:
        if not manifest.get("cad") or not observer or manifest.get("journal") or source.exists():
            raise ValueError("Missing or inconsistent observer-only recording")
    else:
        if not manifest.get("journal") or not source.is_file() or manifest["journal"] != sha(source):
            raise ValueError("Sensor digest mismatch")
        try:
            received = np.asarray(list(encoder_samples(source)), dtype=float).reshape(-1, 5)
        except JournalLimit:
            # A long failure waiting for localization can exhaust the
            # diagnostic budget. Retain that failure in the batch, with
            # no credited encoder samples. Never certify a partial stream.
            if not (manifest.get("error") and manifest.get("real_trace") and
                    "sim_exit" in manifest and 95*1024**2 < source.stat().st_size <= 96*1024**2):
                raise
            return dict(run=folder.parent.name+"/"+folder.name, node=manifest["code"],
                        status=sha(folder/"status.jsonl"), upright=[], journal=manifest["journal"],
                        samples=0, observer_joints=observer, encoder_source="journal_limit", passages=[])
    status = folder / "status.jsonl"
    rows = list(map(json.loads, status.read_text().splitlines()))
    # Gazebo can fail to initialize rendering before sending any encoder
    # samples. Keep this failed start in the batch; an empty stream can
    # never certify a run (summarize requires positive sample counts).
    failed_start = bool(manifest.get("error") and "sim_exit" in manifest and manifest.get("legs")
                        and all(leg.get("status") == "NOT_RUN" and "start" not in leg
                                for leg in manifest["legs"]))
    readings = (observed_joints(folder/"observer_joints.bin", observer, allow_empty=failed_start)
                if observer else received)
    visits = []
    for item in windows(rows):
        visit = inspect_interval(readings, *item)
        if observer and received is not None:
            onboard = inspect_interval(received, *item)
            visit["navigation_samples"] = onboard["samples"]
            visit["navigation_largest_gap_s"] = onboard.get("largest_gap_s")
            visit["navigation_continuous"] = onboard["measured_envelope_verified"]
        visits.append(visit)
    upright = [inspect_upright(readings, *item) for item in upright_windows(rows)]
    return dict(run=folder.parent.name+"/"+folder.name, node=manifest["code"], status=sha(status),
                upright=upright,
                journal=manifest.get("journal"), samples=len(readings), observer_joints=observer,
                encoder_source="observer" if observer else "navigation", passages=visits)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = json.dumps([audit(folder) for folder in args.trials], indent=2, allow_nan=False)+"\n"
    if args.output:
        args.output.write_text(result)
    else:
        print(result, end="")


if __name__ == "__main__":
    main()
