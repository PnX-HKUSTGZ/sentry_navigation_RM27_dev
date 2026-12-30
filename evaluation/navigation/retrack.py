#!/usr/bin/env python3
"""Run the estimator from a sensor journal and only then load scoring data."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"tools"))
from priors import names


def sha(path):
    # Never materialize a multi-minute journal in Python. Concurrent
    # replays each keep just the C++ reader and the small scored rows.
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def restart_markers(source):
    """On compact journals only, an s-to-a edge marks loss of an initialized estimator.

    These are scan boundaries, not command times. The first boot is excluded.
    The same marker stream works for recorded failures that never reacquired.
    """
    stamps = []
    with source.open("rb") as f:
        if f.read(8) != b"RM27IN01":
            raise ValueError("Expected compact sensor journal")
        last, time = None, -1.
        end = source.stat().st_size
        while tag := f.read(1):
            if tag in (b"i", b"j"):
                f.seek(56 if tag == b"i" else 40, 1)
            elif tag in (b"s", b"a"):
                head = f.read(16)
                if len(head) != 16:
                    raise ValueError("Incomplete scan header")
                t, n = struct.unpack("<dd", head)
                if not (time < t < float("inf") and 0 <= n <= 69120 and n.is_integer()):
                    raise ValueError("Invalid exposure")
                if last == b"s" and tag == b"a":
                    stamps.append(time)
                last, time = tag, t
                f.seek(12*int(n), 1)
            else:
                raise ValueError("Unexpected or truncated sensor journal")
            if f.tell() > end:
                raise ValueError("Partial sensor record")
    if not stamps:
        raise ValueError("No recorded reinitialization")
    return stamps


def run(folder, prior, gap, stream="lidar", *, cuda=False, perception=False, ablation=None,
        restarts=False, gap_views=False, field_stops=False):
    program = Path(os.environ["NAV_BIN"])/"sentry_retrack"
    source = folder/"sensors.bin"
    generation = prior.resolve(strict=True)
    args = [program, generation, source] + [str(v) for v in gap] + ([stream] if gap else [])
    markers = None
    if gap_views:
        if gap or ablation or restarts:
            raise ValueError("Gap review expects the unmodified paired sensor journals")
        args.append("--gap-views")
    if restarts:
        if gap or ablation:
            raise ValueError("Restart replay requires unmodified sensor input")
        markers = restart_markers(source)
        args.append("--restarts")
    if cuda:
        args.append("--cuda")
    if field_stops:
        args.append("--field-stops")
    if perception:
        args.append("--perception")
    if ablation:
        if ablation not in ("without-deskew", "without-mask"):
            raise ValueError("Invalid replay variant")
        args.append("--"+ablation)
    data = subprocess.run(args, input=json.dumps(markers).encode() if restarts else None,
                          stdout=subprocess.PIPE, check=True)
    rows = list(map(json.loads, data.stdout.splitlines()))
    # The launched program has already exited here.
    trial = json.loads((folder/"trial.json").read_text())
    journal = sha(source)
    if journal != trial["journal"]:
        raise ValueError("Recording mismatch")
    if gap_views and (not trial.get("delayed_overlap") or
                      trial.get("gap_journal") != sha(folder/"gap_views.bin") or
                      trial["terrain"] != sha(generation/"terrain.json")):
        raise ValueError("Recorded delayed views, map or journal mismatch")
    meta = json.loads((generation/"terrain.json").read_text())
    if any(sha(generation/k) != v for k, v in meta["assets"].items()):
        raise ValueError("Prior digest mismatch")
    if meta.get("observations") and meta["observations"] == trial.get("observations"):
        raise ValueError("Hold the evaluation run out of map building")
    if cuda and (not rows or any(r.get("backend") != "cuda" for r in rows)):
        raise ValueError("Unverified CUDA backend")
    result = dict(estimator=sha(program), map=prior.name, terrain=sha(generation/"terrain.json"),
                  backend=rows[-1].get("backend", "cpu"),
                  full_scans=sum(bool(r.get("full_scan")) for r in rows),
                  journal=journal, gap=gap, frames=len(rows), stream=stream,
                  missed_imu=rows[-1]["missed_imu"], missed_joints=rows[-1]["missed_joints"],
                  dropped=sum(r["dropped"] for r in rows), acquisitions=rows[-1]["acquisitions"])
    if gap_views:
        result["gap_journal"] = trial["gap_journal"]
    if field_stops:
        result.update(field_stop_correction=True, slow_checks=rows[-1]["slow_checks"],
                      slow_updates=rows[-1]["slow_updates"], stacked_updates=rows[-1]["stacked_updates"])
    if trial.get("timed_journal"):
        result.update(variant=ablation or "full", sensor_profile=trial["sensor_profile"],
                      sensor_seed=trial["sensor_seed"],
                      missing_motion=sum(r["missing_motion"] for r in rows),
                      preprocessing_p95_ms=float(np.percentile([r["preprocessing_ms"] for r in rows], 95)))
    if restarts:
        if (not trial.get("stationary_recovery") or not trial.get("relocalize") or
                any(trial.get(k+"_journal") for k in ("dense", "stop", "view", "timed")) or
                [r["t"] for r in rows if r.get("reset_after")] != markers):
            raise ValueError("Require a compact --real-trace normal --relocalize --record trial")
        result["restarts_after"] = markers
    if perception:
        from report import tracking_quality
        timing = [r["perception_ms"] for r in rows if "perception_ms" in r]
        if not timing:
            raise ValueError("No perception frames")
        references = sorted(folder.glob("actor*.csv"))
        raw = sum(r.get("full_scan", False) for r in rows if "perception_ms" in r)
        result.update(perception_frames=len(timing), full_perception_frames=raw,
                      all_perception_points=raw == len(timing),
                      frames_with_detection=sum(bool(r.get("detections")) for r in rows),
                      perception_p95_ms=float(np.percentile(timing, 95)),
                      references={r.name: sha(r) for r in references},
                      actors=tracking_quality(folder, rows, len(references)) if references else [])
    return rows, result


def compare(rows, path, station_score=None):
    if station_score:
        path = path.parent/"station_score.bin"
        if sha(path) != station_score or (path.stat().st_size-8) % 40:
            raise ValueError("Mismatched restart scoring data")
        with path.open("rb") as f:
            if f.read(8) != b"RM27REF1":
                raise ValueError("Invalid restart scoring data")
            reference = np.fromfile(f, dtype="<f8").reshape(-1, 5)
        if not np.isfinite(reference).all() or (np.diff(reference[:, 0]) <= 0).any():
            raise ValueError("Unordered restart scoring data")
    else:
        with path.open() as f:
            reference = np.array([[float(r[k]) for k in ("ros_s", "x_m", "y_m", "z_m", "yaw")] for r in csv.DictReader(f)])
    if len(reference) < 2:
        raise ValueError("No scored trajectory")
    reference = reference[np.r_[True, np.diff(reference[:, 0]) > 0]]
    reference[:, 4] = np.unwrap(reference[:, 4])
    stamp = np.asarray([r["t"] for r in rows])
    i = np.searchsorted(reference[:, 0], stamp).clip(1, len(reference)-1)
    scorable = ((stamp>=reference[0, 0]) & (stamp<=reference[-1, 0]) &
                (reference[i, 0]-reference[i-1, 0]<.055))
    xyz = np.column_stack([np.interp(stamp, reference[:, 0], col) for col in reference[:, 1:].T])
    valid = np.array([r["trusted"] and "pose" in r for r in rows]) & scorable
    if not valid.any():
        return dict(scored=int(scorable.sum()), tracked=0)
    difference = np.array([r.get("pose", [0.]*4) for r in rows])-xyz
    error = np.linalg.norm(difference[:, :2], axis=1)
    yaw = np.rad2deg((difference[:, 3]+np.pi)%(2*np.pi)-np.pi)
    peak = int(np.nanargmax(np.where(valid, error, np.nan)))
    for k in np.where(valid)[0]:
        rows[k]["error_m"] = error[k]
        rows[k]["yaw_error_deg"] = yaw[k]
    return dict(scored=int(scorable.sum()), tracked=int(valid.sum()),
                xy_rmse_m=float(np.sqrt(np.mean(error[valid]**2))),
                xy_p95_m=float(np.quantile(error[valid], .95)), xy_max_m=float(error[peak]),
                peak_stamp=stamp[peak], yaw_p95_deg=float(np.quantile(abs(yaw[valid]), .95)),
                registration_p95_ms=float(np.quantile([r["ms"] for r in rows if r["trusted"]], .95)))


def recovery(rows, gap):
    after = sum(gap)
    matched = [r for r in rows if r["t"]>=after and r["trusted"] and "pose" in r]
    scored = [r for r in matched if "error_m" in r]
    refused = [r for r in rows if gap[0] <= r["t"] < after and not r["trusted"]]
    unsafe = [r for r in rows if gap[0]+.36 < r["t"] < after and r["trusted"]]
    return dict(return_after_gap_s=matched[0]["t"]-after if matched else None,
                max_after_gap_m=max((r["error_m"] for r in scored), default=None),
                untrusted_samples=len(refused), trusted_after_watchdog=len(unsafe),
                tail_reason=rows[-1]["reason"], after_gap_tracked=len(scored),
                incorrect_after_gap=sum(1 for r in scored
                                        if r["error_m"]>=.15 or abs(r["yaw_error_deg"])>=5.))


def restart_summary(rows, markers):
    events = []
    for index, t in enumerate(markers, 1):
        segment = [r for r in rows if r["restarts"] == index]
        if not segment:
            raise ValueError("No scan after restart")
        first = next((r for r in segment if r["trusted"] and "pose" in r), None)
        events.append(dict(after_scan=t, observed_s=segment[-1]["t"]-t,
                           first_trusted_s=first["t"]-t if first else None,
                           xy_m=first.get("error_m") if first else None,
                           yaw_deg=first.get("yaw_error_deg") if first else None,
                           requested_view=any(r["request_view"] for r in segment),
                           anchored=segment[-1]["anchored_fixes"] > segment[0]["anchored_fixes"],
                           tail_reason=segment[-1]["reason"]))
    return events


def gap_summary(rows):
    """Count only fresh poses, separating missing score references from refusal."""
    post = [r for r in rows if "gap_fix" in r]
    if not post or not post[0].get("gap_exposure") or post[0].get("reviewed", 0) <= 0:
        raise ValueError("No interrupted acquisition in paired journals")
    first = post[0]
    if (any(a["t"] >= b["t"] for a, b in zip(post, post[1:])) or
            any(r["gap_fix"] != first["gap_fix"] for r in post)):
        raise ValueError("Interrupted replay needs an ordered sequence from one anchor")
    trusted = next((r for r in post if r["trusted"] and "pose" in r), None)
    scored = [r for r in post if r["trusted"] and "error_m" in r]
    return dict(anchor_s=first["gap_fix"], first_fresh_s=first["t"],
                fresh_frames=len(post), observed_s=post[-1]["t"]-first["t"],
                reviewed=first["reviewed"], dense_scans=sum(r["gap_exposure"] for r in post),
                continuity_searches=max(r["continuity_searches"] for r in post),
                timed_links=max(r.get("timed_links", 0) for r in post),
                late_searches=max(r.get("late_searches", 0) for r in post),
                inclined_checks=any(r["inclined_checks"] for r in post),
                trusted_delay_s=trusted["t"]-first["t"] if trusted else None,
                recovered_m=trusted.get("error_m") if trusted else None,
                recovered_deg=trusted.get("yaw_error_deg") if trusted else None,
                scored=len(scored), peak_m=max((r["error_m"] for r in scored), default=None),
                incorrect=sum(1 for r in scored if r["error_m"] >= .15 or abs(r["yaw_error_deg"]) >= 5.),
                tail=post[-1]["reason"])


def paired(reference, other):
    """No survivor bias in the sample count. Also show common-pose RMSE."""
    if [(r["t"], r["input_count"]) for r in reference] != [(r["t"], r["input_count"]) for r in other]:
        raise ValueError("Scan windows differ")
    common = [(a["error_m"], b["error_m"]) for a, b in zip(reference, other)
              if "error_m" in a and "error_m" in b]
    result = dict(common_tracked=len(common),
                  full_only=sum("error_m" in a and "error_m" not in b for a, b in zip(reference, other)),
                  other_only=sum("error_m" in b and "error_m" not in a for a, b in zip(reference, other)))
    if common:
        rmse = np.sqrt(np.mean(np.square(common), axis=0))
        result.update(full_rmse_m=float(rmse[0]), other_rmse_m=float(rmse[1]))
    return result


def evaluate(args):
    rows, metrics = run(args.trial, ROOT/".work"/args.map, args.gap, args.stream,
                        cuda=args.cuda, perception=args.perception, restarts=args.restarts,
                        gap_views=args.gap_views, field_stops=args.field_stops)
    if args.restarts:
        metrics["station_score"] = json.loads((args.trial/"trial.json").read_text()).get("station_score")
    metrics.update(compare(rows, args.trial/"trace.csv", metrics.get("station_score")))
    if args.gap_views:
        metrics["gap_review"] = gap_summary(rows)
    if args.restarts:
        metrics["restarts"] = restart_summary(rows, metrics["restarts_after"])
    if args.gap:
        metrics.update(recovery(rows, args.gap))
    if args.compare_timing:
        if "variant" not in metrics:
            raise ValueError("--compare-timing requires an evaluation recorded with --timed")
        metrics["comparisons"] = {}
        for variant in ("without-deskew", "without-mask"):
            alternate, stats = run(args.trial, ROOT/".work"/args.map, args.gap, args.stream,
                                   cuda=args.cuda, perception=args.perception, ablation=variant,
                                   field_stops=args.field_stops)
            if any(stats[k] != metrics[k] for k in ("estimator", "terrain", "journal")):
                raise ValueError("Changed inputs during comparison")
            stats.update(compare(alternate, args.trial/"trace.csv"))
            stats.update(paired(rows, alternate))
            metrics["comparisons"][variant] = stats
    return rows, metrics


def evaluate_pool(args):
    """Give each estimator one stream and check its prior before and after replay."""
    started = time.monotonic()
    program = Path(os.environ["NAV_BIN"])/"sentry_retrack"
    estimator = sha(program)
    trials = [t.resolve(strict=True) for t in args.trial]
    if len(trials) != len(set(trials)):
        raise ValueError("Duplicate recording")
    priors = {}
    maps = names(reference=True)
    for trial in trials:
        meta = json.loads((trial/"trial.json").read_text())
        name = meta["map_name"] if args.map == "recorded" else args.map
        if name not in maps:
            raise ValueError("Prior is not installed")
        terrain = sha(ROOT/".work"/name/"terrain.json")
        if args.map == "recorded" and terrain != meta["terrain"]:
            raise ValueError("Recorded prior has changed")
        priors[trial] = name, terrain

    def work(folder):
        start = time.monotonic()
        local = argparse.Namespace(**vars(args))
        local.trial, local.cuda = folder, True
        local.map, terrain = priors[folder]
        _, data = evaluate(local)
        if data["terrain"] != terrain or data["estimator"] != estimator or data["backend"] != "cuda":
            raise ValueError("Different replay version, prior or acceleration backend")
        root = ROOT/".work"/"runs"
        identity = str(folder.relative_to(root)) if folder.is_relative_to(root) else str(folder)
        return dict(run=identity, source_sha256=sha(folder/"trial.json"),
                    trace=sha(folder/"trace.csv"), wall_s=time.monotonic()-start, **data)
    jobs = min(args.jobs, len(trials))
    with ThreadPoolExecutor(max_workers=jobs) as pool:
        reports = list(pool.map(work, trials))
    if sha(program) != estimator or any(sha(ROOT/".work"/m/"terrain.json") != digest
                                        for m, digest in set(priors.values())):
        raise ValueError("Changed replay installation or prior during batch")
    return dict(jobs=jobs, elapsed_s=time.monotonic()-started,
                frames=sum(r["frames"] for r in reports), runs=reports)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path, nargs="+")
    parser.add_argument("-j", "--jobs", type=int, help="replay recordings concurrently using CUDA")
    parser.add_argument("--map", choices=names(reference=True)+["recorded"], metavar="PRIOR", required=True,
                        help="named map or recorded to pin each trial to its original generation")
    parser.add_argument("--gap", nargs=2, type=float, default=[], metavar=("START", "LENGTH"))
    parser.add_argument("--stream", choices=["lidar", "imu", "joints", "all"], default="lidar")
    parser.add_argument("--cuda", action="store_true", help="require CUDA for correlation searches")
    parser.add_argument("--restarts", action="store_true",
                        help="repeat reset boundaries from a compact stationary recovery recording")
    parser.add_argument("--gap-views", action="store_true",
                        help="replay sensors.bin together with its recorded gap_views.bin interruption")
    parser.add_argument("--field-stops", action="store_true",
                        help="enable low-speed scan-pair observations on surveyed maps")
    parser.add_argument("--perception", action="store_true", help="also redetect and track from raw scans")
    parser.add_argument("--compare-timing", action="store_true",
                        help="replay an identical --timed recording with deskew or self-filter removed")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--detail", type=Path)
    args = parser.parse_args()
    if args.stream!="lidar" and not args.gap:
        parser.error("--stream requires a gap")
    if args.restarts and (args.gap or args.compare_timing):
        parser.error("--restarts requires unmodified sensor input")
    if args.gap_views and (args.restarts or args.gap or args.compare_timing):
        parser.error("--gap-views needs a paired interruption recording without added faults")
    if args.jobs is not None and args.jobs < 1:
        parser.error("expected a positive number of jobs")
    if args.jobs is not None or len(args.trial) > 1 or args.map == "recorded":
        if args.detail:
            parser.error("--detail requires a single recording and a named map without --jobs")
        args.jobs = args.jobs or 3
        metrics = evaluate_pool(args)
    else:
        args.trial = args.trial[0]
        rows, metrics = evaluate(args)
    report = json.dumps(metrics, indent=2, allow_nan=False)
    print(report)
    if args.output:
        args.output.write_text(report+"\n")
    if args.detail:
        args.detail.write_text("".join(json.dumps(r, separators=(",", ":"))+"\n" for r in rows))


if __name__ == "__main__":
    main()
