"""Post-run diagnostics for reviewed field circuits and stop/leave challenges.

This runs after scoring. An overlap during an idle interval remains a failure.
Neither a simulator pose nor an actor clock is passed to the controller.
"""
import argparse
from bisect import bisect_right
import csv
import json
import math
from pathlib import Path
import statistics

from field_trace import read_packets, sha


def control_at(t, controls):
    """Use bracketing action bits, without guessing across a gap or a goal switch."""
    j = bisect_right(controls, t, key=lambda row: row[0])
    if not j or j == len(controls):
        return "unknown"
    before, after = controls[j-1:j+1]
    if after[0]-before[0] > .06:
        return "unknown"
    if (before[2] ^ after[2]) & 8:
        return "transition"
    if before[2] & 8:
        return "action"
    return "hold" if (before[2] | after[2]) & 4 else "idle"


def parking_exposure(release, poses, laser):
    """Measure a single neighbour's displacement before relinquishing a side stop.

    This is an offline upper bound on available frame times. Even an arrived
    packet may not have been processed. The field lidar header marks the
    first point of its 100 ms scan. Never take a position after the cutoff
    to fill in a gap, or infer the actor's intent from future samples.
    """
    if not poses or not math.isfinite(release):
        return None
    if any(not all(map(math.isfinite, p)) for p in poses) or any(
            a[0] > b[0] for a, b in zip(poses, poses[1:])):
        raise ValueError("Invalid parking trajectory")
    start = poses[0][1:]
    offsets = [(t, math.dist((x, y), start)) for t, x, y in poses]

    def last(cutoff):
        i = bisect_right(offsets, cutoff, key=lambda p: p[0])
        if not i or cutoff-offsets[i-1][0] > .04:
            return None
        t, delta = offsets[i-1]
        return dict(t=t, displacement_mm=round(1000*delta, 3))

    # A delayed old frame may arrive after a newer one. Only count a
    # complete scan received by the time the action result was reported.
    complete = ((s, t) for t, s, n in laser if n and t <= release and s+.1 <= t+1.e-6)
    packet = max(complete, default=None)
    result = dict(release_s=release, at_result=last(release), frame=None,
                  first_10mm_from_result_s=next(
                      (round(t-release, 6) for t, delta in offsets if delta >= .010), None))
    if packet:
        source, received = packet
        result["frame"] = dict(head_s=source, received_s=received,
                               at_nominal_end=last(min(release, source+.1)))
    return result


def encounters(samples, controls, legs):
    """Record first contact separately from the worst gap in each encounter."""
    out = []
    current = None
    last = -math.inf
    for t, gap in samples:
        if not math.isfinite(t+gap) or t < last:
            raise ValueError("Invalid overlap timeline")
        if gap > 0. or t-last > .06:
            current = None
        last = t
        if gap > 0.:
            continue
        if current is None:
            prev = max((l for l in legs if l.get("finish") is not None and l["finish"] <= t),
                       key=lambda l: l["finish"], default=None)
            upcoming = [l.get("sent", l["start"]) for l in legs if l.get("start") is not None]
            next_time = min((s for s in upcoming if s is not None and s > t), default=None)
            current = dict(first_s=t, action=control_at(t, controls), samples=0,
                           previous_goal=prev["name"] if prev else None,
                           elapsed_from_result_s=round(t-prev["finish"], 5) if prev else None,
                           until_dispatch_s=round(next_time-t, 5) if next_time is not None else None,
                           worst_s=t, gap_m=gap)
            out.append(current)
        current["samples"] += 1
        if gap < current["gap_m"]:
            current.update(worst_s=t, gap_m=gap)
    return out


def read_rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def deadline_snapshot(leg, target, statuses, trace):
    """Separate the last pre-cancel samples from the later scored endpoint.

    Never interpolate across a deadline or fill a missing sample with a
    post-cancellation position. A quiet sensor stream is not evidence of rest.
    """
    start, end = leg["start"], leg["finish"]
    if (leg["status"] != "TIMEOUT" or len(target) < 3 or leg["name"] != target[0]
            or not (math.isfinite(start) and math.isfinite(end) and end > start)):
        raise ValueError("Inconsistent timeout leg")
    goal = target[1:3]
    heading = target[3] if len(target) >= 4 else 0.
    result = dict(name=leg["name"], dispatch_s=start, finish_s=end, target_m=goal,
                  scored_distance_cm=100.*leg["endpoint_m"], navigation=None, observer=None)
    nav = [q for q in statuses if start <= q["t"] <= end and q["phase"] != "IDLE"]
    if nav:
        last = max(nav, key=lambda q: q["t"])
        first = min((q["t"] for q in nav if q["phase"] == "SETTLE"), default=None)
        result["navigation"] = dict(
            age_s=end-last["t"], phase=last["phase"], reason=last["why"],
            since_first_settle_s=None if first is None else end-first,
            distance_cm=100.*math.dist(last["pose"][:2], goal),
            speed_mps=math.hypot(*last["velocity"][:2]),
            heading_error_rad=math.remainder(last["pose"][3]-heading, math.tau),
            chassis_wz=last["chassis_wz"], beside_track=last.get("beside_track"))
    samples = (s for s in trace if s["leg"] == leg["name"] and start <= float(s["ros_s"]) <= end)
    sample = max(samples, key=lambda s: float(s["ros_s"]), default=None)
    if sample is not None:
        pos = float(sample["x_m"]), float(sample["y_m"])
        result["observer"] = dict(age_s=end-float(sample["ros_s"]), speed_mps=float(sample["speed"]),
                                  distance_cm=100.*math.dist(pos, goal))
    return result


def audit(batch, runs_root, deadlines=False):
    meta = json.loads((batch/"batch.json").read_text())
    report = batch/"report"
    scores = {r["run"]: r for r in read_rows(report/"runs.csv")}
    legs = read_rows(report/"legs.csv")
    actors = read_rows(report/"actors.csv")
    result = []
    seen = set()
    for case in meta["cases"]:
        key = case.get("run")
        if not key or key in seen or key not in scores:
            raise ValueError(f"Missing or repeated run for {case['label']}")
        seen.add(key)
        r = scores[key]
        root = runs_root/key
        if (sha(root/"trial.json") != case["sha256"] or r["source_sha256"] != case["sha256"]
                or r["code"] != meta["binaries"]["sentry_node"]
                or case["map_sha256"] != r["map_hash"]
                or case["config_sha256"] != meta["config_sha256"]
                or r["full_verified"] not in {"True", "False"}
                or case["full_verified"] != (r["full_verified"] == "True")):
            raise ValueError(f"Trial and review disagree for {key}")
        trial = json.loads((root/"trial.json").read_text())
        if not trial.get("real_trace") or sha(root/"arrivals.bin") != trial["field_evidence"]["arrivals.bin"]:
            raise ValueError(f"Need the corresponding field arrival journal for {key}")
        _, laser, controls = read_packets(root/"arrivals.bin")
        contacts = []
        parking = None
        cars = [a for a in actors if a["run"] == key]
        for a in cars:
            index = int(a["actor"])
            path = root/(f"actor_{index}.csv" if index else "actor.csv")
            log = read_rows(path)
            samples = [(float(row["t"]), float(row["gap"])) for row in log]
            if (len(samples) != int(a["samples"]) or not samples or
                    abs(min(g for _, g in samples)-float(a["min_gap_m"])) > 1.e-7):
                raise ValueError(f"Missing or inconsistent actor samples for {key}")
            events = encounters(samples, controls, trial["legs"])
            if sum(e["samples"] for e in events) != int(a["overlap_samples"]):
                raise ValueError(f"Overlap count differs for {key}")
            contacts.extend(dict(actor=index, **event) for event in events)
            if (trial["course"] == "side_stop" and len(cars) == 1 and trial["legs"]
                    and trial["legs"][0]["status"] == "SUCCEEDED"):
                poses = [(float(row["t"]), float(row["actor_x"]), float(row["actor_y"]))
                         for row in log]
                parking = parking_exposure(trial["legs"][0]["finish"], poses, laser)
        if not cars or sum(e["samples"] for e in contacts) != int(r["overlap_samples"]):
            raise ValueError(f"Incomplete actor review for {key}")
        completed = [l for l in legs if l["run"] == key and l["passed"] == "True"]
        settled = [float(l["time_settle_s"]) for l in completed if l["time_settle_s"]]
        result.append(dict(run=key, trial_sha256=case["sha256"], scenario=r["actor"],
                           seed=int(r["sensor_seed"]), terrain=r["map_hash"], backend=r["search_backend"],
                           verified=case["full_verified"], passed=int(r["passed"]), requested=int(r["requested"]),
                           blocked=[l["name"] for l in legs if l["run"] == key and l["status"] == "TIMEOUT"],
                           min_gap_m=float(r["min_gap_m"]), contacts=sorted(contacts, key=lambda e: e["first_s"]),
                           settle_median_s=statistics.median(settled) if settled else None,
                           field=r["field_verified"], drive=r["drive_verified"], corridor=r["corridor_audit"],
                           failure=r["failure"]))
        if parking is not None:
            result[-1]["parking_exposure"] = parking
        if deadlines and result[-1]["blocked"]:
            status_hash = sha(root/"status.jsonl")
            if status_hash != trial["field_evidence"]["status.jsonl"]:
                raise ValueError(f"Unmatched status log for {key}")
            with (root/"status.jsonl").open() as stream:
                statuses = [json.loads(line) for line in stream if line.endswith("\n")]
            trace = read_rows(root/"trace.csv")
            records = [deadline_snapshot(leg, trial["route"][i], statuses, trace)
                       for i, leg in enumerate(trial["legs"]) if leg["status"] == "TIMEOUT"]
            if [s["name"] for s in records] != result[-1]["blocked"]:
                raise ValueError(f"Timeout review differs for {key}")
            result[-1]["deadline_review"] = dict(
                status_sha256=status_hash, trace_sha256=sha(root/"trace.csv"), legs=records)
    return dict(batch=meta["id"], binaries=meta["binaries"], config=meta["config_sha256"],
                full_verified=sum(r["verified"] for r in result), trials=len(result),
                with_overlap=sum(bool(r["contacts"]) for r in result), results=result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path, help="Completed tools/nav batch --review directory")
    parser.add_argument("--deadlines", action="store_true",
                        help="Report pre-cancel navigation and observer samples for timeouts")
    parser.add_argument("--runs", type=Path, default=Path(__file__).resolve().parents[2]/".work/runs")
    args = parser.parse_args()
    print(json.dumps(audit(args.batch, args.runs, deadlines=args.deadlines),
                     indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
