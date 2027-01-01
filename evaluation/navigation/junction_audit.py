"""Audit the optional junction trace after a reviewed RMUC 2027 six-gate run.

The recorded controller only checks openings when its prerequisites hold.
Absence of such a check says nothing about unobserved traffic windows. The
observer plane and travel samples below are never used to select a command.
"""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path

from field_trace import sha

PROTOCOL = Path(__file__).resolve().parents[1]/"baseline"/"protocol.json"


def elapsed(t, origin):
    return round(t-origin, 4) if t is not None else None


def first(events, test):
    return next((e["t"] for e in events if test(e)), None)


def axis(a, b):
    d = math.dist(a, b)
    if not math.isfinite(d) or d < .001:
        raise ValueError("Missing crossing direction")
    return [(y-x)/d for x, y in zip(a, b)]


def dot(v, direction):
    return sum(x*y for x, y in zip(v, direction))


def observed_travel(samples, begin, stop, direction):
    """First 20 mm of movement toward the exit from a bracketing observation.

    This includes any incoming momentum. Report pre-existing speed separately.
    Never attribute travel beyond a cancellation or a change of plan.
    """
    anchor = next((row for row in reversed(samples) if row[0] <= begin), None)
    if anchor is None or begin-anchor[0] > .04:
        return None, None
    _, start, speed = anchor
    for t, p, v in samples:
        if t >= stop:
            break
        if t <= begin or v <= .15:
            continue
        if dot([p[0]-start[0], p[1]-start[1]], direction) >= .02:
            return t, speed
    return None, speed


def attempts(events, samples, origin, end):
    """Separate replans of the same exit from actual launch decisions."""
    trials = []
    for i, start in enumerate(events):
        if start.get("stage") != "launch" or not start.get("adopted"):
            continue
        direction = axis(start["p"], start["end"])
        stop, reason = end, "end"
        for j in range(i+1, len(events)):
            e, prev = events[j], events[j-1]
            if e["t"]-prev["t"] > .06:
                stop, reason = min(end, prev["t"]+.021), "trace_gap"
                break
            if e.get("stage") == "cancel":
                stop, reason = e["t"], "cancel"
                break
            if e.get("adopted") and e.get("stage") != "continue":
                stop, reason = e["t"], "relaunch" if e.get("stage") == "launch" else "replan"
                break
        else:
            if end-events[-1]["t"] > .06:
                stop, reason = events[-1]["t"]+.021, "trace_gap"
        segment = [e for e in events[i:] if e["t"] < stop]
        # A passing test at zero speed is not a release. A reduced command
        # has passed collision checks at its reduced speed only.
        def advances(e):
            return dot(e["u"], direction) > .05
        cmd = first(segment, advances)
        checked = first(segment, lambda e: advances(e) and e.get("brake") in ("pass", "reduced"))
        clear = first(segment, lambda e: e.get("clearing") == "pass")
        movement, initial = observed_travel(samples, start["t"], stop, direction)
        trials.append(dict(start_s=elapsed(start["t"], origin), stop_s=elapsed(stop, origin),
                           stop_reason=reason, exit=start["end"], selected=start.get("selected"),
                           view_age=start.get("view"), flank_age=start.get("flanks"),
                           changes_exit=bool(trials and math.dist(trials[-1]["exit"], start["end"]) > .05),
                           continued=sum(q.get("stage") == "continue" for q in segment),
                           speed_at_start=initial, cmd_s=elapsed(cmd, origin),
                           checked_cmd_s=elapsed(checked, origin), travel_s=elapsed(movement, origin),
                           clearing_s=elapsed(clear, origin),
                           denials=dict(Counter(q["clearing"] for q in segment
                                                if q.get("clearing") not in (None, "pass")))))
    return trials


def reference_plane(samples, origin, end):
    if (not samples or abs(samples[0][0]-origin) > .05 or abs(end-samples[-1][0]) > .05
            or any(not 0 <= b[0]-a[0] <= .06 for a, b in zip(samples, samples[1:]))
            or any(not all(map(math.isfinite, (t, *p, v))) for t, p, v in samples)):
        raise ValueError("Invalid observer coverage")
    if samples[0][1][1] <= 5.62:
        raise ValueError("Observer starts past reference plane")
    return next((t for t, p, _ in samples if p[1] <= 5.62), None)


def approach_metrics(samples, status, goal, start, end, limit, outcome, passed):
    """Keep a point sample, the controller stop and the reviewed result separate."""
    deadline = start+limit
    half = next((t for t, p, _ in samples if math.dist(p, goal) <= .50), None)
    slow = next((t for t, p, v in samples if math.dist(p, goal) <= .05 and v <= .05), None)
    settle = first(status, lambda s: s["phase"] == "SETTLE")
    release = end if outcome == "SUCCEEDED" else None
    until = settle if settle is not None else end
    durations = None
    if half is not None and half <= until:
        parts = Counter()
        for s, later in zip(status, status[1:]+[dict(t=end)]):
            dt = min(later["t"], until)-max(s["t"], half)
            if dt > 0:
                parts[s["phase"]] += dt
                if s.get("why"):
                    parts["why_"+s["why"]] += dt
        durations = {k: round(v, 4) for k, v in parts.items()}
    def spare(t):
        return elapsed(deadline, t) if t is not None else None
    return dict(half_margin_s=spare(half), slow_sample_margin_s=spare(slow),
                first_settle_margin_s=spare(settle), result_margin_s=spare(release),
                accepted_margin_s=spare(release) if passed else None,
                half_to_first_settle_or_deadline_s=durations)


def analyze(events, samples, origin, end):
    """All *_s timestamps relative to the first status after the lift."""
    if not events or any(b["t"] <= a["t"] for a, b in zip(events, events[1:])):
        raise ValueError("Missing or unordered junction trace")
    plane = reference_plane(samples, origin, end)
    approach = [q for q in events if plane is None or q["t"] <= plane]
    choices = [q for q in approach if "choice" in q]
    windows = [q for q in choices if q["choice"] == "opening"]
    pivots = [dict(t_s=elapsed(q["t"], origin), route=q["route"], parking=q.get("parking"),
                   id=q.get("pivot_id"), block=q.get("block"), adopted=q.get("adopted"),
                   dist=round(math.dist(q["p"], q["goal"]), 4))
              for q in events if "route" in q and (q.get("parking") or
              (plane is not None and q["t"] >= plane and math.dist(q["p"], q["goal"]) < 1.5))]
    launches = attempts(approach, samples, origin, plane or end)
    # The blind-time threshold is only one prerequisite for clearing.
    # A short exposure age alone cannot certify a departure.
    view = first(windows, lambda e: e.get("view") is not None and 0 <= e["view"] < .24)
    return dict(plane_s=elapsed(plane, origin), first_open_view_s=elapsed(view, origin),
                first_prepare_s=elapsed(first(approach, lambda e: e.get("adopted") and
                                              e.get("stage") in ("prepare", "shoulder")), origin),
                first_test_s=elapsed(first(choices, lambda e: bool(e.get("exits"))), origin),
                first_open_s=elapsed(first(windows, lambda e: True), origin),
                open_scans=len({q["scan"] for q in windows}),
                open_stages=dict(Counter(q["stage"] for q in windows)),
                choices=dict(Counter(q["choice"] for q in choices)),
                checked_scans=len({q["scan"] for q in choices if q.get("exits")}),
                resets_s=[elapsed(q["t"], origin) for q in choices if q["choice"] == "reset_at_shoulder"],
                exits=dict(Counter(x[0] for q in choices for x in q.get("exits", []))),
                stages=dict(Counter(q["stage"] for q in approach if "stage" in q)),
                cancels=[dict(t_s=elapsed(q["t"], origin), reason=q.get("clearing")) for q in approach
                         if q.get("stage") == "cancel"],
                launches=launches, parking=pivots,
                landing_ticks=dict(Counter(q["landing"] for q in events if "landing" in q)))


def audit(root, case, binary):
    if sha(root/"trial.json") != case["sha256"]:
        raise ValueError(f"Trial hash mismatch in {root}")
    trial = json.loads((root/"trial.json").read_text())
    if (trial["course"] != "six_gate" or trial["actor"] not in
            ("field_traffic", "field_traffic_early", "field_traffic_late")
            or trial["code"] != binary or trial["terrain"] != case["map_sha256"]
            or trial["protocol"] != sha(PROTOCOL)
            or sha(root/"status.jsonl") != trial["field_evidence"]["status.jsonl"]):
        raise ValueError(f"Wrong trial or status hash in {root}")
    leg = next(l for l in trial["legs"] if l["name"] == "north_west")
    result = dict(run=case["run"], seed=trial["sensor_seed"], flow=trial["actor"],
                  terrain=trial["terrain"], verified=case["full_verified"], status=leg["status"],
                  passed=leg["passed"], trial_sha256=case["sha256"])
    start, end = leg.get("start"), leg.get("finish")
    if start is None or end is None:
        return dict(result, unavailable="leg_not_executed")
    status, events, dropped = [], [], 0
    with (root/"status.jsonl").open() as f:
        for q in map(json.loads, f):
            if start <= q["t"] <= end:
                status.append(q)
            # A normal status packet may contain decisions from the previous leg.
            for e in q.get("junction", []):
                if start <= e["t"] <= end:
                    events.append(e)
            if start <= q["t"] <= end+.3 and q.get("junction_dropped"):
                dropped += q["junction_dropped"]
    if {q["gate"] for q in status if q["phase"] == "CROSS"} != {4}:
        return dict(result, unavailable="different_passage")
    raised = max((q["t"] for q in status if q["phase"] == "RAISE"), default=end)
    origin = first(status, lambda q: q["t"] > raised)
    if origin is None:
        return dict(result, unavailable="no_raise_end")
    events = [q for q in events if q["t"] >= origin]
    with (root/"trace.csv").open() as f:
        samples = [(float(r["ros_s"]), (float(r["x_m"]), float(r["y_m"])), float(r["speed"]))
                   for r in csv.DictReader(f) if r["leg"] == "north_west"
                   and origin <= float(r["ros_s"]) <= end]
    goal = next(q[1:3] for q in trial["route"] if q[0] == leg["name"])
    limit = json.loads(PROTOCOL.read_text())["leg_sim_s"]
    result.update(trace_sha256=sha(root/"trace.csv"), origin=origin,
                  lift_from_dispatch_s=elapsed(origin, start),
                  plane_s=elapsed(reference_plane(samples, origin, end), origin),
                  arrival=approach_metrics(samples, status, goal, start, end, limit,
                                           leg["status"], leg["passed"]))
    if dropped:
        return dict(result, unavailable="dropped_ticks", dropped=dropped)
    if not events:
        return dict(result, unavailable="no_junction_trace")
    result.update(analyze(events, samples, origin, end))
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch", type=Path, help="Reviewed batch directory containing batch.json")
    args = p.parse_args()
    batch = args.batch.resolve()
    meta = json.loads((batch/"batch.json").read_text())
    print(json.dumps([audit(batch.parents[1]/"runs"/c["run"], c, meta["binaries"]["sentry_node"])
                      for c in meta["cases"]], indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
