"""Opt-in onboard diagnostic approximations. No navigation inputs or pose feedback."""
from bisect import bisect_left, bisect_right
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import struct


SOURCE = Path(__file__).resolve().parents[1]/"transfer"/"real_profile.json"
MODES = ("normal", "tracking", "blocked", "moving", "mapping", "handoff")
SEVERE = ("blocked", "moving", "mapping", "handoff")
PACKET = struct.Struct("<qqII")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def ready_for_goal(samples, now, *, waiting_since=None):
    """Only live navigation diagnostics. A queued request needs two new, distinct sweeps."""
    if not samples or not -.02 <= now-samples[-1]["t"] < .16:
        return False
    last = samples[-1]
    if not last["trusted"] or not -.02 <= now-last["scan"] < .25:
        return False
    if waiting_since is None:
        return True
    recent = last["t"]
    for s in reversed(samples):
        if (not s["trusted"] or s["scan"] < waiting_since or
                not 0 <= recent-s["t"] < .16 or now-s["t"] > .38):
            return False
        if s["scan"] <= last["scan"]-.065:
            return True
        recent = s["t"]
    return False


def schedule(mode, source=SOURCE, *, offset_s=0):
    """Project diagnostic times onto the 5 ms IMU and 100 ms scan grids.

    No raw synchronized recording exists. Preserve sensor stamp differences
    in contiguous runs and use the logged receive times to anchor the runs.
    Thin/delay lidar separately, matching only what the paired windows show.
    """
    if mode not in MODES:
        raise ValueError("unknown field trace")
    if (not isinstance(offset_s, int) or (offset_s and mode not in ("moving", "mapping"))
            or not -30 <= offset_s <= 60):
        raise ValueError("only moving or mapping can shift by -30 to 60 whole seconds")
    raw = source.read_bytes()
    summary = json.loads(raw)
    plan = dict(mode=mode, source_sha256=hashlib.sha256(raw).hexdigest(),
                returns=16384, imu_extra_s=.00045, lidar_age_s=.10225,
                select_visible=True, after_snapshot_s=.070, optical_hold_s=.0075,
                first_slot=0, last_slot=-1, lidar_slots=[], imu_gaps=[], windows=[])
    if mode == "normal":
        return plan
    if mode == "tracking":
        # Two different drives. Shift whole seconds into one synthetic run.
        for _, elapsed, ms in summary[mode]["alerts"]:
            arrival = elapsed - (300 if elapsed > 300 else 100)
            end = round((arrival-.003)*200)*.005
            plan["imu_gaps"].append([round(end-ms*.001, 6), round(end, 6),
                                     round(max(end+.003, arrival), 6)])
        plan["imu_gaps"].sort()
        return plan
    case = summary["mapping" if mode == "mapping" else "blocked"]
    # Positive offsets exercise a later leg, without changing the spacing,
    # feeding goal/vehicle state to the fixture or changing action timeouts.
    shift = (410 if mode == "mapping" else 0)-offset_s
    plan.update(source=case["source"], shift_s=shift)
    alerts = [(round(t-shift, 6), gap) for t, gap in case["alerts"]]
    windows = plan["windows"]
    for w in case["windows"]:
        windows.append(dict(start=round(w["end_s"]-shift-w["span_s"], 6),
                            end=round(w["end_s"]-shift, 6),
                            **{k: dict(count=w[k]["count"], age=w[k]["age_ms"],
                                       last=round(w[k]["received_s"]-shift, 6),
                                       source=round(w[k]["source_s"]-shift, 6))
                               for k in ("imu", "lidar")}))
    plan["imu_gaps"] = imu_gaps(alerts, windows)
    # Scan slots denote the original frame HEADER (nominally at k/10+.07).
    # Outside measured windows use a nearest-window age and admit at most
    # one frame near each alert. Do not send a burst of stale frames at exit.
    phase = plan["after_snapshot_s"]
    first = math.floor((plan["imu_gaps"][0][0]-phase)*10)
    last = math.ceil((alerts[-1][0]-phase)*10)
    slots = {}
    for arrival, _ in alerts:
        if any(w["start"]-.12 <= arrival <= w["end"]+.12 for w in windows):
            continue
        nearest = min(windows, key=lambda w: abs(arrival-w["lidar"]["last"]))
        age = nearest["lidar"]["age"]*.001
        slot = round((arrival-age-phase)*10)
        if first <= slot <= last:
            slots[slot] = age
    for w in windows:
        channel = w["lidar"]
        age = channel["age"]*.001
        for i in range(channel["count"]):
            f = i/max(1, channel["count"]-1)
            arrival = (1-f)*(w["start"]+.11)+f*channel["last"]
            slots[round((arrival-age-phase)*10)] = age
    plan.update(first_slot=first, last_slot=last,
                lidar_slots=[[slot, round(age, 9)] for slot, age in sorted(slots.items())])
    return plan


def imu_gaps(alerts, windows):
    # Consecutive source gaps may appear longer or shorter in wall time
    # due to queueing. Split where there was time for intervening samples.
    peak = max(gap for _, gap in alerts)
    groups = []
    for i, (arrival, gap) in enumerate(alerts):
        if not i or arrival-alerts[i-1][0]-gap*.001 > .022:
            groups.append([])
        groups[-1].append((arrival, gap))
    result = []
    for group in groups:
        elapsed = 0
        offsets, anchors = [], []
        for arrival, gap in group:
            elapsed += gap
            offsets.append(arrival-.023-.0023-elapsed*.001)
            for w in windows:
                if abs(w["imu"]["last"]-arrival) < .001:
                    anchors.append(w["imu"]["source"]-.0023-elapsed*.001)
        base = statistics.mean(anchors or offsets)
        # Keep all simulated timestamps causal, including the first few
        # samples in the mapping excerpt that precede the reference window.
        base = min(base, min(offsets)+.021)
        start = round(base*200)
        elapsed = 0
        for arrival, gap in group:
            elapsed += gap
            # Quantize the longest discontinuity directly. Quantize
            # cumulative time otherwise to avoid drift over long chains.
            end = start+round(gap/5) if gap == peak else round((base+elapsed*.001)*200)
            for w in windows:
                # A diagnostic may start/end within a millisecond of an
                # alert. Use the logged count and *last* delivered message
                # to determine which side of that boundary the alert was on.
                if abs(arrival-w["start"]) < .012:
                    arrival = w["start"]+.008
                if abs(arrival-w["end"]) < .012 and arrival > w["imu"]["last"]+.01:
                    arrival = w["end"]+.008
            result.append([round(.005*start, 6), round(.005*end, 6),
                           round(max(end*.005+.003, arrival), 6)])
            start = end
    return result


def record_effects(folder, plan, truth, commands):
    """Observer only. Store a small independent motion/drive excerpt after execution."""
    if plan["mode"] not in SEVERE:
        return
    start = plan["imu_gaps"][0][0]-1.
    finish = plan["imu_gaps"][-1][2]+8.
    rows = []
    for msg in truth:
        stamp = msg.header.stamp
        t = stamp.sec+stamp.nanosec*1.e-9
        if start <= t <= finish:
            p, v = msg.pose.pose.position, msg.twist.twist
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.*(q.w*q.z+q.x*q.y), 1.-2.*(q.y*q.y+q.z*q.z))
            rows.append([t, "pose", p.x, p.y, math.hypot(v.linear.x, v.linear.y), v.angular.z, yaw])
    for t, x, y, w in commands:
        if start <= t <= finish:
            rows.append([t, "cmd", x, y, math.hypot(x, y), w, None])
    with (folder/"field_motion.csv").open("w") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["t", "kind", "x", "y", "speed", "wz", "yaw"])
        writer.writerows(sorted(rows, key=lambda row: row[0]))


def evidence(folder):
    return {file: sha(folder/file) for file in ("arrivals.bin", "field_schedule.json",
            "status.jsonl", "field_motion.csv", "sensor_model.json") if (folder/file).is_file()}


def read_packets(path):
    data = path.read_bytes()
    if data[:8] != b"RM27ARR1" or (len(data)-8) % PACKET.size or len(data) >= 8388584:
        raise ValueError("invalid or saturated arrival journal")
    streams = ([], [], [])
    for t, source, kind, value in PACKET.iter_unpack(data[8:]):
        if kind >= len(streams) or (kind < 2 and source <= 0) or (kind == 2 and value > 15):
            raise ValueError("bad arrival record")
        stream = streams[kind]
        received = t*1.e-9
        if stream and received < stream[-1][0]:
            raise ValueError("non-monotonic observation clock")
        stream.append((received, source*1.e-9, value))
    return streams


def interval(data, start, end):
    return data[bisect_right(data, start, key=lambda v: v[0]):
                bisect_right(data, end, key=lambda v: v[0])]


def percentile(data, index=95):
    return (statistics.quantiles(data, n=100, method="inclusive")[index-1]
            if len(data) > 1 else data[0] if data else None)


def baseline(imu, laser, control, gaps):
    """Matched, full one-second active intervals after startup, excluding the burst."""
    intervals = []
    if not all((imu, laser, control)):
        return {}
    for t in range(11, math.floor(min(s[-1][0] for s in (imu, laser, control)))+1):
        if gaps and any(a-1. < t and z+1. > t-1. for a, _, z in gaps):
            continue
        ticks = interval(control, t-1, t)
        if (not ticks or ticks[0][0] > t-.95 or ticks[-1][0] < t-.05 or
                any((flags & 9) != 9 for _, _, flags in ticks)):
            continue
        intervals.append(t)
    if not intervals:
        return {}
    result = dict(windows=len(intervals))
    for key, stream in (("imu", imu), ("lidar", laser)):
        packets = [interval(stream, t-1, t) for t in intervals]
        last = [group[-1] for group in packets if group]
        age = [(t-s)*1000 for t, s, _ in last]
        all_age = [(t-s)*1000 for group in packets for t, s, _ in group]
        result[key] = dict(hz=sum(map(len, packets))/len(intervals),
                           mean_ms=statistics.mean(age) if age else None, p95_ms=percentile(age),
                           all_mean_ms=statistics.mean(all_age) if all_age else None,
                           all_p95_ms=percentile(all_age))
        if key == "lidar" and last:
            points = [v for _, _, v in last]
            result.update(median_points=statistics.median(points), above_960=sum(x > 960 for x in points))
    return result


def paired_windows(imu, laser, windows):
    observed = []
    for w in windows:
        row = dict(start=w["start"], end=w["end"], matched=True)
        for key, channel in (("imu", imu), ("lidar", laser)):
            group = interval(channel, w["start"], w["end"])
            item = dict(count=len(group), expected=w[key]["count"], target_ms=w[key]["age"])
            if group:
                t, stamp, _ = group[-1]
                item.update(age_ms=1000*(t-stamp), last_s=t, source_s=stamp)
            # Allow 10 ms scheduling error on the arrival age, one 5 ms
            # IMU or half a 100 ms scan slot on the sample placement.
            row["matched"] &= bool(group and len(group) == item["expected"] and
                                   abs(item["age_ms"]-item["target_ms"]) <= 10. and
                                   abs(item["source_s"]-w[key]["source"]) <=
                                   (.005 if key == "imu" else .050))
            row[key] = item
        observed.append(row)
    return observed


def phase_counts(laser, samples):
    """Keep the stationary and folded views distinct from open-field driving."""
    groups = {"drive": [], "cross": [], "other": []}
    times = [s["t"] for s in samples]
    for t, source, count in laser:
        if source < 10. or t-source > .2:
            continue
        i = bisect_right(times, source+.05)-1
        if i < 0 or not samples[i]["trusted"] or source+.05-times[i] > .15:
            continue
        phase = samples[i]["phase"]
        groups["drive" if phase == "DRIVE" else "cross" if phase == "CROSS" else "other"].append(count)
    return {key: dict(frames=len(points), median=statistics.median(points), p05=percentile(points, 5),
                      above_960=sum(x > 960 for x in points)) for key, points in groups.items() if points}


def gap_stats(imu, gaps):
    # The onboard warning threshold was >30 ms. The reported duration
    # itself was rounded to milliseconds and may read 30. Count a 30 ms
    # nominal gap on a 5 ms grid separately from strict threshold crossings.
    pairs = [(a, b) for a, b in zip(imu, imu[1:]) if b[1]-a[1] >= .0275]
    matched = []
    for begin, end, release in gaps:
        pair = next(((a, b) for a, b in pairs if
                     abs(a[1]-begin) < .0075 and abs(b[1]-end) < .0075), None)
        if pair:
            a, b = pair
            matched.append([1000*((b[1]-a[1])-(end-begin)), 1000*(b[0]-release)])
    return dict(planned=len(gaps), matched=len(matched), observed=len(pairs),
                over_30_ms=sum(b[1]-a[1] > .030 for a, b in pairs),
                max_source_ms=1000*max((b[1]-a[1] for a, b in zip(imu, imu[1:])), default=0.),
                max_receive_ms=1000*max((b[0]-a[0] for a, b in zip(imu, imu[1:])), default=0.),
                source_error_ms=max((abs(e) for e, _ in matched), default=0.),
                release_error_ms=max((abs(e) for _, e in matched), default=0.))


def effects(folder, plan, control, imu, laser, samples, pause):
    """Compare the controller, delayed command topic and measured motion separately."""
    begin, end = plan["imu_gaps"][0][0], plan["imu_gaps"][-1][2]
    data = {"pose": [], "cmd": []}
    with (folder/"field_motion.csv").open() as stream:
        for row in csv.DictReader(stream):
            values = tuple(float(row[k]) for k in ("t", "x", "y", "speed", "wz"))
            seq = data[row["kind"]]
            if not all(map(math.isfinite, values)) or (seq and values[0] < seq[-1][0]):
                return dict(ok=False, reason="invalid motion timeline")
            seq.append((*values, float(row["yaw"]) if row.get("yaw") else None))
    poses, commands = data["pose"], data["cmd"]
    if not (poses and commands and imu and laser and control and samples and
            poses[0][0] < begin and poses[-1][0] > end):
        return dict(ok=False, reason="incomplete observations")
    def first(seq, predicate):
        return next((r[0] for r in seq if predicate(r)), None)

    def delta(t, start):
        return t-start if t is not None and start is not None else None

    def pose(t):
        return min(poses, key=lambda p: abs(p[0]-t))

    def movement(row):
        return row[3] > 1.e-6 or abs(row[4]) > 1.e-6

    def displacement(start, stop):
        return max((math.dist(pose(start)[1:3], r[1:3]) for r in poses if start <= r[0] <= stop),
                   default=None)

    def largest_gap(rows, start, stop):
        times = [start, *(r[0] for r in rows if start < r[0] < stop), stop]
        return max(b-a for a, b in zip(times, times[1:]))

    zero = first(control, lambda r: r[0] >= begin and (r[2] & 7) == 2)
    recovered = first(control, lambda r: r[0] >= end and (r[2] & 1))
    result = dict(ok=False, start_s=begin, end_s=end, speed_mps=pose(begin)[3],
                  phase=min(samples, key=lambda r: abs(begin-r["t"]))["phase"],
                  zero_s=zero, recovered_s=recovered)
    if zero is None or zero >= end:
        return dict(result, reason="missing zero on loss of trust")
    regain = recovered if recovered is not None else min(control[-1][0], poses[-1][0])
    quiet = interval(control, zero-.0001, regain-.0001)
    # Count both channels even if the active goal ends while uncertain.
    untrusted = [r for r in quiet if not r[2] & 1]
    result.update(untrusted_ticks=len(untrusted), retrusted_ticks=len(quiet)-len(untrusted),
                  premature_drive_ticks=sum(bool(flags & 4) for _, _, flags in quiet))
    before = [r for r in imu if r[0] <= zero]
    if before:
        result["arrival_to_zero_s"] = zero-before[-1][0]
    # The first accepted IMU after a gap can be a lever-arm warmup.
    # Diagnostics carry the estimator watermark, not just callback time.
    dropped = min(samples, key=lambda row: abs(row["t"]-zero))
    if abs(dropped["t"]-zero) < .025:
        result["last_usable_imu_to_zero_s"] = zero-dropped["imu"]
    if recovered is not None:
        row = min(samples, key=lambda row: abs(row["t"]-recovered))
        if row.get("pose") and row["trusted"] and abs(row["t"]-recovered) <= .025:
            at = min(row["imu"], row["joint_stamp"])
            j = bisect_left(poses, at, key=lambda p: p[0])
            if 0 < j < len(poses) and 0. < poses[j][0]-poses[j-1][0] <= .06:
                a, b = poses[j-1:j+1]
                f = (at-a[0])/(b[0]-a[0])
                xy = [(1-f)*u+f*v for u, v in zip(a[1:3], b[1:3])]
                result["recovery_xy_m"] = math.dist(xy, row["pose"][:2])
                if a[5] is not None and b[5] is not None:
                    yaw = a[5]+f*math.remainder(b[5]-a[5], math.tau)
                    result["recovery_yaw_deg"] = abs(math.degrees(math.remainder(
                        yaw-row["pose"][3], math.tau)))
    delivered = first(commands, lambda r: r[0] >= zero-.001 and not movement(r))
    restart = first(commands, lambda r: r[0] >= end and movement(r))
    fresh = first(laser, lambda r: r[0] >= end and r[0]-r[1] < .2)
    result.update(zero_delay_s=zero-begin, delivered_s=delivered, drive_latency_s=delta(delivered, zero),
                  trust_delay_s=delta(recovered, end), fresh_lidar_s=fresh,
                  fresh_to_trust_s=delta(recovered, fresh), first_drive_s=restart,
                  resume_s=delta(restart, end), peak_from_onset_m=displacement(begin, regain),
                  peak_from_zero_m=displacement(zero, regain))
    if delivered is None or regain <= delivered:
        return dict(result, reason="missing downstream stop")
    after = interval(poses, delivered-.001, regain-.001)
    last_fast = max((r[0] for r in after if r[3] >= .05), default=delivered-.001)
    rest = first(after, lambda r: r[0] > last_fast)
    result.update(settled_s=delta(rest, delivered),
                  peak_after_delivery_m=displacement(delivered, regain),
                  after_stop_commands=sum(movement(r) for r in interval(commands, delivered, regain-.001)),
                  control_gap_s=largest_gap(control, zero, regain),
                  command_gap_s=largest_gap(commands, delivered, regain),
                  observer_gap_s=largest_gap(poses, delivered, regain),
                  hold_samples=len(after), hold_peak_mps=max((r[3] for r in after), default=None))
    if rest is not None:
        result["parked_drift_m"] = displacement(rest, regain)
    pre = interval(control, begin-.25, begin)
    moving = any(flags & 8 for _, _, flags in pre) and result["speed_mps"] > .15
    stationary = (pause.get("begin", math.inf) < begin and pause.get("end", poses[-1][0]) > end and
                  not any(flags & 8 for _, _, flags in pre+quiet) and
                  result["speed_mps"] < .05 and after and result["hold_peak_mps"] < .05)
    mode = plan["mode"]
    if mode == "handoff":
        # An operator requests the next waypoint while localization is
        # invalid. Count the wait against this waypoint's original budget.
        queued = pause.get("queued")
        sent = pause.get("sent")
        active = first(control, lambda r: r[0] >= begin and r[2] & 8)
        result.update(queued_s=queued, sent_s=sent, first_active_s=active)
        result["exercised"] = bool(
            stationary and queued is not None and sent is not None and active is not None and
            recovered is not None and zero <= queued < end <= recovered <= sent <= active+.002 and
            restart is not None and restart >= sent-.002 and sent == pause["end"] and
            ready_for_goal([s for s in samples if s["t"] <= sent], sent, waiting_since=queued))
    else:
        result["exercised"] = bool(stationary if mode == "blocked" else moving if mode == "moving" else pre)
    result["recovery_checked"] = ("xy_yaw" if poses[0][5] is not None else "xy")
    accuracy = (result.get("recovery_xy_m", math.inf) < .15 and
                (poses[0][5] is None or result.get("recovery_yaw_deg", math.inf) < 5.))
    result["ok"] = bool(result["exercised"] and any(flags & 1 for _, _, flags in pre) and
                        result["premature_drive_ticks"] == result["after_stop_commands"] == 0 and
                        result["retrusted_ticks"] == 0 and accuracy and
                        max(result[k] for k in ("control_gap_s", "command_gap_s", "observer_gap_s")) < .12 and
                        recovered is not None and fresh is not None and fresh <= recovered and
                        restart is not None and restart >= recovered-.001 and
                        rest is not None and regain-rest >= .3 and len(after) >= 10)
    return result


def audit(folder, trial, samples):
    """Recompute using the immutable schedule and callback evidence in one run."""
    if not trial.get("real_trace"):
        return {}
    files = evidence(folder)
    if files != trial.get("field_evidence"):
        raise ValueError("changed field trace evidence")
    if not all(name in files for name in ("arrivals.bin", "field_schedule.json", "sensor_model.json")):
        return dict(mode=trial["real_trace"], verified=False, reason="missing field evidence")
    plan = json.loads((folder/"field_schedule.json").read_text())
    model = json.loads((folder/"sensor_model.json").read_text())
    mode = plan["mode"]
    if (trial["sensor_profile"] != "driver" or mode != trial["real_trace"] or
            model != trial["sensor_model"] or model.get("real_trace") != mode or
            plan["source_sha256"] != trial["field_source"] or
            files["field_schedule.json"] != trial["field_schedule"] or
            bool(trial.get("delayed_overlap")) != ("check_delayed_overlap:=true" in trial["command"]) or
            bool(trial.get("bounded_imu")) != ("bounded_imu_interval:=true" in trial["command"]) or
            bool(trial.get("field_travel_guard")) != ("field_travel_guard:=true" in trial["command"]) or
            bool(trial.get("field_exit_look")) != ("field_exit_look:=true" in trial["command"]) or
            (trial.get("field_exit_look") and mode != "normal") or
            bool(trial.get("verify_hold_lift")) != ("verify_hold_lift:=true" in trial["command"]) or
            bool(trial.get("stationary_recovery")) != ("stationary_recovery:=true" in trial["command"]) or
            (trial.get("stationary_recovery") and (mode != "normal" or not trial.get("relocalize"))) or
            "record_arrivals:=true" not in trial["command"] or
            "field_schedule:=field_schedule.json" not in trial["sensor_command"]):
        raise ValueError("inconsistent field trace")
    if "field_offset_s" in trial and plan != schedule(mode, offset_s=trial["field_offset_s"]):
        raise ValueError("schedule differs from recorded onboard diagnostics")
    imu, laser, control = read_packets(folder/"arrivals.bin")
    gaps = gap_stats(imu, plan["imu_gaps"])
    windows = paired_windows(imu, laser, plan["windows"])
    normal = baseline(imu, laser, control, plan["imu_gaps"])
    bracketed = max((s.get("bounded_intervals", 0) for s in samples), default=0)
    longest = max((s.get("bounded_max_s", 0.) for s in samples), default=0.)
    reaction = {}
    if mode in SEVERE:
        reaction = effects(folder, plan, control, imu, laser, samples, trial.get("field_pause", {}))
        if mode == "handoff" and reaction.get("exercised"):
            legs = [leg for leg in trial["legs"] if leg.get("start") == reaction["queued_s"]]
            if len(legs) != 1 or legs[0].get("sent") != reaction["sent_s"]:
                raise ValueError("handoff dispatch does not match the original goal clock")
        lift = [s.get("lift_confirmed", -1.) for s in samples
                if not s["trusted"] and plan["imu_gaps"][0][0] <= s["t"] <= plan["imu_gaps"][-1][2]]
        if any(t > 0 for t in lift):
            reaction.update(lift_confirmed_s=min(t for t in lift if t > 0))
        reaction.update(delayed_overlap=bool(trial.get("delayed_overlap")),
                        stale_frames=max((s.get("cloud_stale", 0) for s in samples), default=0),
                        peak_views=max((s.get("delayed_views", 0) for s in samples), default=0),
                        span_s=max((s.get("delayed_span", 0.) for s in samples), default=0.),
                        searches=max((s.get("delayed_searches", 0) for s in samples), default=0),
                        bound_s=max((s.get("gap_bound_s", 0.) for s in samples), default=0.))
    unsafe = sum(not flags & 1 and (flags & 6) != 2 for _, _, flags in control)
    ordered = all(all(b[1] > a[1] for a, b in zip(ch, ch[1:])) for ch in (imu, laser))
    matched = (all(w["matched"] for w in windows) and gaps["planned"] == gaps["matched"] ==
               model["gaps_completed"] and gaps["source_error_ms"] < 6. and
               gaps["release_error_ms"] < 20. and
               model["return_budget"] == plan["returns"] and
               model.get("max_optical_hold_ms", 0.) <= plan.get("optical_hold_s", 0.)*1000+.001)
    verified = bool(normal and ordered and not model["overload"] and unsafe == 0 and
                    matched and reaction.get("ok", True) and longest <= .041 and
                    (trial.get("bounded_imu") or bracketed == 0))
    return dict(mode=mode, verified=verified, inputs_matched=matched, ordered=ordered,
                offset_s=trial.get("field_offset_s", 0), bounded_imu=bool(trial.get("bounded_imu")),
                bounded_intervals=bracketed, bounded_max_ms=1000*longest,
                imu_samples=len(imu), lidar_samples=len(laser), control_samples=len(control),
                unsafe_ticks=unsafe, normal=normal, points_by_phase=phase_counts(laser, samples),
                gaps=gaps, windows=windows, response=reaction)


def metrics(report):
    base, reaction, gaps = (report.get(k, {}) for k in ("normal", "response", "gaps"))
    return dict(real_trace=report["mode"], field_verified=report["verified"],
                field_inputs_matched=report.get("inputs_matched"), field_windows=base.get("windows"),
                field_lidar_hz=base.get("lidar", {}).get("hz"), field_imu_hz=base.get("imu", {}).get("hz"),
                field_head_age_ms=base.get("lidar", {}).get("mean_ms"),
                field_head_p95_ms=base.get("lidar", {}).get("p95_ms"),
                field_points=base.get("median_points"), field_gaps=gaps.get("matched"),
                field_max_gap_ms=gaps.get("max_source_ms"), field_unsafe_ticks=report.get("unsafe_ticks"),
                field_speed_mps=reaction.get("speed_mps"), field_zero_s=reaction.get("zero_delay_s"),
                field_brake_m=reaction.get("peak_after_delivery_m"), field_trust_s=reaction.get("trust_delay_s"),
                field_resume_s=reaction.get("resume_s"))


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    trial = json.loads((folder/"trial.json").read_text())
    rows = [json.loads(line) for line in (folder/"status.jsonl").read_text().splitlines()]
    print(json.dumps(audit(folder, trial, rows), allow_nan=False, indent=2))
