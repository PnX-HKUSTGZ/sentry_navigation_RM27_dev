#!/usr/bin/env python3
"""Compact retrospective scoring. No publishers or ROS runtime are required."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import linear_sum_assignment

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"tools"))
from terrain import read_xyz, sha
from relief import leg_relief
from criteria import checks, vehicle_passed, hold_metrics, shadow_metrics


def wall_ends(cloud, center, axis, width, depth):
    """Find the two ends independently of the robot, its plans and gate IDs.

    Each 5 cm slice must contain both faces relative to the measured road.
    The outer edge of a slice is conservative. Use the dense unwarped PCD.
    """
    xy = cloud[:, :2] - center
    lane = np.abs(xy @ np.array([-axis[1], axis[0]])) < width / 2 + .05
    lane &= np.abs(xy @ axis) < 5.
    s = xy[lane] @ axis
    lat = xy[lane] @ np.array([-axis[1], axis[0]])
    height = cloud[lane, 2]
    def extent(direction):
        cells = np.floor(s * direction / .05).astype(int)
        distance = depth / 2
        for i in range(100):
            subset = cells == i
            road = height[subset & (abs(lat) < .245)]
            if not road.size:
                break
            dz = height - np.quantile(road, .10)
            patch = subset & (dz > .05) & (dz < .26)
            if not all(np.count_nonzero(patch & (abs(lat * side - width / 2) < .047)) >= 2
                       for side in (-1, 1)):
                break
            distance = max(distance, (i+1) * .05)
        return distance
    return (extent(-1), extent(1))


def opening_reference():
    """Fit centre lines to the official map for scoring only, never to a survey."""
    import os
    reference = json.loads((ROOT/".work/map/terrain.json").read_text())
    pcd = Path(os.environ["RM27_BASE"])/"pcd/simulation/RMUC2027.pcd"
    if sha(pcd) != reference["sources"][pcd.name]:
        raise ValueError("Wrong scoring map")
    cloud = read_xyz(pcd)
    result = []
    for g in reference["gates"]:
        axis = np.array(g["axis"])
        normal = np.array([-axis[1], axis[0]])
        near = cloud[np.max(np.abs(cloud[:, :2]-g["center"]), axis=1) < .82]
        along = (near[:, :2]-g["center"]) @ axis
        lateral = (near[:, :2]-g["center"]) @ normal
        z = near[:, 2]-g["floor"]
        face = ((abs(along) <= g["length"]/2+.14) & (z > .052) & (z < .208)
                & (abs(lateral) > .24) & (abs(lateral) < .53))
        left = np.quantile(lateral[face & (lateral < 0)], .90)
        right = np.quantile(lateral[face & (lateral > 0)], .10)
        center = np.array(g["center"])+.5*(left+right)*normal
        ends = wall_ends(cloud, center, axis, right-left, g["length"])
        result.append((center, axis, normal, g["length"], right-left, *ends))
    return result


def read_trace(path):
    trace = {}
    if not path.exists():
        return trace
    with path.open() as f:
        for r in csv.DictReader(f):
            values = [float(r[k]) for k in ("ros_s", "x_m", "y_m", "z_m", "yaw", "speed")]
            values.append(float(r.get("wz") or "nan"))
            if "joint_dt" in r:
                values.extend(float(r.get(k) or "nan") for k in ("joint_yaw","joint_roll","joint_dt"))
            trace.setdefault(r["leg"], []).append(values)
    for k, rows in trace.items():
        a = np.asarray(rows)
        a = a[np.r_[True, np.diff(a[:, 0]) > 0]]
        a[:, 4] = np.unwrap(a[:, 4])
        if len(a) > 1 and np.isnan(a[:, 6]).any():
            a[:, 6] = np.gradient(a[:, 4], a[:, 0])
        trace[k] = a
    return trace


def joint_yaw_error(yaw):
    """Absolute wrapped error without losing precision at the 25 mrad limit."""
    a = np.fmod(np.abs(yaw), 2*np.pi)
    return np.minimum(a, 2*np.pi-a)


def sampled_joints(trace):
    """Auditor-side readings, independent of navigation receiver faults."""
    if trace.shape[1] < 10 or len(trace) < 2:
        return {}
    samples = trace[:, 7:10]
    valid = np.isfinite(samples).all(axis=1) & (np.abs(samples[:, 2]) <= .015)
    result = dict(joint_samples=int(valid.sum()), joints_confirmed=False)
    if not valid.any():
        return result
    yaw, roll, _ = samples[valid].T
    angles = joint_yaw_error(yaw)
    bad = (angles >= .025) | (roll <= -.004) | (roll >= .017)
    dt = np.diff(trace[:, 0])
    result.update(
        joint_max_yaw_rad=float(angles.max()), joint_min_roll_rad=float(roll.min()),
        joint_max_roll_rad=float(roll.max()), joint_violations=int(bad.sum()),
        joints_confirmed=bool(valid.all() and not bad.any() and dt.min()>0. and dt.max()<=.06),
    )
    return result


def braking(trace, event):
    """Differentiate the stop request from the measured braking trajectory."""
    if not trace or not all(k in event for k in ("start", "held")):
        return {}
    start = event["start"]
    end = event.get("recovered", event.get("resumed", start))
    rows = next((v for v in trace.values() if len(v) and v[0,0] <= start <= v[-1,0]), None)
    if rows is None or end > rows[-1,0]:
        return {}
    samples = rows[(rows[:,0] >= start) & (rows[:,0] < end)]
    if len(samples)<2 or np.diff(np.r_[start,samples[:,0],end]).max()>.06:
        return {}
    origin = [np.interp(start, rows[:,0], rows[:,k]) for k in (1,2)]
    travel = np.linalg.norm(samples[:,1:3]-origin, axis=1)
    moving = np.flatnonzero(samples[:,5] >= .05)
    index = moving[-1]+1 if len(moving) else 0
    stable = index < len(samples) and end-samples[index,0] >= .10
    score = dict(brake_peak_displacement_m=float(travel.max()),
                 brake_settled_s=float(samples[index,0]-start) if stable else None)
    if event.get("phase") == "CROSS":
        score.update({"outage_"+k:v for k,v in sampled_joints(samples).items()})
    return score


def corridor_mask(trace, opening):
    """Include the projected front/rear while any part of the hull overlaps."""
    center, axis, normal, _, width, minus, plus = opening
    along = (trace[:, 1:3]-center) @ axis
    lateral = (trace[:, 1:3]-center) @ normal
    angle = trace[:, 4]-math.atan2(axis[1], axis[0])
    span = np.minimum(.3791, .312176*(np.abs(np.cos(angle))+np.abs(np.sin(angle))))
    overlap = (along >= -minus-span) & (along <= plus+span) & (abs(lateral) < width/2)
    return overlap, along, lateral, span


def check_corridor(d, trace, opening, g):
    """Use all ground truth samples, including approach and exit outside CROSS."""
    center, axis, normal, _, width, minus, plus = opening
    gate = g["gate"]
    mask, along, lateral, support = corridor_mask(trace, opening)
    rows = [x for x in d if x["gate"] == gate and x["phase"] == "CROSS"]
    result = dict(wall_minus_m=minus, wall_plus_m=plus, wall_samples=int(mask.sum()),
                  corridor_confirmed=False)
    if not mask.any() or not rows:
        return result
    sign = 1 if along[mask][0] < 0 else -1
    entry, exit = (minus, plus) if sign > 0 else (plus, minus)
    err = (trace[mask, 4]-math.atan2(sign*axis[1], sign*axis[0])+np.pi) % (2*np.pi)-np.pi
    times = trace[mask, 0]
    # 10 Hz status is sampled independently of the body odometry. Treat
    # missing samples as unverified rather than filling long gaps.
    dt = np.array([x["t"] for x in d])
    i = np.clip(np.searchsorted(dt, times), 0, len(dt)-1)
    j = np.maximum(0, i-1)
    idx = np.where(abs(dt[i]-times) < abs(dt[j]-times), i, j)
    occupied = [d[k] for k in np.unique(idx)]
    result.update(sampled_joints(trace[mask]))
    held = [x for x in occupied if not x.get("trusted", True)]
    # A pre-dropout encoder reading cannot certify a fold during an outage.
    # Require independently time-aligned measurements and a commanded hold.
    protected = all(x["gate"] == gate and x["phase"] == "CROSS" and
                    not x["ack_up"] and not x["spinning"] and abs(x["cmd"][2]) < 2. and
                    (x.get("locked", False) if x.get("trusted", True) else
                     all(v==0. for v in x["cmd"])) for x in occupied)
    result["hold_status_samples"] = len(held)
    protected = protected and result.get("joints_confirmed", not held)
    last = rows[-1]["t"]
    raises = [x for x in d if x["gate"] == gate and x["phase"] == "RAISE" and
              x["t"] > last and x["ack_up"] and x["ack"] > last]
    def clearance(t, side, extent):
        if not trace[0, 0] <= t <= trace[-1, 0]:
            return None
        return float(np.interp(t, trace[:, 0], side*along-support) - extent)
    fold = rows[0]["ack"]
    up = raises[0]["ack"] if raises else None
    # Even outside the lane a correction following a fold request must
    # wait for this request's response and fresh encoder confirmation.
    entered, trim, invalid = None, [], 0
    for r in d:
        if r["gate"] != gate or r["phase"] != "FOLD":
            entered = None
            continue
        if entered is None:
            entered = r["t"]
        if not any(r["cmd"]):
            continue
        gap = clearance(r["t"], -sign, entry)
        if gap is not None:
            trim.append(gap)
        if not (gap is not None and gap > 0. and r.get("trusted") and r.get("locked")
                and r.get("folded") and not r["spinning"] and not r["ack_up"]
                and entered-.02 <= r["ack"] <= r["t"]
                and math.hypot(*r["cmd"][:2]) <= .24 and abs(r["cmd"][2]) <= .60):
            invalid += 1
    result.update(trim_samples=len(trim), trim_unverified=invalid,
                  trim_front_gap_m=min(trim, default=None))
    before = clearance(fold, -sign, entry)
    after = clearance(up, sign, exit) if up is not None else None
    # The folded chassis can settle on a nearby turning point before
    # lift. Independently require the entire turning disk past the rail,
    # including the observer samples bracketing each reported command.
    shifts = [r for r in rows if r.get("why") == "EXIT_CENTRE"]
    shift_errors, shift_clearance = 0, []
    for r in shifts:
        t = r["t"]
        j = int(np.searchsorted(trace[:, 0], t))
        if not 0 < j < len(trace):
            shift_errors += 1
            continue
        pair = slice(j-1, j+1)
        gap = float(np.min(sign*along[pair])) - exit - .3791
        shift_clearance.append(gap)
        if not (gap > 0. and times[-1] < t and fold <= r["ack"] <= t and
                not r["ack_up"] and not r["spinning"] and r.get("trusted") and
                r.get("locked") and -.03 <= t-r.get("encoder_stamp", -1.) < .06 and
                math.hypot(*r["cmd"][:2]) <= .22001 and abs(r["cmd"][2]) < 2. and
                sampled_joints(trace[pair]).get("joints_confirmed", False)):
            shift_errors += 1
    result.update(exit_shift_samples=len(shifts), exit_shift_unverified=shift_errors,
                  exit_shift_disk_gap_m=min(shift_clearance, default=None))
    # Inspect every turn requested during a lift. Use the circumscribed
    # disk through the entire turn, even at an axially aligned pose.
    turns = [r for r in d if r["gate"] == gate and r["phase"] == "RAISE" and r["cmd"][2]]
    turn_clearance = []
    turn_errors = 0
    for r in turns:
        t = r["t"]
        gap = float(np.interp(t,trace[:,0],sign*along)) - exit - .3791
        turn_clearance.append(gap)
        k = int(np.argmin(np.abs(trace[:,0]-t)))
        lift = (trace.shape[1]<10 or
                (abs(trace[k,9])<=.015 and trace[k,8]>.30 and abs(trace[k,0]-t)<=.040))
        if not (up is not None and last<up<=r["ack"]<=t and r["ack_up"] and
                t<=trace[-1,0] and gap>0. and r.get("trusted") and not r["spinning"] and
                r.get("roll",0.)>.38 and -.03<=t-r.get("encoder_stamp",-1.)<.06 and
                r["cmd"][0]==r["cmd"][1]==0. and abs(r["cmd"][2])<=2.15 and lift):
            turn_errors += 1
    result.update(exit_turn_samples=len(turns),exit_turn_min_gap_m=min(turn_clearance,default=None),
                  exit_turn_unverified=turn_errors)
    result.update(fold_front_gap_m=before, raise_rear_gap_m=after,
                  wall_protected=protected, wall_status_gap_s=float(np.max(abs(dt[idx]-times))),
                  wall_peak_error_m=float(np.max(abs(lateral[mask]))),
                  wall_heading_deg=float(np.rad2deg(np.max(abs(err)))),
                  wall_min_margin_m=float(np.min(width*.5-support[mask]-abs(lateral[mask]))),
                  wall_peak_wz=float(np.max(abs(trace[mask, 6]))),
                  wall_peak_command=max(abs(x["cmd"][2]) for x in occupied))
    result["corridor_confirmed"] = bool(
        g.get("front_confirmed") and protected and not invalid and not turn_errors and not shift_errors and
        result["wall_status_gap_s"] < .12 and
        before is not None and before > 0. and after is not None and after > 0. and
        fold < times[0] and up > times[-1] and result["wall_min_margin_m"] > 0. and
        result["wall_heading_deg"] < 5.)
    return result


def fold_motion(records, trace, gate, normal):
    """Separate measured wall centring from post-run drift before any trim.

    The passage table has a single row per gate and leg. Leave these
    diagnostics blank on repeated visits or missing phase transitions.
    """
    crosses = [i for i, row in enumerate(records)
               if row.get("gate") == gate and row["phase"] == "CROSS"]
    if not crosses or crosses[-1]-crosses[0]+1 != len(crosses):
        return {}
    end = crosses[0]
    start = end
    while start and records[start-1].get("gate") == gate and records[start-1]["phase"] == "FOLD":
        start -= 1
    if start == end:
        return {}
    begin = start
    while begin and records[begin-1].get("gate") == gate and records[begin-1]["phase"] == "ALIGN":
        begin -= 1
    segment = records[begin:end+1]
    if any(not 0. <= b["t"]-a["t"] <= .15 for a, b in zip(segment, segment[1:])):
        return {}
    folding = records[start:end]
    t0, t1 = folding[0]["t"], records[end]["t"]
    result = {"fold_to_cross_s": t1-t0}
    if begin < start:
        result["align_to_fold_s"] = t0-records[begin]["t"]
    if all(r.get("lateral") is not None and r.get("trusted", True) for r in folding):
        result["fold_initial_estimate_m"] = abs(folding[0]["lateral"])
        result["fold_peak_estimate_m"] = max(abs(r["lateral"]) for r in folding)
    if not all(len(r.get("cmd", [])) == 3 for r in folding):
        return result
    stop = next((r["t"] for r in folding if any(r["cmd"])), t1)
    # Use the same time interval for both odometry components. Include
    # interpolated endpoints, never extrapolate across missing samples.
    times = trace[:, 0]
    if not len(times) or not times[0] <= t0 < stop <= times[-1]:
        return result
    lo, hi = np.searchsorted(times, [t0, stop])
    if times[lo] > t0:
        lo -= 1
    if np.any(np.diff(times[lo:hi+1]) > .05):
        return result
    projection = trace[:, 1:3] @ normal
    endpoints = np.interp([t0, stop], times, projection)
    drift = np.r_[projection[(times > t0) & (times < stop)], endpoints[1]] - endpoints[0]
    if np.isfinite(drift).all():
        result["fold_pretrim_s"] = stop-t0
        result["fold_pretrim_lateral_drift_m"] = float(np.max(np.abs(drift)))
    return result


def check_crossing(d, trace, openings, g):
    gate = g["gate"]
    times = [x["t"] for x in d if x["gate"] == gate and x["phase"] == "CROSS"]
    if not times:
        return {}
    cloud = trace[(trace[:, 0] >= times[0]-.02) & (trace[:, 0] <= times[-1]+.06)]
    if len(cloud) < 3:
        return {}
    center, axis, normal, length, width = openings[gate][:5]
    along = (cloud[:, 1:3]-center) @ axis
    lateral = (cloud[:, 1:3]-center) @ normal
    # Score orientation against the direction of travel through the nominal
    # corridor. A backwards or sideways passage cannot earn forward credit.
    sign = 1. if along[0] < 0 else -1.
    forward = sign*axis
    direction = math.atan2(forward[1], forward[0])
    err = (cloud[:, 4]-direction+np.pi) % (2*np.pi)-np.pi
    silhouette = np.minimum(.3791, .312176*(np.abs(np.cos(err))+np.abs(np.sin(err))))
    band = np.abs(along) <= length*.5+silhouette
    result = dict(nominal_width_m=width, direction_rad=direction, crossing_start_s=times[0],
                  complete=bool(sign*along[-1] > length*.5+.3791 and
                                sign*along[0] < -length*.5-.3791),
                  beam_samples=int(band.sum()))
    if band.any():
        result.update(peak_center_error_m=float(np.max(np.abs(lateral[band]))),
                      peak_heading_deg=float(np.rad2deg(np.max(np.abs(err[band])))),
                      min_projected_margin_m=float(np.min(width*.5-silhouette[band]-np.abs(lateral[band]))),
                      peak_turn_rad_s=float(np.max(np.abs(cloud[band, 6]))))
    result.update(fold_motion(d, trace, gate, normal))
    result["front_confirmed"] = bool(result["complete"] and not g["axis_fallback"] and
        g["received_fold"] and g["locked_in_motion"] and g["raised"] and result["beam_samples"] and
        result["peak_heading_deg"] < 5. and result["min_projected_margin_m"] > 0.)
    return result


def score_spin(d, trace):
    samples = [r for r in d if r["phase"] == "DRIVE" and r["left"] > 1.15 and
               math.hypot(*r["cmd"][:2]) > .15 and trace[0, 0] <= r["t"] <= trace[-1, 0]]
    if not samples or len(trace) < 3:
        return dict(cruise=0, angular_commands=0, physical_spin=0)
    times = [r["t"] for r in samples]
    demand = np.array([r["cmd"][2] for r in samples])
    rate = np.interp(times, trace[:, 0], trace[:, 6])
    moving = np.interp(times, trace[:, 0], trace[:, 5]) > .15
    return dict(cruise=len(samples), angular_commands=int((abs(demand) > .6).sum()),
                physical_spin=int((moving & (abs(rate) > .6) & (rate*demand > 0)).sum()),
                median_abs_wz=float(np.median(abs(rate))))


def tracking_quality(folder, samples, count):
    """Score each fresh lidar detection once with a one-to-one assignment.

    The fixtures' odometry and velocities only exist on the scoring side.
    An old extrapolated track cannot count as another independent observation.
    """
    paths = [folder/(f"actor_{i}.csv" if i else "actor.csv") for i in range(count)]
    if not all(f.is_file() for f in paths):
        return [{} for _ in paths]
    reference = [np.genfromtxt(f, delimiter=",", skip_header=1, ndmin=2) for f in paths]
    if any(len(r) < 4 for r in reference):
        return [{} for _ in paths]
    start = max(r[0, 0] for r in reference)
    stop = min(r[-1, 0] for r in reference)
    scans = {}
    for d in samples:
        t = d.get("scan", -1.)
        if start <= t <= stop:
            scans[t] = [v for v in d["tracks"] if abs(v[6]-t) < .002]
    def position(t):
        return np.array([[np.interp(t, a[:, 0], a[:, j]) for j in (1, 2)] for a in reference])
    stats = [[] for _ in paths]
    for t, detections in sorted(scans.items()):
        if not detections:
            continue
        data = np.asarray(detections)
        distance = np.linalg.norm(position(t)[:, None, :]-data[None, :, 1:3], axis=2)
        past, future = max(start, t-.10), min(stop, t+.10)
        motion = (position(future)-position(past))/(future-past)
        ids, detected = linear_sum_assignment(np.where(distance < .55, distance, 1.e3))
        for i, j in zip(ids, detected):
            if distance[i, j] < .55:
                stats[i].append((t-start, distance[i, j], np.linalg.norm(motion[i]),
                                 np.linalg.norm(data[j, 3:5]), np.linalg.norm(data[j, 3:5]-motion[i]),
                                 data[j, 0]))
    def describe(rows):
        if not rows:
            return dict(scans=len(scans), fresh=0)
        t, err, speed, estimate, dv, ids = np.asarray(rows).T
        parked, moving = speed < .06, speed > .23
        return dict(scans=len(scans), fresh=len(rows), first_fresh_s=t[0],
                    position_median_m=float(np.median(err)), position_p95_m=float(np.percentile(err,95)),
                    velocity_mae_mps=float(dv.mean()), tracks=int(len(np.unique(ids))),
                    reassigned=int(np.count_nonzero(np.diff(ids))),
                    parked_frames=int(parked.sum()), parked_false_motion=int((parked & (estimate > .23)).sum()),
                    moving_frames=int(moving.sum()), moving_recognised=int((moving & (estimate > .15)).sum()))
    return [describe(rows) for rows in stats]


PHASES = ("drive", "view", "wait", "align", "fold", "cross", "raise", "narrow",
          "dock", "settle", "other", "unknown")


def phase_times(records, start, finish):
    """Account for the action clock once, including gaps in the 10 Hz log.

    Changes of controller phase cause immediate status messages. Changes
    within a phase (notably WAIT_VIEW) may lag by one reporting interval.
    Never charge the initial gap or a missing report to a manoeuvre.
    """
    if not math.isfinite(start+finish) or finish < start:
        raise ValueError("Invalid action interval")
    seconds = {k: 0. for k in PHASES}
    seconds["unknown"] = finish-start
    for i, row in enumerate(records):
        t = row["t"]
        until = records[i+1]["t"] if i+1 < len(records) else finish
        dt = until-t
        if not start <= t <= until <= finish:
            raise ValueError("Status outside the action or out of order")
        if dt > .15:
            continue
        phase = row.get("phase", "").lower()
        reason = row.get("why")
        if phase == "look" or (phase == "drive" and reason == "WAIT_VIEW"):
            phase = "view"
        elif phase == "drive" and reason in ("WAIT_ROUTE", "YIELD_CROSSING"):
            phase = "wait"
        elif phase in ("orient", "narrow"):
            phase = "narrow"
        elif phase in ("turn", "dock"):
            phase = "dock"
        elif phase not in seconds or phase == "unknown":
            phase = "other"
        seconds[phase] += dt
        seconds["unknown"] -= dt
    seconds["unknown"] = max(0., seconds["unknown"])
    return {f"time_{k}_s": v for k, v in seconds.items()}


def docking_observations(samples):
    """Sampled evidence only. A scan of another track cannot refresh the neighbour."""
    dock = [r for r in samples if r.get("beside_track", 0) > 0 and r.get("phase") in ("DOCK", "SETTLE")]
    if not dock:
        return {}
    ages = []
    missing = 0
    for r in dock:
        if math.hypot(*r["cmd"][:2]) <= .02:
            continue
        stamp = next((o[6] for o in r.get("tracks", ()) if o[0] == r["beside_track"]), None)
        if stamp is None or not math.isfinite(stamp) or stamp > r["t"] + .03:
            missing += 1
        else:
            ages.append(max(0., r["t"] - stamp))
    return dict(dock_samples=len(dock),
                dock_sweeping=sum(bool(r.get("spinning")) and abs(r["joint_rates"][0]) > .8
                                  for r in dock if r.get("joint_rates")),
                dock_motion=len(ages) + missing, dock_unobserved=missing,
                dock_max_age_s=max(ages, default=None))


def sensor_diagnostics(trial, samples):
    """Distinguish original snapshots, rolling tests, and their negative controls."""
    last = samples[-1] if samples else {}
    frames = {}
    for row in samples:
        seen = row.get("snapshots", 0) + row.get("deskewed", 0)
        if seen:
            frames[seen] = row

    def percentile(key, p=95):
        values = [s[key] for s in frames.values() if key in s]
        return float(np.percentile(values, p)) if values else None

    model = trial.get("sensor_model", {})
    result = dict(sensor_profile=trial.get("sensor_profile", "snapshot"),
                  sensor_seed=trial.get("sensor_seed"), flatten_time=trial.get("flatten_time"),
                  sensor_code=trial.get("sensor_code"), returns_median=percentile("returns", 50),
                  self_returns_median=percentile("self_returns", 50),
                  exposure_median_ms=percentile("exposure_ms", 50),
                  deskew_p95_ms=percentile("deskew_ms"), sync_p95_ms=percentile("sync_ms"),
                  model_end_age_ms=model.get("mean_end_age_ms"), model_peak_age_ms=model.get("max_end_age_ms"),
                  model_frames=model.get("published"), model_overload=model.get("overload"),
                  model_predicted_pairs=model.get("predicted_pairs"), model_imu_loss=model.get("imu_loss"),
                  model_skipped=model.get("intentional_lidar_loss"))
    result.update(docking_observations(samples))
    for key in ("snapshots", "deskewed", "imu_invalid", "imu_warmups", "clock_invalid", "cloud_invalid",
                "cloud_stale", "missing_motion", "missing_geometry", "sync_waits", "scene_stops",
                "gyro_bias", "relative_updates", "slow_checks", "slow_updates"):
        result[key] = last.get(key)
    if trial.get("drive_delay_ms"):
        link = trial.get("drive_model", {})
        delay = trial["drive_delay_ms"]
        event = next(iter(link.get("events", ())), {})
        result.update(drive_delay_ms=delay, drive_estimate_ms=trial.get("drive_estimate_ms"),
                      drive_mean_ms=link.get("mean_delay_ms"), drive_peak_ms=link.get("max_delay_ms"),
                      drive_expired=link.get("expired"), drive_frames=link.get("forwarded"),
                      drive_code=trial.get("drive_code"), drive_dropped_motion=link.get("dropped_motion"),
                      drive_dropped_stop=link.get("dropped_stop"), drive_first_expiry_s=event.get("t"),
                      drive_expiry_reason=event.get("reason"), drive_expiry_age_ms=event.get("age_ms"),
                      drive_verified=(set(trial.get("drive_subscriptions", [])) - {"/parameter_events"}
                                      == {"/clock", "/transfer/drive"} and link.get("delay_ms") == delay
                                      and link.get("moving", 0)>0 and link.get("expired") == 0
                                      and link.get("mean_delay_ms", 0) >= delay-.001))
    if trial.get("sensor_profile"):
        flat = trial["flatten_time"]
        mode = (last.get("snapshots", 0) > 0 and last.get("deskewed") == 0 if flat else
                last.get("deskewed", 0) > 0 and last.get("snapshots") == 0)
        raw = trial.get("sensor_subscriptions", trial.get("relay_subscriptions", []))
        streams = {"imu": "/transfer/imu", "lidar": "/transfer/points",
                   "joints": "/transfer/joints", "gimbal": "/sim/gimbal/state"}
        relay_ok = True
        if trial.get("drop") or trial.get("boot_shadow"):
            key = "lidar" if trial.get("boot_shadow") else trial["drop"][0]
            if key in ("timing", "late"):
                key = "lidar"
            expected = {"/clock", "/sentry/status"}
            if trial.get("boot_shadow"):
                expected.add("/joint_states")
            for name in (("imu", "lidar", "joints") if key == "all" else (key,)):
                expected.add(streams[name])
                streams[name] = "/evaluation/received_sensor/"+name
            relay_ok = set(trial.get("relay_subscriptions", [])) - {"/parameter_events"} == expected
        result["sensor_verified"] = (mode and model.get("published", 0) > 0 and
            model.get("seed") == trial["sensor_seed"] and model.get("flatten_time") is flat and
            model.get("profile") == trial["sensor_profile"] and
            relay_ok and set(raw) - {"/parameter_events"} ==
            {"/clock", "/livox/imu", "/velodyne_points", "/joint_states"} and
            set(trial.get("subscriptions", [])) - {"/parameter_events"} == {"/clock", *streams.values()})
    return result


def analyse(folder, openings):
    trial = json.loads((folder/"trial.json").read_text())
    if "shadow_result" in trial:
        path = folder/"shadow.json"
        score = shadow_metrics(json.loads(path.read_text()),trial)
        if dict(score,trace=sha(path))!=trial["shadow_result"]:
            raise ValueError("Inconsistent startup occlusion evidence")
    if "hold_result" in trial:
        path = folder/"hold.csv"
        protocol = ROOT/"evaluation/baseline/protocol.json"
        if sha(path)!=trial["hold_result"]["trace"] or sha(protocol)!=trial["protocol"]:
            raise ValueError("Post-arrival trace or scoring protocol changed")
        with path.open() as stream:
            data = csv.reader(stream)
            if next(data)!=["ros_s","x_m","y_m","yaw","speed"]:
                raise ValueError("Post-arrival trace schema changed")
            rows = [tuple(map(float, row)) for row in data]
        score = hold_metrics(rows,trial["route"][-1],trial["hold_seconds"],json.loads(protocol.read_text()))
        if dict(score,trace=sha(path))!=trial["hold_result"]:
            raise ValueError("Inconsistent post-arrival metrics")
    old = "profile" in trial
    title = folder.parent.name+"/"+folder.name
    sim = trial.get("sim_version", "original")
    map_info = trial.get("map", {})
    trace = read_trace(folder/"trace.csv") if not old else {}
    status = folder/"status.jsonl"
    samples = list(map(json.loads, status.read_text().splitlines())) if status.is_file() else []
    legs, gates, actors = [], [], []
    for leg in trial["legs"]:
        label = leg["name"]
        row = {k: leg.get(k) for k in ("name", "status", "passed", "reason", "start", "finish",
              "sim_s", "wall_s", "path_m", "endpoint_m", "goal_yaw_rad", "endpoint_yaw_deg",
              "stop_peak_mps", "stop_n", "truth_n",
              "tf_n", "tf_xy_sq_m2", "tf_z_sq_m2", "tf_yaw_sq_rad2", "tf_xy_max_m",
              "live_n", "live_xy_sq_m2", "live_xy_max_m")}
        row["run"] = title
        legs.append(row)
        if not old and leg.get("start") is not None and leg.get("finish") is not None:
            records = [r for r in samples if leg["start"] <= r["t"] <= leg["finish"]]
            row.update(phase_times(records, leg["start"], leg["finish"]))
        else:
            records = []
        if label in trace and len(trace[label]) and "start" in leg and "finish" in leg:
            row.update(score_spin(records, trace[label]))
            row.update(leg_relief(trace[label], leg["start"], leg["finish"]))
            row["goal_offset_m"] = max((r["goal_offset"] for r in records if "goal_offset" in r),
                                       default=None)
            row["max_speed_mps"] = float(trace[label][:, 5].max())
            graded = set()
            for g in leg.get("passages", []):
                metrics = check_crossing(records, trace[label], openings, g)
                entry = dict(run=title, name=label, **g, **metrics)
                graded.add(g["gate"])
                entry.update(check_corridor(records, trace[label], openings[g["gate"]], entry))
                gates.append(entry)
            for i, opening in enumerate(openings):
                if i not in graded and corridor_mask(trace[label], opening)[0].any():
                    gates.append(dict(run=title, name=label, gate=i, unprotected_entry=True,
                                      front_confirmed=False, corridor_confirmed=False))
        if leg.get("actor"):
            actor = leg["actor"]
            row["avoidance_passed"] = vehicle_passed(actor)
            vehicles = actor.get("vehicles", [actor])
            scores = tracking_quality(folder, samples, len(vehicles))
            for i, data in enumerate(vehicles):
                actors.append(dict(run=title, name=label, actor=i, **data, **scores[i]))
    if trial.get("actor_result"):
        actor = trial["actor_result"]
        vehicles = actor.get("vehicles", [actor])
        scores = tracking_quality(folder, samples, len(vehicles))
        for i, data in enumerate(vehicles):
            actors.append(dict(run=title, name="mission", actor=i, **data, **scores[i]))
    def total(key):
        return sum((r.get(key) or 0) for r in legs)
    def maximum(key):
        return max((r[key] for r in legs if r.get(key) is not None), default=None)
    def rms(key, factor):
        return (math.sqrt(total(key)/total("tf_n"))*factor if total("tf_n") and
                any(r.get(key) is not None for r in legs) else None)
    res = trial.get("resources", [])
    hashes = trial.get("hashes", {})
    tracked = [d for d in samples if d.get("trusted")]
    searches = {}
    for sample in samples:
        if sample.get("backend") and sample.get("hypotheses", 0):
            searches.setdefault(sample["acquired"], sample)
    first_search = next(iter(searches.values()), {})
    elapsed = [r["scan_ms"] for r in tracked if "scan_ms" in r]
    intervals = np.diff([r["scan"] for r in tracked if r.get("scan", -1.) > 0.])
    drop = trial.get("drop_result", {})
    hold = trial.get("hold_result", {})
    shadow = trial.get("shadow_result", {})
    result = dict(run=title, sim=sim, revision=trial.get("revision"), sim_digest=trial.get("sim_digest"),
                  course=trial.get("course", "baseline"), actor=trial.get("actor"),
                  random_seed=(trial.get("sampling") or {}).get("seed"),
                  sample_pattern=(trial["sampling"].get("pattern","regional") if trial.get("sampling") else None),
                  sample_map=(trial.get("sampling") or {}).get("terrain"),
                  dropout=" ".join(trial.get("drop") or []), drop_ok=drop.get("ok"),
                  held_after_s=drop.get("delay_s"), recovery_s=drop.get("recovery_s"),
                  hold_seconds=trial.get("hold_seconds"), hold_passed=hold.get("ok"),
                  boot_shadow=" ".join(map(str,trial.get("boot_shadow") or [])),
                  boot_shadow_passed=shadow.get("ok"), boot_delay_s=shadow.get("delay_s"),
                  boot_removed=shadow.get("fraction_removed"), boot_peak_turret=shadow.get("peak_turret_rad"),
                  hold_displacement_m=hold.get("max_displacement_m"), hold_peak_speed=hold.get("peak_speed_mps"),
                  hold_peak_error_m=hold.get("peak_error_m"), hold_peak_yaw_deg=hold.get("peak_yaw_deg"),
                  cancel_requested=trial.get("cancel_in_gate") or trial.get("cancel_in_gap", False),
                  cancel_phase=trial.get("interruption", {}).get("phase"),
                  relocalize=trial.get("relocalize"),
                  profile=trial.get("profile", "sentry_navigation"), map=map_info.get("mode", "prior_map"),
                  cuda_requested=trial.get("cuda", False),
                  search_backend=",".join(sorted({s["backend"] for s in searches.values()})),
                  search_fallback=next((s["search_fallback"] for s in samples if s.get("search_fallback")), None),
                  initial_search_ms=first_search.get("search_ms"), initial_refine_ms=first_search.get("refine_ms"),
                  search_samples=len(searches),
                  map_name=trial.get("map_name"), map_hash=trial.get("terrain"),
                  pcd_hash=map_info.get("sources", {}).get("RMUC2027.pcd"),
                  gate_speed_override=next((x.split(":=")[1] for x in trial.get("command", [])
                                            if x.startswith("gate_speed:=")), None),
                  code=trial.get("code", hashes.get("run.py")), config=trial.get("config"),
                  protocol=trial.get("protocol", hashes.get("protocol.json")),
                  axis_enabled=trial.get("axis_fallback", "allow_axis_fallback:=true" in trial.get("command", [])),
                  distance_only="shortest_distance:=true" in trial.get("command", []),
                  requested=len(legs), reached=sum(l["status"]=="SUCCEEDED" for l in legs),
                  passed=sum(l["passed"] is True for l in legs),
                  aborted=sum(l["status"]=="ABORTED" for l in legs),
                  timeout=sum(l["status"]=="TIMEOUT" for l in legs),
                  not_run=sum(l["status"]=="NOT_RUN" for l in legs), seconds=total("sim_s"),
                  path_m=total("path_m"), max_endpoint_m=maximum("endpoint_m"),
                  max_goal_offset_m=maximum("goal_offset_m"),
                  max_endpoint_yaw_deg=maximum("endpoint_yaw_deg"),
                  xy_rmse_cm=rms("tf_xy_sq_m2", 100.), z_rmse_cm=rms("tf_z_sq_m2", 100.),
                  yaw_rmse_deg=rms("tf_yaw_sq_rad2", 180/math.pi),
                  tf_rate=total("tf_n")/total("truth_n") if total("truth_n") else None,
                  live_rate=total("live_n")/total("truth_n") if total("truth_n") and
                     any(r.get("live_n") is not None for r in legs) else None,
                  live_xy_rmse_cm=100*math.sqrt(total("live_xy_sq_m2")/total("live_n")) if total("live_n") else None,
                  live_xy_max_m=maximum("live_xy_max_m"),
                  initial_sim_s=(trial.get("initial") or {}).get("t"),
                  initial_xy_m=(trial.get("initial_error") or {}).get("xy_m"),
                  initial_z_m=(trial.get("initial_error") or {}).get("z_m"),
                  initial_yaw_deg=(trial.get("initial_error") or {}).get("yaw_deg"),
                  startup_cmd=trial.get("prestart_max_cmd_mps"), cruise=total("cruise"),
                  angular_commands=total("angular_commands"), physical_spin=total("physical_spin"),
                  gates=len(gates), front_confirmed=sum(g.get("front_confirmed", False) for g in gates),
                  corridor_confirmed=sum(g.get("corridor_confirmed", False) for g in gates),
                  unprotected=sum(g.get("unprotected_entry", False) for g in gates),
                  incomplete=not old and ("sim_exit" not in trial or
                                          len(trial.get("route", [])) != len(legs) or
                                          bool(trial.get("interrupted"))),
                  min_gap_m=min((g["min_gap_m"] for g in actors), default=None),
                  cpu_percent=float(np.mean([v[1] for v in res])) if res else None,
                  peak_mib=max((v[2] for v in res), default=None), cpu_s_per_sim_s=trial.get("cpu_s_per_sim_s"),
                  scan_p95_ms=float(np.percentile(elapsed, 95)) if elapsed else None,
                  gap_s=float(np.max(intervals)) if len(intervals) else None,
                  rejected=samples[-1]["rejected"] if samples else None,
                  wall_watchdog_stops=samples[-1].get("wall_watchdog_stops") if samples else None,
                  max_control_gap_ms=samples[-1].get("max_control_gap_ms") if samples else None,
                  brakes=samples[-1]["brakes"] if samples else None, sim_exit=trial.get("sim_exit", trial.get("exit")),
                  nav_exit=trial.get("nav_exit"), forced_shutdown=" ".join(trial.get("forced_shutdown", [])),
                  failure=trial.get("error"), source_sha256=sha(folder/"trial.json"))
    if not old:
        for phase in PHASES:
            key = f"time_{phase}_s"
            result[key] = total(key)
        result.update(checks(trial, gates, {label for label, data in trace.items() if len(data)}))
        result.update(sensor_diagnostics(trial, samples))
        if trial.get("real_trace"):
            from field_trace import audit, metrics
            result.update(metrics(audit(folder, trial, samples)))
            if not result["field_verified"]:
                result["evaluation_passed"] = False
        if result.get("sensor_verified") is False or result.get("drive_verified") is False:
            result["evaluation_passed"] = False
        result.update(braking(trace, drop))
        result["profiled_legs"] = sum("height_excess_m" in leg for leg in legs)
        if result["profiled_legs"] > 0:
            for key in ("height_variation_m", "height_excess_m", "climbs", "descents"):
                result[key] = total(key)
        result["overlap_samples"] = sum(r.get("overlap_samples", 0) for r in actors)
        result["actor_sensor_wait_s"] = trial.get("actor_sensor_wait_s")
        if actors and all(row.get("actor_path_m") is not None for row in actors):
            result["actor_path_m"] = " ".join(f"{row['actor_path_m']:.3f}" for row in actors)
        result["max_linear_cmd_mps"] = max(
            (math.hypot(*s["cmd"][:2]) for s in samples if len(s.get("cmd") or []) >= 2),
            default=None)
    return result, legs, gates, actors


def table(path, rows):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    if "run" in keys:
        keys.insert(0, keys.pop(keys.index("run")))
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, keys)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: round(v, 9) if isinstance(v, float) else v for k, v in row.items()})


def analyse_group(task):
    paths, openings, full, geometry_jobs = task
    rows = [analyse(path, openings) for path in paths]
    if not full:
        return rows, [], []
    from evidence import measure
    return rows, *measure(paths, rows, openings, geometry_jobs)


def analyse_trials(paths, openings, full, jobs):
    """Order input and output identically irrespective of worker count."""
    n = min(jobs, len(paths))
    if n == 1:
        return analyse_group((paths, openings, full, jobs))
    from concurrent.futures import ProcessPoolExecutor
    from multiprocessing import get_context
    groups = [(paths[len(paths)*i//n:len(paths)*(i+1)//n], openings, full,
               jobs//n + int(i < jobs % n)) for i in range(n)]
    # Numerical libraries may already have started threads in this process.
    with ProcessPoolExecutor(max_workers=n, mp_context=get_context("spawn")) as workers:
        return tuple([item for group in results for item in group]
                     for results in zip(*workers.map(analyse_group, groups), strict=True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trials", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("-j", "--jobs", type=int, default=1,
                        help="parallel trials, spare workers split the same CAD checks by pose")
    parser.add_argument("--full", action="store_true",
                        help="also check sealed encoder records and independent CAD measurements")
    parser.add_argument("--review", action="store_true",
                        help="write a self-contained review.html beside the CSV files")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    paths = sorted({f.parent for p in args.trials for f in
                    ([p] if p.name=="trial.json" else p.glob("**/trial.json"))})
    if not paths:
        parser.error("No trial.json files")
    openings = opening_reference()
    rows, geometry, joints = analyse_trials(paths, openings, args.full, args.jobs)
    args.output.mkdir(exist_ok=True, parents=True)
    if args.full:
        from evidence import write
        write(args.output, rows, geometry, joints)
    for name, data in zip(("runs", "legs", "passages", "actors"), zip(*rows)):
        entries = list(data) if name == "runs" else [item for group in data for item in group]
        table(args.output/(name+".csv"), entries)
        print(name, len(entries))
    if args.review:
        from review import prepare, render
        page = render(prepare(paths, rows, ROOT/".work"))
        (args.output/"review.html").write_text(page)
        print("review", args.output/"review.html")


if __name__ == "__main__":
    main()
