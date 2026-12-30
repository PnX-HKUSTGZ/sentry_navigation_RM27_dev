"""Shared evaluation rules. No ROS or simulator access."""

import math

import circuit


def six_gate_complete(trial):
    """Rebuild each lap from its recorded route and passage evidence."""
    route, legs = trial["route"], trial["legs"]
    if len(route) != len(legs) or len(route) < 2:
        return False
    try:
        size = next(i for i, goal in enumerate(route[1:], 1) if goal[1:] == route[0][1:])
        if (len(route)-1) % size or any(
                goal[1:] != route[1+(i % size)][1:] for i, goal in enumerate(route[1:])):
            return False
        laps = circuit.summarize(legs, size)
    except (StopIteration, KeyError, TypeError):
        return False
    return bool(laps) and all(lap["passed"] for lap in laps) and laps == trial.get("circuit")


def registration_metrics(trial):
    """Score stationary restarts separately from the initial fix and route errors."""
    if not trial.get("relocalize"):
        return {}
    events = trial.get("recovery")
    legs = trial["legs"]
    if not isinstance(events, list):
        events = []
    result = dict(relocalization_events=len(events), relocalization_verified=False)
    if not events or len(events) != len(legs) or len(legs) != len(trial["route"]):
        return result
    for event, leg in zip(events, legs):
        if not isinstance(event, dict) or event.get("after") != leg["name"]:
            return result
        fields = ("time_s", "dt_s", "xy_m", "z_m", "yaw_deg", "max_linear_cmd")
        if not all(type(event.get(k)) in (int, float) and math.isfinite(event[k]) for k in fields):
            return result
        # Use the same reference time tolerance as the boot-shadow check.
        # Report accuracy as measured, without inventing a new pass threshold.
        if not (type(event.get("attempts")) is int and event["attempts"] > 0 and
                event["time_s"] > 0 and abs(event["dt_s"]) < .055 and event["xy_m"] >= 0. and
                0. <= event["max_linear_cmd"] <= 1.e-6):
            return result
    result.update(relocalization_verified=True,
                  relocalization_max_s=max(e["time_s"] for e in events),
                  relocalization_max_xy_m=max(e["xy_m"] for e in events),
                  relocalization_max_yaw_deg=max(abs(e["yaw_deg"]) for e in events),
                  relocalization_max_cmd_mps=max(e["max_linear_cmd"] for e in events))
    return result


def shadow_metrics(record, trial):
    """A fix obtained only after restoring the full scan is a failed challenge."""
    scans = record.get("samples", [])
    result = dict(ok=False, samples=len(scans))
    if (record.get("release")!="trusted" or len(scans)<3 or
            [record.get("width"),record.get("centre")]!=trial.get("boot_shadow") or
            any(len(row)!=5 or not all(map(math.isfinite,row)) for row in scans)):
        return result
    error = trial.get("initial_error", {})
    first = trial.get("initial", {})
    scan = record.get("trusted_scan", -1.)
    matched = [row for row in scans if abs(row[0]-scan)<1.e-6]
    issued = trial.get("prestart_max_cmd_mps")
    if (not matched or not error or issued is None or not first.get("trusted") or
            abs(record.get("trusted_stamp",-1.)-first["t"])>.16 or
            abs(first["scan"]-scan)>.11 or any(row[3]<=row[4] or row[4]<=0 for row in scans) or
            any(b[0]<=a[0] for a,b in zip(scans,scans[1:]))):
        return result
    delay = first["t"]-record["first"]
    skew = max(abs(row[1]) for row in scans)
    return dict(result, delay_s=delay, max_encoder_offset_s=skew,
                fraction_removed=sum(r[4] for r in scans)/sum(r[3] for r in scans),
                peak_turret_rad=max(abs(r[2]) for r in scans),
                ok=bool(0.<delay<=18. and skew<=.008 and 0.<=issued<=1.e-6 and
                        abs(error["dt_s"])<.055 and error["xy_m"]<.15 and abs(error["yaw_deg"])<5.))


def hold_metrics(rows, target, duration, protocol):
    """Optional endurance check, strictly after the normal settling score."""
    result = dict(seconds=duration, samples=len(rows), ok=False)
    if len(rows)<2 or not all(math.isfinite(v) for row in rows for v in row):
        return result
    gaps = [b[0]-a[0] for a,b in zip(rows, rows[1:])]
    if min(gaps)<=0. or max(gaps)>.060 or rows[-1][0]-rows[0][0] < duration-.060:
        return result
    yaw = target[3] if len(target)>3 else 0.
    speed = max(row[4] for row in rows)
    error = max(math.dist(row[1:3],target[1:3]) for row in rows)
    drift = max(math.dist(row[1:3],rows[0][1:3]) for row in rows)
    angle = max(abs(math.remainder(row[3]-yaw,2.*math.pi)) for row in rows)
    return dict(result, max_displacement_m=drift, peak_speed_mps=speed, peak_error_m=error,
                peak_yaw_deg=math.degrees(angle), max_gap_s=max(gaps),
                ok=bool(speed<protocol["stop_below_mps"] and error<=protocol["max_error_m"]
                        and drift<.032 and angle<.055))


def vehicle_passed(actor):
    """All participants need measured separation, tracking and coverage."""
    if not actor:
        return False
    rows = actor.get("vehicles", [actor])
    return bool(rows) and all(
        math.isfinite(row.get("min_gap_m", math.nan))
        and row["min_gap_m"] > 0.0
        and row.get("overlap_samples", 0) == 0
        and row.get("matched", 0) > 0
        and row.get("coverage", 0.0) > 0.95
        for row in rows
    )


def checks(trial, gates, trace_names):
    """Keep protocol outcomes separate from auxiliary validation failures.

    An interrupted run cannot inherit success solely from its completed legs.
    Absence of actor or fault equipment is distinct from a negative result.
    Clearance against the CAD meshes is a separate offline measurement.
    """
    legs = trial["legs"]
    complete = len(legs) == len(trial.get("route", [])) and bool(legs)
    stopped = complete and all(leg.get("passed") is True for leg in legs)
    registration = registration_metrics(trial)
    lap_coverage = six_gate_complete(trial) if trial.get("course") == "six_gate" else None
    avoidance = None
    if trial.get("actor_result"):
        avoidance = vehicle_passed(trial["actor_result"])
    elif trial.get("actor"):
        avoidance = complete and all(vehicle_passed(leg.get("actor")) for leg in legs)
    verified = complete and all(leg["name"] in trace_names for leg in legs)
    if verified:
        verified = all(row.get("corridor_confirmed", False) for row in gates)
        expected = sum(len(leg.get("passages", [])) for leg in legs)
        verified = verified and len(gates) == expected
    transport = not trial.get("drop") or trial.get("drop_result", {}).get("ok") is True
    held = not trial.get("hold_seconds") or trial.get("hold_result", {}).get("ok") is True
    boot = not trial.get("boot_shadow") or trial.get("shadow_result", {}).get("ok") is True
    interruption = trial.get("interruption") or {}
    resumed = True
    if trial.get("cancel_in_gate") or trial.get("cancel_in_gap"):
        paused = interruption.get("stop_samples", 0) >= 5 and interruption.get("zero_cmd") is True
        if trial.get("cancel_in_gap"):
            resumed = (paused and interruption.get("phase") == "NARROW" and
                       interruption.get("stayed_upright") is True and interruption.get("secured") is True)
        else:
            resumed = (paused and interruption.get("stayed_folded") is True and
                       interruption.get("locked_at_restart") is True)
    helper_failures = " ".join(f"{key}={code}" for key, code in
                               sorted(trial.get("helper_exits", {}).items()) if code != 0)
    clean = (
        trial.get("sim_exit") == 0
        and trial.get("nav_exit") == 0
        and not helper_failures
        and not trial.get("forced_shutdown")
        and not trial.get("error")
        and not trial.get("interrupted")
    )
    return dict(
        **registration,
        route_stopped=stopped,
        circuit_passed=lap_coverage,
        avoidance_passed=avoidance,
        corridor_audit=verified,
        interruption_passed=resumed if trial.get("cancel_in_gate") or trial.get("cancel_in_gap") else None,
        clean_exit=clean,
        helper_failures=helper_failures,
        evaluation_passed=(stopped and registration.get("relocalization_verified", True)
                           and lap_coverage is not False and avoidance is not False
                           and verified and transport and resumed and held and boot and clean),
    )
