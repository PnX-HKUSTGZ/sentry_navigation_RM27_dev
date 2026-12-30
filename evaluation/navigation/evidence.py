"""Join independent post-run audits without changing the navigation protocol."""
import json
import math
import os
from pathlib import Path

import clearance
import hinge
from report import ROOT, sha


def passage_metrics(measurement):
    """Folded crossing evidence includes the wheels against the roof and rails."""
    item = measurement or {}
    result = dict(cad_corridor_samples=item.get("samples", 0),
                  cad_corridor_missing=item.get("missing"),
                  base_peak_roll_deg=item.get("peak_roll_deg"),
                  base_peak_pitch_deg=item.get("peak_pitch_deg"))
    good = bool(item.get("samples", 0) > 0 and item.get("missing") == 0)
    for group in ("roof", "side"):
        closest = item.get(group) or {}
        distance = closest.get("m")
        good &= bool(distance is not None and math.isfinite(distance) and distance > 1.e-7
                     and closest.get("touch_samples") == 0)
        result[group + "_min_m"] = distance
        for key in ("time", "field", "part", "touch_samples", "base_pitch_deg", "base_roll_deg",
                    "base_z_m", "speed_mps", "joint_yaw_rad", "joint_roll_rad"):
            result[group + "_" + key] = closest.get(key)
    return dict(result, cad_corridor_passed=good)


def passage_index(geometry):
    return {(leg["name"], item["gate"]): item
            for leg in (geometry or {}).get("legs", []) for item in leg.get("passages", [])}


def match_visits(legs, gates, visits):
    """The protocol lists gates by ID per leg. Journals use temporal order."""
    if len(visits) != len(gates):
        return None
    by_leg = {leg["name"]: leg for leg in legs}
    pending, ordered = list(visits), []
    for gate in gates:
        leg = by_leg.get(gate["name"], {})
        if leg.get("start") is None or leg.get("finish") is None:
            return None
        candidates = [p for p in pending if p["gate"] == gate["gate"] and
                      leg["start"] <= p["start"] <= p["end"] <= leg["finish"]]
        if len(candidates) != 1:
            return None
        ordered.append(candidates[0])
        pending.remove(candidates[0])
    return ordered


def summarize(run, legs, gates, geometry, joints):
    """Missing data never certifies a collision-free crossing or an entire run."""
    body = geometry and geometry["legs"]
    samples = geometry["samples"] if geometry else 0
    missing = geometry["missing"] if geometry else None
    bodies = [r.get("body") for r in (body or [])]
    measured = [r for r in bodies if r and math.isfinite(r["m"])]
    contact = sum(r["touch_samples"] for r in measured)
    sides = [r["level_side"] for r in (body or []) if r.get("level_side")]
    complete = bool(
        geometry and geometry["closed"] and samples and not missing and
        len(measured) == len(legs) and
        [r["name"] for r in body] == [r["name"] for r in legs] and
        all(a["samples"] == b["truth_n"] and a["samples"] > 0 for a, b in zip(body, legs))
    )
    visits_cad = passage_index(geometry)
    inspected = [passage_metrics(visits_cad.get((g["name"], g["gate"]))) for g in gates]
    corridor_ok = all(p["cad_corridor_passed"] for p in inspected)
    positive = complete and contact == 0 and all(r["m"] > 1.e-7 for r in measured) and corridor_ok
    visits = joints["passages"] if joints else []
    verified = [p for p in visits if p["measured_envelope_verified"]]
    open_mesh = (geometry or {}).get("upright", [])
    open_encoders = (joints or {}).get("upright", [])
    upright_ok = len(open_mesh) == len(open_encoders) and all(
        a["verified"] and b["verified"] and a["start"] == b["start"] and a["end"] == b["end"]
        for a, b in zip(open_mesh, open_encoders)
    )
    if open_mesh:
        upright_ok = upright_ok and geometry["status"] == joints["status"]
    encoders = bool(
        joints and joints["samples"] > 0 and len(visits) == len(verified) == len(gates) and
        match_visits(legs, gates, visits) is not None
    )
    startup = run.get("startup_cmd")
    stationary = startup is not None and 0. <= startup <= 1.e-6
    return dict(
        cad_samples=samples, cad_missing=missing, cad_complete=complete,
        upright_gaps=len(open_mesh), upright_verified=upright_ok if open_mesh or open_encoders else None,
        upright_obstacle_min_m=min((a["nearest"]["m"] for a in open_mesh if a["nearest"]), default=None),
        body_min_m=min((r["m"] for r in measured), default=None),
        level_samples=sum(r.get("level_samples", 0) for r in body) if body else None,
        level_side_min_m=min((r["m"] for r in sides), default=None),
        level_side_contact_samples=sum(r["touch_samples"] for r in sides) if sides else None,
        roof_min_m=min((p["roof_min_m"] for p in inspected if p["roof_min_m"] is not None), default=None),
        side_min_m=min((p["side_min_m"] for p in inspected if p["side_min_m"] is not None), default=None),
        cad_corridors_verified=sum(p["cad_corridor_passed"] for p in inspected),
        body_contact_samples=contact if measured else None, cad_passed=positive,
        encoder_samples=joints["samples"] if joints else None,
        encoder_passages=len(visits) if joints else None,
        encoder_verified=len(verified) if joints else None,
        encoder_excursions=sum(p.get("out_of_envelope", 0) for p in visits) if joints else None,
        forecast_warnings=sum(p.get("opening_warnings", 0) for p in visits) if joints else None,
        encoder_passed=encoders, startup_stationary=stationary,
        full_verified=bool(run.get("evaluation_passed") and stationary and positive and encoders and upright_ok),
    )


def startup_without_samples(folder, manifest):
    """Allow a sealed header-only abort to be reported as a failed trial."""
    journal = folder/"sensors.bin"
    if (not manifest.get("error") or manifest.get("ready_wall_s") is not None or
            manifest.get("observer_joints") or (folder/"trace.csv").exists() or
            any(x.get("status") != "NOT_RUN" for x in manifest.get("legs", [])) or
            not journal.is_file() or journal.stat().st_size != 8):
        return False
    return (journal.read_bytes() in (b"RM27IN01", b"RM27TM01") and
            manifest.get("journal") == sha(journal))


def measure(paths, reports, openings, jobs=1):
    """Evaluate sealed trials, retaining evidence digests and missing counts."""
    sim = Path(os.environ["RM27_BASE"]).parents[1]/"pnx-stimulation/rm_27_stimulation"
    scene = None
    geometry, joints = [], []
    for folder, (run, legs, gates, _) in zip(paths, reports, strict=True):
        manifest = json.loads((folder/"trial.json").read_text())
        if run["source_sha256"] != sha(folder/"trial.json") or "sim_exit" not in manifest:
            raise ValueError(f"Select closed navigation runs only: {folder}")
        mesh = encoder = None
        if manifest.get("cad") and (folder/"trace.csv").is_file() and any(r.get("truth_n") for r in legs):
            if scene is None:
                scene = clearance.build_scene(sim, openings)
            mesh = clearance.analyse(folder, scene, openings, ROOT/".work/clearance", jobs)
            geometry.append(mesh)
            passages = passage_index(mesh)
            for gate in gates:
                gate.update(passage_metrics(passages.get((gate["name"], gate["gate"]))))
            for i, leg in enumerate(legs):
                requested = mesh["requested_perimeter"][i]
                if requested["name"] != leg["name"]:
                    raise ValueError("Requested and reported actions disagree")
                leg.update(requested_perimeter_m=requested["margin_m"],
                           requested_boundary=requested["field"])
                for part in mesh["legs"]:
                    if leg["name"] == part["name"]:
                        leg.update(cad_samples=part["samples"], cad_missing=part["missing"],
                                   level_samples=part["level_samples"],
                                   level_side_min_m=(part["level_side"] or {}).get("m"),
                                   level_side_contacts=(part["level_side"] or {}).get("touch_samples"),
                                   body_min_m=(part["body"] or {}).get("m"),
                                   body_contact_samples=(part["body"] or {}).get("touch_samples"))
                        break
        if (manifest.get("encoder_only") and manifest.get("observer_joints")) or (
                manifest.get("journal") and (folder/"sensors.bin").is_file() and
                not startup_without_samples(folder, manifest)):
            encoder = hinge.audit(folder)
            run["encoder_source"] = encoder["encoder_source"]
            joints.append(encoder)
            visits = match_visits(legs, gates, encoder["passages"])
            if visits is not None:
                for gate, visit in zip(gates, visits):
                    gate.update(encoder_verified=visit["measured_envelope_verified"],
                                encoder_source=encoder["encoder_source"],
                                navigation_largest_gap_s=visit.get("navigation_largest_gap_s"),
                                encoder_excursions=visit.get("out_of_envelope"),
                                encoder_violation_groups=visit.get("violation_groups"),
                                encoder_yaw_violations=visit.get("yaw_violations"),
                                encoder_roll_violations=visit.get("roll_violations"),
                                encoder_peak_yaw_time_s=visit.get("peak_yaw_time_s"),
                                encoder_peak_yaw_rad=visit.get("peak_yaw_rad"),
                                forecast_warnings=visit.get("opening_warnings"))
        run.update(summarize(run, legs, gates, mesh, encoder))
    return geometry, joints


def write(output, reports, geometry, joints):
    for file, records in (("clearance.json", geometry), ("hinge.json", joints)):
        (output/file).write_text(json.dumps(records, indent=2, allow_nan=False)+"\n")
    print("full_verified", sum(bool(r[0]["full_verified"]) for r in reports), "/", len(reports))


def augment(paths, reports, openings, output):
    write(output, reports, *measure(paths, reports, openings))
