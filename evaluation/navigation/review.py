"""Generate a portable post-run review using only the independent report data.

Imported by the retrospective reporter, never by the ROS processes. The
overview is downsampled for display. Decisions and extrema are always those
of the full-rate scorer, including incomplete and failed trials.
"""
import base64
import csv
import hashlib
import json
import math
from pathlib import Path

import cv2
import numpy as np


RUN_FIELDS = (
    "run", "course", "profile", "actor", "sim", "sim_digest", "revision", "map",
    "map_hash", "map_name", "code", "protocol", "config", "random_seed", "sample_pattern", "distance_only",
    "dropout", "boot_shadow", "cancel_phase", "relocalize", "hold_seconds",
    "sensor_profile", "sensor_seed", "sensor_verified", "flatten_time", "returns_median",
    "real_trace", "field_verified", "field_inputs_matched", "field_windows", "field_imu_hz",
    "field_lidar_hz", "field_head_age_ms", "field_head_p95_ms", "field_points", "field_gaps",
    "field_max_gap_ms", "field_unsafe_ticks", "field_speed_mps", "field_zero_s", "field_brake_m",
    "field_trust_s", "field_resume_s",
    "self_returns_median", "deskew_p95_ms", "deskewed", "model_end_age_ms", "scene_stops",
    "model_imu_loss", "model_skipped", "drive_verified", "drive_mean_ms", "drive_estimate_ms",
    "drive_expired", "drive_dropped_motion", "drive_dropped_stop", "drive_first_expiry_s",
    "drive_expiry_reason", "helper_failures", "forced_shutdown",
    "relocalization_verified", "relocalization_events", "relocalization_max_s",
    "relocalization_max_xy_m", "relocalization_max_yaw_deg", "relocalization_max_cmd_mps",
    "boot_delay_s", "boot_removed", "brake_settled_s", "circuit_passed",
    "evaluation_passed", "full_verified", "incomplete", "failure", "route_stopped",
    "clean_exit", "avoidance_passed", "corridor_audit", "cad_passed", "cad_missing",
    "encoder_passed", "encoder_verified", "encoder_passages", "encoder_excursions",
    "startup_stationary", "interruption_passed", "drop_ok", "boot_shadow_passed",
    "hold_passed", "brake_peak_displacement_m", "held_after_s", "recovery_s",
    "requested", "reached", "passed", "aborted", "timeout", "not_run", "seconds",
    "path_m", "xy_rmse_cm", "live_xy_rmse_cm", "live_rate", "yaw_rmse_deg", "z_rmse_cm",
    "initial_xy_m", "initial_yaw_deg", "max_endpoint_m", "max_endpoint_yaw_deg",
    "min_gap_m", "overlap_samples", "body_min_m", "side_min_m", "roof_min_m",
    "actor_path_m", "actor_sensor_wait_s", "max_linear_cmd_mps",
    "gates", "corridor_confirmed", "search_backend", "peak_mib", "cpu_s_per_sim_s",
    "scan_p95_ms", "source_sha256", "profiled_legs", "height_variation_m", "height_excess_m",
    "climbs", "descents")
LEG_FIELDS = (
    "name", "status", "reason", "passed", "start", "finish", "height_variation_m",
    "height_excess_m", "climbs", "descents", "sim_s", "path_m", "endpoint_m",
    "endpoint_yaw_deg", "stop_peak_mps", "body_min_m", "avoidance_passed")
GATE_FIELDS = (
    "name", "gate", "front_confirmed", "corridor_confirmed", "encoder_verified",
    "wall_peak_error_m", "wall_heading_deg", "wall_min_margin_m", "fold_front_gap_m",
    "raise_rear_gap_m", "encoder_peak_yaw_rad", "encoder_excursions",
    "encoder_violation_groups", "encoder_yaw_violations", "encoder_roll_violations",
    "encoder_peak_yaw_time_s")


def pack(row, fields):
    out = {}
    for key in fields:
        value = row.get(key)
        if isinstance(value, np.generic):
            value = value.item()
        if isinstance(value, float):
            value = round(value, 9) if math.isfinite(value) else None
        if value is not None:
            out[key] = value
    return out


def terrain_image(root, digest):
    """Resolve by recorded digest. A later 'updated' symlink is not evidence."""
    if not digest:
        return None
    for meta in sorted(root.glob("*/terrain.json")):
        raw = meta.read_bytes()
        if hashlib.sha256(raw).hexdigest() != digest:
            continue
        prior = json.loads(raw)
        path = meta.with_name("terrain.bin")
        if not path.is_file():
            continue
        cells = path.read_bytes()
        if hashlib.sha256(cells).hexdigest() != prior.get("assets", {}).get("terrain.bin"):
            continue
        h, w = prior["height"], prior["width"]
        _, roof, slope, blocked = np.frombuffer(cells, "<f4").reshape(h, w, 4)[::-1].transpose(2, 0, 1)
        # Map colours are display layers only, never a second feasibility test.
        image = np.full((h, w, 3), (242, 246, 244), np.uint8)
        image[slope > .075] = (202, 226, 217)
        image[roof < .398] = (245, 202, 124)
        image[blocked > .5] = (70, 86, 96)
        ok, png = cv2.imencode(".png", image[:, :, ::-1])
        if not ok:
            raise RuntimeError("Terrain preview encoding failed")
        return dict(origin=prior["origin"][:2], width=w*prior["resolution"],
                    height=h*prior["resolution"], png=base64.b64encode(png).decode("ascii"),
                    gates=[g["center"] for g in prior["gates"]])
    return None


def polylines(path, x, y, clock, group=None, interval=.18, elevation=False):
    """Thin the display only. Split at missing records and keep both endpoints."""
    paths, previous, last = {}, {}, {}
    if not path.is_file():
        return paths
    with path.open(newline="") as fh:
        for row in csv.DictReader(fh):
            try:
                name = row[group] if group else ""
                t, u, v = (float(row[k]) for k in (clock, x, y))
            except (KeyError, TypeError, ValueError):
                continue
            if not all(map(math.isfinite, (t, u, v))):
                continue
            p = [round(u, 3), round(v, 3)]
            if elevation and row.get("z_m"):
                height = float(row["z_m"])
                if math.isfinite(height):
                    p.extend((round(t, 4), round(height, 4)))
            chunks = paths.setdefault(name, [])
            if name not in previous or not 0. <= t-previous[name][0] <= .25:
                if chunks and previous[name][1] != chunks[-1][-1]:
                    chunks[-1].append(previous[name][1])
                chunks.append([p])
                last[name] = t
            elif t-last[name] >= interval:
                if chunks[-1][-1] != p:
                    chunks[-1].append(p)
                last[name] = t
            previous[name] = (t, p)
    for name, chunks in paths.items():
        if chunks[-1][-1] != previous[name][1]:
            chunks[-1].append(previous[name][1])
    return paths


def recorded_names(file):
    """Annotate archived trials by identity and digest, never by folder name alone."""
    if not file.is_file():
        return {}
    with file.open(newline="") as stream:
        return {(row.get("run"), row.get("source_sha256")): row["test"]
                for row in csv.DictReader(stream) if row.get("test") and row.get("source_sha256")}


def prepare(paths, reports, root):
    maps, runs = {}, []
    names = recorded_names(Path(__file__).resolve().parents[1] / "transfer/results.csv")
    for folder, (run, legs, gates, actors) in zip(paths, reports, strict=True):
        item = pack(run, RUN_FIELDS)
        if item.get("run") != folder.parent.name+"/"+folder.name:
            raise ValueError("Report and raw trial names disagree")
        trial_raw = (folder/"trial.json").read_bytes()
        if hashlib.sha256(trial_raw).hexdigest() != item["source_sha256"]:
            raise ValueError("Trial changed during retrospective review")
        name = names.get((item["run"], item["source_sha256"]))
        if name:
            item["test"] = name
        trial = json.loads(trial_raw)
        digest = item.get("map_hash")
        if digest and digest not in maps:
            maps[digest] = terrain_image(root, digest)
        coords = {r[0]: list(r[1:3]) for r in trial.get("route", [])}
        trace = polylines(folder/"trace.csv", "x_m", "y_m", "ros_s", "leg", .075, True)
        item["legs"] = []
        for leg in legs:
            lr = pack(leg, LEG_FIELDS)
            lr["target"] = coords.get(lr["name"])
            lr["track"] = trace.get(lr["name"], [])
            lr["seconds"] = pack(leg, (k for k in leg if k.startswith("time_")))
            n = leg.get("live_n")
            if n and leg.get("live_xy_sq_m2") is not None:
                lr["rmse"] = round(100*math.sqrt(leg["live_xy_sq_m2"]/n), 5)
            item["legs"].append(lr)
        ordered = sorted(gates, key=lambda r: r.get("crossing_start_s", math.inf))
        item["passages"] = [pack(r, GATE_FIELDS) for r in ordered]
        item["vehicles"] = []
        for actor in sorted({a["actor"] for a in actors}):
            name = f"actor_{actor}.csv" if actor else "actor.csv"
            lines = polylines(folder/name, "actor_x", "actor_y", "t").get("", [])
            item["vehicles"].extend(lines)
        runs.append(item)
    return {"runs": runs, "maps": maps}


def render(payload):
    raw = json.dumps(payload, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    # The data block is non-executable. Even an error description cannot
    # terminate it or insert markup into the document.
    raw = raw.replace("<", r"\u003c").replace(">", r"\u003e").replace("&", r"\u0026")
    return Path(__file__).with_name("review.html.in").read_text().replace("@DATA@", raw)
